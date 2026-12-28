/* Lua-среда исполнения скриптов датчиков: одна VM, отдельная задача.
   Все обращения к lua_State выполняются ТОЛЬКО из lua-задачи; запросы из
   других задач (http_api, адаптеры) ставятся в очередь FreeRTOS.

   File = /littlefs/scripts/<name>.lua; behavior is determined by hooks:
     on_update()  — on a schedule (sensor element, web «Sensors» + MQTT);
     on_frame(fx) — LED frames, activation rgb_effect('fx:name').
   Both hooks in one file share state/local variables: the effect env is borrowed
   from the registered script. Each file has its own env table (metatable
   __index=_G), so global names of different files do not collide. */
#include "lua_runtime.h"

#include "storage_littlefs.h"
#include "gpio_map.h"
#include "mqtt_manager.h"
#include "ledc_shared.h"
#include "rgb_led.h"
#include "virtual_state.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_private/adc_private.h"
#include "soc/soc_caps.h"
#include "esp_netif_sntp.h"
#include "time_sync.h"
#include "cJSON.h"
#include "wifi_manager.h"

#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

/* Lua 5.5 headers не оборачивают API в extern "C" — делаем это сами,
   иначе C++-компилятор порождает машинированные имена и линкер не
   находит символы liblua.a. */
extern "C" {
#include <lua.h>
#include <lualib.h>
#include <lauxlib.h>
}

#include <sys/stat.h>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <cmath>
#include <map>
#include <algorithm>
#include <mutex>
#include <string>
#include <vector>
#include <deque>

static const char *TAG = "lua_runtime";

static const char *SCRIPTS_DIR = STORAGE_LITTLEFS_MOUNT_POINT "/scripts";
static const char *EFFECTS_DIR = STORAGE_LITTLEFS_MOUNT_POINT "/effects";
/* Ключ таблицы окружений в реестре Lua-состояния */
#define REGKEY "HUB_SCRIPTS"
/* Бюджет CPU на один вызов on_update(): защита от while true do end */
static const int64_t QUOTA_US = 250 * 1000;
/* Период планировщика */
static const int64_t TICK_US = 250 * 1000;

/* Время последнего mqtt_publish() из Lua-скрипта (esp_timer, мкс).
   -1 — публикаций ещё не было. */
static int64_t s_last_pub_us = -1;
/* Минимальный интервал скрипта */
static const uint32_t MIN_SCRIPT_INTERVAL_MS = 250;

static ISensorDataSource *s_src = nullptr;
static lua_State *s_L = nullptr;
static QueueHandle_t s_cmd_q = nullptr;
static TaskHandle_t s_task = nullptr;

/* id скрипта, выполняемого прямо сейчас (только lua-задача; для log()) */
static std::string s_current = "?";
/* окно watchdog: до какого времени разрешён счёт инструкций */
static int64_t s_quota_end_us = 0;

/* ------------------------------------------------------------------ */
/* Журнал log()/print() из скриптов: кольцевой буфер в RAM             */
/* ------------------------------------------------------------------ */
static std::mutex s_log_mtx;
static std::vector<std::string> s_logs;

static void add_log_line(const std::string &s) {
    std::lock_guard<std::mutex> l(s_log_mtx);
    s_logs.push_back(s);
    if (s_logs.size() > 100) s_logs.erase(s_logs.begin(), s_logs.end() - 100);
}

std::vector<std::string> lua_runtime_recent_logs(size_t count) {
    std::lock_guard<std::mutex> l(s_log_mtx);
    if (count >= s_logs.size()) return s_logs;
    return std::vector<std::string>(s_logs.end() - (ptrdiff_t)count, s_logs.end());
}

/* ------------------------------------------------------------------ */
/* Реестр скриптов и результаты                                        */
/* ------------------------------------------------------------------ */
struct ScriptCtx {
    std::string id;
    std::string file;
    uint32_t interval_ms = MIN_SCRIPT_INTERVAL_MS;
    uint32_t last_run_ms = 0;
    bool compiled = false;      // file loaded and on_update() found
    bool has_frame = false;     // the file also contains on_frame() — can be an animation
    std::string error;
};

struct Res {
    SensorDataMap data;
    SensorTextDataMap text_data;
    bool has = false;
    std::string error;
    std::string file;
    bool has_frame = false;     // the file contains on_frame() (for the UI list)
    int64_t last_us = -1;       // duration of the last on_update()
    int64_t max_us = 0;         // maximum duration since loading
};

static std::vector<ScriptCtx> s_scripts;            // только lua-задача
static std::mutex s_res_mtx;                         // защищает s_results
static std::map<std::string, Res> s_results;         // lua-задача пишет, читают другие

/* ------------------------------------------------------------------ */
/* Очередь команд                                                      */
/* ------------------------------------------------------------------ */
enum CmdType { CMD_ADD = 1, CMD_DEL, CMD_RELOAD, CMD_TEST, CMD_RUN_ONCE, CMD_NET_UP };

struct Cmd {
    CmdType type;
    char id[64];
    char file[64];
    uint32_t interval_ms;
    EventGroupHandle_t done;   // только для CMD_TEST
};

struct LuaMqttMessage { std::string topic, payload; };
static std::mutex s_mqtt_queue_mtx;
static std::deque<LuaMqttMessage> s_mqtt_queue;
static std::map<std::string, std::vector<std::string>> s_script_mqtt_topics;
static void lua_runtime_on_mqtt(const std::string &topic, const std::string &payload) {
    std::lock_guard<std::mutex> lock(s_mqtt_queue_mtx);
    if (s_mqtt_queue.size() >= 16) s_mqtt_queue.pop_front();
    s_mqtt_queue.push_back({topic, payload});
}
void lua_runtime_on_mqtt_message(const std::string &topic, const std::string &payload) {
    lua_runtime_on_mqtt(topic, payload);
}

/* ------------------------------------------------------------------ */
/* Хелпер: копирование строк в очередь команд                          */
/* ------------------------------------------------------------------ */
static void copy_str(char *dst, size_t cap, const std::string &s) {
    size_t n = s.size() < cap - 1 ? s.size() : cap - 1;
    memcpy(dst, s.c_str(), n);
    dst[n] = '\0';
}

/* ------------------------------------------------------------------ */
/* Lua: окружение скрипта + загрузка файла                             */
/* ------------------------------------------------------------------ */

/* Стек: [.., reg] -> [.., reg, env]. Создаёт env с self/state/tick
   и метатаблицей __index=_G (глобальные имена скриптов изолированы). */
static void create_env(lua_State *L, const std::string &id, const std::string &file) {
    lua_newtable(L);                                  // env
    lua_newtable(L);                                  // metatable
    lua_getglobal(L, "_G");
    lua_setfield(L, -2, "__index");
    lua_setmetatable(L, -2);
    /* self = {id=..., script=file} */
    lua_createtable(L, 0, 2);
    lua_pushlstring(L, id.c_str(), id.size());
    lua_setfield(L, -2, "id");
    lua_pushlstring(L, file.c_str(), file.size());
    lua_setfield(L, -2, "script");
    lua_setfield(L, -2, "self");
    /* state = {} — живёт между вызовами on_update() */
    lua_newtable(L);
    lua_setfield(L, -2, "state");
    lua_pushinteger(L, 0);
    lua_setfield(L, -2, "tick");
}

/* Стек: [.., reg, env]. Загружает файл в env и исполняет чанк
   (определяет on_update). Возвращает "" либо текст ошибки.
   При ошибке errmsg снят; env остаётся на стеке.
   require_update=false — для эффектов (требуется on_frame, не on_update). */
static std::string compile_current_env(lua_State *L, const std::string &file,
                                       const char *base_dir = nullptr, bool require_update = true) {
    std::string path = std::string(base_dir ? base_dir : SCRIPTS_DIR) + "/" + file;
    char *buf = nullptr;
    size_t size = 0;
    if (storage_littlefs_read_file(path.c_str(), &buf, &size) != ESP_OK) {
        return "файл недоступен: " + path;
    }
    int r = luaL_loadbufferx(L, buf, size, ("@" + file).c_str(), "t");
    if (r == LUA_OK) {
        /* env становится _ENV чанка (первый upvalue) */
        lua_pushvalue(L, -2);
        lua_setupvalue(L, -2, 1);
        r = lua_pcall(L, 0, 0, 0);
    }
    free(buf);
    if (r != LUA_OK) {
        const char *e = lua_tostring(L, -1);
        std::string err = e ? e : "ошибка загрузки";
        lua_pop(L, 1);
        return err;
    }
    if (!require_update) return "";
    /* Скрипт обязан определить on_update() */
    lua_getfield(L, -1, "on_update");
    bool ok = lua_isfunction(L, -1);
    lua_pop(L, 1);
    if (!ok) return "не определена функция on_update()";
    return "";
}

/* Загрузить/перегрузить один скрипт, обновив запись в s_scripts.
   ВАЖНО: параметры по значению — при CMD_RELOAD вызов идёт по ссылкам
   на поля записей, а load_one перезаписывает саму запись (*sc = ScriptCtx()). */
static void load_one(std::string id, std::string file, uint32_t interval_ms) {
    s_script_mqtt_topics.erase(id);
    s_current = id;
    ScriptCtx *sc = nullptr;
    for (auto &s : s_scripts) if (s.id == id) { sc = &s; break; }
    if (!sc) {
        ScriptCtx n;
        n.id = id;
        s_scripts.push_back(n);
        sc = &s_scripts.back();
    }
    *sc = ScriptCtx();
    sc->id = id;
    sc->file = file;
    sc->interval_ms = interval_ms < MIN_SCRIPT_INTERVAL_MS ? MIN_SCRIPT_INTERVAL_MS : interval_ms;

    lua_getfield(s_L, LUA_REGISTRYINDEX, REGKEY);      // reg
    create_env(s_L, id, file);                          // [reg, env]
    std::string err = compile_current_env(s_L, file);
    if (err.empty()) {
        lua_pushvalue(s_L, -1);
        lua_setfield(s_L, -3, id.c_str());             // reg[id] = env
        sc->compiled = true;
        /* on_frame() is optional: the file can also be a LED animation */
        lua_getfield(s_L, -2, "on_frame");
        sc->has_frame = lua_isfunction(s_L, -1);
        lua_pop(s_L, 1);
        ESP_LOGI(TAG, "скрипт '%s' (%s) загружен%s", id.c_str(), file.c_str(),
                 sc->has_frame ? ", есть on_frame() — возможен как анимация" : "");
    } else {
        sc->error = err;
        ESP_LOGW(TAG, "скрипт '%s' (%s): %s", id.c_str(), file.c_str(), err.c_str());
    }
    lua_settop(s_L, 0);
    s_current = "?";
    {
        std::lock_guard<std::mutex> l(s_res_mtx);
        Res &r = s_results[id];
        r.file = file;
        r.has_frame = sc->has_frame;
        r.error = sc->error;
    }
}

static void remove_env(const std::string &key) {
    lua_getfield(s_L, LUA_REGISTRYINDEX, REGKEY);
    lua_pushnil(s_L);
    lua_setfield(s_L, -2, key.c_str());
    lua_settop(s_L, 0);
}

/* ------------------------------------------------------------------ */
/* Мосты C <-> Lua (регистрируются в _G один раз при старте VM)        */
/* ------------------------------------------------------------------ */

/* log(...) / print(...) — в кольцевой буфер + ESP_LOG */
static int l_log(lua_State *L) {
    int n = lua_gettop(L);
    std::string s = "[" + s_current + "] ";
    for (int i = 1; i <= n; i++) {
        size_t len = 0;
        const char *str = luaL_tolstring(L, i, &len);
        if (i > 1) s += ' ';
        s += (str ? str : "?");
        lua_pop(L, 1);
    }
    if (s.size() > 500) s.resize(500);
    add_log_line(s);
    ESP_LOGI(TAG, "%s", s.c_str());
    return 0;
}

/* read(id) — синоним sensors[id]; nil, если элемента нет */
static int l_read(lua_State *L) {
    const char *id = luaL_checkstring(L, 1);
    lua_getglobal(L, "sensors");
    if (lua_istable(L, -1)) lua_getfield(L, -1, id);
    else lua_pushnil(L);
    return 1;
}

/* virtual_get(id) — значение виртуального элемента «Сенсоров» по ID:
   поле ввода (INPUT) — число, если введено число (коэффициент/время),
   иначе строка (текст); переключатель (SWITCH) — 0/1.
   nil, если элемента нет. Текстовые значения в таблице sensors недоступны
   (она числовая) — только здесь. */
static int l_virtual_get(lua_State *L) {
    const char *id = luaL_checkstring(L, 1);
    std::string raw;
    if (!virtual_state_get(std::string(id), raw)) { lua_pushnil(L); return 1; }
    /* целиком число? — отдаём number, скрипт сразу может умножать */
    char *end = nullptr;
    errno = 0;
    double d = strtod(raw.c_str(), &end);
    if (!raw.empty() && end && *end == '\0' && errno == 0) {
        lua_pushnumber(L, (lua_Number)d);
        return 1;
    }
    lua_pushlstring(L, raw.c_str(), raw.size());
    return 1;
}

/* virtual_set(id, value) — записать значение виртуального элемента:
   value — число или строка (до 256 знаков), boolean -> 1/0.
   Сохранение в NVS — только если у элемента в web-форме включён
   «Сохранять состояние» (cfg.persist); иначе значение до перезагрузки.
   Возвращает true/false. */
static int l_virtual_set(lua_State *L) {
    const char *id = luaL_checkstring(L, 1);
    std::string raw;
    if (lua_isboolean(L, 2)) {
        raw = lua_toboolean(L, 2) ? "1" : "0";
    } else if (lua_isnumber(L, 2)) {
        char buf[32];
        snprintf(buf, sizeof(buf), "%.10g", (double)lua_tonumber(L, 2));
        raw = buf;
    } else if (lua_isstring(L, 2)) {
        size_t len = 0;
        const char *s = lua_tolstring(L, 2, &len);
        if (s) raw.assign(s, len);
    } else {
        return luaL_error(L, "virtual_set: value должен быть числом или строкой");
    }
    if (raw.size() > VIRTUAL_STATE_VALUE_MAX) raw.resize(VIRTUAL_STATE_VALUE_MAX);
    /* сохранять в NVS — только элементы с cfg.persist=true (из web-формы) */
    bool persist = false;
    if (s_src)
        for (auto &c : s_src->configs())
            if (c.driver == "virtual" && c.id == id) { persist = c.persist; break; }
    esp_err_t e = virtual_state_set(std::string(id), raw, persist);
    if (e != ESP_OK)
        return luaL_error(L, "virtual_set: не удалось записать значение (%s)", esp_err_to_name(e));
    lua_pushboolean(L, 1);
    return 1;
}

/* thermostat_set(id, running, target, hysteresis, curve, factor) — изменить runtime-параметры
   виртуального термостата (THERMOSTAT_H или THERMOSTAT_W). Параметры optional;
   nil — не менять. Для THERMOSTAT_H используются running/target/hysteresis,
   для THERMOSTAT_W — running/curve/factor. Состояние хранится в virtual_state
   (persist зависит от настройки элемента). Возвращает true/false. */
static int l_thermostat_set(lua_State *L) {
    const char *id = luaL_checkstring(L, 1);
    bool has_running = false, running = false;
    bool has_target = false;
    bool has_hysteresis = false;
    bool has_curve = false;
    bool has_factor = false;
    float target = 0.0f, hysteresis = 0.0f, curve = 0.0f, factor = 0.0f;
    if (lua_gettop(L) >= 2 && !lua_isnil(L, 2)) {
        has_running = true;
        running = lua_toboolean(L, 2);
    }
    if (lua_gettop(L) >= 3 && !lua_isnil(L, 3)) {
        has_target = true;
        target = (float)luaL_checknumber(L, 3);
    }
    if (lua_gettop(L) >= 4 && !lua_isnil(L, 4)) {
        has_hysteresis = true;
        hysteresis = (float)luaL_checknumber(L, 4);
    }
    if (lua_gettop(L) >= 5 && !lua_isnil(L, 5)) {
        has_curve = true;
        curve = (float)luaL_checknumber(L, 5);
    }
    if (lua_gettop(L) >= 6 && !lua_isnil(L, 6)) {
        has_factor = true;
        factor = (float)luaL_checknumber(L, 6);
    }

    bool persist = false;
    const SensorConfig *cfg = nullptr;
    std::string thermostat_type;
    if (s_src) {
        for (auto &c : s_src->configs()) {
            if (c.driver == "virtual" && (c.type == "THERMOSTAT_H" || c.type == "THERMOSTAT_W") && c.id == id) {
                cfg = &c;
                persist = c.persist;
                thermostat_type = c.type;
                break;
            }
        }
    }
    if (!cfg)
        return luaL_error(L, "thermostat_set: термостат '%s' не найден", id);

    cJSON *root = cJSON_CreateObject();
    if (!root) return luaL_error(L, "thermostat_set: ошибка JSON");

    if (thermostat_type == "THERMOSTAT_H") {
        float cur_target = cfg->target_temp;
        float cur_hysteresis = cfg->hysteresis;
        bool cur_running = true;
        std::string raw;
        if (virtual_state_get(id, raw) && !raw.empty()) {
            cJSON *st = cJSON_Parse(raw.c_str());
            if (st) {
                cJSON *v;
                if ((v = cJSON_GetObjectItem(st, "target")) && cJSON_IsNumber(v))
                    cur_target = (float)v->valuedouble;
                if ((v = cJSON_GetObjectItem(st, "hysteresis")) && cJSON_IsNumber(v))
                    cur_hysteresis = (float)v->valuedouble;
                if ((v = cJSON_GetObjectItem(st, "running")) && cJSON_IsBool(v))
                    cur_running = cJSON_IsTrue(v);
                cJSON_Delete(st);
            }
        }
        if (has_target) cur_target = std::round(target * 100.0f) / 100.0f;
        if (has_hysteresis) cur_hysteresis = std::round(hysteresis * 100.0f) / 100.0f;
        if (has_running) cur_running = running;
        cJSON_AddNumberToObject(root, "target", cur_target);
        cJSON_AddNumberToObject(root, "hysteresis", cur_hysteresis);
        cJSON_AddBoolToObject(root, "running", cur_running);
    } else {
        float cur_curve = cfg->curve;
        float cur_factor = 1.0f;
        bool cur_running = true;
        std::string raw;
        if (virtual_state_get(id, raw) && !raw.empty()) {
            cJSON *st = cJSON_Parse(raw.c_str());
            if (st) {
                cJSON *v;
                if ((v = cJSON_GetObjectItem(st, "curve")) && cJSON_IsNumber(v))
                    cur_curve = (float)v->valuedouble;
                if ((v = cJSON_GetObjectItem(st, "factor")) && cJSON_IsNumber(v))
                    cur_factor = (float)v->valuedouble;
                if ((v = cJSON_GetObjectItem(st, "running")) && cJSON_IsBool(v))
                    cur_running = cJSON_IsTrue(v);
                cJSON_Delete(st);
            }
        }
        if (has_curve) cur_curve = std::round(curve * 100.0f) / 100.0f;
        if (has_factor) cur_factor = std::round(factor * 100.0f) / 100.0f;
        if (has_running) cur_running = running;
        if (cur_curve < 0.1f) cur_curve = 0.1f;
        if (cur_curve > 5.0f) cur_curve = 5.0f;
        if (cur_factor < 0.0f) cur_factor = 0.0f;
        if (cur_factor > 10.0f) cur_factor = 10.0f;
        cJSON_AddNumberToObject(root, "curve", cur_curve);
        cJSON_AddNumberToObject(root, "factor", cur_factor);
        cJSON_AddBoolToObject(root, "running", cur_running);
    }

    char *str = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!str) return luaL_error(L, "thermostat_set: ошибка JSON");
    std::string json(str);
    cJSON_free(str);

    esp_err_t e = virtual_state_set(id, json, persist);
    if (e != ESP_OK)
        return luaL_error(L, "thermostat_set: не удалось записать состояние (%s)", esp_err_to_name(e));
    lua_pushboolean(L, 1);
    return 1;
}

/* pid_set(id, running?, setpoint?, kp?, ki?, kd?, tuner?) — изменить runtime-параметры
   виртуального PID-термостата (THERMOSTAT_PID). Параметры optional; nil — не менять.
   Состояние хранится в virtual_state (persist зависит от настройки элемента).
   Возвращает true/false. */
static int l_pid_set(lua_State *L) {
    const char *id = luaL_checkstring(L, 1);
    bool has_running = false, running = false;
    bool has_setpoint = false, has_kp = false, has_ki = false, has_kd = false;
    bool has_tuner = false, has_tuner_type = false;
    float setpoint = 0.0f, kp = 0.0f, ki = 0.0f, kd = 0.0f;
    bool tuner_enabled = false;
    int tuner_type = 0;
    if (lua_gettop(L) >= 2 && !lua_isnil(L, 2)) {
        has_running = true;
        running = lua_toboolean(L, 2);
    }
    if (lua_gettop(L) >= 3 && !lua_isnil(L, 3)) {
        has_setpoint = true;
        setpoint = (float)luaL_checknumber(L, 3);
    }
    if (lua_gettop(L) >= 4 && !lua_isnil(L, 4)) {
        has_kp = true;
        kp = (float)luaL_checknumber(L, 4);
    }
    if (lua_gettop(L) >= 5 && !lua_isnil(L, 5)) {
        has_ki = true;
        ki = (float)luaL_checknumber(L, 5);
    }
    if (lua_gettop(L) >= 6 && !lua_isnil(L, 6)) {
        has_kd = true;
        kd = (float)luaL_checknumber(L, 6);
    }
    if (lua_gettop(L) >= 7 && !lua_isnil(L, 7)) {
        has_tuner = true;
        tuner_enabled = lua_toboolean(L, 7);
    }
    if (lua_gettop(L) >= 8 && !lua_isnil(L, 8)) {
        has_tuner_type = true;
        tuner_type = (int)luaL_checkinteger(L, 8);
    }

    const SensorConfig *cfg = nullptr;
    if (s_src) {
        for (auto &c : s_src->configs()) {
            if (c.driver == "virtual" && c.type == "THERMOSTAT_PID" && c.id == id) {
                cfg = &c;
                break;
            }
        }
    }
    if (!cfg)
        return luaL_error(L, "pid_set: PID-термостат '%s' не найден", id);

    bool ok = s_src->setPidThermostatRuntime(id,
                                             has_running, running,
                                             has_setpoint, setpoint,
                                             has_kp, kp,
                                             has_ki, ki,
                                             has_kd, kd,
                                             has_tuner, tuner_enabled, has_tuner_type, tuner_type);
    if (!ok)
        return luaL_error(L, "pid_set: не удалось изменить состояние термостата '%s'", id);
    lua_pushboolean(L, 1);
    return 1;
}

static int l_opentherm_request(lua_State *L) {
    const char *sensor = luaL_checkstring(L, 1);
    const char *operation = luaL_checkstring(L, 2);
    lua_Integer id = luaL_checkinteger(L, 3);
    lua_Integer data = luaL_checkinteger(L, 4);
    unsigned int type;
    if (!strcmp(operation, "read")) type = 0;
    else if (!strcmp(operation, "write")) type = 1;
    else if (!strcmp(operation, "invalid")) type = 2;
    else return luaL_error(L, "opentherm_request: expected read, write or invalid");
    if (id < 0 || id > 255 || data < 0 || data > 65535)
        return luaL_error(L, "opentherm_request: id or data out of range");
    uint32_t ticket = 0;
    std::string error;
    if (!s_src || !s_src->openThermRequest(sensor, type, (unsigned int)id,
                                            (unsigned int)data, ticket, error)) {
        lua_pushnil(L);
        lua_pushstring(L, s_src ? error.c_str() : "not_running");
        return 2;
    }
    lua_pushinteger(L, ticket);
    return 1;
}

static int l_opentherm_result(lua_State *L) {
    const char *sensor = luaL_checkstring(L, 1);
    lua_Integer ticket = luaL_checkinteger(L, 2);
    if (ticket <= 0 || (uint64_t)ticket > UINT32_MAX)
        return luaL_error(L, "opentherm_result: invalid ticket");
    bool consume = lua_isnoneornil(L, 3) || lua_toboolean(L, 3);
    RawCommandResult result;
    if (!s_src || !s_src->openThermResult(sensor, (uint32_t)ticket, result, consume)) {
        lua_pushnil(L);
        lua_pushstring(L, "not_found");
        return 2;
    }
    lua_newtable(L);
    lua_pushboolean(L, result.complete); lua_setfield(L, -2, "complete");
    lua_pushstring(L, result.status.c_str()); lua_setfield(L, -2, "status");
    lua_pushinteger(L, result.request); lua_setfield(L, -2, "request");
    if (result.has_response) {
        lua_pushinteger(L, result.response); lua_setfield(L, -2, "response");
        lua_pushinteger(L, result.response & 0xffffu); lua_setfield(L, -2, "data");
    }
    return 1;
}

/* mqtt_publish(topic, payload, retain?); payload по умолчанию "", retain по умолчанию false */
static int l_mqtt_publish(lua_State *L) {
    const char *topic = luaL_checkstring(L, 1);
    size_t len = 0;
    const char *payload = luaL_optlstring(L, 2, "", &len);
    bool retain = lua_toboolean(L, 3);
    esp_err_t e = mqtt_manager_publish(topic, std::string(payload, len), retain);
    if (e != ESP_OK) {
        lua_pushnil(L);
        lua_pushstring(L, esp_err_to_name(e));
        return 2;
    }
    /* Запоминаем время успешной публикации для телеметрии "lua.last_pub_ago_s" */
    s_last_pub_us = esp_timer_get_time();
    lua_pushboolean(L, 1);
    return 1;
}

static int l_mqtt_connected(lua_State *L) {
    lua_pushboolean(L, mqtt_manager_status().connected);
    return 1;
}

static int l_mqtt_subscribe(lua_State *L) {
    const char *topic = luaL_checkstring(L, 1);
    esp_err_t e = mqtt_manager_subscribe(topic);
    if (e != ESP_OK) {
        lua_pushnil(L);
        lua_pushstring(L, esp_err_to_name(e));
        return 2;
    }
    auto &topics = s_script_mqtt_topics[s_current];
    if (std::find(topics.begin(), topics.end(), topic) == topics.end()) topics.emplace_back(topic);
    lua_pushboolean(L, 1);
    return 1;
}

/* ------------------------------------------------------------------ */
/* HTTP/HTTPS: синхронные GET/POST из Lua-скриптов.                   */
/* Используется esp_http_client + mbedtls (crt bundle). Вызов блокирует */
/* lua-задачу, поэтому подходит для редких запросов (погода, API и т.п.).*/
/* ------------------------------------------------------------------ */

/* RFC 3986 unreserved: A-Z a-z 0-9 - _ . ~. Пробел кодируется как %20. */
static std::string url_encode(const std::string &value) {
    std::string escaped;
    escaped.reserve(value.size() * 3);
    for (unsigned char c : value) {
        if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') {
            escaped += static_cast<char>(c);
        } else {
            char buf[8];
            snprintf(buf, sizeof(buf), "%%%02X", c);
            escaped += buf;
        }
    }
    return escaped;
}

static int l_url_encode(lua_State *L) {
    size_t len = 0;
    const char *s = luaL_checklstring(L, 1, &len);
    std::string encoded = url_encode(std::string(s, len));
    lua_pushlstring(L, encoded.c_str(), encoded.size());
    return 1;
}

static int l_wifi_connected(lua_State *L) {
    lua_pushboolean(L, wifi_manager_status().sta_connected);
    return 1;
}

struct HttpCtx {
    std::string body;
    size_t max_size = 16384;
    bool truncated = false;
};

static esp_err_t lua_http_event(esp_http_client_event_t *evt) {
    if (evt->event_id == HTTP_EVENT_ON_DATA && evt->data && evt->data_len > 0) {
        HttpCtx *ctx = static_cast<HttpCtx *>(evt->user_data);
        size_t avail = 0;
        if (ctx->body.size() < ctx->max_size) avail = ctx->max_size - ctx->body.size();
        size_t to_copy = evt->data_len < (int)avail ? evt->data_len : avail;
        if (to_copy > 0) {
            ctx->body.append(static_cast<const char *>(evt->data), to_copy);
        }
        if (to_copy < (size_t)evt->data_len) ctx->truncated = true;
    }
    return ESP_OK;
}



static void parse_http_options(lua_State *L, int opts_idx,
                               int &timeout_ms, size_t &max_size,
                               bool &follow_redirects, int &max_redirects,
                               std::vector<std::pair<std::string, std::string>> &headers) {
    if (!lua_istable(L, opts_idx)) return;
    lua_getfield(L, opts_idx, "timeout_ms");
    if (lua_isnumber(L, -1)) timeout_ms = (int)lua_tointeger(L, -1);
    lua_pop(L, 1);

    lua_getfield(L, opts_idx, "max_size");
    if (lua_isnumber(L, -1)) max_size = (size_t)lua_tointeger(L, -1);
    lua_pop(L, 1);

    lua_getfield(L, opts_idx, "follow_redirects");
    if (lua_isboolean(L, -1)) follow_redirects = lua_toboolean(L, -1);
    lua_pop(L, 1);

    lua_getfield(L, opts_idx, "max_redirects");
    if (lua_isnumber(L, -1)) max_redirects = (int)lua_tointeger(L, -1);
    lua_pop(L, 1);

    lua_getfield(L, opts_idx, "headers");
    if (lua_istable(L, -1)) {
        lua_pushnil(L);
        while (lua_next(L, -2) != 0) {
            if (lua_type(L, -2) == LUA_TSTRING && lua_isstring(L, -1)) {
                headers.emplace_back(lua_tostring(L, -2), lua_tostring(L, -1));
            }
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
}

static int l_http_get(lua_State *L) {
    const char *url = luaL_checkstring(L, 1);
    if (!url || !*url) return luaL_argerror(L, 1, "URL пустой");

    WifiStatus st = wifi_manager_status();
    if (!st.sta_connected) {
        lua_pushnil(L);
        lua_pushnil(L);
        lua_pushstring(L, "WiFi STA не подключена");
        return 3;
    }

    int timeout_ms = 8000;
    size_t max_size = 16384;
    bool follow_redirects = true;
    int max_redirects = 5;
    std::vector<std::pair<std::string, std::string>> headers;
    parse_http_options(L, 2, timeout_ms, max_size, follow_redirects, max_redirects, headers);

    if (timeout_ms < 1000) timeout_ms = 1000;
    if (timeout_ms > 60000) timeout_ms = 60000;
    if (max_size < 256) max_size = 256;
    if (max_size > 65536) max_size = 65536;

    HttpCtx ctx;
    ctx.max_size = max_size;

    esp_http_client_config_t cfg = {};
    cfg.url = url;
    cfg.method = HTTP_METHOD_GET;
    cfg.timeout_ms = timeout_ms;
    cfg.buffer_size = 4096;
    cfg.buffer_size_tx = 1024;
    cfg.event_handler = lua_http_event;
    cfg.user_data = &ctx;
    cfg.max_redirection_count = follow_redirects ? max_redirects : 0;
    cfg.disable_auto_redirect = !follow_redirects;
#ifdef CONFIG_MBEDTLS_CERTIFICATE_BUNDLE
    cfg.crt_bundle_attach = esp_crt_bundle_attach;
#endif

    /* Продлеваем окно watchdog на время блокирующего сетевого вызова. */
    s_quota_end_us = esp_timer_get_time() + (int64_t)timeout_ms * 1000 + 500 * 1000;

    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (!client) {
        lua_pushnil(L);
        lua_pushnil(L);
        lua_pushstring(L, "esp_http_client_init failed");
        return 3;
    }
    for (auto &h : headers) {
        esp_http_client_set_header(client, h.first.c_str(), h.second.c_str());
    }

    esp_err_t err = esp_http_client_perform(client);
    int status = 0;
    if (err == ESP_OK) status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);

    if (err != ESP_OK) {
        lua_pushnil(L);
        lua_pushnil(L);
        lua_pushstring(L, esp_err_to_name(err));
        return 3;
    }

    lua_pushlstring(L, ctx.body.data(), ctx.body.size());
    lua_pushinteger(L, status);
    if (ctx.truncated) {
        lua_pushstring(L, "response truncated");
    } else if (status < 200 || status >= 300) {
        lua_pushstring(L, "HTTP error");
    } else {
        lua_pushnil(L);
    }
    return 3;
}
static int l_http_post(lua_State *L) {
    const char *url = luaL_checkstring(L, 1);
    if (!url || !*url) return luaL_argerror(L, 1, "URL пустой");
    size_t body_len = 0;
    const char *body = luaL_checklstring(L, 2, &body_len);

    WifiStatus st = wifi_manager_status();
    if (!st.sta_connected) {
        lua_pushnil(L);
        lua_pushnil(L);
        lua_pushstring(L, "WiFi STA не подключена");
        return 3;
    }

    int timeout_ms = 8000;
    size_t max_size = 16384;
    bool follow_redirects = true;
    int max_redirects = 5;
    std::vector<std::pair<std::string, std::string>> headers;
    parse_http_options(L, 3, timeout_ms, max_size, follow_redirects, max_redirects, headers);

    if (timeout_ms < 1000) timeout_ms = 1000;
    if (timeout_ms > 60000) timeout_ms = 60000;
    if (max_size < 256) max_size = 256;
    if (max_size > 65536) max_size = 65536;

    HttpCtx ctx;
    ctx.max_size = max_size;

    esp_http_client_config_t cfg = {};
    cfg.url = url;
    cfg.method = HTTP_METHOD_POST;
    cfg.timeout_ms = timeout_ms;
    cfg.buffer_size = 4096;
    cfg.buffer_size_tx = 1024;
    cfg.event_handler = lua_http_event;
    cfg.user_data = &ctx;
    cfg.max_redirection_count = follow_redirects ? max_redirects : 0;
    cfg.disable_auto_redirect = !follow_redirects;
#ifdef CONFIG_MBEDTLS_CERTIFICATE_BUNDLE
    cfg.crt_bundle_attach = esp_crt_bundle_attach;
#endif

    s_quota_end_us = esp_timer_get_time() + (int64_t)timeout_ms * 1000 + 500 * 1000;

    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (!client) {
        lua_pushnil(L);
        lua_pushnil(L);
        lua_pushstring(L, "esp_http_client_init failed");
        return 3;
    }
    for (auto &h : headers) {
        esp_http_client_set_header(client, h.first.c_str(), h.second.c_str());
    }
    esp_http_client_set_post_field(client, body, (int)body_len);

    esp_err_t err = esp_http_client_perform(client);
    int status = 0;
    if (err == ESP_OK) status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);

    if (err != ESP_OK) {
        lua_pushnil(L);
        lua_pushnil(L);
        lua_pushstring(L, esp_err_to_name(err));
        return 3;
    }

    lua_pushlstring(L, ctx.body.data(), ctx.body.size());
    lua_pushinteger(L, status);
    if (ctx.truncated) {
        lua_pushstring(L, "response truncated");
    } else if (status < 200 || status >= 300) {
        lua_pushstring(L, "HTTP error");
    } else {
        lua_pushnil(L);
    }
    return 3;
}




/* ------------------------------------------------------------------ */
/* GPIO: white-list gpio_map + защита пинов, занятых I2C-датчиками      */
/* ------------------------------------------------------------------ */
static bool pin_allowed(int pin, std::string *why) {
    bool listed = false;
    for (int g : gpio_map_available()) if (g == pin) { listed = true; break; }
    if (!listed) {
        if (why) *why = "GPIO " + std::to_string(pin) + " отсутствует в списке доступных";
        return false;
    }
    if (rgb_led_owns_gpio(pin)) {
        if (why) *why = "GPIO " + std::to_string(pin) + " занят RGB-светодиодом";
        return false;
    }
    if (s_src) {
        for (auto &c : s_src->configs()) {
            if (c.driver == "opentherm" &&
                (c.opentherm_rx_gpio == pin || c.opentherm_tx_gpio == pin)) {
                if (why) *why = "GPIO " + std::to_string(pin) + " занят OpenTherm '" + c.id + "'";
                return false;
            }
            if (c.driver != "lua" && (c.sda_gpio == pin || c.scl_gpio == pin)) {
                if (why) *why = "GPIO " + std::to_string(pin) + " занят шиной I2C датчика '" + c.id + "'";
                return false;
            }
        }
    }
    return true;
}

static int l_gpio_mode(lua_State *L) {
    int pin = (int)luaL_checkinteger(L, 1);
    const char *mode = luaL_checkstring(L, 2);
    std::string why;
    if (!pin_allowed(pin, &why)) return luaL_error(L, "gpio_mode: %s", why.c_str());
    gpio_config_t c = {};
    c.pin_bit_mask = 1ULL << pin;
    if (!strcmp(mode, "out")) c.mode = GPIO_MODE_OUTPUT;
    else if (!strcmp(mode, "in")) c.mode = GPIO_MODE_INPUT;
    else if (!strcmp(mode, "in_pu")) { c.mode = GPIO_MODE_INPUT; c.pull_up_en = GPIO_PULLUP_ENABLE; }
    else if (!strcmp(mode, "in_pd")) { c.mode = GPIO_MODE_INPUT; c.pull_down_en = GPIO_PULLDOWN_ENABLE; }
    else return luaL_error(L, "gpio_mode: режим '%s' не поддерживается (in|in_pu|in_pd|out)", mode);
    if (gpio_config(&c) != ESP_OK) return luaL_error(L, "gpio_mode: gpio_config() failed");
    lua_pushboolean(L, 1);
    return 1;
}

static int l_gpio_read(lua_State *L) {
    int pin = (int)luaL_checkinteger(L, 1);
    std::string why;
    if (!pin_allowed(pin, &why)) return luaL_error(L, "gpio_read: %s", why.c_str());
    lua_pushinteger(L, gpio_get_level((gpio_num_t)pin));
    return 1;
}

static int l_gpio_write(lua_State *L) {
    int pin = (int)luaL_checkinteger(L, 1);
    lua_Integer v = luaL_checkinteger(L, 2);
    std::string why;
    if (!pin_allowed(pin, &why)) return luaL_error(L, "gpio_write: %s", why.c_str());
    /* выход настраиваем ленивым образом при каждой записи (дёшево и безопасно) */
    gpio_config_t c = {};
    c.pin_bit_mask = 1ULL << pin;
    c.mode = GPIO_MODE_OUTPUT;
    if (gpio_config(&c) != ESP_OK) return luaL_error(L, "gpio_write: gpio_config() failed");
    gpio_set_level((gpio_num_t)pin, v ? 1 : 0);
    lua_pushboolean(L, 1);
    return 1;
}

/* ------------------------------------------------------------------ */
/* PWM: LEDC-каналы/таймеры арендуются через ledc_shared — общий реестр   */
/* с RGB-драйвером (rgb_setup), двойная конфигурация канала исключена.    */
/* ------------------------------------------------------------------ */

static int l_pwm_setup(lua_State *L) {
    int pin = (int)luaL_checkinteger(L, 1);
    lua_Integer freq = luaL_checkinteger(L, 2);
    std::string why;
    if (!pin_allowed(pin, &why)) return luaL_error(L, "pwm_setup: %s", why.c_str());
    if (freq < 10 || freq > 40000) return luaL_error(L, "pwm_setup: частота %lld Гц вне диапазона 10..40000", (long long)freq);

    /* пин уже настроен: при пересоздании прежний канал освобождаем */
    int old = ledc_shared_channel_by_gpio(pin);
    if (old >= 0) ledc_shared_release_channel(old);

    int chan = ledc_shared_claim_channel(pin);
    if (chan < 0)
        return luaL_error(L, "pwm_setup: свободных LEDC-каналов нет (максимум %d)", ledc_shared_max_channels());

    int bits = 0;
    int ti = ledc_shared_claim_timer((int)freq, &bits);
    if (ti < 0) {
        ledc_shared_release_channel(chan);
        return luaL_error(L, "pwm_setup: свободных LEDC-таймеров нет (не более %d разных частот)", SOC_LEDC_TIMER_NUM);
    }
    ledc_shared_bind_timer(chan, ti);

    ledc_channel_config_t cc = {};
    cc.gpio_num = pin;
    cc.speed_mode = LEDC_LOW_SPEED_MODE;
    cc.channel = (ledc_channel_t)chan;
    cc.timer_sel = (ledc_timer_t)ti;
    cc.duty = 0;
    cc.hpoint = 0;
    if (ledc_channel_config(&cc) != ESP_OK) {
        ledc_shared_release_channel(chan);
        ledc_shared_release_timer(ti);
        return luaL_error(L, "pwm_setup: ledc_channel_config() failed");
    }
    lua_pushboolean(L, 1);
    return 1;
}

static int l_pwm_set(lua_State *L) {
    int pin = (int)luaL_checkinteger(L, 1);
    lua_Integer duty = luaL_checkinteger(L, 2);
    int chan = ledc_shared_channel_by_gpio(pin);
    if (chan < 0) return luaL_error(L, "pwm_set: GPIO %d не настроен (сначала pwm_setup)", pin);
    int bits = ledc_shared_timer_bits(ledc_shared_channel_timer(chan));
    if (bits <= 0) return luaL_error(L, "pwm_set: таймер канала GPIO %d не настроен", pin);
    if (duty < 0) duty = 0;
    if (duty > 100) duty = 100;
    uint32_t val = (uint32_t)((double)duty / 100.0 * (double)((1LL << bits) - 1) + 0.5);
    if (ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)chan, val) != ESP_OK ||
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)chan) != ESP_OK)
        return luaL_error(L, "pwm_set: ledc_set_duty() failed");
    lua_pushboolean(L, 1);
    return 1;
}

/* ------------------------------------------------------------------ */
/* RGB-светодиод (компонент rgb_led): обычный PWM-LED или WS2812          */
/* ------------------------------------------------------------------ */

/* Число 0..255 из аргумента Lua (дробные допустимы, значение обрезается) */
static uint8_t rgb_arg_byte(lua_State *L, int idx) {
    double v = luaL_checknumber(L, idx);
    if (v < 0) v = 0;
    if (v > 255) v = 255;
    return (uint8_t)(v + 0.5);
}

static int rgb_err_none(lua_State *L, const char *fn) {
    return luaL_error(L, "%s: RGB-вывод не настроен (сначала rgb_setup)", fn);
}

static int hexval(int c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* Разбор '#rrggbb' или '#rgb' */
static bool rgb_parse_hex(const char *s, uint8_t *r, uint8_t *g, uint8_t *b) {
    if (*s == '#') s++;
    size_t len = strlen(s);
    int rr, gg, bb;
    if (len == 6) {
        for (size_t i = 0; i < len; i++)
            if (hexval(s[i]) < 0) return false;
        rr = hexval(s[0]) * 16 + hexval(s[1]);
        gg = hexval(s[2]) * 16 + hexval(s[3]);
        bb = hexval(s[4]) * 16 + hexval(s[5]);
    } else if (len == 3) {
        for (int i = 0; i < 3; i++)
            if (hexval(s[i]) < 0) return false;
        rr = hexval(s[0]) * 17;   /* 0xf -> 0xff */
        gg = hexval(s[1]) * 17;
        bb = hexval(s[2]) * 17;
    } else {
        return false;
    }
    *r = (uint8_t)rr;
    *g = (uint8_t)gg;
    *b = (uint8_t)bb;
    return true;
}

/* rgb_setup{...} — настройка вывода RGB-светодиода.
   mode='pwm'  : r=, g=, b= — пины каналов; invert=true — общий анод
   mode='ws2812': pin= — пин данных; count= — число светодиодов (1..512)
   общие: gamma=true|false, brightness=0..100, color={r,g,b}|'#rrggbb',
          effect=имя, period=мс, power=true|false */
static int l_rgb_setup(lua_State *L) {
    if (!lua_istable(L, 1))
        return luaL_error(L, "rgb_setup: ожидается таблица {mode=..., ...}");
    const char *mode = nullptr;
    lua_getfield(L, 1, "mode");
    if (lua_isstring(L, -1)) mode = lua_tostring(L, -1);
    lua_pop(L, 1);

    auto has_num = [&](const char *k) {
        lua_getfield(L, 1, k);
        bool ok = lua_isnumber(L, -1);
        lua_pop(L, 1);
        return ok;
    };
    auto num = [&](const char *k, int def) {
        lua_getfield(L, 1, k);
        int v = def;
        if (lua_isnumber(L, -1)) v = (int)lua_tointeger(L, -1);
        lua_pop(L, 1);
        return v;
    };
    auto flag = [&](const char *k, bool def) {
        lua_getfield(L, 1, k);
        bool v = def;
        if (lua_isboolean(L, -1)) v = lua_toboolean(L, -1) != 0;
        else if (lua_isnumber(L, -1)) v = lua_tonumber(L, -1) != 0.0;  /* 0 = false (в Lua число 0 — истина!) */
        lua_pop(L, 1);
        return v;
    };

    RgbLedCfg cfg = {};
    cfg.mode = RGB_LED_MODE_NONE;
    if (mode) {
        if (!strcmp(mode, "pwm")) cfg.mode = RGB_LED_MODE_PWM;
        else if (!strcmp(mode, "ws2812")) cfg.mode = RGB_LED_MODE_WS2812;
        else return luaL_error(L, "rgb_setup: mode='%s' — только 'pwm' или 'ws2812'", mode);
    } else if (has_num("r") && has_num("g") && has_num("b")) {
        cfg.mode = RGB_LED_MODE_PWM;       /* вывод по умолчанию по наличию r/g/b */
    } else if (has_num("pin")) {
        cfg.mode = RGB_LED_MODE_WS2812;
    } else {
        return luaL_error(L, "rgb_setup: укажите mode='pwm' (r,g,b) или mode='ws2812' (pin)");
    }

    int pins[3] = {-1, -1, -1};
    int npins = 0;
    if (cfg.mode == RGB_LED_MODE_PWM) {
        cfg.pin_r = num("r", -1);
        cfg.pin_g = num("g", -1);
        cfg.pin_b = num("b", -1);
        cfg.count = 1;
        pins[npins++] = cfg.pin_r;
        pins[npins++] = cfg.pin_g;
        pins[npins++] = cfg.pin_b;
    } else {
        cfg.pin_data = num("pin", -1);
        cfg.count = num("count", 1);
        if (cfg.count < 1 || cfg.count > RGB_LED_MAX_COUNT)
            return luaL_error(L, "rgb_setup: count=%d — допустимо 1..%d", cfg.count, RGB_LED_MAX_COUNT);
        pins[npins++] = cfg.pin_data;
        /* матрица: cols*rows задаёт count; layout — физическая укладка цепочки */
        int cols = num("cols", 0);
        int rows = num("rows", 0);
        if (cols > 0 || rows > 0) {
            if (cols <= 0 || rows <= 0)
                return luaL_error(L, "rgb_setup: укажите и cols, и rows");
            if ((long long)cols * (long long)rows > RGB_LED_MAX_COUNT)
                return luaL_error(L, "rgb_setup: матрица %dx%d больше лимита %d", cols, rows, RGB_LED_MAX_COUNT);
            cfg.cols = cols;
            cfg.rows = rows;
            cfg.count = cols * rows;
            const char *lay = nullptr;
            lua_getfield(L, 1, "layout");
            if (lua_isstring(L, -1)) lay = lua_tostring(L, -1);
            lua_pop(L, 1);
            if (!lay || !strcmp(lay, "snake")) cfg.layout = RGB_LED_LAYOUT_SNAKE;
            else if (!strcmp(lay, "rows")) cfg.layout = RGB_LED_LAYOUT_ROWS;
            else if (!strcmp(lay, "snake_col")) cfg.layout = RGB_LED_LAYOUT_SNAKECOL;
            else if (!strcmp(lay, "cols")) cfg.layout = RGB_LED_LAYOUT_COLS;
            else return luaL_error(L, "rgb_setup: layout='%s' — snake|rows|snake_col|cols", lay);
        }
        cfg.flipx = flag("flipx", false);
        cfg.flipy = flag("flipy", false);
    }
    /* повторная настройка: снимаем прошлое владение пинами rgb (иначе
       pin_allowed не пропустит эти же пины), затем валидируем заново */
    rgb_led_teardown();
    for (int i = 0; i < npins; i++) {
        std::string why;
        if (pins[i] < 0 || !pin_allowed(pins[i], &why))
            return luaL_error(L, "rgb_setup: %s", why.c_str());
    }
    /* если какой-то из пинов был под lua-pwm — канал освобождаем: теперь
       его занимает светодиод (симметрично пересозданию pwm_setup) */
    for (int i = 0; i < npins; i++) {
        int ch = ledc_shared_channel_by_gpio(pins[i]);
        if (ch >= 0) ledc_shared_release_channel(ch);
    }
    cfg.invert = flag("invert", false);
    cfg.gamma = flag("gamma", true);

    /* конфигурация железа может занять до полсекунды — не попадать под watchdog */
    s_quota_end_us += 600 * 1000;
    esp_err_t e = rgb_led_setup(&cfg);
    if (e != ESP_OK) return luaL_error(L, "rgb_setup: %s", esp_err_to_name(e));

    /* необязательные стартовые параметры */
    lua_getfield(L, 1, "brightness");
    if (lua_isnumber(L, -1)) rgb_led_set_brightness((float)lua_tonumber(L, -1));
    lua_pop(L, 1);

    uint8_t cr = 0, cg = 0, cb = 0;
    lua_getfield(L, 1, "color");
    if (lua_istable(L, -1)) {
        bool have[3] = {false, false, false};
        double val[3] = {0, 0, 0};
        const char *keys[3] = {"r", "g", "b"};
        for (int k = 0; k < 3; k++) {
            lua_getfield(L, -1, keys[k]);
            if (lua_isnumber(L, -1)) { have[k] = true; val[k] = lua_tonumber(L, -1); }
            lua_pop(L, 1);
        }
        if (have[0] && have[1] && have[2]) {
            auto cl = [](double v) {
                if (v < 0) v = 0;
                if (v > 255) v = 255;
                return (uint8_t)(v + 0.5);
            };
            cr = cl(val[0]); cg = cl(val[1]); cb = cl(val[2]);
            rgb_led_set_color(-1, cr, cg, cb);
        } else {
            lua_pop(L, 1);
            return luaL_error(L, "rgb_setup: color — таблица {r=,g=,b=}");
        }
    } else if (lua_isstring(L, -1)) {
        const char *s = lua_tostring(L, -1);
        if (!rgb_parse_hex(s, &cr, &cg, &cb)) {
            lua_pop(L, 1);
            return luaL_error(L, "rgb_setup: color='%s' — ожидается '#rrggbb' или '#rgb'", s);
        }
        rgb_led_set_color(-1, cr, cg, cb);
    }
    lua_pop(L, 1);

    lua_getfield(L, 1, "effect");
    if (lua_isstring(L, -1)) {
        const char *fx = lua_tostring(L, -1);
        lua_pop(L, 1);
        lua_Integer period = 0;
        lua_getfield(L, 1, "period");
        if (lua_isnumber(L, -1)) period = lua_tointeger(L, -1);
        lua_pop(L, 1);
        esp_err_t ee = rgb_led_set_effect(fx, (uint32_t)period);
        if (ee == ESP_ERR_INVALID_ARG)
            return luaL_error(L, "rgb_setup: неизвестный effect='%s'", fx);
        if (ee != ESP_OK) return luaL_error(L, "rgb_setup: effect: %s", esp_err_to_name(ee));
    } else {
        lua_pop(L, 1);
    }

    lua_getfield(L, 1, "power");
    if (lua_isboolean(L, -1)) rgb_led_set_power(lua_toboolean(L, -1) != 0);
    else if (lua_isnumber(L, -1)) rgb_led_set_power(lua_tonumber(L, -1) != 0.0);
    lua_pop(L, 1);

    lua_pushboolean(L, 1);
    return 1;
}

/* rgb_set(r, g, b) — цвет всех светодиодов, 0..255 */
static int l_rgb_set(lua_State *L) {
    if (rgb_led_set_color(-1, rgb_arg_byte(L, 1), rgb_arg_byte(L, 2), rgb_arg_byte(L, 3)) != ESP_OK)
        return rgb_err_none(L, "rgb_set");
    lua_pushboolean(L, 1);
    return 1;
}

/* rgb_set_led(i, r, g, b) — цвет одного светодиода WS2812 (i = 0..count-1) */
static int l_rgb_set_led(lua_State *L) {
    lua_Integer i = luaL_checkinteger(L, 1);
    if (rgb_led_set_color((int)i, rgb_arg_byte(L, 2), rgb_arg_byte(L, 3), rgb_arg_byte(L, 4)) != ESP_OK)
        return luaL_error(L, "rgb_set_led: индекс вне диапазона или RGB-вывод не настроен");
    lua_pushboolean(L, 1);
    return 1;
}

/* rgb_brightness(p) — общая яркость 0..100 % */
static int l_rgb_brightness(lua_State *L) {
    double p = luaL_checknumber(L, 1);
    if (rgb_led_set_brightness((float)p) != ESP_OK) return rgb_err_none(L, "rgb_brightness");
    lua_pushboolean(L, 1);
    return 1;
}

/* rgb_hsv(h, s, v) — цвет по HSV: h 0..360, s/v 0..1 */
static int l_rgb_hsv(lua_State *L) {
    double h = luaL_checknumber(L, 1);
    double s = luaL_checknumber(L, 2);
    double v = luaL_checknumber(L, 3);
    if (rgb_led_set_hsv((float)h, (float)s, (float)v) != ESP_OK) return rgb_err_none(L, "rgb_hsv");
    lua_pushboolean(L, 1);
    return 1;
}

/* rgb_hex('#ff8800'|'#fa0') — цвет из hex-строки */
static int l_rgb_hex(lua_State *L) {
    const char *s = luaL_checkstring(L, 1);
    uint8_t r, g, b;
    if (!rgb_parse_hex(s, &r, &g, &b))
        return luaL_error(L, "rgb_hex: ожидается '#rrggbb' или '#rgb'");
    if (rgb_led_set_color(-1, r, g, b) != ESP_OK) return rgb_err_none(L, "rgb_hex");
    lua_pushboolean(L, 1);
    return 1;
}

/* rgb_effect(name, ms|{period=, duration=, frequency=, ...}) */
static int l_rgb_effect(lua_State *L) {
    const char *name = luaL_checkstring(L, 1);
    RgbLedEffectOptions options = {};
    if (lua_istable(L, 2)) {
        lua_pushnil(L);
        while (lua_next(L, 2)) {
            const char *key = lua_type(L, -2) == LUA_TSTRING ? lua_tostring(L, -2) : nullptr;
            if (!key || (strcmp(key, "period") && strcmp(key, "duration") &&
                         strcmp(key, "frequency") && strcmp(key, "brightness") &&
                         strcmp(key, "gamma") && strcmp(key, "power") &&
                         strcmp(key, "color") && strcmp(key, "steps") &&
                         strcmp(key, "reverse") && strcmp(key, "palette")))
                return luaL_error(L, "rgb_effect: неизвестный параметр '%s'", key ? key : "?");
            lua_pop(L, 1);
        }
        int time_fields = 0;
        const char *time_keys[] = {"period", "duration"};
        for (const char *key : time_keys) {
            lua_getfield(L, 2, key);
            if (!lua_isnil(L, -1)) {
                lua_Integer value = luaL_checkinteger(L, -1);
                if (value < 1 || (uint64_t)value > UINT32_MAX)
                    return luaL_error(L, "rgb_effect: %s должен быть от 1 до 4294967295 мс", key);
                options.period_ms = (uint32_t)value;
                ++time_fields;
            }
            lua_pop(L, 1);
        }
        lua_getfield(L, 2, "frequency");
        if (!lua_isnil(L, -1)) {
            double hz = luaL_checknumber(L, -1);
            if (!std::isfinite(hz) || hz < 1000.0 / UINT32_MAX || hz > 1000.0)
                return luaL_error(L, "rgb_effect: frequency вне диапазона");
            options.period_ms = (uint32_t)(1000.0 / hz + 0.5);
            ++time_fields;
        }
        lua_pop(L, 1);
        if (time_fields > 1)
            return luaL_error(L, "rgb_effect: укажите только один из period, duration и frequency");
        lua_getfield(L, 2, "brightness");
        if (!lua_isnil(L, -1)) {
            double value = luaL_checknumber(L, -1);
            if (!std::isfinite(value) || value < 0 || value > 100)
                return luaL_error(L, "rgb_effect: brightness должен быть от 0 до 100");
            options.has_brightness = true;
            options.brightness = (float)value;
        }
        lua_pop(L, 1);
        lua_getfield(L, 2, "gamma");
        if (!lua_isnil(L, -1)) {
            luaL_checktype(L, -1, LUA_TBOOLEAN);
            options.has_gamma = true;
            options.gamma = lua_toboolean(L, -1) != 0;
        }
        lua_pop(L, 1);
        lua_getfield(L, 2, "power");
        if (!lua_isnil(L, -1)) {
            luaL_checktype(L, -1, LUA_TBOOLEAN);
            options.has_power = true;
            options.power = lua_toboolean(L, -1) != 0;
        }
        lua_pop(L, 1);
        lua_getfield(L, 2, "reverse");
        if (!lua_isnil(L, -1)) {
            luaL_checktype(L, -1, LUA_TBOOLEAN);
            options.reverse = lua_toboolean(L, -1) != 0;
        }
        lua_pop(L, 1);
        lua_getfield(L, 2, "steps");
        if (!lua_isnil(L, -1)) {
            lua_Integer value = luaL_checkinteger(L, -1);
            if (value < 1 || value > RGB_LED_MAX_COUNT)
                return luaL_error(L, "rgb_effect: steps должен быть от 1 до %d", RGB_LED_MAX_COUNT);
            options.steps = (int)value;
        }
        lua_pop(L, 1);
        lua_getfield(L, 2, "color");
        if (!lua_isnil(L, -1)) {
            options.has_color = true;
            if (lua_type(L, -1) == LUA_TSTRING) {
                if (!rgb_parse_hex(lua_tostring(L, -1), &options.r, &options.g, &options.b))
                    return luaL_error(L, "rgb_effect: color должен быть '#rrggbb' или '#rgb'");
            } else if (lua_istable(L, -1)) {
                uint8_t *channels[] = {&options.r, &options.g, &options.b};
                for (int i = 0; i < 3; ++i) {
                    lua_geti(L, -1, i + 1);
                    lua_Integer value = luaL_checkinteger(L, -1);
                    if (value < 0 || value > 255)
                        return luaL_error(L, "rgb_effect: компоненты color должны быть от 0 до 255");
                    *channels[i] = (uint8_t)value;
                    lua_pop(L, 1);
                }
            } else {
                return luaL_error(L, "rgb_effect: color должен быть строкой или таблицей {r,g,b}");
            }
        }
        lua_pop(L, 1);
        lua_getfield(L, 2, "palette");
        if (!lua_isnil(L, -1)) {
            luaL_checktype(L, -1, LUA_TTABLE);
            const size_t len = lua_rawlen(L, -1);
            if (len < 2 || len > RGB_LED_BUILTIN_PALETTE_MAX)
                return luaL_error(L, "rgb_effect: palette должна содержать от 2 до %d цветов",
                                  RGB_LED_BUILTIN_PALETTE_MAX);
            int n = 0;
            for (size_t i = 0; i < len; ++i) {
                lua_rawgeti(L, -1, (lua_Integer)(i + 1));
                uint8_t rr = 0, gg = 0, bb = 0;
                bool got = false;
                if (lua_isstring(L, -1)) {
                    got = rgb_parse_hex(lua_tostring(L, -1), &rr, &gg, &bb);
                } else if (lua_istable(L, -1)) {
                    uint8_t *channels[] = {&rr, &gg, &bb};
                    got = true;
                    for (int k = 0; k < 3; ++k) {
                        lua_geti(L, -1, k + 1);
                        if (!lua_isnumber(L, -1)) {
                            lua_pop(L, 1);
                            lua_getfield(L, -1, k == 0 ? "r" : k == 1 ? "g" : "b");
                        }
                        if (!lua_isnumber(L, -1)) { got = false; }
                        else {
                            lua_Integer v = luaL_checkinteger(L, -1);
                            if (v < 0 || v > 255) got = false;
                            else *channels[k] = (uint8_t)v;
                        }
                        lua_pop(L, 1);
                    }
                }
                lua_pop(L, 1);
                if (!got)
                    return luaL_error(L, "rgb_effect: элемент palette должен быть '#rrggbb', '#rgb' или {r,g,b}");
                options.palette[n][0] = rr;
                options.palette[n][1] = gg;
                options.palette[n][2] = bb;
                ++n;
            }
            options.has_palette = true;
            options.palette_count = n;
        }
        lua_pop(L, 1);
    } else {
        options.period_ms = (uint32_t)luaL_optinteger(L, 2, 0);
    }
    esp_err_t e = rgb_led_set_effect_options(name, &options);
    if (e == ESP_ERR_INVALID_ARG)
        return luaL_error(L, "rgb_effect: неверный эффект или параметры '%s'", name);
    if (e != ESP_OK) return rgb_err_none(L, "rgb_effect");
    lua_pushboolean(L, 1);
    return 1;
}

/* rgb_power(0|1|true|false) — включить/выключить вывод (0 — выключить) */
static int l_rgb_power(lua_State *L) {
    luaL_checkany(L, 1);
    bool on;
    if (lua_isboolean(L, 1)) on = lua_toboolean(L, 1) != 0;
    else if (lua_isnumber(L, 1)) on = lua_tonumber(L, 1) != 0.0;  /* 0 = false (в Lua число 0 — истина!) */
    else return luaL_error(L, "rgb_power: ожидается 0|1 или true|false");
    if (rgb_led_set_power(on) != ESP_OK) return rgb_err_none(L, "rgb_power");
    lua_pushboolean(L, 1);
    return 1;
}

/* rgb_state() — текущее состояние: {mode=..., count=..., r,g,b, brightness=,
   effect=..., period=..., power=..., invert=..., gamma=...} */
static int l_rgb_state(lua_State *L) {
    RgbLedState st;
    rgb_led_get_state(&st);
    lua_newtable(L);
    lua_pushstring(L, st.mode == RGB_LED_MODE_PWM ? "pwm" :
                      st.mode == RGB_LED_MODE_WS2812 ? "ws2812" : "none");
    lua_setfield(L, -2, "mode");
    lua_pushinteger(L, st.count);      lua_setfield(L, -2, "count");
    lua_pushinteger(L, st.r);          lua_setfield(L, -2, "r");
    lua_pushinteger(L, st.g);          lua_setfield(L, -2, "g");
    lua_pushinteger(L, st.b);          lua_setfield(L, -2, "b");
    lua_pushnumber(L, st.brightness);  lua_setfield(L, -2, "brightness");
    lua_pushstring(L, st.effect);      lua_setfield(L, -2, "effect");
    lua_pushinteger(L, (lua_Integer)st.period_ms); lua_setfield(L, -2, "period");
    lua_pushboolean(L, st.power);      lua_setfield(L, -2, "power");
    lua_pushboolean(L, st.invert);     lua_setfield(L, -2, "invert");
    lua_pushboolean(L, st.gamma);      lua_setfield(L, -2, "gamma");
    lua_pushinteger(L, st.cols);       lua_setfield(L, -2, "cols");
    lua_pushinteger(L, st.rows);       lua_setfield(L, -2, "rows");
    return 1;
}

/* ------------------------------------------------------------------ */
/* Lua-эффекты из /littlefs/effects (rgb_effect('fx:имя')).              */
/* Движок rgb_led отправляет последний готовый кадр на своих 10-20 мс;    */
/* lua-задача готовит новый кадр C-примитивами по запросу движка.         */
/* Таблица fx в on_frame(fx):                                            */
/*   px(x,y,r,g,b) · set(i,r,g,b) · px_hsv(x,y,h,s,v) · set_hsv(i,h,s,v) */
/*   clear(r,g,b) · pxg(x,y,t) и grad(t) -> r,g,b (палитра setpal)       */
/*   heat(i) -> 0..255 · heat_set(i,v) — состояние симуляций             */
/*   noise2(x, y, t) -> 0..255 — быстрый value-noise                     */
/*   t (мс от старта) · frame · cols · rows · count                      */
/* ------------------------------------------------------------------ */
static const char *FX_ENVKEY = "##fx";
static const int FX_BUDGET_MS = 30;   /* бюджет одного on_frame() */

static int fnx_px(lua_State *L) {
    rgb_led_fx_px((int)luaL_checknumber(L, 1), (int)luaL_checknumber(L, 2),
                  rgb_arg_byte(L, 3), rgb_arg_byte(L, 4), rgb_arg_byte(L, 5));
    return 0;
}

static int fnx_set(lua_State *L) {
    rgb_led_fx_set((int)luaL_checknumber(L, 1),
                   rgb_arg_byte(L, 2), rgb_arg_byte(L, 3), rgb_arg_byte(L, 4));
    return 0;
}

static int fnx_px_hsv(lua_State *L) {
    rgb_led_fx_px_hsv((int)luaL_checknumber(L, 1), (int)luaL_checknumber(L, 2),
                      (float)luaL_checknumber(L, 3), (float)luaL_checknumber(L, 4),
                      (float)luaL_checknumber(L, 5));
    return 0;
}

static int fnx_set_hsv(lua_State *L) {
    rgb_led_fx_hsv((int)luaL_checknumber(L, 1),
                   (float)luaL_checknumber(L, 2), (float)luaL_checknumber(L, 3),
                   (float)luaL_checknumber(L, 4));
    return 0;
}

static int fnx_clear(lua_State *L) {
    rgb_led_fx_clear(rgb_arg_byte(L, 1), rgb_arg_byte(L, 2), rgb_arg_byte(L, 3));
    return 0;
}

static int fnx_heat(lua_State *L) {
    lua_pushinteger(L, (lua_Integer)rgb_led_fx_heat((int)luaL_checknumber(L, 1)));
    return 1;
}

static int fnx_heat_set(lua_State *L) {
    double v = luaL_checknumber(L, 2);
    if (v < 0) v = 0;
    if (v > 255) v = 255;
    rgb_led_fx_heat_set((int)luaL_checknumber(L, 1), (uint8_t)(v + 0.5));
    return 0;
}

/* value-noise 3D: точка (x, y, время) -> 0..255, без буферов и состояния */
static inline uint32_t fx_hash3(int32_t a, int32_t b, int32_t c) {
    uint32_t h = (uint32_t)a * 374761393u + (uint32_t)b * 668265263u + (uint32_t)c * 1274126177u;
    h ^= h >> 13;
    h *= 3266489917u;
    h ^= h >> 16;
    return h;
}

static int fnx_noise2(lua_State *L) {
    const float x = (float)luaL_checknumber(L, 1);
    const float y = (float)luaL_checknumber(L, 2);
    const float z = (float)luaL_checknumber(L, 3);
    const int32_t xi = (int32_t)floorf(x), yi = (int32_t)floorf(y), zi = (int32_t)floorf(z);
    const float xf = x - (float)xi, yf = y - (float)yi, zf = z - (float)zi;
    const float u = xf * xf * (3.0f - 2.0f * xf);
    const float v = yf * yf * (3.0f - 2.0f * yf);
    const float w = zf * zf * (3.0f - 2.0f * zf);
    auto val = [&](int dx, int dy, int dz) -> float {
        return (float)(fx_hash3(xi + dx, yi + dy, zi + dz) & 0xFFFF) / 65535.0f;
    };
    const float c00 = val(0, 0, 0) * (1.0f - u) + val(1, 0, 0) * u;
    const float c10 = val(0, 1, 0) * (1.0f - u) + val(1, 1, 0) * u;
    const float c01 = val(0, 0, 1) * (1.0f - u) + val(1, 0, 1) * u;
    const float c11 = val(0, 1, 1) * (1.0f - u) + val(1, 1, 1) * u;
    const float c0 = c00 * (1.0f - v) + c10 * v;
    const float c1 = c01 * (1.0f - v) + c11 * v;
    const float res = c0 * (1.0f - w) + c1 * w;
    lua_pushinteger(L, (lua_Integer)(res * 255.0f + 0.5f));
    return 1;
}

/* палитра: fx.setpal{'#000000', '#902000', {255,200,80}, ...} — до 8 стопов */
static int fnx_setpal(lua_State *L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    uint8_t pal[RGB_LED_PALETTE_MAX][3];
    int n = 0;
    const size_t len = lua_rawlen(L, 1);
    for (size_t i = 0; i < len && n < RGB_LED_PALETTE_MAX; i++) {
        lua_rawgeti(L, 1, (lua_Integer)(i + 1));
        uint8_t rr = 0, gg = 0, bb = 0;
        bool got = false;
        if (lua_isstring(L, -1)) {
            got = rgb_parse_hex(lua_tostring(L, -1), &rr, &gg, &bb);
        } else if (lua_istable(L, -1)) {
            double vals[3] = {0, 0, 0};
            const char *keys[3] = {"r", "g", "b"};
            bool have = true;
            for (int k = 0; k < 3; k++) {
                lua_rawgeti(L, -1, k + 1);
                if (lua_isnumber(L, -1)) {
                    vals[k] = lua_tonumber(L, -1);
                } else {
                    lua_pop(L, 1);
                    lua_getfield(L, -1, keys[k]);
                    if (lua_isnumber(L, -1)) vals[k] = lua_tonumber(L, -1);
                    else have = false;
                }
                lua_pop(L, 1);
            }
            if (have) {
                for (int k = 0; k < 3; k++) {
                    if (vals[k] < 0) vals[k] = 0;
                    if (vals[k] > 255) vals[k] = 255;
                }
                rr = (uint8_t)(vals[0] + 0.5);
                gg = (uint8_t)(vals[1] + 0.5);
                bb = (uint8_t)(vals[2] + 0.5);
                got = true;
            }
        }
        lua_pop(L, 1);
        if (!got) return luaL_error(L, "setpal: элементы — '#rrggbb', '#rgb' или {r,g,b}");
        pal[n][0] = rr;
        pal[n][1] = gg;
        pal[n][2] = bb;
        n++;
    }
    if (n < 2) return luaL_error(L, "setpal: минимум два цвета");
    rgb_led_fx_setpal(&pal[0][0], n);
    return 0;
}

static int fnx_grad(lua_State *L) {
    uint8_t r, g, b;
    rgb_led_fx_grad((float)luaL_checknumber(L, 1), &r, &g, &b);
    lua_pushinteger(L, r);
    lua_pushinteger(L, g);
    lua_pushinteger(L, b);
    return 3;
}

static int fnx_pxg(lua_State *L) {
    rgb_led_fx_pxg((int)luaL_checknumber(L, 1), (int)luaL_checknumber(L, 2),
                   (float)luaL_checknumber(L, 3));
    return 0;
}

/* --- состояние активного lua-эффекта (только lua-задача) ----------------- */
struct FxCtx {
    std::string name;        /* имя файла без 'fx:' и '.lua' */
    bool ok = false;
    std::string err;
    long long mtime = 0;     /* mtime уже загруженной/проверенной версии */
    int64_t t0_us = 0;       /* время активации эффекта (для fx.t) */
    uint32_t frame = 0;
    int64_t last_check_us = 0;   /* темп stat() при ожидании правок файла */
    bool borrowed = false;   /* env заимствован у зарегистрированного скрипта */
    std::string env_id;      /* ключ env в реестре: id скрипта или "##fx" */
};
static FxCtx s_fxc;

static void fx_unload(void) {
    if (!s_fxc.borrowed) remove_env(FX_ENVKEY);  /* чужой env гибрида не трогаем */
    rgb_led_fx_frame_reset();
    s_fxc = FxCtx{};
}

/* Загрузка/перегрузка эффекта: файл из единого каталога, чанк исполняется
   один раз (глобальные local живут между кадрами). require_update=false —
   вместо on_update() понадобится on_frame(). Если файл уже зарегистрирован
   как скрипт-элемент — окружение заимствуется: общий state/local с on_update.
   mtime берётся тут же (для авто-перегрузки). */
static void fx_load(const std::string &name) {
    const std::string file = name + ".lua";
    fx_unload();
    s_fxc.name = name;
    s_fxc.last_check_us = esp_timer_get_time();
    struct stat st;
    s_fxc.mtime = (stat((std::string(SCRIPTS_DIR) + "/" + file).c_str(), &st) == 0)
                      ? (long long)st.st_mtime : 0;

    /* гибрид: окружение этого файла уже есть — заимствуем его */
    for (auto &sc : s_scripts) {
        if (sc.file == file && sc.compiled) {
            s_fxc.borrowed = true;
            s_fxc.env_id = sc.id;
            s_fxc.ok = true;
            s_fxc.t0_us = esp_timer_get_time();
            s_fxc.frame = 0;
            rgb_led_fx_frame_reset();
            ESP_LOGI(TAG, "[fx] '%s': заимствовано окружение скрипта '%s' (общий state)",
                     name.c_str(), sc.id.c_str());
            return;
        }
    }

    lua_getfield(s_L, LUA_REGISTRYINDEX, REGKEY);      // reg
    create_env(s_L, "fx", file);                        // reg, env
    std::string err = compile_current_env(s_L, file, SCRIPTS_DIR, false);
    if (err.empty()) {
        lua_pushvalue(s_L, -1);
        lua_setfield(s_L, -3, FX_ENVKEY);              // reg["##fx"] = env
        s_fxc.ok = true;
        s_fxc.t0_us = esp_timer_get_time();
        s_fxc.frame = 0;
        rgb_led_fx_frame_reset();
        ESP_LOGI(TAG, "[fx] эффект '%s' (%s) загружен", name.c_str(), file.c_str());
    } else {
        s_fxc.err = err;
        ESP_LOGW(TAG, "[fx] эффект '%s': %s", name.c_str(), err.c_str());
        add_log_line("[fx] ошибка '" + name + "': " + err);
    }
    lua_settop(s_L, 0);
}

/* Реакция на смену желаемого эффекта/правку файла (движок -> lua). */
static void fx_sync(void) {
    char want[RGB_LED_EFFECT_BUFSZ];
    if (!rgb_led_fx_desired(want, sizeof(want))) {
        if (!s_fxc.name.empty() || s_fxc.ok || !s_fxc.err.empty()) fx_unload();
        return;
    }
    const std::string name(want);
    if (s_fxc.name != name) { fx_load(name); return; }   /* мгновенная реакция */
    /* авто-перегрузка по mtime не чаще 2 раз в секунду (правка в web) */
    const int64_t now = esp_timer_get_time();
    if (now - s_fxc.last_check_us < 500000) return;
    s_fxc.last_check_us = now;
    struct stat st;
    const long long mt = (stat((std::string(SCRIPTS_DIR) + "/" + name + ".lua").c_str(), &st) == 0)
                             ? (long long)st.st_mtime : 0;
    if (mt == s_fxc.mtime) return;
    if (mt == 0) {                                       /* файл удалён */
        fx_unload();
        rgb_led_set_effect("none", 0);                   /* снять эффект на движке */
        ESP_LOGW(TAG, "[fx] '%s': файл удалён — эффект снят", name.c_str());
        return;
    }
    s_fxc.mtime = mt;
    if (s_fxc.borrowed) {
        /* окружение гибрида перечитывается через reload_all (сохранение в web);
           здесь только перезапуск хода анимации: t0/кадр/heat с нуля */
        s_fxc.t0_us = esp_timer_get_time();
        s_fxc.frame = 0;
        rgb_led_fx_frame_reset();
    } else {
        fx_load(name);
    }
}

/* Один кадр lua-эффекта (свой или заимствованный env): вызов on_frame(fx). */
static void run_fx_frame(void) {
    const int64_t t0 = esp_timer_get_time();
    /* собственный бюджет кадра: продлить окно watchdog */
    s_quota_end_us = t0 + FX_BUDGET_MS * 1000;
    s_current = s_fxc.borrowed ? s_fxc.env_id : ("fx:" + s_fxc.name);  /* для log() */
    lua_getfield(s_L, LUA_REGISTRYINDEX, REGKEY);      // reg
    lua_getfield(s_L, -1, s_fxc.borrowed ? s_fxc.env_id.c_str() : FX_ENVKEY);
    if (!lua_istable(s_L, -1)) {
        lua_settop(s_L, 0);
        fx_unload();   /* env исчез (снятие регистрации/удаление) — само-восстановление */
        return;
    }
    lua_getfield(s_L, -1, "on_frame");                 // reg, env, f
    if (!lua_isfunction(s_L, -1)) {
        lua_settop(s_L, 0);
        s_fxc.ok = false;
        s_fxc.err = "не определена функция on_frame(fx)";
        ESP_LOGW(TAG, "[fx] %s", s_fxc.err.c_str());
        return;
    }
    /* таблица fx: примитивы + параметры кадра */
    lua_createtable(s_L, 0, 16);
    static const struct { const char *k; lua_CFunction f; } prims[] = {
        {"px", fnx_px},           {"set", fnx_set},
        {"px_hsv", fnx_px_hsv},   {"set_hsv", fnx_set_hsv},
        {"clear", fnx_clear},     {"heat", fnx_heat},
        {"heat_set", fnx_heat_set}, {"noise2", fnx_noise2},
        {"setpal", fnx_setpal},   {"grad", fnx_grad},
        {"pxg", fnx_pxg},
    };
    for (size_t i = 0; i < sizeof(prims) / sizeof(prims[0]); i++) {
        lua_pushcfunction(s_L, prims[i].f);
        lua_setfield(s_L, -2, prims[i].k);
    }
    const int cols = rgb_led_fx_cols();
    const int rows = rgb_led_fx_rows();
    lua_pushinteger(s_L, (lua_Integer)((t0 - s_fxc.t0_us) / 1000));
    lua_setfield(s_L, -2, "t");
    lua_pushinteger(s_L, (lua_Integer)++s_fxc.frame);
    lua_setfield(s_L, -2, "frame");
    lua_pushinteger(s_L, cols);
    lua_setfield(s_L, -2, "cols");
    lua_pushinteger(s_L, rows);
    lua_setfield(s_L, -2, "rows");
    lua_pushinteger(s_L, (lua_Integer)cols * rows);
    lua_setfield(s_L, -2, "count");

    if (lua_pcall(s_L, 1, 0, 0) == LUA_OK) {
        rgb_led_fx_commit();                           /* кадр готов */
    } else {
        const char *e = lua_tostring(s_L, -1);
        s_fxc.err = e ? e : "ошибка выполнения";
        s_fxc.ok = false;
        rgb_led_fx_frame_reset();
        ESP_LOGW(TAG, "[fx] '%s': %s", s_fxc.name.c_str(), s_fxc.err.c_str());
        add_log_line("[fx] ошибка '" + s_fxc.name + "': " + s_fxc.err);
    }
    lua_settop(s_L, 0);
}




/* ------------------------------------------------------------------ */
/* ADC: однократные измерения (маппинг GPIO -> канал через esp-idf)    */
/* ------------------------------------------------------------------ */
static const int LUA_ADC_UNITS = 4;       // с запасом для всех чипов
static const int LUA_ADC_CHANNELS = 16;
static adc_oneshot_unit_handle_t s_adc_h[LUA_ADC_UNITS];
static bool s_adc_cfg[LUA_ADC_UNITS][LUA_ADC_CHANNELS];

static int l_adc_read(lua_State *L) {
    int pin = (int)luaL_checkinteger(L, 1);
    std::string why;
    if (!pin_allowed(pin, &why)) return luaL_error(L, "adc_read: %s", why.c_str());
    adc_unit_t unit;
    adc_channel_t ch;
    if (adc_io_to_channel(pin, &unit, &ch) != ESP_OK)
        return luaL_error(L, "adc_read: GPIO %d не поддерживает АЦП", pin);
    int u = (int)unit;
    if (u < 0 || u >= LUA_ADC_UNITS || (int)ch >= LUA_ADC_CHANNELS)
        return luaL_error(L, "adc_read: недопустимый канал АЦП");
    if (!s_adc_h[u]) {
        adc_oneshot_unit_init_cfg_t ini = {};
        ini.unit_id = unit;
        /* ESP32/S2/S3: SAR-ADC через RTC-контроллер (см. adc_shared.cpp). */
#if CONFIG_IDF_TARGET_ESP32 || CONFIG_IDF_TARGET_ESP32S2 || CONFIG_IDF_TARGET_ESP32S3
        ini.clk_src = ADC_RTC_CLK_SRC_DEFAULT;
#else
        ini.clk_src = ADC_DIGI_CLK_SRC_DEFAULT;
#endif
        if (adc_oneshot_new_unit(&ini, &s_adc_h[u]) != ESP_OK)
            return luaL_error(L, "adc_read: не удалось открыть АЦП");
    }
    if (!s_adc_cfg[u][(int)ch]) {
        adc_oneshot_chan_cfg_t cc = {};
        cc.atten = ADC_ATTEN_DB_12;
        cc.bitwidth = ADC_BITWIDTH_DEFAULT;
        if (adc_oneshot_config_channel(s_adc_h[u], ch, &cc) != ESP_OK)
            return luaL_error(L, "adc_read: конфигурация канала не удалась");
        s_adc_cfg[u][(int)ch] = true;
    }
    int raw = 0;
    if (adc_oneshot_read(s_adc_h[u], ch, &raw) != ESP_OK) {
        lua_pushnil(L);
        lua_pushstring(L, "adc_read: ошибка чтения");
        return 2;
    }
    lua_pushnumber(L, raw);
    return 1;
}

/* ------------------------------------------------------------------ */
/* Время и SNTP                                                        */
/* ------------------------------------------------------------------ */
static int l_time(lua_State *L) {
    lua_pushinteger(L, (lua_Integer)time(nullptr));
    return 1;
}

static int l_time_ms(lua_State *L) {
    lua_pushinteger(L, (lua_Integer)(esp_timer_get_time() / 1000));
    return 1;
}

/* sync_time([host]) — запуск/перезапуск SNTP; без аргумента — сервер из
   настройки «NTP сервер» (вкладка «Подключение»), он же стартует автоматически
   при получении IP по STA. Вызов с хостом, который уже используется, игнорируется. */
static int l_sync_time(lua_State *L) {
    const char *host = luaL_optstring(L, 1, "");
    const std::string before = time_sync_current_host();
    esp_err_t e = time_sync_apply(host);
    if (e != ESP_OK) {
        lua_pushnil(L);
        lua_pushstring(L, esp_err_to_name(e));
        return 2;
    }
    const std::string after = time_sync_current_host();
    if (after != before) {
        add_log_line(before.empty()
            ? "[lua] SNTP запущен: " + after
            : "[lua] SNTP переключён: " + after + " (был " + before + ")");
    }
    lua_pushboolean(L, 1);
    return 1;
}

/* date_str([fmt]) — nil, если время ещё не синхронизировано.
   Время локальное: TZ задаётся настройкой «Часовой пояс» на вкладке «Подключение». */
static int l_date_str(lua_State *L) {
    const char *fmt = luaL_optstring(L, 1, "%Y-%m-%d %H:%M:%S");
    if (strlen(fmt) > 64) return luaL_error(L, "date_str: слишком длинный формат");
    tzset();   /* подстроиться под актуальный TZ без перезагрузки */
    time_t now = time(nullptr);
    struct tm tmv;
    localtime_r(&now, &tmv);
    if (tmv.tm_year + 1900 < 2020) {
        lua_pushnil(L);
        lua_pushstring(L, "время не синхронизировано (NTP синхронизирует автоматически после подключения WiFi; есть sync_time)");
        return 2;
    }
    char buf[80];
    if (!strftime(buf, sizeof(buf), fmt, &tmv)) {
        lua_pushnil(L);
        return 1;
    }
    lua_pushstring(L, buf);
    return 1;
}

/* ------------------------------------------------------------------ */
/* JSON через cJSON                                                    */
/* ------------------------------------------------------------------ */
static cJSON *lua_to_cjson(lua_State *L, int tbl_abs_idx, int depth) {
    if (depth > 8) return cJSON_CreateString("...");
    cJSON *obj = cJSON_CreateObject();
    if (!obj) return nullptr;
    lua_pushnil(L);
    while (lua_next(L, tbl_abs_idx) != 0) {
        cJSON *v = nullptr;
        int val_idx = lua_gettop(L);
        if (lua_isnumber(L, -1)) v = cJSON_CreateNumber(lua_tonumber(L, -1));
        else if (lua_isboolean(L, -1)) v = cJSON_CreateBool(lua_toboolean(L, -1));
        else if (lua_isstring(L, -1)) v = cJSON_CreateString(lua_tostring(L, -1));
        else if (lua_istable(L, -1)) v = lua_to_cjson(L, val_idx, depth + 1);
        if (v) {
            char kbuf[16];
            const char *key = nullptr;
            if (lua_type(L, -2) == LUA_TSTRING) key = lua_tostring(L, -2);
            else {
                snprintf(kbuf, sizeof(kbuf), "%.0f", lua_tonumber(L, -2));
                key = kbuf;
            }
            cJSON_AddItemToObject(obj, (key && *key) ? key : "_", v);
        }
        lua_pop(L, 1);
    }
    return obj;
}

static void cjson_to_lua(lua_State *L, const cJSON *c, int depth) {
    if (depth > 8) { lua_pushnil(L); return; }
    if (cJSON_IsNumber(c)) lua_pushnumber(L, c->valuedouble);
    else if (cJSON_IsBool(c)) lua_pushboolean(L, cJSON_IsTrue(c));
    else if (cJSON_IsString(c)) lua_pushstring(L, c->valuestring ? c->valuestring : "");
    else if (cJSON_IsArray(c) || cJSON_IsObject(c)) {
        lua_newtable(L);
        int ai = 0;
        bool is_arr = cJSON_IsArray(c);
        for (const cJSON *it = c->child; it; it = it->next) {
            cjson_to_lua(L, it, depth + 1);
            if (is_arr) lua_rawseti(L, -2, ++ai);
            else lua_setfield(L, -2, it->string ? it->string : "_");
        }
    } else lua_pushnil(L);
}

/* json_encode(t) — числовые ключи превращаются в строки (JSON-объект) */
static int l_json_encode(lua_State *L) {
    if (!lua_istable(L, 1)) return luaL_error(L, "json_encode: ожидается таблица");
    cJSON *c = lua_to_cjson(L, 1, 0);
    if (!c) return luaL_error(L, "json_encode: не удалось сериализовать");
    char *s = cJSON_PrintUnformatted(c);
    lua_pushstring(L, s ? s : "{}");
    if (s) cJSON_free(s);
    cJSON_Delete(c);
    return 1;
}

static int l_json_decode(lua_State *L) {
    size_t len = 0;
    const char *s = luaL_checklstring(L, 1, &len);
    if (!s || !len) { lua_pushnil(L); return 1; }
    cJSON *c = cJSON_ParseWithLength(s, len);
    if (!c) {
        lua_pushnil(L);
        lua_pushstring(L, "json_decode: некорректный JSON");
        return 2;
    }
    cjson_to_lua(L, c, 0);
    cJSON_Delete(c);
    return 1;
}

/* sleep_ms(ms) — пауза lua-задачи (кап 1000 мс: тормозит и другие скрипты) */
static int l_sleep_ms(lua_State *L) {
    lua_Integer ms = luaL_checkinteger(L, 1);
    if (ms < 0) ms = 0;
    if (ms > 1000) ms = 1000;
    /* продлеваем окно watchdog на время сна */
    s_quota_end_us += ms * 1000;
    vTaskDelay(pdMS_TO_TICKS(ms));
    return 0;
}

/* ------------------------------------------------------------------ */
/* Исполнение скриптов                                                 */
/* ------------------------------------------------------------------ */

/* Watchdog: прерывает скрипт, если он не уложился в QUOTA_US */
static void watchdog_hook(lua_State *L, lua_Debug *ar) {
    (void)ar;
    if (esp_timer_get_time() > s_quota_end_us)
        luaL_error(L, "остановлен watchdog: on_update() не завершилась за %d мс", (int)(QUOTA_US / 1000));
}

/* Пересоздаёт _G.sensors: физические датчики + результаты lua-скриптов.
   Вызывать раз в тик перед исполнением due-скриптов. */
static void push_sensors_table(void) {
    auto put = [](const std::string &id, const SensorDataMap *numbers,
                  const SensorTextDataMap *strings) {
        lua_pushlstring(s_L, id.c_str(), id.size());
        lua_createtable(s_L, 0, (int)((numbers ? numbers->size() : 0) +
                                      (strings ? strings->size() : 0)));
        if (numbers) {
            for (const auto &kv : *numbers) {
                lua_pushlstring(s_L, kv.first.c_str(), kv.first.size());
                lua_pushnumber(s_L, kv.second);
                lua_rawset(s_L, -3);
            }
        }
        if (strings) {
            for (const auto &kv : *strings) {
                lua_pushlstring(s_L, kv.first.c_str(), kv.first.size());
                lua_pushlstring(s_L, kv.second.c_str(), kv.second.size());
                lua_rawset(s_L, -3);
            }
        }
        lua_rawset(s_L, -3);
    };
    lua_newtable(s_L);
    if (s_src) {
        const auto readings = s_src->latestReadings();
        const auto text_readings = s_src->latestTextReadings();
        for (const auto &kv : readings) {
            auto text = text_readings.find(kv.first);
            put(kv.first, &kv.second, text == text_readings.end() ? nullptr : &text->second);
        }
        for (const auto &kv : text_readings) {
            if (readings.find(kv.first) == readings.end()) put(kv.first, nullptr, &kv.second);
        }
    }
    {
        std::lock_guard<std::mutex> l(s_res_mtx);
        for (const auto &kv : s_results)
            if (kv.second.has) put(kv.first, &kv.second.data, &kv.second.text_data);
    }
    lua_setglobal(s_L, "sensors");
}

/* Числовые и строковые поля результата on_update() сохраняются отдельно. */
static bool parse_result(lua_State *L, SensorDataMap &out, SensorTextDataMap &text_out) {
    if (lua_type(L, -1) == LUA_TNUMBER) {
        out["value"] = (float)lua_tonumber(L, -1);
        return true;
    }
    if (lua_type(L, -1) == LUA_TSTRING) {
        size_t len = 0;
        const char *value = lua_tolstring(L, -1, &len);
        text_out["value"] = std::string(value, len);
        return true;
    }
    if (!lua_istable(L, -1)) return false;
    bool got = false;
    lua_pushnil(L);
    while (lua_next(L, -2) != 0) {
        if (lua_type(L, -2) == LUA_TSTRING) {
            size_t key_len = 0;
            const char *key_data = lua_tolstring(L, -2, &key_len);
            std::string key(key_data, key_len);
            if (lua_type(L, -1) == LUA_TNUMBER) {
                out[key] = (float)lua_tonumber(L, -1);
                got = true;
            } else if (lua_isboolean(L, -1)) {
                out[key] = lua_toboolean(L, -1) ? 1.0f : 0.0f;
                got = true;
            } else if (lua_type(L, -1) == LUA_TSTRING) {
                size_t value_len = 0;
                const char *value = lua_tolstring(L, -1, &value_len);
                text_out[key] = std::string(value, value_len);
                got = true;
            }
        }
        lua_pop(L, 1);
    }
    return got;
}

struct RunOut {
    bool has = false;
    std::string error;
    SensorDataMap data;
    SensorTextDataMap text_data;
};

/* Выполнить on_update() скрипта с данным id окружения */
static RunOut run_script(const std::string &id) {
    RunOut out;
    s_current = id;
    lua_getfield(s_L, LUA_REGISTRYINDEX, REGKEY);       // reg
    lua_getfield(s_L, -1, id.c_str());                  // reg, env
    if (!lua_istable(s_L, -1)) {
        lua_settop(s_L, 0);
        out.error = "окружение скрипта не найдено";
        return out;
    }
    lua_getfield(s_L, -1, "tick");                      // reg, env, num
    lua_pushinteger(s_L, lua_tointeger(s_L, -1) + 1);   // reg, env, num, new
    lua_setfield(s_L, -3, "tick");
    lua_pop(s_L, 1);                                    // reg, env
    lua_getfield(s_L, -1, "on_update");                 // reg, env, f
    if (!lua_isfunction(s_L, -1)) {
        lua_settop(s_L, 0);
        out.error = "не определена функция on_update()";
        return out;
    }
    s_quota_end_us = esp_timer_get_time() + QUOTA_US;
    if (lua_pcall(s_L, 0, 1, 0) == LUA_OK) {
        out.has = parse_result(s_L, out.data, out.text_data);
    } else {
        const char *e = lua_tostring(s_L, -1);
        out.error = e ? e : "ошибка выполнения";
    }
    lua_settop(s_L, 0);
    return out;
}

/* Исполнить все скрипты, у которых подошёл интервал */
static void run_due(uint32_t now_ms) {
    std::vector<size_t> due;
    for (size_t i = 0; i < s_scripts.size(); i++) {
        ScriptCtx &sc = s_scripts[i];
        if (!sc.compiled) continue;
        if (now_ms - sc.last_run_ms >= sc.interval_ms) due.push_back(i);
    }
    if (due.empty()) return;
    push_sensors_table();
    for (size_t i : due) {
        ScriptCtx &sc = s_scripts[i];
        const int64_t t0_us = esp_timer_get_time();
        RunOut r = run_script(sc.id);
        const int64_t exec_us = esp_timer_get_time() - t0_us;
        sc.last_run_ms = now_ms;
        {
            std::lock_guard<std::mutex> l(s_res_mtx);
            Res &d = s_results[sc.id];
            d.file = sc.file;
            d.last_us = exec_us;
            if (exec_us > d.max_us) d.max_us = exec_us;
            if (r.has) {
                d.has = true;
                d.data = r.data;
                d.text_data = r.text_data;
                d.error.clear();
                sc.error.clear();
            } else if (!r.error.empty()) {
                d.error = r.error;   // последние корректные данные не затираем
                sc.error = r.error;
            }
        }
        if (!r.error.empty()) ESP_LOGW(TAG, "%s: %s", sc.id.c_str(), r.error.c_str());
    }
}

/* ------------------------------------------------------------------ */
/* VM: открытие и стартовый набор функций                              */
/* ------------------------------------------------------------------ */
static bool vm_open(void) {
    s_L = luaL_newstate();
    if (!s_L) return false;
    luaL_openlibs(s_L);
    /* Самодостаточные скрипты: require недоступен, io/os урезаны */
    lua_pushnil(s_L);
    lua_setglobal(s_L, "package");
    lua_getglobal(s_L, "os");
    if (lua_istable(s_L, -1)) {
        lua_pushnil(s_L); lua_setfield(s_L, -2, "execute");
        lua_pushnil(s_L); lua_setfield(s_L, -2, "remove");
        lua_pushnil(s_L); lua_setfield(s_L, -2, "rename");
        lua_pushnil(s_L); lua_setfield(s_L, -2, "exit");
    }
    lua_pop(s_L, 1);
    lua_getglobal(s_L, "io");
    if (lua_istable(s_L, -1)) {
        lua_pushnil(s_L); lua_setfield(s_L, -2, "open");
    }
    lua_pop(s_L, 1);

    lua_register(s_L, "print", l_log);
    lua_register(s_L, "log", l_log);
    lua_register(s_L, "read", l_read);
    lua_register(s_L, "virtual_get", l_virtual_get);
    lua_register(s_L, "virtual_set", l_virtual_set);
    lua_register(s_L, "thermostat_set", l_thermostat_set);
    lua_register(s_L, "weather_thermostat_set", l_thermostat_set);
    lua_register(s_L, "pid_set", l_pid_set);
    lua_register(s_L, "opentherm_request", l_opentherm_request);
    lua_register(s_L, "opentherm_result", l_opentherm_result);
    lua_register(s_L, "mqtt_publish", l_mqtt_publish);
    lua_register(s_L, "mqtt_connected", l_mqtt_connected);
    lua_register(s_L, "mqtt_subscribe", l_mqtt_subscribe);
    lua_register(s_L, "gpio_mode", l_gpio_mode);
    lua_register(s_L, "gpio_read", l_gpio_read);
    lua_register(s_L, "gpio_write", l_gpio_write);
    lua_register(s_L, "pwm_setup", l_pwm_setup);
    lua_register(s_L, "pwm_set", l_pwm_set);
    lua_register(s_L, "adc_read", l_adc_read);
    lua_register(s_L, "time", l_time);
    lua_register(s_L, "time_ms", l_time_ms);
    lua_register(s_L, "sync_time", l_sync_time);
    lua_register(s_L, "date_str", l_date_str);
    lua_register(s_L, "json_encode", l_json_encode);
    lua_register(s_L, "json_decode", l_json_decode);
    lua_register(s_L, "sleep_ms", l_sleep_ms);
    lua_register(s_L, "rgb_setup", l_rgb_setup);
    lua_register(s_L, "rgb_set", l_rgb_set);
    lua_register(s_L, "rgb_set_led", l_rgb_set_led);
    lua_register(s_L, "rgb_brightness", l_rgb_brightness);
    lua_register(s_L, "rgb_hsv", l_rgb_hsv);
    lua_register(s_L, "rgb_hex", l_rgb_hex);
    lua_register(s_L, "rgb_effect", l_rgb_effect);
    lua_register(s_L, "rgb_power", l_rgb_power);
    lua_register(s_L, "rgb_state", l_rgb_state);
    lua_register(s_L, "http_get", l_http_get);
    lua_register(s_L, "http_post", l_http_post);
    lua_register(s_L, "url_encode", l_url_encode);
    lua_register(s_L, "wifi_connected", l_wifi_connected);



    /* Таблица окружений в реестре VM */
    lua_newtable(s_L);
    lua_setfield(s_L, LUA_REGISTRYINDEX, REGKEY);

    lua_sethook(s_L, watchdog_hook, LUA_MASKCOUNT, 100000);
    return true;
}

/* ------------------------------------------------------------------ */
/* Lua-задача: очередь команд + планировщик тиков                      */
/* ------------------------------------------------------------------ */
static std::mutex s_test_mtx;
static LuaTestResult s_test;

/* Принудительный запуск on_update() уже зарегистрированного скрипта по id.
   Результат пишется в s_test (под s_test_mtx), last_run_ms обновляется,
   чтобы run_due() не дернул скрипт повторно сразу после этого вызова. */
static void do_run_once(const std::string &id) {
    LuaTestResult res;
    push_sensors_table();
    ScriptCtx *found = nullptr;
    for (auto &sc : s_scripts) if (sc.id == id) { found = &sc; break; }
    RunOut r;
    if (found && found->compiled) {
        const int64_t t0_us = esp_timer_get_time();
        r = run_script(found->id);
        const int64_t exec_us = esp_timer_get_time() - t0_us;
        found->last_run_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
        {
            std::lock_guard<std::mutex> l(s_res_mtx);
            Res &d = s_results[found->id];
            d.file = found->file;
            d.last_us = exec_us;
            if (exec_us > d.max_us) d.max_us = exec_us;
            if (r.has) {
                d.has = true;
                d.data = r.data;
                d.text_data = r.text_data;
                d.error.clear();
                found->error.clear();
            } else if (!r.error.empty()) {
                d.error = r.error;
                found->error = r.error;
            }
        }
        if (!r.error.empty()) ESP_LOGW(TAG, "%s: %s", found->id.c_str(), r.error.c_str());
    } else {
        r.error = found ? "скрипт не скомпилирован" : "скрипт не зарегистрирован";
    }
    res.ran = true;
    res.ok = r.error.empty() && r.has;
    res.result = r.data;
    res.text_result = r.text_data;
    res.error = r.error;
    std::lock_guard<std::mutex> l(s_test_mtx);
    s_test = res;
}

/* Разовый запуск: зарегистрированный скрипт — «как в работе»;
   незарегистрированный — компилируется во временное окружение. */
static void do_test(const std::string &file) {
    LuaTestResult res;
    push_sensors_table();
    ScriptCtx *found = nullptr;
    for (auto &sc : s_scripts) if (sc.file == file) { found = &sc; break; }
    RunOut r;
    if (found && found->compiled) {
        r = run_script(found->id);
        {
            std::lock_guard<std::mutex> l(s_res_mtx);
            Res &d = s_results[found->id];
            d.file = found->file;
            if (r.has) { d.has = true; d.data = r.data; d.text_data = r.text_data; d.error.clear(); }
            else if (!r.error.empty()) d.error = r.error;
        }
    } else {
        remove_env("__test_tmp");
        lua_getfield(s_L, LUA_REGISTRYINDEX, REGKEY);
        create_env(s_L, "__test", file);                     // [reg, env]
        std::string err = compile_current_env(s_L, file);
        if (err.empty()) {
            lua_pushvalue(s_L, -1);
            lua_setfield(s_L, -3, "__test_tmp");
            lua_settop(s_L, 0);
            r = run_script("__test_tmp");
        } else {
            r.error = err;
        }
        lua_settop(s_L, 0);
        remove_env("__test_tmp");
    }
    res.ran = true;
    res.ok = r.error.empty();
    res.result = r.data;
    res.text_result = r.text_data;
    res.error = r.error;
    std::lock_guard<std::mutex> l(s_test_mtx);
    s_test = res;
}

static void handle_cmd(const Cmd &c) {
    switch (c.type) {
        case CMD_ADD:
            load_one(c.id, c.file, c.interval_ms);
            break;
        case CMD_DEL:
            s_script_mqtt_topics.erase(c.id);
            for (size_t i = 0; i < s_scripts.size(); i++) {
                if (s_scripts[i].id == c.id) {
                    s_scripts.erase(s_scripts.begin() + i);
                    break;
                }
            }
            remove_env(c.id);
            {
                std::lock_guard<std::mutex> l(s_res_mtx);
                s_results.erase(c.id);
            }
            break;
        case CMD_RELOAD: {
            /* Снапшот: цикл не должен держать ссылки на элементы вектора,
               которые load_one может пересоздать/дополнить (push_back). */
            std::vector<ScriptCtx> snap = s_scripts;
            for (auto &e : snap) load_one(e.id, e.file, e.interval_ms);
            ESP_LOGI(TAG, "reload: %u скриптов", (unsigned)s_scripts.size());
            break;
        }
        case CMD_TEST:
            do_test(c.file);
            if (c.done) xEventGroupSetBits(c.done, 1);
            break;
        case CMD_RUN_ONCE:
            do_run_once(c.id);
            if (c.done) xEventGroupSetBits(c.done, 1);
            break;
        case CMD_NET_UP:
            /* Сеть появилась — перепланировать все скрипты так, чтобы они
               гарантированно выполнились на ближайшем тике планировщика.
               last_run_ms сбрасываем на (now - interval - 1): разность
               обязана быть >= interval независимо от того, сколько времени
               прошло с момента загрузки. */
            {
                uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
                for (auto &sc : s_scripts) {
                    if (sc.compiled) sc.last_run_ms = now_ms - sc.interval_ms - 1;
                }
            }
            ESP_LOGI(TAG, "IP_EVENT_STA_GOT_IP — перепланировка %u скриптов",
                     (unsigned)s_scripts.size());
            break;
    }
}

static bool mqtt_topic_matches(const std::string &filter, const std::string &topic) {
    size_t fi = 0, ti = 0;
    while (fi < filter.size()) {
        if (filter[fi] == '#') return fi + 1 == filter.size() && (fi == 0 || filter[fi - 1] == '/');
        size_t fe = filter.find('/', fi), te = topic.find('/', ti);
        if (fe == std::string::npos) fe = filter.size();
        if (te == std::string::npos) te = topic.size();
        if (!(fe == fi + 1 && filter[fi] == '+') && filter.compare(fi, fe - fi, topic, ti, te - ti) != 0) return false;
        if (fe == filter.size()) return te == topic.size();
        if (te == topic.size()) return false;
        fi = fe + 1; ti = te + 1;
    }
    return ti == topic.size();
}

static void dispatch_mqtt_message(const LuaMqttMessage &msg) {
    cJSON *json = cJSON_ParseWithLength(msg.payload.data(), msg.payload.size());
    for (auto &sc : s_scripts) {
        auto found = s_script_mqtt_topics.find(sc.id);
        if (!sc.compiled || found == s_script_mqtt_topics.end()) continue;
        bool matches = false;
        for (const auto &filter : found->second) if (mqtt_topic_matches(filter, msg.topic)) { matches = true; break; }
        if (!matches) continue;
        lua_getfield(s_L, LUA_REGISTRYINDEX, REGKEY);
        lua_getfield(s_L, -1, sc.id.c_str());
        lua_getfield(s_L, -1, "on_mqtt_message");
        /* Compatibility fallback for chunks whose _ENV assignment left hooks in _G. */
        if (!lua_isfunction(s_L, -1)) {
            lua_pop(s_L, 1);
            lua_getglobal(s_L, "on_mqtt_message");
        }
        if (lua_isfunction(s_L, -1)) {
            lua_pushlstring(s_L, msg.topic.data(), msg.topic.size());
            lua_pushlstring(s_L, msg.payload.data(), msg.payload.size());
            if (json) cjson_to_lua(s_L, json, 0); else lua_pushnil(s_L);
            s_current = sc.id;
            s_quota_end_us = esp_timer_get_time() + QUOTA_US;
            if (lua_pcall(s_L, 3, 0, 0) != LUA_OK) {
                const char *err = lua_tostring(s_L, -1);
                ESP_LOGW(TAG, "%s on_mqtt_message: %s", sc.id.c_str(), err ? err : "Lua error");
            }
        }
        lua_settop(s_L, 0);
    }
    s_current = "?";
    if (json) cJSON_Delete(json);
}

/* Обработчик события сети: когда STA получает IP (IP_EVENT_STA_GOT_IP),
   посылаем в очередь Lua-задачи команду CMD_NET_UP. Lua-задача сбросит
   last_run_ms у всех скриптов, и они выполнятся на ближайшем тике
   планировщика — уже с работающей сетью. Весь доступ к Lua VM остаётся
   внутри lua-задачи, как требует архитектуры. */
static void lua_netif_event_handler(void *, esp_event_base_t base, int32_t id, void *) {
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        if (s_cmd_q) {
            Cmd c = {};
            c.type = CMD_NET_UP;
            /* Не блокируем обработчик события: если очередь переполнена,
               скрипты просто выполнятся по обычному расписанию. */
            (void)xQueueSend(s_cmd_q, &c, 0);
        }
    }
}

static void lua_task_fn(void *) {
    int64_t next_tick_us = 0;
    for (;;) {
        LuaMqttMessage mqtt_msg;
        bool have_mqtt = false;
        {
            std::lock_guard<std::mutex> lock(s_mqtt_queue_mtx);
            if (!s_mqtt_queue.empty()) { mqtt_msg = std::move(s_mqtt_queue.front()); s_mqtt_queue.pop_front(); have_mqtt = true; }
        }
        if (have_mqtt) dispatch_mqtt_message(mqtt_msg);
        Cmd c;
        if (xQueueReceive(s_cmd_q, &c, pdMS_TO_TICKS(20)) == pdPASS) {
            handle_cmd(c);
            continue;
        }
        int64_t now = esp_timer_get_time();
        if (now >= next_tick_us) {
            next_tick_us = now + TICK_US;
            run_due((uint32_t)(now / 1000));
        }
        /* lua-эффекты: реакция на смену/правку + кадр по запросу движка */
        fx_sync();
        if (rgb_led_fx_take_request() && s_fxc.ok) run_fx_frame();
    }
}

/* ------------------------------------------------------------------ */
/* Публичный API (вызовы из любых задач — через очередь/мьютексы)      */
/* ------------------------------------------------------------------ */

/* Однократный перенос старых /littlefs/effects в единый /littlefs/scripts:
   эффекты стали обычными Lua-файлами с хуком on_frame() (список в UI один). */
static void migrate_effects_dir(void) {
    std::vector<std::string> names;
    std::vector<size_t> sizes;
    if (storage_littlefs_list_dir(EFFECTS_DIR, names, sizes) != ESP_OK) return;
    int moved = 0, skipped = 0;
    for (size_t i = 0; i < names.size(); i++) {
        std::string src = std::string(EFFECTS_DIR) + "/" + names[i];
        std::string dst = std::string(SCRIPTS_DIR) + "/" + names[i];
        struct stat st;
        if (stat(dst.c_str(), &st) == 0) {              /* коллизия: приоритет у /scripts */
            storage_littlefs_delete_file(src.c_str());
            ESP_LOGW(TAG, "миграция: '%s' уже в /scripts — копия в /effects удалена",
                     names[i].c_str());
            skipped++;
            continue;
        }
        char *buf = nullptr;
        size_t size = 0;
        if (storage_littlefs_read_file(src.c_str(), &buf, &size) != ESP_OK) {
            ESP_LOGW(TAG, "миграция: не прочитан '%s'", names[i].c_str());
            continue;
        }
        bool ok = (storage_littlefs_write_file(dst.c_str(), buf, size) == ESP_OK) &&
                  (storage_littlefs_delete_file(src.c_str()) == ESP_OK);
        free(buf);
        if (ok) { moved++; continue; }
        storage_littlefs_delete_file(dst.c_str());      /* не оставлять обрывок файла */
        ESP_LOGW(TAG, "миграция: '%s' перенести не удалось", names[i].c_str());
    }
    if (moved || skipped)
        ESP_LOGI(TAG, "миграция эффектов: перенесено %d, удалено дублей %d", moved, skipped);
}

esp_err_t lua_runtime_init(ISensorDataSource *src) {
    if (s_task) return ESP_OK;
    s_src = src;
    struct stat st;
    if (stat(SCRIPTS_DIR, &st) != 0) {
        if (mkdir(SCRIPTS_DIR, 0777) != 0 && errno != EEXIST)
            ESP_LOGW(TAG, "не удалось создать каталог %s (errno=%d)", SCRIPTS_DIR, errno);
    }
    migrate_effects_dir();   /* старый /effects -> единый /scripts (если есть) */
    if (!vm_open()) {
        ESP_LOGE(TAG, "не удалось создать Lua VM");
        return ESP_FAIL;
    }
    s_cmd_q = xQueueCreate(24, sizeof(Cmd));
    if (!s_cmd_q) return ESP_ERR_NO_MEM;
    /* При получении IP по STA — все скрипты выполнятся на ближайшем тике
       планировщика, чтобы сетевые скрипты не ждали следующего интервала. */
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                        lua_netif_event_handler, nullptr, nullptr);
    if (xTaskCreate(lua_task_fn, "lua_rt", 12288, nullptr, 4, &s_task) != pdPASS) return ESP_FAIL;
    ESP_LOGI(TAG, "Lua %s.%s запущена, свободная память: %u байт",
             LUA_VERSION_MAJOR, LUA_VERSION_MINOR, (unsigned)esp_get_free_heap_size());
    if (esp_get_free_heap_size() < 40000)
        ESP_LOGW(TAG, "мало памяти: VM + Wi-Fi могут конкурировать за heap");
    return ESP_OK;
}

esp_err_t lua_runtime_register_script(const std::string &id, const std::string &file, uint32_t interval_ms) {
    if (!s_cmd_q) return ESP_ERR_INVALID_STATE;
    Cmd c = {};
    c.type = CMD_ADD;
    copy_str(c.id, sizeof(c.id), id);
    copy_str(c.file, sizeof(c.file), file);
    c.interval_ms = interval_ms;
    c.done = nullptr;
    if (xQueueSend(s_cmd_q, &c, pdMS_TO_TICKS(100)) != pdPASS) {
        ESP_LOGW(TAG, "очередь команд переполнена, регистрация %s потеряна", id.c_str());
        return ESP_FAIL;
    }
    return ESP_OK;
}

void lua_runtime_unregister_script(const std::string &id) {
    if (!s_cmd_q) return;
    Cmd c = {};
    c.type = CMD_DEL;
    copy_str(c.id, sizeof(c.id), id);
    xQueueSend(s_cmd_q, &c, 0);
}

esp_err_t lua_runtime_reload_all(void) {
    if (!s_cmd_q) return ESP_ERR_INVALID_STATE;
    Cmd c = {};
    c.type = CMD_RELOAD;
    if (xQueueSend(s_cmd_q, &c, pdMS_TO_TICKS(100)) != pdPASS) return ESP_FAIL;
    return ESP_OK;
}

bool lua_runtime_get_result(const std::string &id, SensorDataMap &out, SensorTextDataMap &text_out) {
    std::lock_guard<std::mutex> l(s_res_mtx);
    auto it = s_results.find(id);
    if (it == s_results.end() || !it->second.has) {
        out.clear();
        text_out.clear();
        return false;
    }
    out = it->second.data;
    text_out = it->second.text_data;
    return true;
}

bool lua_runtime_status(const std::string &id, ScriptStatus &st) {
    std::lock_guard<std::mutex> l(s_res_mtx);
    auto it = s_results.find(id);
    if (it == s_results.end()) return false;
    st.registered = true;
    st.has_result = it->second.has;
    st.has_frame = it->second.has_frame;
    st.file = it->second.file;
    st.error = it->second.error;
    return true;
}

void lua_runtime_collect_errors(std::map<std::string, std::string> &out) {
    std::lock_guard<std::mutex> l(s_res_mtx);
    for (auto &kv : s_results)
        if (!kv.second.error.empty()) out[kv.second.file] = kv.second.error;
}

void lua_runtime_collect_exec_stats(std::map<std::string, ScriptExecStat> &out) {
    /* агрегируем по файлу (несколько элементов могут использовать один скрипт):
       last — максимальный из последних запусков; max — максимум максимумов */
    std::map<std::string, std::pair<int64_t, int64_t>> acc;
    std::lock_guard<std::mutex> l(s_res_mtx);
    for (auto &kv : s_results) {
        const Res &r = kv.second;
        if (r.last_us < 0) continue;                 // скрипт ещё ни разу не выполнялся
        auto &p = acc[r.file];
        if (r.last_us > p.first) p.first = r.last_us;
        if (r.max_us > p.second) p.second = r.max_us;
    }
    for (auto &kv : acc) {
        ScriptExecStat &s = out[kv.first];
        s.last_ms = (float)kv.second.first / 1000.0f;
        s.max_ms = (float)kv.second.second / 1000.0f;
    }
}

void lua_runtime_collect_frames(std::map<std::string, bool> &out) {
    /* хук on_frame у зарегистрированных скриптов (по файлу; элементы,
       использующие один файл, делят одно окружение) */
    std::lock_guard<std::mutex> l(s_res_mtx);
    for (auto &kv : s_results) out[kv.second.file] = kv.second.has_frame;
}

esp_err_t lua_runtime_set_fx(const char *name, uint32_t period_ms) {
    if (!name || !*name) return ESP_ERR_INVALID_ARG;
    for (const char *p = name; *p; p++)
        if (*p == '/' || *p == '\\' || *p == '.') return ESP_ERR_INVALID_ARG;
    /* встроенный ('none','blink','breathe','rainbow','chase','fadein','fadeout')
       идёт в движок как есть; всё остальное — Lua-файл с on_frame() из /scripts */
    std::string path = std::string(SCRIPTS_DIR) + "/" + name + ".lua";
    struct stat st;
    std::string effect = (stat(path.c_str(), &st) == 0) ? ("fx:" + std::string(name))
                                                        : std::string(name);
    return rgb_led_set_effect(effect.c_str(), period_ms);
}

bool lua_runtime_fx_active(char *name_out, size_t out_len) {
    return rgb_led_fx_desired(name_out, (int)out_len);
}

void lua_runtime_test_script(const std::string &file, LuaTestResult &out) {
    if (!s_task || !s_cmd_q) {
        out.error = "Lua-среда не запущена";
        return;
    }
    EventGroupHandle_t ev = xEventGroupCreate();
    if (!ev) {
        out.error = "не хватает памяти для теста";
        return;
    }
    Cmd c = {};
    c.type = CMD_TEST;
    copy_str(c.file, sizeof(c.file), file);
    c.done = ev;
    if (xQueueSend(s_cmd_q, &c, pdMS_TO_TICKS(50)) != pdPASS) {
        vEventGroupDelete(ev);
        out.error = "очередь Lua-задачи переполнена";
        return;
    }
    EventBits_t bits = xEventGroupWaitBits(ev, 1, pdTRUE, pdFALSE, pdMS_TO_TICKS(3000));
    if (bits & 1) {
        std::lock_guard<std::mutex> l(s_test_mtx);
        out = s_test;
    } else {
        out.error = "тест не завершился за 3 с";
    }
    vEventGroupDelete(ev);
}

bool lua_runtime_run_once(const std::string &id, SensorDataMap &out,
                          SensorTextDataMap &text_out, std::string *error) {
    out.clear();
    text_out.clear();
    if (error) error->clear();
    if (!s_task || !s_cmd_q) {
        if (error) *error = "Lua-среда не запущена";
        return false;
    }
    EventGroupHandle_t ev = xEventGroupCreate();
    if (!ev) {
        if (error) *error = "не хватает памяти для run_once";
        return false;
    }
    Cmd c = {};
    c.type = CMD_RUN_ONCE;
    copy_str(c.id, sizeof(c.id), id);
    c.done = ev;
    if (xQueueSend(s_cmd_q, &c, pdMS_TO_TICKS(50)) != pdPASS) {
        vEventGroupDelete(ev);
        if (error) *error = "очередь Lua-задачи переполнена";
        return false;
    }
    EventBits_t bits = xEventGroupWaitBits(ev, 1, pdTRUE, pdFALSE, pdMS_TO_TICKS(3000));
    bool ok = false;
    if (bits & 1) {
        std::lock_guard<std::mutex> l(s_test_mtx);
        if (s_test.ran && s_test.ok) {
            out = s_test.result;
            text_out = s_test.text_result;
            ok = true;
        } else if (error) {
            *error = s_test.error.empty() ? "скрипт не вернул данных" : s_test.error;
        }
    } else {
        if (error) *error = "run_once не завершился за 3 с";
    }
    vEventGroupDelete(ev);
    return ok;
}

/* Секунды с последнего mqtt_publish() из Lua-скрипта.
   -1 — публикаций ещё не было. */
double lua_runtime_last_pub_ago_s(void) {
    if (s_last_pub_us < 0) return -1.0;
    return (double)(esp_timer_get_time() - s_last_pub_us) / 1000000.0;
}
