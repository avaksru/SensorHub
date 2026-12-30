#include "local_automation.h"
#include "storage_littlefs.h"
#include "mqtt_manager.h"
#include "lua_runtime.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include <algorithm>
#include <cerrno>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"


static const char *TAG = "local_automation";
static const char *AUTOMATION_PATH = STORAGE_LITTLEFS_MOUNT_POINT "/automation.json";

static std::string uuid_new() {
    uint8_t buf[16];
    esp_fill_random(buf, sizeof(buf));
    char out[33];
    for (int i = 0; i < 16; i++) snprintf(out + i * 2, 3, "%02x", buf[i]);
    return std::string(out);
}

/* Возвращает topic для публикации в формате HOMEd:
   {topicPrefix}/td/{service}/{deviceId}, где service="custom", deviceId=MAC.
   Используется для Property-действий локальной автоматизации, чтобы публикация
   выглядела так же, как и у остальных компонентов (homed_discovery и т.п.). */
static std::string homedTdTopic(const std::string &topicPrefix,
                                const std::string &endpoint) {
    std::string prefix = topicPrefix;
    if (!prefix.empty() && prefix.back() == '/') prefix.pop_back();
    std::string deviceId = mqtt_manager_effective_client_id();
    return prefix + "/td/custom/" + deviceId;
}

static std::string stmtKey(AutomationStatement::Kind k) {
    switch (k) {
        case AutomationStatement::Equals: return "equals";
        case AutomationStatement::Differs: return "differs";
        case AutomationStatement::Above: return "above";
        case AutomationStatement::Below: return "below";
        case AutomationStatement::Between: return "between";
        case AutomationStatement::Outside: return "outside";
        case AutomationStatement::Changes: return "changes";
        case AutomationStatement::Updates: return "updates";
        case AutomationStatement::Value: return "value";
        case AutomationStatement::Increase: return "increase";
        case AutomationStatement::Decrease: return "decrease";
    }
    return "";
}

static bool parseStmtKind(const char *key, AutomationStatement &out, bool action) {
    if (!key) return false;
    struct Pair { const char *k; AutomationStatement::Kind v; };
    static const Pair cond[] = {
        {"equals", AutomationStatement::Equals},
        {"differs", AutomationStatement::Differs},
        {"above", AutomationStatement::Above},
        {"below", AutomationStatement::Below},
        {"between", AutomationStatement::Between},
        {"outside", AutomationStatement::Outside},
    };
    static const Pair trig[] = {
        {"equals", AutomationStatement::Equals},
        {"differs", AutomationStatement::Differs},
        {"above", AutomationStatement::Above},
        {"below", AutomationStatement::Below},
        {"between", AutomationStatement::Between},
        {"outside", AutomationStatement::Outside},
        {"changes", AutomationStatement::Changes},
        {"updates", AutomationStatement::Updates},
    };
    static const Pair act[] = {
        {"value", AutomationStatement::Value},
        {"increase", AutomationStatement::Increase},
        {"decrease", AutomationStatement::Decrease},
    };
    if (action) {
        for (auto &p : act) if (!strcmp(key, p.k)) { out.kind = p.v; return true; }
    } else {
        for (auto &p : cond) if (!strcmp(key, p.k)) { out.kind = p.v; return true; }
        for (auto &p : trig) if (!strcmp(key, p.k)) { out.kind = p.v; return true; }
    }
    return false;
}

AutomationValue cjsonToValue(cJSON *v) {
    if (!v || v->type == cJSON_NULL) return AutomationValue();
    if (cJSON_IsBool(v)) return AutomationValue(cJSON_IsTrue(v));
    if (cJSON_IsNumber(v)) return AutomationValue(v->valuedouble);
    if (cJSON_IsString(v)) return AutomationValue(v->valuestring);
    if (cJSON_IsArray(v)) {
        std::string s;
        for (cJSON *it = v->child; it; it = it->next) {
            if (!s.empty()) s += ",";
            if (cJSON_IsNumber(it)) { char b[32]; snprintf(b, sizeof(b), "%g", it->valuedouble); s += b; }
            else if (cJSON_IsString(it)) s += it->valuestring;
        }
        return AutomationValue(s);
    }
    return AutomationValue();
}

static cJSON *valueToCjson(const AutomationValue &v) {
    switch (v.type) {
        case AutomationValue::Bool: return cJSON_CreateBool(v.b);
        case AutomationValue::Number: return cJSON_CreateNumber(v.n);
        case AutomationValue::String: return cJSON_CreateString(v.s.c_str());
        default: return cJSON_CreateNull();
    }
}

static std::string trim(const std::string &s) {
    size_t a = 0, b = s.size();
    while (a < b && isspace((unsigned char)s[a])) a++;
    while (b > a && isspace((unsigned char)s[b - 1])) b--;
    return s.substr(a, b - a);
}

static bool parseFiniteNumber(const AutomationValue &value, double &out) {
    if (value.type == AutomationValue::Number) {
        out = value.n;
        return std::isfinite(out);
    }
    if (value.type != AutomationValue::String) return false;

    const std::string text = trim(value.s);
    if (text.empty()) return false;
    char *end = nullptr;
    errno = 0;
    const double parsed = std::strtod(text.c_str(), &end);
    if (end == text.c_str() || *end != '\0' || errno == ERANGE || !std::isfinite(parsed))
        return false;
    out = parsed;
    return true;
}

static bool strToBool(const std::string &s) {
    if (s.empty()) return false;
    static const char *truthy[] = {"on", "true", "1", "yes", "open", "occupied", "detected", "low", "wet"};
    std::string l;
    for (char c : s) l += (char)tolower((unsigned char)c);
    for (auto t : truthy) if (l == t) return true;
    return false;
}

double AutomationValue::asNumber() const {
    if (type == Number) return n;
    if (type == Bool) return b ? 1.0 : 0.0;
    if (type == String) return strtod(s.c_str(), nullptr);
    return 0.0;
}

std::string AutomationValue::asString() const {
    if (type == String) return s;
    if (type == Number) {
        char b[64];
        if (n == floor(n) && fabs(n) < 1e15) snprintf(b, sizeof(b), "%.0f", n);
        else snprintf(b, sizeof(b), "%g", n);
        return std::string(b);
    }
    if (type == Bool) return b ? "true" : "false";
    return "";
}

bool AutomationValue::operator==(const AutomationValue &other) const {
    if (type != other.type) {
        if ((type == Number || type == Bool) && (other.type == Number || other.type == Bool))
            return asNumber() == other.asNumber();
        if ((type == String && other.type == Bool) || (type == Bool && other.type == String)) {
            bool a = type == Bool ? b : strToBool(s);
            bool b_ = other.type == Bool ? other.b : strToBool(other.s);
            return a == b_;
        }
        return false;
    }
    switch (type) {
        case Null: return true;
        case Bool: return b == other.b;
        case Number: return n == other.n;
        case String: return s == other.s;
    }
    return false;
}

LocalAutomation::LocalAutomation() = default;
LocalAutomation::~LocalAutomation() = default;

esp_err_t LocalAutomation::init(const std::string &hostname, const std::string &topicPrefix,
                                MqttPublishCb publish, MqttSubscribeCb subscribe,
                                ControlCb control, GetSensorCb getSensor,
                                ThermostatCb thermostat) {
    {
        std::lock_guard<std::recursive_mutex> lock(mtx_);
        hostname_ = hostname;
        topicPrefix_ = topicPrefix;
        publish_ = publish;
        subscribe_ = subscribe;
        control_ = control;
        getSensor_ = getSensor;
        thermostat_ = thermostat;
        initialized_ = true;
    }
    return load();
}

esp_err_t LocalAutomation::load() {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    automations_.clear();
    char *buf = nullptr;
    size_t size = 0;
    esp_err_t ret = storage_littlefs_read_file(AUTOMATION_PATH, &buf, &size);
    if (ret == ESP_ERR_NOT_FOUND) {
        ESP_LOGI(TAG, "no automation database yet");
        return ESP_OK;
    }
    if (ret != ESP_OK) return ret;
    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (!root) return ESP_FAIL;
    cJSON *automations = cJSON_GetObjectItem(root, "automations");
    if (cJSON_IsArray(automations)) {
        for (cJSON *it = automations->child; it; it = it->next) {
            auto a = parseAutomation(it);
            if (a) automations_.push_back(a);
        }
    }
    cJSON *states = cJSON_GetObjectItem(root, "states");
    if (cJSON_IsObject(states)) {
        for (cJSON *it = states->child; it; it = it->next) {
            if (it->string) states_[it->string] = cjsonToValue(it);
        }
    }
    cJSON_Delete(root);
    ESP_LOGI(TAG, "loaded %u automations", (unsigned)automations_.size());
    subscribeMqttTriggers();
    return ESP_OK;
}

esp_err_t LocalAutomation::save() {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    cJSON *root = cJSON_CreateObject();
    cJSON *automations = cJSON_CreateArray();
    for (auto &a : automations_) cJSON_AddItemToArray(automations, serializeAutomation(*a));
    cJSON_AddItemToObject(root, "automations", automations);
    cJSON *states = cJSON_CreateObject();
    for (auto &kv : states_) cJSON_AddItemToObject(states, kv.first.c_str(), valueToCjson(kv.second));
    cJSON_AddItemToObject(root, "states", states);
    cJSON_AddNumberToObject(root, "timestamp", (double)time(nullptr));
    cJSON_AddStringToObject(root, "version", "1.0");
    char *str = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!str) return ESP_FAIL;
    esp_err_t ret = storage_littlefs_write_file(AUTOMATION_PATH, str, strlen(str));
    cJSON_free(str);
    if (ret == ESP_OK) publishStatus();
    return ret;
}

esp_err_t LocalAutomation::setDatabaseJson(const std::string &json) {
    cJSON *root = cJSON_Parse(json.c_str());
    if (!root) return ESP_ERR_INVALID_ARG;

    std::lock_guard<std::recursive_mutex> lock(mtx_);
    automations_.clear();
    cJSON *automations = cJSON_GetObjectItem(root, "automations");
    if (cJSON_IsArray(automations)) {
        for (cJSON *it = automations->child; it; it = it->next) {
            auto a = parseAutomation(it);
            if (a) automations_.push_back(a);
        }
    }

    states_.clear();
    cJSON *states = cJSON_GetObjectItem(root, "states");
    if (cJSON_IsObject(states)) {
        for (cJSON *it = states->child; it; it = it->next) {
            if (it->string) states_[it->string] = cjsonToValue(it);
        }
    }

    cJSON_Delete(root);
    ESP_LOGI(TAG, "restored %u automations", (unsigned)automations_.size());
    mqttCache_.clear();
    subscribeMqttTriggers();
    return save();
}

esp_err_t LocalAutomation::clear() {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    automations_.clear();
    states_.clear();
    mqttCache_.clear();
    sensorCache_.clear();
    storage_littlefs_delete_file(AUTOMATION_PATH);
    publishStatus();
    return ESP_OK;
}

std::string LocalAutomation::getDatabaseJson() const {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    cJSON *root = cJSON_CreateObject();
    cJSON *automations = cJSON_CreateArray();
    for (auto &a : automations_) cJSON_AddItemToArray(automations, serializeAutomation(*a));
    cJSON_AddItemToObject(root, "automations", automations);
    cJSON *states = cJSON_CreateObject();
    for (auto &kv : states_) cJSON_AddItemToObject(states, kv.first.c_str(), valueToCjson(kv.second));
    cJSON_AddItemToObject(root, "states", states);
    cJSON_AddNumberToObject(root, "timestamp", (double)time(nullptr));
    cJSON_AddStringToObject(root, "version", "1.0");
    char *str = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    std::string out = str ? str : "{}";
    if (str) cJSON_free(str);
    return out;
}

esp_err_t LocalAutomation::updateAutomation(const std::string &json) {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    cJSON *root = cJSON_Parse(json.c_str());
    if (!root) return ESP_ERR_INVALID_ARG;
    auto a = parseAutomation(root);
    cJSON_Delete(root);
    if (!a || a->name.empty() || a->triggers.empty() || a->actions.empty()) {
        ESP_LOGW(TAG, "automation update failed: incomplete data");
        return ESP_ERR_INVALID_ARG;
    }
    if (a->uuid.empty()) a->uuid = uuid_new();
    for (size_t i = 0; i < automations_.size(); i++) {
        if (automations_[i]->uuid == a->uuid) {
            automations_[i] = a;
            subscribeMqttTriggers();
            ESP_LOGI(TAG, "automation '%s' updated", a->name.c_str());
            return save();
        }
    }
    automations_.push_back(a);
    subscribeMqttTriggers();
    ESP_LOGI(TAG, "automation '%s' added", a->name.c_str());
    return save();
}

esp_err_t LocalAutomation::removeAutomation(const std::string &uuid) {
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    for (auto it = automations_.begin(); it != automations_.end(); ++it) {
        if ((*it)->uuid == uuid) {
            ESP_LOGI(TAG, "automation '%s' removed", (*it)->name.c_str());
            automations_.erase(it);
            return save();
        }
    }
    return ESP_ERR_NOT_FOUND;
}

esp_err_t LocalAutomation::updateState(const std::string &name, const AutomationValue &value) {
    {
        std::lock_guard<std::recursive_mutex> lock(mtx_);
        states_[name] = value;
    }
    handleTriggerState(name, value);
    return save();
}

esp_err_t LocalAutomation::removeState(const std::string &name) {
    {
        std::lock_guard<std::recursive_mutex> lock(mtx_);
        auto it = states_.find(name);
        if (it == states_.end()) return ESP_ERR_NOT_FOUND;
        states_.erase(it);
    }
    handleTriggerState(name, AutomationValue());
    return save();
}

void LocalAutomation::onMqttMessage(const std::string &topic, const std::string &payload) {
    if (!initialized_) return;
    std::string sub = topic;
    if (sub.rfind(topicPrefix_ + "/", 0) == 0) sub = sub.substr(topicPrefix_.size() + 1);

    // command/automation/<hostname>
    if (sub == "command/" + serviceTopic()) {
        cJSON *json = cJSON_Parse(payload.c_str());
        if (json) {
            cJSON *action = cJSON_GetObjectItem(json, "action");
            if (cJSON_IsString(action)) {
                const char *a = action->valuestring;
                if (!strcmp(a, "updateAutomation")) {
                    cJSON *data = cJSON_GetObjectItem(json, "data");
                    if (data) {
                        char *s = cJSON_PrintUnformatted(data);
                        if (s) { updateAutomation(s); cJSON_free(s); }
                    }
                } else if (!strcmp(a, "removeAutomation")) {
                    cJSON *u = cJSON_GetObjectItem(json, "automation");
                    if (cJSON_IsString(u)) removeAutomation(u->valuestring);
                } else if (!strcmp(a, "removeState")) {
                    cJSON *s = cJSON_GetObjectItem(json, "state");
                    if (cJSON_IsString(s)) removeState(s->valuestring);
                } else if (!strcmp(a, "callScene")) {
                    cJSON *s = cJSON_GetObjectItem(json, "scene");
                    if (cJSON_IsString(s)) {
                        // TODO: scene trigger support if needed later
                        ESP_LOGW(TAG, "callScene not implemented");
                    }
                }
            }
            cJSON_Delete(json);
        }
        return;
    }

    auto it = mqttCache_.find(topic);
    bool startup = it == mqttCache_.end();
    std::string oldPayload = startup ? "" : it->second;
    mqttCache_[topic] = payload;
    handleTriggerMqtt(topic, payload, startup, oldPayload);
}

void LocalAutomation::onMqttConnected() {
    if (!initialized_ || !subscribe_) return;
    esp_err_t err = subscribe_(mqttTopic("command/" + serviceTopic()));
    if (err != ESP_OK)
        ESP_LOGW(TAG, "failed to subscribe to automation command topic: %s", esp_err_to_name(err));
    subscribeMqttTriggers();
    publishStatus();
}

void LocalAutomation::subscribeMqttTriggers() {
    if (!subscribe_) return;
    for (const auto &automation : automations_) {
        if (!automation->active) continue;
        for (const auto &trigger : automation->triggers) {
            if (!trigger->active || trigger->type != AutomationTrigger::Mqtt) continue;
            esp_err_t err = subscribe_(trigger->topic);
            if (err != ESP_OK)
                ESP_LOGW(TAG, "[%s] failed to subscribe to MQTT trigger topic '%s': %s",
                         automation->name.c_str(), trigger->topic.c_str(), esp_err_to_name(err));
        }
    }
}

void LocalAutomation::onSensorUpdate(const std::string &sensorId, const std::string &property, const AutomationValue &value) {
    if (!initialized_) return;
    std::string endpoint = hostname_ + "/" + sensorId;
    std::string key = sensorId + "/" + property;
    AutomationValue old;
    {
        std::lock_guard<std::recursive_mutex> lock(mtx_);
        auto it = sensorCache_.find(key);
        if (it != sensorCache_.end()) old = it->second;
        sensorCache_[key] = value;
    }
    handleTriggerProperty(endpoint, property, old, value, false);
}

void LocalAutomation::onMinuteTick(int hour, int minute) {
    onSecondTick(hour, minute, 0);
}

void LocalAutomation::onSecondTick(int hour, int minute, int second) {
    if (!initialized_) return;
    if (second == 0) handleTriggerTime(hour, minute);
    handleTriggerInterval(hour * 3600 + minute * 60 + second);
}

void LocalAutomation::onStartup() {
    if (!initialized_) return;
    handleTriggerProperty("", "", AutomationValue(), AutomationValue(), true);
    handleTriggerMqtt("", "", true);
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    for (auto &a : automations_) {
        if (!a->active) continue;
        for (auto &t : a->triggers) {
            if (!t->active || t->type != AutomationTrigger::Startup) continue;
            runAutomation(*a, t.get(), {});
        }
    }
}

void LocalAutomation::publishStatus() {
    if (!publish_) return;
    publish_(mqttTopic("status/" + serviceTopic()), getDatabaseJson(), true);
}

void LocalAutomation::publishEvent(const std::string &name, const std::string &event) {
    if (!publish_) return;
    cJSON *o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "automation", name.c_str());
    cJSON_AddStringToObject(o, "event", event.c_str());
    char *s = cJSON_PrintUnformatted(o);
    cJSON_Delete(o);
    if (s) {
        publish_(mqttTopic("event/" + serviceTopic()), s, false);
        cJSON_free(s);
    }
}

static std::string jstr(cJSON *o, const char *key) {
    cJSON *v = cJSON_GetObjectItem(o, key);
    return cJSON_IsString(v) ? trim(v->valuestring) : std::string();
}
static bool jbool(cJSON *o, const char *key, bool def) {
    cJSON *v = cJSON_GetObjectItem(o, key);
    return cJSON_IsBool(v) ? cJSON_IsTrue(v) : def;
}
static int jint(cJSON *o, const char *key, int def) {
    cJSON *v = cJSON_GetObjectItem(o, key);
    return cJSON_IsNumber(v) ? (int)v->valuedouble : def;
}
static bool valid_lua_script_name(const std::string &name) {
    if (name.size() < 5 || name.size() > 47 || name.compare(name.size() - 4, 4, ".lua") != 0)
        return false;
    for (size_t i = 0; i + 4 < name.size(); ++i)
        if (!(isalnum((unsigned char)name[i]) || name[i] == '_' || name[i] == '-'))
            return false;
    return true;
}

static std::string normalizeEndpoint(const std::string &hostname, const std::string &endpoint) {
    if (endpoint.rfind(hostname + "/", 0) == 0) return endpoint;
    if (endpoint.rfind("custom/", 0) == 0) return endpoint;
    if (endpoint.find('/') == std::string::npos) return hostname + "/" + endpoint;
    return endpoint;
}

std::shared_ptr<Automation> LocalAutomation::parseAutomation(cJSON *json) const {
    auto a = std::make_shared<Automation>();
    a->uuid = jstr(json, "uuid");
    a->name = jstr(json, "name");
    a->note = jstr(json, "note");
    a->active = jbool(json, "active", true);
    a->log = jbool(json, "log", false);
    a->debounce = jint(json, "debounce", 0);
    std::string mode = jstr(json, "mode");
    if (mode == "restart") a->mode = Automation::Restart;
    else if (mode == "queued") a->mode = Automation::Queued;
    else if (mode == "parallel") a->mode = Automation::Parallel;
    else a->mode = Automation::Single;

    cJSON *triggers = cJSON_GetObjectItem(json, "triggers");
    if (cJSON_IsArray(triggers)) for (cJSON *it = triggers->child; it; it = it->next) { auto t = parseTrigger(it); if (t) a->triggers.push_back(t); }
    cJSON *conditions = cJSON_GetObjectItem(json, "conditions");
    if (cJSON_IsArray(conditions)) for (cJSON *it = conditions->child; it; it = it->next) { auto c = parseCondition(it); if (c) a->conditions.push_back(c); }
    cJSON *actions = cJSON_GetObjectItem(json, "actions");
    if (cJSON_IsArray(actions)) for (cJSON *it = actions->child; it; it = it->next) { auto ac = parseAction(it); if (ac) a->actions.push_back(ac); }

    if (a->name.empty()) return nullptr;
    if (a->uuid.empty()) a->uuid = uuid_new();
    return a;
}

static AutomationStatement parseStatementObject(cJSON *json, bool action) {
    AutomationStatement s;
    for (cJSON *it = json->child; it; it = it->next) {
        if (!it->string) continue;
        if (parseStmtKind(it->string, s, action)) {
            s.hasValue = true;
            s.value = cjsonToValue(it);
            break;
        }
    }
    return s;
}

std::shared_ptr<AutomationTrigger> LocalAutomation::parseTrigger(cJSON *json) const {
    auto t = std::make_shared<AutomationTrigger>();
    std::string type = jstr(json, "type");
    if (type == "property") t->type = AutomationTrigger::Property;
    else if (type == "mqtt") t->type = AutomationTrigger::Mqtt;
    else if (type == "state") t->type = AutomationTrigger::State;
    else if (type == "time") t->type = AutomationTrigger::Time;
    else if (type == "interval") t->type = AutomationTrigger::Interval;
    else if (type == "startup") t->type = AutomationTrigger::Startup;
    else return nullptr;

    t->endpoint = jstr(json, "endpoint");
    t->topic = jstr(json, "topic");
    t->property = jstr(json, "property");
    t->stateName = jstr(json, "state");
    t->time = jstr(json, "time");
    t->interval = jint(json, "interval", 0);
    t->offset = jint(json, "offset", 0);
    t->intervalSeconds = jstr(json, "intervalUnit") == "seconds";
    t->name = jstr(json, "name");
    t->hold = jint(json, "hold", 0);
    t->force = jbool(json, "force", false);
    t->startup = jbool(json, "startup", true);
    t->active = jbool(json, "active", true);
    t->statement = parseStatementObject(json, false);
    return t;
}

std::shared_ptr<AutomationCondition> LocalAutomation::parseCondition(cJSON *json) const {
    auto c = std::make_shared<AutomationCondition>();
    std::string type = jstr(json, "type");
    if (type == "property") c->type = AutomationCondition::Property;
    else if (type == "mqtt") c->type = AutomationCondition::Mqtt;
    else if (type == "state") c->type = AutomationCondition::State;
    else if (type == "date") c->type = AutomationCondition::Date;
    else if (type == "time") c->type = AutomationCondition::Time;
    else if (type == "week") c->type = AutomationCondition::Week;
    else if (type == "pattern") c->type = AutomationCondition::Pattern;
    else if (type == "AND") c->type = AutomationCondition::AND;
    else if (type == "OR") c->type = AutomationCondition::OR;
    else if (type == "NOT") c->type = AutomationCondition::NOT;
    else return nullptr;

    c->endpoint = jstr(json, "endpoint");
    c->topic = jstr(json, "topic");
    c->property = jstr(json, "property");
    c->stateName = jstr(json, "state");
    c->date = jstr(json, "date");
    c->time = jstr(json, "time");
    c->pattern = jstr(json, "pattern");
    c->active = jbool(json, "active", true);
    cJSON *days = cJSON_GetObjectItem(json, "days");
    if (cJSON_IsArray(days)) for (cJSON *it = days->child; it; it = it->next)
        if (cJSON_IsNumber(it)) c->days.push_back((int)it->valuedouble);
    cJSON *conds = cJSON_GetObjectItem(json, "conditions");
    if (cJSON_IsArray(conds)) for (cJSON *it = conds->child; it; it = it->next) {
        auto sub = parseCondition(it);
        if (sub) c->conditions.push_back(sub);
    }
    c->statement = parseStatementObject(json, false);
    return c;
}

std::shared_ptr<AutomationAction> LocalAutomation::parseAction(cJSON *json) const {
    auto a = std::make_shared<AutomationAction>();
    std::string type = jstr(json, "type");
    if (type == "property") a->type = AutomationAction::Property;
    else if (type == "mqtt") a->type = AutomationAction::Mqtt;
    else if (type == "state") a->type = AutomationAction::State;
    else if (type == "delay") a->type = AutomationAction::Delay;
    else if (type == "lua") a->type = AutomationAction::Lua;
    else if (type == "thermostat") a->type = AutomationAction::Thermostat;
    else if (type == "pid") a->type = AutomationAction::PID;
    else return nullptr;

    a->endpoint = jstr(json, "endpoint");
    a->property = jstr(json, "property");
    a->topic = jstr(json, "topic");
    a->message = jstr(json, "message");
    a->stateName = jstr(json, "name");
    a->retain = jbool(json, "retain", false);
    a->triggerName = jstr(json, "triggerName");
    a->active = jbool(json, "active", true);

    // For actions, valid statements are value/increase/decrease (legacy equals maps to value)
    a->statement = parseStatementObject(json, true);
    if (!a->statement.hasValue && a->type != AutomationAction::Mqtt && a->type != AutomationAction::Lua) {
        // Try legacy condition-style keys and map them to value
        AutomationStatement legacy = parseStatementObject(json, false);
        if (legacy.hasValue) {
            a->statement.kind = AutomationStatement::Value;
            a->statement.value = legacy.value;
            a->statement.hasValue = true;
        }
    }

    if (a->type == AutomationAction::Mqtt) {
        // MQTT action primary payload is "message"; fallback to statement.value for legacy data
        if (a->message.empty() && a->statement.hasValue && a->statement.kind == AutomationStatement::Value)
            a->message = a->statement.value.asString();
        if (a->topic.empty()) return nullptr;
    }

    if (a->type == AutomationAction::State) {
        // State action primary value is "value"; fallback to statement.value for legacy data
        if (!a->statement.hasValue) {
            cJSON *val = cJSON_GetObjectItem(json, "value");
            if (val) {
                a->statement.kind = AutomationStatement::Value;
                a->statement.value = cjsonToValue(val);
                a->statement.hasValue = true;
            }
        }
        if (a->stateName.empty()) return nullptr;
    }

    if (a->type == AutomationAction::Property) {
        if (a->endpoint.empty() || a->property.empty()) return nullptr;
    }

    if (a->type == AutomationAction::Lua) {
        a->script = jstr(json, "script");
        if (!valid_lua_script_name(a->script)) return nullptr;
    }

    if (a->type == AutomationAction::Delay) {
        cJSON *delay = cJSON_GetObjectItem(json, "delay");
        if (cJSON_IsNumber(delay)) {
            a->statement.kind = AutomationStatement::Value;
            a->statement.value = cjsonToValue(delay);
            a->statement.hasValue = true;
        } else if (a->statement.hasValue && a->statement.kind != AutomationStatement::Value) {
            a->statement.kind = AutomationStatement::Value;
        }
    }

    if (a->type == AutomationAction::Thermostat) {
        cJSON *tr = cJSON_GetObjectItem(json, "running");
        if (cJSON_IsBool(tr) || cJSON_IsNumber(tr)) {
            a->thermostat_running_set = true;
            a->thermostat_running = cJSON_IsTrue(tr) || (cJSON_IsNumber(tr) && tr->valuedouble != 0);
        }
        cJSON *tt = cJSON_GetObjectItem(json, "target");
        if (cJSON_IsNumber(tt)) { a->thermostat_target_set = true; a->thermostat_target = tt->valuedouble; }
        cJSON *th = cJSON_GetObjectItem(json, "hysteresis");
        if (cJSON_IsNumber(th)) { a->thermostat_hysteresis_set = true; a->thermostat_hysteresis = th->valuedouble; }
        cJSON *tc = cJSON_GetObjectItem(json, "curve");
        if (cJSON_IsNumber(tc)) { a->thermostat_curve_set = true; a->thermostat_curve = tc->valuedouble; }
        cJSON *tf = cJSON_GetObjectItem(json, "factor");
        if (cJSON_IsNumber(tf)) { a->thermostat_factor_set = true; a->thermostat_factor = tf->valuedouble; }
        if (a->endpoint.empty() ||
            (!a->thermostat_running_set && !a->thermostat_target_set && !a->thermostat_hysteresis_set &&
             !a->thermostat_curve_set && !a->thermostat_factor_set))
            return nullptr;
    }

    if (a->type == AutomationAction::PID) {
        cJSON *tr = cJSON_GetObjectItem(json, "running");
        if (cJSON_IsBool(tr) || cJSON_IsNumber(tr)) {
            a->pid_running_set = true;
            a->pid_running = cJSON_IsTrue(tr) || (cJSON_IsNumber(tr) && tr->valuedouble != 0);
        }
        cJSON *tp;
        if ((tp = cJSON_GetObjectItem(json, "setpoint")) && cJSON_IsNumber(tp)) {
            a->pid_setpoint_set = true; a->pid_setpoint = tp->valuedouble;
        }
        if ((tp = cJSON_GetObjectItem(json, "kp")) && cJSON_IsNumber(tp)) {
            a->pid_kp_set = true; a->pid_kp = tp->valuedouble;
        }
        if ((tp = cJSON_GetObjectItem(json, "ki")) && cJSON_IsNumber(tp)) {
            a->pid_ki_set = true; a->pid_ki = tp->valuedouble;
        }
        if ((tp = cJSON_GetObjectItem(json, "kd")) && cJSON_IsNumber(tp)) {
            a->pid_kd_set = true; a->pid_kd = tp->valuedouble;
        }
        if ((tp = cJSON_GetObjectItem(json, "tuner")) && (cJSON_IsBool(tp) || cJSON_IsNumber(tp))) {
            a->pid_tuner_set = true;
            a->pid_tuner = cJSON_IsTrue(tp) || (cJSON_IsNumber(tp) && tp->valuedouble != 0);
        }
        if ((tp = cJSON_GetObjectItem(json, "tuner_type"))) {
            if (cJSON_IsNumber(tp)) { a->pid_tuner_type_set = true; a->pid_tuner_type = (int)tp->valuedouble; }
            else if (cJSON_IsString(tp) && tp->valuestring[0]) {
                a->pid_tuner_type_set = true; a->pid_tuner_type = atoi(tp->valuestring);
            }
        }
        if (a->endpoint.empty() ||
            (!a->pid_running_set && !a->pid_setpoint_set && !a->pid_kp_set &&
             !a->pid_ki_set && !a->pid_kd_set && !a->pid_tuner_set && !a->pid_tuner_type_set))
            return nullptr;
    }
    return a;
}

cJSON *LocalAutomation::serializeAutomation(const Automation &a) const {
    cJSON *o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "mode", a.mode == Automation::Restart ? "restart" :
        a.mode == Automation::Queued ? "queued" :
        a.mode == Automation::Parallel ? "parallel" : "single");
    cJSON_AddStringToObject(o, "uuid", a.uuid.c_str());
    cJSON_AddStringToObject(o, "name", a.name.c_str());
    if (!a.note.empty()) cJSON_AddStringToObject(o, "note", a.note.c_str());
    cJSON_AddBoolToObject(o, "active", a.active);
    cJSON_AddBoolToObject(o, "log", a.log);
    if (a.debounce) cJSON_AddNumberToObject(o, "debounce", a.debounce);
    if (a.lastTriggeredUs) cJSON_AddNumberToObject(o, "lastTriggered", (double)(a.lastTriggeredUs / 1000000));

    cJSON *triggers = cJSON_CreateArray();
    for (auto &t : a.triggers) cJSON_AddItemToArray(triggers, serializeTrigger(*t));
    cJSON_AddItemToObject(o, "triggers", triggers);

    cJSON *conditions = cJSON_CreateArray();
    for (auto &c : a.conditions) cJSON_AddItemToArray(conditions, serializeCondition(*c));
    if (cJSON_GetArraySize(conditions)) cJSON_AddItemToObject(o, "conditions", conditions);
    else cJSON_Delete(conditions);

    cJSON *actions = cJSON_CreateArray();
    for (auto &ac : a.actions) cJSON_AddItemToArray(actions, serializeAction(*ac));
    cJSON_AddItemToObject(o, "actions", actions);
    return o;
}

cJSON *LocalAutomation::serializeTrigger(const AutomationTrigger &t) const {
    cJSON *o = cJSON_CreateObject();
    const char *type = t.type == AutomationTrigger::Property ? "property" :
        t.type == AutomationTrigger::Mqtt ? "mqtt" :
        t.type == AutomationTrigger::State ? "state" :
        t.type == AutomationTrigger::Time ? "time" :
        t.type == AutomationTrigger::Interval ? "interval" : "startup";
    cJSON_AddStringToObject(o, "type", type);
    cJSON_AddBoolToObject(o, "active", t.active);
    if (!t.endpoint.empty()) cJSON_AddStringToObject(o, "endpoint", t.endpoint.c_str());
    if (!t.topic.empty()) cJSON_AddStringToObject(o, "topic", t.topic.c_str());
    if (!t.property.empty()) cJSON_AddStringToObject(o, "property", t.property.c_str());
    if (!t.stateName.empty()) cJSON_AddStringToObject(o, "state", t.stateName.c_str());
    if (!t.time.empty()) cJSON_AddStringToObject(o, "time", t.time.c_str());
    if (t.interval) cJSON_AddNumberToObject(o, "interval", t.interval);
    if (t.intervalSeconds) cJSON_AddStringToObject(o, "intervalUnit", "seconds");
    if (t.offset) cJSON_AddNumberToObject(o, "offset", t.offset);
    if (!t.name.empty()) cJSON_AddStringToObject(o, "name", t.name.c_str());
    if (t.hold) cJSON_AddNumberToObject(o, "hold", t.hold);
    if (t.force) cJSON_AddBoolToObject(o, "force", true);
    if ((t.type == AutomationTrigger::Property || t.type == AutomationTrigger::Mqtt) && !t.startup)
        cJSON_AddBoolToObject(o, "startup", false);
    if (t.statement.hasValue)
        cJSON_AddItemToObject(o, stmtKey(t.statement.kind).c_str(), valueToCjson(t.statement.value));
    return o;
}

cJSON *LocalAutomation::serializeCondition(const AutomationCondition &c) const {
    cJSON *o = cJSON_CreateObject();
    const char *type = c.type == AutomationCondition::Property ? "property" :
        c.type == AutomationCondition::Mqtt ? "mqtt" :
        c.type == AutomationCondition::State ? "state" :
        c.type == AutomationCondition::Date ? "date" :
        c.type == AutomationCondition::Time ? "time" :
        c.type == AutomationCondition::Week ? "week" :
        c.type == AutomationCondition::Pattern ? "pattern" :
        c.type == AutomationCondition::AND ? "AND" :
        c.type == AutomationCondition::OR ? "OR" : "NOT";
    cJSON_AddStringToObject(o, "type", type);
    if (c.type != AutomationCondition::AND && c.type != AutomationCondition::OR && c.type != AutomationCondition::NOT)
        cJSON_AddBoolToObject(o, "active", c.active);
    if (!c.endpoint.empty()) cJSON_AddStringToObject(o, "endpoint", c.endpoint.c_str());
    if (!c.topic.empty()) cJSON_AddStringToObject(o, "topic", c.topic.c_str());
    if (!c.property.empty()) cJSON_AddStringToObject(o, "property", c.property.c_str());
    if (!c.stateName.empty()) cJSON_AddStringToObject(o, "state", c.stateName.c_str());
    if (!c.date.empty()) cJSON_AddStringToObject(o, "date", c.date.c_str());
    if (!c.time.empty()) cJSON_AddStringToObject(o, "time", c.time.c_str());
    if (!c.pattern.empty()) cJSON_AddStringToObject(o, "pattern", c.pattern.c_str());
    if (!c.days.empty()) {
        cJSON *arr = cJSON_CreateArray();
        for (int d : c.days) cJSON_AddItemToArray(arr, cJSON_CreateNumber(d));
        cJSON_AddItemToObject(o, "days", arr);
    }
    if (c.statement.hasValue)
        cJSON_AddItemToObject(o, stmtKey(c.statement.kind).c_str(), valueToCjson(c.statement.value));
    if (!c.conditions.empty()) {
        cJSON *arr = cJSON_CreateArray();
        for (auto &sub : c.conditions) cJSON_AddItemToArray(arr, serializeCondition(*sub));
        cJSON_AddItemToObject(o, "conditions", arr);
    }
    return o;
}

cJSON *LocalAutomation::serializeAction(const AutomationAction &a) const {
    cJSON *o = cJSON_CreateObject();
    const char *type = a.type == AutomationAction::Property ? "property" :
        a.type == AutomationAction::Mqtt ? "mqtt" :
        a.type == AutomationAction::State ? "state" :
        a.type == AutomationAction::Delay ? "delay" :
        a.type == AutomationAction::Thermostat ? "thermostat" :
        a.type == AutomationAction::PID ? "pid" : "lua";
    cJSON_AddStringToObject(o, "type", type);
    cJSON_AddStringToObject(o, "uuid", uuid_new().c_str());
    cJSON_AddBoolToObject(o, "active", a.active);
    if (!a.endpoint.empty()) cJSON_AddStringToObject(o, "endpoint", a.endpoint.c_str());
    if (!a.property.empty()) cJSON_AddStringToObject(o, "property", a.property.c_str());
    if (!a.topic.empty()) cJSON_AddStringToObject(o, "topic", a.topic.c_str());
    if (!a.message.empty()) cJSON_AddStringToObject(o, "message", a.message.c_str());
    if (!a.stateName.empty()) cJSON_AddStringToObject(o, "name", a.stateName.c_str());
    if (a.type == AutomationAction::Lua && !a.script.empty())
        cJSON_AddStringToObject(o, "script", a.script.c_str());
    if (a.retain) cJSON_AddBoolToObject(o, "retain", true);
    if (!a.triggerName.empty()) cJSON_AddStringToObject(o, "triggerName", a.triggerName.c_str());
    if (a.type == AutomationAction::State && a.statement.hasValue) {
        cJSON_AddItemToObject(o, "value", valueToCjson(a.statement.value));
    } else if (a.statement.hasValue) {
        const std::string key = a.type == AutomationAction::Delay ? "delay" : stmtKey(a.statement.kind);
        cJSON_AddItemToObject(o, key.c_str(), valueToCjson(a.statement.value));
    }
    if (a.type == AutomationAction::Thermostat) {
        if (a.thermostat_running_set) cJSON_AddBoolToObject(o, "running", a.thermostat_running);
        if (a.thermostat_target_set) cJSON_AddNumberToObject(o, "target", a.thermostat_target);
        if (a.thermostat_hysteresis_set) cJSON_AddNumberToObject(o, "hysteresis", a.thermostat_hysteresis);
        if (a.thermostat_curve_set) cJSON_AddNumberToObject(o, "curve", a.thermostat_curve);
        if (a.thermostat_factor_set) cJSON_AddNumberToObject(o, "factor", a.thermostat_factor);
    }
    if (a.type == AutomationAction::PID) {
        if (a.pid_running_set) cJSON_AddBoolToObject(o, "running", a.pid_running);
        if (a.pid_setpoint_set) cJSON_AddNumberToObject(o, "setpoint", a.pid_setpoint);
        if (a.pid_kp_set) cJSON_AddNumberToObject(o, "kp", a.pid_kp);
        if (a.pid_ki_set) cJSON_AddNumberToObject(o, "ki", a.pid_ki);
        if (a.pid_kd_set) cJSON_AddNumberToObject(o, "kd", a.pid_kd);
        if (a.pid_tuner_set) cJSON_AddBoolToObject(o, "tuner", a.pid_tuner);
        if (a.pid_tuner_type_set) cJSON_AddNumberToObject(o, "tuner_type", a.pid_tuner_type);
    }
    return o;
}

static AutomationValue getProperty(const std::string &json, const std::string &property);

AutomationValue LocalAutomation::parsePattern(const std::string &str,
                                               const std::map<std::string, AutomationValue> &meta) const {
    if (str.find("{{") == std::string::npos && str.find("[[") == std::string::npos)
        return str.empty() ? AutomationValue() : AutomationValue(str);

    std::string out = str;
    size_t pos = 0;
    while ((pos = out.find("{{", pos)) != std::string::npos) {
        size_t end = out.find("}}", pos);
        if (end == std::string::npos) break;
        std::string pat = trim(out.substr(pos + 2, end - pos - 2));
        size_t p1 = pat.find('|');
        std::string key = p1 == std::string::npos ? pat : trim(pat.substr(0, p1));
        std::string rest = p1 == std::string::npos ? "" : trim(pat.substr(p1 + 1));
        std::string value;

        if (key == "state") {
            auto it = states_.find(rest);
            value = it != states_.end() ? it->second.asString() : "";
        } else if (key == "mqtt") {
            size_t p2 = rest.find('|');
            std::string topic = trim(p2 == std::string::npos ? rest : rest.substr(0, p2));
            std::string prop = p2 == std::string::npos ? "" : trim(rest.substr(p2 + 1));
            auto it = mqttCache_.find(topic);
            value = it != mqttCache_.end() ? getProperty(it->second, prop).asString() : "";
        } else if (key == "triggerName") {
            auto it = meta.find("triggerName");
            value = it != meta.end() ? it->second.asString() : "";
        } else if (key == "triggerEndpoint") {
            auto it = meta.find("triggerEndpoint");
            value = it != meta.end() ? it->second.asString() : "";
        } else if (key == "triggerProperty") {
            auto it = meta.find("triggerProperty");
            value = it != meta.end() ? it->second.asString() : "";
        } else if (p1 != std::string::npos && !rest.empty()) {
            auto it = sensorCache_.find(key + "/" + rest);
            if (it != sensorCache_.end()) value = it->second.asString();
            else ESP_LOGW(TAG, "sensor pattern value unavailable: %s/%s", key.c_str(), rest.c_str());
        }
        out.replace(pos, end - pos + 2, value);
        pos += value.size();
    }

    pos = 0;
    while ((pos = out.find("[[", pos)) != std::string::npos) {
        size_t end = out.find("]]", pos);
        if (end == std::string::npos) break;
        std::string expr = trim(out.substr(pos + 2, end - pos - 2));
        double result = 0;
        size_t opPos = expr.find_first_of("+-*/");
        if (opPos != std::string::npos && opPos > 0) {
            double a = strtod(expr.substr(0, opPos).c_str(), nullptr);
            double b = strtod(expr.substr(opPos + 1).c_str(), nullptr);
            char op = expr[opPos];
            if (op == '+') result = a + b;
            else if (op == '-') result = a - b;
            else if (op == '*') result = a * b;
            else if (op == '/') result = b != 0 ? a / b : 0;
        } else {
            result = strtod(expr.c_str(), nullptr);
        }
        char buf[64]; snprintf(buf, sizeof(buf), "%g", result);
        out.replace(pos, end - pos + 2, buf);
        pos += strlen(buf);
    }
    return AutomationValue(out);
}


// ---- evaluation ----

bool LocalAutomation::evalStatement(const AutomationValue &value, const AutomationStatement &stmt,
                                      const AutomationValue &oldValue) const {
    if (!stmt.hasValue) return false;
    AutomationValue match = stmt.value;
    if (value.type == AutomationValue::Bool && match.type == AutomationValue::String)
        match = AutomationValue(strToBool(match.s));

    switch (stmt.kind) {
        case AutomationStatement::Equals:
            return (oldValue.isNull() || oldValue != match || value != match) && value == match;
        case AutomationStatement::Differs:
            return (oldValue.isNull() || oldValue == match || value == match) && value != match;
        case AutomationStatement::Above:
            return value.asNumber() >= match.asNumber();
        case AutomationStatement::Below:
            return value.asNumber() <= match.asNumber();
        case AutomationStatement::Between: {
            if (match.type != AutomationValue::String) return false;
            double mn, mx;
            if (sscanf(match.s.c_str(), "%lf,%lf", &mn, &mx) != 2) return false;
            double v = value.asNumber();
            return v >= std::min(mn, mx) && v <= std::max(mn, mx);
        }
        case AutomationStatement::Outside: {
            if (match.type != AutomationValue::String) return false;
            double mn, mx;
            if (sscanf(match.s.c_str(), "%lf,%lf", &mn, &mx) != 2) return false;
            double v = value.asNumber();
            return v < std::min(mn, mx) || v > std::max(mn, mx);
        }
        case AutomationStatement::Changes: {
            double change = match.asNumber();
            return value != oldValue && (value.asNumber() <= oldValue.asNumber() - change ||
                value.asNumber() >= oldValue.asNumber() + change);
        }
        case AutomationStatement::Updates:
            return value != oldValue;
        case AutomationStatement::Value:
            return true;
        case AutomationStatement::Increase:
        case AutomationStatement::Decrease:
            return true;
    }
    return false;
}

static AutomationValue getProperty(const std::string &json, const std::string &property) {
    if (property.empty()) return AutomationValue(json);
    cJSON *root = cJSON_Parse(json.c_str());
    if (!root) return AutomationValue(json);
    cJSON *v = root;
    size_t start = 0;
    while (v && start < property.size()) {
        size_t end = property.find('.', start);
        std::string key = property.substr(start, end == std::string::npos
            ? std::string::npos : end - start);
        v = key.empty() ? nullptr : cJSON_GetObjectItem(v, key.c_str());
        if (end == std::string::npos) break;
        start = end + 1;
    }
    AutomationValue out = cjsonToValue(v);
    cJSON_Delete(root);
    return out;
}

bool LocalAutomation::evalCondition(const AutomationCondition &cond) const {
    if (!cond.active) return false;
    switch (cond.type) {
        case AutomationCondition::Property: {
            if (cond.endpoint.empty() || cond.property.empty()) return false;
            std::string full = normalizeEndpoint(hostname_, cond.endpoint);
            std::string sid;
            if (full.rfind(hostname_ + "/", 0) == 0)
                sid = full.substr(hostname_.size() + 1);
            else if (full.rfind("sensorhub/", 0) == 0)
                sid = full.substr(10);
            else return false;
            auto it = sensorCache_.find(sid + "/" + cond.property);
            if (it == sensorCache_.end()) return false;
            return evalStatement(it->second, cond.statement);
        }
        case AutomationCondition::Pattern: {
            // Pattern condition: value is result of parsePattern(pattern), compared to statement
            AutomationValue value = parsePattern(cond.pattern.empty() ? cond.statement.value.asString() : cond.pattern, {});
            return evalStatement(value, cond.statement);
        }
        case AutomationCondition::Mqtt: {
            auto it = mqttCache_.find(cond.topic);
            if (it == mqttCache_.end()) return false;
            return evalStatement(getProperty(it->second, cond.property), cond.statement);
        }
        case AutomationCondition::State: {
            auto it = states_.find(cond.stateName);
            if (it == states_.end()) return false;
            return evalStatement(it->second, cond.statement);
        }
        case AutomationCondition::Date:
        case AutomationCondition::Time:
        case AutomationCondition::Week:
            return true; // evaluated inline in evalConditions
        case AutomationCondition::AND:
        case AutomationCondition::OR:
        case AutomationCondition::NOT:
            return evalConditions(cond.conditions, cond.type);
    }
    return false;
}

static bool parseClockMinutes(const std::string &value, int &minutes) {
    int hour = 0, minute = 0;
    char extra = 0;
    if (sscanf(value.c_str(), "%d:%d%c", &hour, &minute, &extra) != 2 ||
        hour < 0 || hour > 23 || minute < 0 || minute > 59)
        return false;
    minutes = hour * 60 + minute;
    return true;
}

bool LocalAutomation::evalConditions(const std::vector<std::shared_ptr<AutomationCondition>> &list,
                                      AutomationCondition::Type type) const {
    if (list.empty()) return true;

    time_t now = time(nullptr);
    struct tm tmv;
    localtime_r(&now, &tmv);

    int count = 0, total = 0;
    for (auto &c : list) {
        if (!c->active) continue;
        bool ok = false;
        if (c->type == AutomationCondition::Date) {
            if (c->statement.kind == AutomationStatement::Between ||
                c->statement.kind == AutomationStatement::Outside) {
                int first = 0, last = 0;
                const std::string bounds = c->statement.value.asString();
                if (sscanf(bounds.c_str(), "%d,%d", &first, &last) == 2 &&
                    first >= 1 && first <= 31 && last >= 1 && last <= 31) {
                    const int lower = std::min(first, last), upper = std::max(first, last);
                    const bool inRange = tmv.tm_mday >= lower && tmv.tm_mday <= upper;
                    ok = c->statement.kind == AutomationStatement::Between ? inRange : !inRange;
                }
            } else {
                char buf[16];
                snprintf(buf, sizeof(buf), "%02d.%02d", tmv.tm_mday, tmv.tm_mon + 1);
                const std::string expected = c->statement.value.asString();
                char *end = nullptr;
                long day = std::strtol(expected.c_str(), &end, 10);
                if (!expected.empty() && expected.find('.') == std::string::npos &&
                    end && *end == '\0' && day >= 1 && day <= 31) {
                    AutomationStatement statement = c->statement;
                    statement.value = AutomationValue(static_cast<int>(day));
                    ok = evalStatement(AutomationValue(tmv.tm_mday), statement);
                } else {
                    ok = evalStatement(AutomationValue(buf), c->statement);
                }
            }
        } else if (c->type == AutomationCondition::Time) {
            if (c->statement.kind == AutomationStatement::Between ||
                c->statement.kind == AutomationStatement::Outside) {
                const std::string bounds = c->statement.value.asString();
                const size_t comma = bounds.find(',');
                int firstMinutes = 0, lastMinutes = 0;
                if (comma != std::string::npos &&
                    parseClockMinutes(bounds.substr(0, comma), firstMinutes) &&
                    parseClockMinutes(bounds.substr(comma + 1), lastMinutes)) {
                    const int lower = std::min(firstMinutes, lastMinutes);
                    const int upper = std::max(firstMinutes, lastMinutes);
                    const int nowMinutes = tmv.tm_hour * 60 + tmv.tm_min;
                    const bool inRange = nowMinutes >= lower && nowMinutes <= upper;
                    ok = c->statement.kind == AutomationStatement::Between ? inRange : !inRange;
                }
            } else {
                char buf[8];
                snprintf(buf, sizeof(buf), "%02d:%02d", tmv.tm_hour, tmv.tm_min);
                ok = evalStatement(AutomationValue(buf), c->statement);
            }
        } else if (c->type == AutomationCondition::Week) {
            ok = std::find(c->days.begin(), c->days.end(), tmv.tm_wday ? tmv.tm_wday : 7) != c->days.end();
        } else {
            ok = evalCondition(*c);
        }
        if (ok) count++;
        total++;
    }
    if (!total) return true;
    switch (type) {
        case AutomationCondition::AND: return count == total;
        case AutomationCondition::OR: return count != 0;
        case AutomationCondition::NOT: return count == 0;
        default: return count == total;
    }
}

// ---- trigger dispatch ----

void LocalAutomation::handleTriggerProperty(const std::string &endpoint, const std::string &property,
                                              const AutomationValue &oldValue, const AutomationValue &newValue,
                                              bool startup) {
    if (!initialized_) return;
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    int64_t now = esp_timer_get_time();
    for (auto &a : automations_) {
        if (!a->active) continue;
        for (auto &t : a->triggers) {
            if (!t->active || t->type != AutomationTrigger::Property) continue;
            if (startup && !t->startup) continue;
            std::string tEndpoint = normalizeEndpoint(hostname_, t->endpoint);
            if (tEndpoint != endpoint) continue;
            if (!property.empty() && t->property != property) continue;

            bool match = evalStatement(newValue, t->statement, oldValue);
            if (!match) {
                if (t->hold) {
                    t->pending = false;
                    t->holdStartUs = 0;
                }
                continue;
            }
            if (t->hold) {
                if (!t->pending) {
                    t->pending = true;
                    t->holdStartUs = now;
                }
                continue;
            }
            std::map<std::string, AutomationValue> meta = {
                {"triggerEndpoint", AutomationValue(endpoint)},
                {"triggerProperty", AutomationValue(property)},
            };
            runAutomation(*a, t.get(), meta);
        }
    }
}

void LocalAutomation::handleTriggerMqtt(const std::string &topic, const std::string &payload, bool startup,
                                        const std::string &oldPayload) {
    if (!initialized_) return;
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    int64_t now = esp_timer_get_time();
    for (auto &a : automations_) {
        if (!a->active) continue;
        for (auto &t : a->triggers) {
            if (!t->active || t->type != AutomationTrigger::Mqtt) continue;
            if (startup && !t->startup) continue;
            if (t->topic != topic) continue;
            AutomationValue newValue = getProperty(payload, t->property);
            AutomationValue oldValue = startup ? AutomationValue() : getProperty(oldPayload, t->property);
            bool match = evalStatement(newValue, t->statement, oldValue);
            if (!match) {
                if (t->hold) {
                    t->pending = false;
                    t->holdStartUs = 0;
                }
                continue;
            }
            if (t->hold) {
                if (!t->pending) {
                    t->pending = true;
                    t->holdStartUs = now;
                }
                continue;
            }
            std::map<std::string, AutomationValue> meta = {
                {"triggerTopic", AutomationValue(topic)},
                {"triggerMessage", AutomationValue(payload)},
            };
            runAutomation(*a, t.get(), meta);
        }
    }
}

void LocalAutomation::handleTriggerState(const std::string &name, const AutomationValue &value) {
    if (!initialized_) return;
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    int64_t now = esp_timer_get_time();
    for (auto &a : automations_) {
        if (!a->active) continue;
        for (auto &t : a->triggers) {
            if (!t->active || t->type != AutomationTrigger::State) continue;
            if (t->stateName != name) continue;
            AutomationValue oldValue = t->lastValue;
            t->lastValue = value;
            bool match = evalStatement(value, t->statement, oldValue);
            if (!match) {
                if (t->hold) {
                    t->pending = false;
                    t->holdStartUs = 0;
                }
                continue;
            }
            if (t->hold) {
                if (!t->pending) {
                    t->pending = true;
                    t->holdStartUs = now;
                }
                continue;
            }
            std::map<std::string, AutomationValue> meta;
            runAutomation(*a, t.get(), meta);
        }
    }
}

void LocalAutomation::handleTriggerTime(int hour, int minute) {
    if (!initialized_) return;
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    char buf[8];
    snprintf(buf, sizeof(buf), "%02d:%02d", hour, minute);
    AutomationValue nowValue(buf);
    for (auto &a : automations_) {
        if (!a->active) continue;
        for (auto &t : a->triggers) {
            if (!t->active || t->type != AutomationTrigger::Time) continue;
            if (!evalStatement(nowValue, t->statement)) continue;
            std::map<std::string, AutomationValue> meta;
            runAutomation(*a, t.get(), meta);
        }
    }
}

void LocalAutomation::handleTriggerInterval(int secondsSinceMidnight) {
    if (!initialized_) return;
    std::lock_guard<std::recursive_mutex> lock(mtx_);
    for (auto &a : automations_) {
        if (!a->active) continue;
        for (auto &t : a->triggers) {
            if (!t->active || t->type != AutomationTrigger::Interval) continue;
            if (!t->interval) continue;
            if (!t->intervalSeconds && secondsSinceMidnight % 60 != 0) continue;
            int v = t->intervalSeconds
                ? secondsSinceMidnight - t->offset * 60
                : secondsSinceMidnight / 60 - t->offset;
            if (v < 0 || v % t->interval != 0) continue;
            std::map<std::string, AutomationValue> meta;
            runAutomation(*a, t.get(), meta);
        }
    }
}

// ---- action runner ----

void LocalAutomation::runAutomation(const Automation &a, const AutomationTrigger *trigger,
                                    const std::map<std::string, AutomationValue> &meta) {
    if (!a.active) return;
    int64_t now = esp_timer_get_time();
    if (a.debounce > 0 && a.lastTriggeredUs > 0 &&
        (a.lastTriggeredUs + (int64_t)a.debounce * 1000000) > now) {
        if (a.log) ESP_LOGI(TAG, "[%s] debounced", a.name.c_str());
        return;
    }

    std::map<std::string, AutomationValue> m = meta;
    if (trigger) {
        if (!trigger->name.empty()) m["triggerName"] = AutomationValue(trigger->name);
        else {
            int idx = 1;
            for (const auto &tp : a.triggers) {
                if (tp.get() == trigger) break;
                ++idx;
            }
            m["triggerName"] = AutomationValue("[" + std::to_string(idx) + "]");
        }
    }

    if (!evalConditions(a.conditions, AutomationCondition::AND)) {
        if (a.log) ESP_LOGI(TAG, "[%s] conditions mismatch", a.name.c_str());
        return;
    }

    const_cast<Automation&>(a).lastTriggeredUs = now;
    save();

    if (a.log) ESP_LOGI(TAG, "[%s] triggered", a.name.c_str());
    runActions(a.actions, m, trigger ? trigger->name : "");
    publishEvent(a.name, "triggered");
}

void LocalAutomation::runActions(const std::vector<std::shared_ptr<AutomationAction>> &actions,
                                 const std::map<std::string, AutomationValue> &meta,
                                 const std::string &triggerName) {
    for (auto &a : actions) {
        if (!a->active) continue;
        if (a->triggerName != triggerName) continue;

        switch (a->type) {
            case AutomationAction::Property: {
                std::string endpoint = parsePattern(a->endpoint, meta).asString();
                std::string prop = parsePattern(a->property, meta).asString();
                AutomationValue val = parsePattern(a->statement.value.asString(), meta);
                std::string sid;
                if (endpoint.rfind(hostname_ + "/", 0) == 0)
                    sid = endpoint.substr(hostname_.size() + 1);
                else if (endpoint.rfind("sensorhub/", 0) == 0)
                    sid = endpoint.substr(10);
                else
                    sid = endpoint; // allow bare sensorId as well
                if (prop == "target" || prop == "hysteresis") {
                    if (a->statement.kind != AutomationStatement::Value) {
                        ESP_LOGW(TAG, "thermostat action: %s for %s requires a value",
                                 prop.c_str(), sid.c_str());
                        break;
                    }
                    double numeric_value;
                    if (!parseFiniteNumber(val, numeric_value) ||
                        (prop == "hysteresis" && numeric_value < 0.0) ||
                        !std::isfinite(static_cast<float>(numeric_value))) {
                        ESP_LOGW(TAG, "thermostat action: invalid %s value for %s",
                                 prop.c_str(), sid.c_str());
                        break;
                    }
                    const float value = static_cast<float>(numeric_value);
                    const bool target_set = prop == "target";
                    const bool hysteresis_set = prop == "hysteresis";
                    const bool curve_set = prop == "curve";
                    const bool factor_set = prop == "factor";
                    if (!thermostat_ ||
                        !thermostat_(sid, false, false, target_set, value,
                                     hysteresis_set, value,
                                     curve_set, value,
                                     factor_set, value,
                                     false, false,
                                     false, 0.0f,
                                     false, 0.0f,
                                     false, 0.0f,
                                     false, 0.0f,
                                     false, false,
                                     false, 0)) {
                        ESP_LOGW(TAG, "thermostat action: failed to set %s for %s",
                                 prop.c_str(), sid.c_str());
                        break;
                    }
                    val = AutomationValue(numeric_value);
                } else {
                    if (a->statement.kind == AutomationStatement::Increase ||
                        a->statement.kind == AutomationStatement::Decrease) {
                        AutomationValue old = getSensor_(sid);
                        double v = a->statement.kind == AutomationStatement::Increase
                            ? old.asNumber() + val.asNumber()
                            : old.asNumber() - val.asNumber();
                        val = AutomationValue(v);
                    }
                    if (!control_ || !control_(sid, prop, val)) {
                        ESP_LOGW(TAG, "property action failed to set %s/%s",
                                 sid.c_str(), prop.c_str());
                        break;
                    }
                }
                if (publish_) {
                    cJSON *o = cJSON_CreateObject();
                    cJSON_AddItemToObject(o, prop.c_str(), valueToCjson(val));
                    char *s = cJSON_PrintUnformatted(o);
                    cJSON_Delete(o);
                    if (s) {
                        std::string topic = homedTdTopic(topicPrefix_, endpoint);
                        publish_(topic, s, false);
                        cJSON_free(s);
                    }
                }
                break;
            }
            case AutomationAction::Mqtt: {
                std::string topic = parsePattern(a->topic, meta).asString();
                std::string msg = parsePattern(a->message, meta).asString();
                if (publish_) publish_(topic, msg, a->retain);
                break;
            }
            case AutomationAction::State: {
                std::string name = parsePattern(a->stateName, meta).asString();
                AutomationValue val = parsePattern(a->statement.value.asString(), meta);
                if (val.isNull()) removeState(name);
                else updateState(name, val);
                break;
            }
            case AutomationAction::Delay: {
                int sec = (int)parsePattern(a->statement.value.asString(), meta).asNumber();
                if (sec > 0) vTaskDelay(pdMS_TO_TICKS(sec * 1000));
                break;
            }
            case AutomationAction::Lua: {
                LuaTestResult result;
                lua_runtime_test_script(a->script, result);
                if (!result.ran || !result.ok)
                    ESP_LOGE(TAG, "Lua action '%s' failed: %s", a->script.c_str(),
                             result.error.empty() ? "script did not run" : result.error.c_str());
                else
                    ESP_LOGI(TAG, "Lua action executed: %s", a->script.c_str());
                break;
            }
            case AutomationAction::Thermostat: {
                std::string endpoint = parsePattern(a->endpoint, meta).asString();
                if (thermostat_)
                    thermostat_(endpoint,
                                a->thermostat_running_set, a->thermostat_running,
                                a->thermostat_target_set, (float)a->thermostat_target,
                                a->thermostat_hysteresis_set, (float)a->thermostat_hysteresis,
                                a->thermostat_curve_set, (float)a->thermostat_curve,
                                a->thermostat_factor_set, (float)a->thermostat_factor,
                                false, false,
                                false, 0.0f,
                                false, 0.0f,
                                false, 0.0f,
                                false, 0.0f,
                                false, false,
                                false, 0);
                break;
            }
            case AutomationAction::PID: {
                std::string endpoint = parsePattern(a->endpoint, meta).asString();
                if (thermostat_)
                    thermostat_(endpoint,
                                false, false,
                                false, 0.0f,
                                false, 0.0f,
                                false, 0.0f,
                                false, 0.0f,
                                a->pid_running_set, a->pid_running,
                                a->pid_setpoint_set, (float)a->pid_setpoint,
                                a->pid_kp_set, (float)a->pid_kp,
                                a->pid_ki_set, (float)a->pid_ki,
                                a->pid_kd_set, (float)a->pid_kd,
                                a->pid_tuner_set, a->pid_tuner,
                                a->pid_tuner_type_set, a->pid_tuner_type);
                break;
            }
        }
    }
}
