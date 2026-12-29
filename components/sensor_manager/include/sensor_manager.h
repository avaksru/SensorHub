#ifndef SENSOR_MANAGER_H
#define SENSOR_MANAGER_H

#include "app_config.h"
#include "sensor_abstraction.h"
#include "sensor_data_source.h"
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

using SensorPollCallback = void (*)(const std::map<std::string, SensorDataMap> &polled);
bool sensor_manager_validate_opentherm(const SensorSystemConfig &cfg, std::string &error);

class SensorManager : public ISensorDataSource {
public:
    struct DiscoverySnapshot {
        std::vector<SensorConfig> configs;
        std::map<std::string, SensorDataMap> readings;
        std::map<std::string, SensorTextDataMap> text_readings;
    };
    bool discoverySnapshot(DiscoverySnapshot &out) const noexcept;
    bool init(const SensorSystemConfig &cfg);
    bool reload(const SensorSystemConfig &cfg);
    bool applySingleSensorDelta(const SensorSystemConfig &cfg, const std::string &id, bool added);
    ~SensorManager();

    /* Принудительный опрос всех датчиков немедленно (интервалы игнорируются).
       Свежие показания попадают в кэш latestReadings() и возвращаются в out. */
    bool readAll(std::map<std::string, SensorDataMap> &out) const;

    /* Опрос датчиков по их расписанию: опрашиваются только те, у кого истёк
       poll_interval_ms («Период опроса» в UI). Каждый фактический замер
       логируется: id, пауза от прошлого замера, настроенный период и значения. */
    bool pollDue(std::map<std::string, SensorDataMap> &out) const;

    /* Управление актюаторами (элементы типа PIN): value 1 = вкл, 0 = выкл.
       Возвращает false, если элемент не найден или не управляемый. */
    bool setControl(const std::string &id, int value);
    bool setRgbControl(const std::string &id, bool powerSet, bool power,
                       bool brightnessSet, float brightness,
                       bool colorSet, uint8_t red, uint8_t green, uint8_t blue);
    bool openThermRequest(const std::string &sensor_id, unsigned int type,
                          unsigned int id, unsigned int data, uint32_t &ticket,
                          std::string &error) override;
    bool openThermStatus(const std::string &sensor_id, unsigned int bit, bool value,
                         uint32_t &ticket, std::string &error);
    bool setOpenThermParameter(const std::string &sensor_id, const std::string &attribute,
                               double value, double &actual, std::string &error);
    bool openThermResult(const std::string &sensor_id, uint32_t ticket,
                         RawCommandResult &result, bool consume) override;
    bool openThermClearResults(const std::string &sensor_id, size_t &count);

    /* Изменить runtime-параметры виртуального термостата: загружает текущее
       состояние, применяет только переданные поля (set-флаги), сохраняет JSON
       в virtual_state и обновляет кэш телеметрии. */
    bool setThermostatRuntime(const std::string &id,
                              bool running_set, bool running,
                              bool target_set, float target,
                              bool hysteresis_set, float hysteresis);

    /* Изменить runtime-параметры погодозависимого виртуального термостата. */
    bool setWeatherThermostatRuntime(const std::string &id,
                                     bool running_set, bool running,
                                     bool curve_set, float curve,
                                     bool factor_set, float factor);

    /* Изменить runtime-параметры виртуального PID-термостата: загружает текущее
       состояние, применяет только переданные поля (set-флаги), сохраняет JSON
       в virtual_state и обновляет кэш телеметрии. */ 
    bool setPidThermostatRuntime(const std::string &id,
                                 bool running_set, bool running,
                                 bool setpoint_set, float setpoint,
                                 bool kp_set, float kp,
                                 bool ki_set, float ki,
                                 bool kd_set, float kd,
                                 bool tuner_set, bool tuner_enabled, bool tuner_type_set, int tuner_type,
                                 bool out_min_set = false, int16_t out_min = 0,
                                 bool out_max_set = false, int16_t out_max = 100,
                                 bool direction_set = false, bool direction = false,
                                 bool mode_set = false, bool mode = false);

    /* Записать значение виртуального поля ввода и сразу обновить числовой кэш,
       если значение является числом. */
    bool setVirtualInput(const std::string &id, const std::string &value);

    /* Переинициализировать один датчик по id без пересоздания всех шин
       (в отличие от reload()), обновить его конфигурацию внутри менеджера
       и сразу выполнить опрос. Для Lua-сенсоров после инициализации
       принудительно выполняется on_update(). Свежие показания попадают
       в кэш и, при включённом HOMEd Discovery, публикуются через MQTT.
       Возвращает false, если id не найден или init()/опрос не прошёл. */
    bool reinitAndPollOne(const std::string &id, const SensorConfig &new_cfg);
    bool syncOpenThermState(std::string &error);
    bool finishPendingOpenThermState(std::string &error);
    bool needsOpenThermApply() const;
    void deferOpenThermApply();

    /* ISensorDataSource */
    std::map<std::string, SensorDataMap> latestReadings() const override;
    std::map<std::string, SensorTextDataMap> latestTextReadings() const override;
    std::vector<SensorConfig> configs() const override;
    double roundForTelemetry(const std::string &sensor_id, const std::string &attribute,
                             double value) const;

    const SensorSystemConfig &config() const { return cfg_; }

    /* Callback, установленный sensor_manager_start_polling. Используется для
       немедленной публикации телеметрии при ручном изменении значения
       (веб-интерфейс, MQTT-управление, автоматизация). */
    void setPollCallback(SensorPollCallback cb) { on_poll_ = cb; }

private:
    /* Общий код опроса; only_due=false — опросить всех принудительно */
    bool poll(std::map<std::string, SensorDataMap> &out, bool only_due) const;
    bool setControlTransient(const std::string &id, int value);

    /* Немедленно вызвать on_poll_ с одним id, чтобы опубликовать изменение
       состояния управляемого/виртуального элемента без ожидания poll_interval. */
    void notifyChanged(const std::string &id) const;

    SensorSystemConfig cfg_;
    std::vector<std::unique_ptr<GenericSensor>> sensors_;
    std::mutex reload_mutex_;
    mutable std::recursive_mutex mtx_;
    bool ot_state_pending_ = false;
    bool ot_apply_pending_ = false;
    mutable std::map<std::string, SensorDataMap> latest_;
    mutable std::map<std::string, SensorTextDataMap> latest_text_;
    /* Время последнего фактического замера датчика, мс (esp_timer, монотонное) */
    mutable std::map<std::string, int64_t> last_poll_ms_;
    SensorPollCallback on_poll_ = nullptr;
};

class LocalAutomation;
void sensor_manager_set_automation(LocalAutomation *automation);
void sensor_manager_start_polling(SensorManager *manager, SensorPollCallback on_poll);

#endif
