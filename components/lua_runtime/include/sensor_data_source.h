#ifndef SENSOR_DATA_SOURCE_H
#define SENSOR_DATA_SOURCE_H

#include "app_config.h"
#include "sensor_abstraction.h"
#include <cstdint>
#include <map>
#include <string>
#include <vector>

/* Минимальный интерфейс поставщика телеметрии. Реализуется SensorManager;
   вынесен отдельно, чтобы lua_runtime не зависел от sensor_manager
   (иначе возникает циклическая CMake-зависимость через lua-адаптер). */
class ISensorDataSource {
public:
    virtual ~ISensorDataSource() = default;
    /* Последние показания всех физических датчиков: id -> {атрибут -> значение} */
    virtual std::map<std::string, SensorDataMap> latestReadings() const = 0;
    /* Строковые атрибуты, поддерживаемые отдельными адаптерами (например Lua). */
    virtual std::map<std::string, SensorTextDataMap> latestTextReadings() const { return {}; }
    /* Актуальная конфигурация элементов (для проверки занятых GPIO) */
    virtual std::vector<SensorConfig> configs() const = 0;
    virtual bool openThermRequest(const std::string &, unsigned int, unsigned int, unsigned int,
                                  uint32_t &, std::string &error) {
        error = "unsupported";
        return false;
    }
    virtual bool openThermResult(const std::string &, uint32_t, RawCommandResult &, bool) {
        return false;
    }

    /* Изменить runtime-параметры виртуального PID-термостата.
       Реализуется SensorManager; по умолчанию — false (PID-термостат недоступен). */
    virtual bool setPidThermostatRuntime(const std::string &id,
                                         bool running_set, bool running,
                                         bool setpoint_set, float setpoint,
                                         bool kp_set, float kp,
                                         bool ki_set, float ki,
                                         bool kd_set, float kd,
                                         bool tuner_set, bool tuner_enabled,
                                         bool tuner_type_set, int tuner_type,
                                         bool out_min_set = false, int16_t out_min = 0,
                                         bool out_max_set = false, int16_t out_max = 100,
                                         bool direction_set = false, bool direction = false,
                                         bool mode_set = false, bool mode = false) {
        (void)id; (void)running_set; (void)running; (void)setpoint_set; (void)setpoint;
        (void)kp_set; (void)kp; (void)ki_set; (void)ki; (void)kd_set; (void)kd;
        (void)tuner_set; (void)tuner_enabled; (void)tuner_type_set; (void)tuner_type;
        (void)out_min_set; (void)out_min; (void)out_max_set; (void)out_max;
        (void)direction_set; (void)direction; (void)mode_set; (void)mode;
        return false;
    }
};

#endif
