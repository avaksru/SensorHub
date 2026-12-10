#ifndef HOMED_DISCOVERY_H
#define HOMED_DISCOVERY_H

#include "sensor_manager.h"
#include <functional>
#include <string>

struct HomedDiscoveryConfig {
    std::string homed_topic = "homed/sensorhub";   // Топик HOMEd-sensorhub для команд
    std::string service_name = "sensorhub";          // Имя сервиса HOMEd (сегмент в топиках fd/td)
    std::string device_name_prefix = "SensorHUB";  // Префикс имени устройства
    uint32_t availability_interval_ms = 30000;     // Интервал публикации online/offline
    uint32_t layout_republish_interval_ms = 60000; // Интервал перепубликации layout
};

/* Инициализация модуля HOMEd Discovery.
   manager — указатель на SensorManager для доступа к конфигурации и телеметрии.
   cfg — опциональная конфигурация. */
void homed_discovery_init(const SensorManager* manager, const HomedDiscoveryConfig& cfg = {});

/* Публикация layout устройства в HOMEd-custom (updateDevice).
   Вызывается при старте и при изменении конфигурации датчиков. */
void homed_discovery_publish_layout();

/* Публикация агрегированной телеметрии, если среди опрошенных датчиков
   есть хотя бы один с публикуемыми данными в HOMEd. */
void homed_discovery_publish_telemetry(
    const std::map<std::string, SensorDataMap> &polled);

/* Публикация доступности устройства (online/offline).
   retain — установить флаг retain (обычно true только для online при подключении). */
void homed_discovery_publish_availability(bool online, bool retain = false);

/* Обработка входящих MQTT сообщений на control топике (TD).
   Парсит JSON и вызывает control_callback для каждого ключа. */
void homed_discovery_handle_mqtt(const std::string& topic, const std::string& payload);

/* Callback для управления датчиками из HOMEd.
   Возвращает true если управление успешно. */
using homed_control_cb_t = std::function<bool(const std::string& sensor_id, int value)>;
void homed_discovery_set_control_callback(homed_control_cb_t cb);

/* Запись значения в виртуальное поле ввода. */
using homed_virtual_input_cb_t = std::function<bool(const std::string& sensor_id, const std::string& value)>;
void homed_discovery_set_virtual_input_callback(homed_virtual_input_cb_t cb);

/* Принудительная перепубликация layout (например, после изменения конфигурации). */
void homed_discovery_request_layout_republish();

#endif