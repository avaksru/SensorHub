#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <string>
#include <vector>
#include <map>
#include <cstdint>
#include <cmath>

static constexpr const char *OPENTHERM_STATUS_ATTRIBUTES[] = {
    "ot-status-heating", "ot-status-hot-water", "ot-status-cooling",
    "ot-status-outside-compensation", "ot-status-heating2", "ot-status-summer",
    "ot-status-dhw-block", "ot-status-immergas"
};
static constexpr unsigned int OPENTHERM_STATUS_ATTRIBUTE_COUNT = 8;

struct OpenThermParameterConfig {
    std::string name;
    unsigned int id = 0;
    unsigned int read_data = 0;
    uint32_t interval_ms = 30000;
    std::string format = "raw16";
    bool read = true;
    bool write = false;
    bool periodic_write = false;
    double write_value = 0;
    bool save_state = true;

    bool operator==(const OpenThermParameterConfig &other) const {
        return name == other.name && id == other.id && read_data == other.read_data &&
               interval_ms == other.interval_ms && format == other.format &&
               read == other.read && write == other.write &&
               periodic_write == other.periodic_write &&
               write_value == other.write_value && save_state == other.save_state;
    }
};

inline bool opentherm_encode_value(const std::string &format, double value, uint16_t &raw) {
    if (!std::isfinite(value)) return false;
    if (format == "f8.8") {
        if (value < -128 || value > 32767.0 / 256.0) return false;
        raw = static_cast<uint16_t>(static_cast<int32_t>(std::round(value * 256)));
        return true;
    }
    if (std::floor(value) != value) return false;
    if (format == "s16") {
        if (value < -32768 || value > 32767) return false;
        raw = static_cast<uint16_t>(static_cast<int32_t>(value));
        return true;
    }
    if (format != "raw16" && format != "u16" && format != "bytes" && format != "flags")
        return false;
    if (value < 0 || value > 65535) return false;
    raw = static_cast<uint16_t>(value);
    return true;
}

inline double opentherm_decode_value(const std::string &format, uint16_t raw) {
    int32_t signed_raw = raw < 0x8000 ? raw : static_cast<int32_t>(raw) - 65536;
    if (format == "f8.8") return signed_raw / 256.0;
    if (format == "s16") return signed_raw;
    return raw;
}

struct SensorConfig {
    static constexpr int default_precision = 2;
    static constexpr int max_precision = 6;

    std::string id;
    std::string driver = "esp_iot";   // esp_iot | builtin (встроенный в кристалл) | onewire (1-Wire) | lua (скрипт) | virtual (виртуальный: INPUT — поле ввода, SWITCH — переключатель без GPIO)
    std::string type;
    std::string bus = "I2C_0";
    int sda_gpio = 21;
    int scl_gpio = 22;
    uint8_t i2c_addr = 0x76;
    uint32_t poll_interval_ms = 5000;
    std::string script;               // для driver=="lua": файл скрипта /littlefs/scripts/<имя>.lua
    /* Универсальный пин для не-I2C сенсоров: вход АЦП (типы NTC и ADC)
       или линия 1-Wire (DS18B20). -1 — не задан. */
    int gpio = -1;
    /* Параметры делителя NTC (используются только типом NTC). */
    int ntc_mode = 2;                 // схема включения: 1 = NTC у питания (VCC), 2 = NTC у земли (GND)
    int ntc_beta = 3950;              // бета-коэффициент NTC, K
    int ntc_r25_ohm = 10000;          // номинальное сопротивление NTC при 25 °C, Ом
    int ntc_fixed_ohm = 10000;        // сопротивление балластного резистора делителя, Ом
    int ntc_vdd_mv = 3300;            // напряжение питания делителя, мВ
    /* Параметры DS18B20: датчик выбирается по ROM-адресу, если задан
       ds_addr, иначе по порядковому номеру ds_index среди найденных
       DS18B20 на шине (0 = первый). */
    int ds_index = 0;
    std::string ds_addr;              // ROM-адрес, 16 hex-цифр (напр. 28FF641E1416034C); пусто — по индексу
    /* Инверсия выхода для управляющих элементов (тип PIN): логической 1
       соответствует низкий уровень на пине (реле с активным LOW). */
    bool invert = false;
    /* RGB LED output. `rgb_mode` is `pwm` or `ws2812`; gpio is the WS2812
       data pin and rgb_r/g/b are the three PWM channel pins. */
    std::string rgb_mode = "ws2812";
    int rgb_r_gpio = -1;
    int rgb_g_gpio = -1;
    int rgb_b_gpio = -1;
    int rgb_count = 1;
    float rgb_brightness = 100.0f;
    /* Сохранять состояние виртуального элемента (INPUT/SWITCH) или RGB LED в NVS:
       только при persist=true изменение значения пишется в энергонезависимую
       память и переживает перезагрузку; иначе значение живёт в RAM (при
       перезагрузке элемент пустой). По умолчанию выключено. */
    bool persist = false;
    /* Параметры чтения входа GPIO (тип GPIO_IN). */
    int in_mode = 1;                  // режим входа: 0 = без подтяжки, 1 = подтяжка к питанию, 2 = подтяжка к земле
    int in_level = 1;                 // активный уровень: уровень на пине, означающий «ВКЛ» (до инверсии)
    int deb_ms = 50;                  // задержка антидребезга, мс
    std::map<std::string, std::string> units;  // атрибут -> единицы измерения (показ на «Сенсоры»: °C, %, kPa…)
    std::map<std::string, int> precision;      // атрибут -> знаки после запятой в телеметрии (0..6)
    /* Порядок показа атрибутов на странице «Сенсоры»: перечисленные идут первыми
       (в заданном порядке), не перечисленные — следом по алфавиту (порядок std::map
       телеметрии). Задаётся кнопкой «⇑» на строке карточки. Пусто — только алфавит. */
    std::vector<std::string> order;
    /* Проброс датчика в HOMEd-custom через MQTT Discovery.
       Если включено, датчик будет добавлен в устройство HOMEd (ESP как одно устройство). */
    bool homed_discovery = false;

    /* Параметры датчика давления JHM1200 (software/bit-bang I2C на любых GPIO).
       zero_offset — сырой 24-битный код АЦП при нулевом давлении;
       max_val     — диапазон датчика, единицы (например, 16 бар);
       raw_mode    — возвращать сырое давление вместо масштабированного;
       i2c_speed_hz — период bit-bang I2C (не боды!), по умолчанию 10000 Гц. */
    int zero_offset = 0;
    int max_val = 16;
    bool raw_mode = false;
    uint32_t i2c_speed_hz = 10000;

    /* Диапазон значений для виртуального поля ввода (driver="virtual", type="INPUT")
       при пробросе в HOMEd-custom. Используется в options как min/max/step. */
    double min = -100000.0;
    double max = 100000.0;
    double step = 1.0;

    /* Параметры виртуального термостата (driver="virtual", type="THERMOSTAT_H").
       target_temp — целевая температура, hysteresis — величина гистерезиса,
       sensor_id — ID элемента-датчика температуры, actuator_id — ID управляемого
       элемента (PIN или виртуальный SWITCH). */
    float target_temp = 0.0f;
    float hysteresis = 1.0f;
    std::string sensor_id;
    std::string sensor_attr;

    /* Параметры виртуального PID-термостата (driver="virtual", type="THERMOSTAT_PID").
        setpoint — заданная температура,
        kp/Ki/Kd — коэффициенты PID регулирования,
        dt_ms — период дискретизации в мс,
        out_min/out_max — лимиты выходной мощности (0..100 по умолчанию),
        direction — направление: 0=NORMAL, 1=REVERSE,
        mode — режим: 0=ON_ERROR, 1=ON_RATE,
        tuner_enabled — включить автокалибровку,
        tuner_type — тип тюнера: 0=PIDtuner (реле), 1=PIDtuner2 (Cohen-Coon). */ 
    float pid_setpoint = 22.0f;
    float pid_kp = 10.0f;
    float pid_ki = 0.02f;
    float pid_kd = 8.0f;
    uint32_t pid_dt_ms = 1000;
    int16_t pid_out_min = 0;
    int16_t pid_out_max = 100;
    bool pid_direction = false;
    bool pid_mode = false;
    bool pid_tuner_enabled = false;
    int pid_tuner_type = 0;

    std::string actuator_id;
    std::string actuator_attr;

    /* Параметры погодозависимого виртуального термостата
       (driver="virtual", type="THERMOSTAT_W").
       curve — величина эквитермической кривой (0.1..5.0),
       outdoor_sensor_id — уличный датчик температуры,
       room_sensor_id — комнатный датчик температуры (опционально),
       setpoint_id — элемент с заданной температурой в помещении (опционально),
       room_factor_id — элемент с коэффициентом влияния (опционально). */
    float curve = 1.0f;
    std::string outdoor_sensor_id;
    std::string outdoor_sensor_attr;
    std::string room_sensor_id;
    std::string room_sensor_attr;
    std::string setpoint_id;
    std::string setpoint_attr;
    std::string room_factor_id;
    std::string room_factor_attr;

    /* OpenTherm uses its own worker and two GPIOs; entries are dynamically sized. */
    int opentherm_rx_gpio = -1;
    int opentherm_tx_gpio = -1;
    bool opentherm_rx_invert = false;
    bool opentherm_tx_invert = false;
    bool opentherm_write_enabled = true;
    bool opentherm_log = false;
    bool opentherm_immergas_fix = false;
    unsigned int opentherm_status_flags = 3;
    unsigned int opentherm_status_visible = 3;   // по умолчанию отображать отопление (бит 0) и ГВС (бит 1)
    std::vector<OpenThermParameterConfig> opentherm_parameters;
};


struct SensorSystemConfig {
    std::vector<SensorConfig> sensors;
};

struct WifiConfig {
    std::string ssid;
    std::string password;
    std::string hostname = "SensorHUB";
    std::string bssid;              // MAC точки доступа (BSSID), пусто = любая
    bool ap_fallback = true;
};

struct MqttConfig {
    std::string uri;
    std::string username;
    std::string password;
    std::string client_id = "esp-sensor-hub";
    std::string topic_prefix = "/sensorhub";
    bool enabled = false;
};

#endif
