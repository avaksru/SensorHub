#include "config_store.h"
#include <cassert>

#ifdef OT_TEST_MOCK_STORAGE
#include "storage_littlefs.h"
#include <cstdlib>
#include <cstring>
static std::string test_file;
static esp_err_t read_error = ESP_ERR_NOT_FOUND;
static unsigned file_writes;
esp_err_t storage_littlefs_read_file(const char *, char **out, size_t *size) {
    if (read_error != ESP_OK) return read_error;
    *size = test_file.size();
    *out = static_cast<char *>(malloc(*size + 1));
    if (!*out) return ESP_ERR_NO_MEM;
    memcpy(*out, test_file.c_str(), *size + 1);
    return ESP_OK;
}
esp_err_t storage_littlefs_write_file(const char *, const char *data, size_t size) {
    test_file.assign(data, size);
    ++file_writes;
    return ESP_OK;
}
#endif

static std::string config(const std::string &parameters, const std::string &rx = "4",
                          const std::string &tx = "5")
{
    return "{\"sensors\":[{\"id\":\"boiler\",\"driver\":\"opentherm\","
           "\"type\":\"OPENTHERM\",\"opentherm_rx_gpio\":" + rx +
           ",\"opentherm_tx_gpio\":" + tx + ",\"opentherm_parameters\":" +
           parameters + "}]}";
}

int main()
{
    SensorSystemConfig malformed;
    assert(config_store_sensors_from_json("{}", malformed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json("{\"sensors\":{}}", malformed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json("{\"sensors\":[{}]}", malformed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json("{\"sensors\":[{\"id\":\"x\"}]}", malformed) == ESP_ERR_INVALID_ARG);
#ifdef OT_TEST_MOCK_STORAGE
    bool used_defaults = false;
    assert(config_store_load_sensors(malformed, true, &used_defaults) == ESP_OK && used_defaults);
    assert(file_writes == 0);
    assert(config_store_load_sensors(malformed, false, &used_defaults) == ESP_OK && used_defaults);
    assert(file_writes == 1);
    read_error = ESP_OK;
    test_file = "{}";
    assert(config_store_load_sensors(malformed, true, &used_defaults) == ESP_ERR_INVALID_ARG && !used_defaults);
    read_error = ESP_FAIL;
    assert(config_store_load_sensors(malformed, true, &used_defaults) == ESP_FAIL && !used_defaults);
    assert(file_writes == 1);
#endif
    SensorSystemConfig original;
    SensorConfig boiler;
    boiler.id = "boiler";
    boiler.driver = "opentherm";
    boiler.type = "OPENTHERM";
    boiler.opentherm_rx_gpio = 4;
    boiler.opentherm_tx_gpio = 5;
    boiler.opentherm_rx_invert = true;
    boiler.opentherm_write_enabled = true;
    boiler.opentherm_log = true;
    boiler.opentherm_immergas_fix = true;
    boiler.opentherm_status_flags = 0;
    boiler.opentherm_status_visible = 0xa5;
    for (unsigned int i = 0; i < 300; ++i) {
        OpenThermParameterConfig p;
        p.name = "p" + std::to_string(i);
        p.id = i % 256;
        p.read_data = i;
        p.interval_ms = 100 + i;
        p.format = i % 2 ? "f8.8" : "raw16";
        p.write = i % 2 != 0;
        p.periodic_write = i % 3 == 1 && p.id != 0;
        p.write_value = p.format == "f8.8" ? -5.25 : 123;
        p.save_state = i % 2 != 0;
        boiler.opentherm_parameters.push_back(p);
    }
    original.sensors.push_back(boiler);
    SensorSystemConfig parsed;
    assert(config_store_sensors_from_json(config_store_sensors_to_json(original), parsed) == ESP_OK);
    assert(parsed.sensors.size() == 1);
    const SensorConfig &result = parsed.sensors[0];
    assert(result.opentherm_rx_gpio == 4 && result.opentherm_tx_gpio == 5);
    assert(result.opentherm_rx_invert && !result.opentherm_tx_invert &&
           result.opentherm_write_enabled && result.opentherm_log && result.opentherm_immergas_fix);
    assert(result.opentherm_status_flags == 0);
    assert(result.opentherm_status_visible == 0xa5);
    assert(result.opentherm_parameters == boiler.opentherm_parameters);

    const std::string entry =
        "{\"name\":\"p\",\"id\":255,\"read_data\":65535,\"interval_ms\":100,"
        "\"format\":\"raw16\",\"read\":true,\"write\":false}";
    assert(config_store_sensors_from_json(config("[" + entry + "]"), parsed) == ESP_OK);
    assert(parsed.sensors[0].opentherm_write_enabled);
    assert(!parsed.sensors[0].opentherm_log);
    assert(!parsed.sensors[0].opentherm_immergas_fix && parsed.sensors[0].opentherm_status_flags == 3);
    assert(parsed.sensors[0].opentherm_status_visible == 3);
    assert(!parsed.sensors[0].opentherm_parameters[0].periodic_write);
    assert(parsed.sensors[0].opentherm_parameters[0].save_state);
    assert(parsed.sensors[0].opentherm_parameters[0].write_value == 0);
    auto parameter = [](const char *extra, const char *format = "raw16", const char *id = "1") {
        return config("[{\"name\":\"p\",\"id\":" + std::string(id) +
            ",\"read_data\":0,\"interval_ms\":100,\"format\":\"" + format +
            "\",\"read\":true,\"write\":false," + extra + "}]");
    };
    assert(config_store_sensors_from_json(parameter("\"periodic_write\":true,\"write_value\":-5.25,\"save_state\":false", "f8.8"), parsed) == ESP_OK);
    assert(parsed.sensors[0].opentherm_parameters[0].periodic_write);
    assert(!parsed.sensors[0].opentherm_parameters[0].write);
    assert(!parsed.sensors[0].opentherm_parameters[0].save_state);
    assert(config_store_sensors_from_json(parameter("\"periodic_write\":true", "raw16", "0"), parsed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json(parameter("\"periodic_write\":1"), parsed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json(parameter("\"save_state\":1"), parsed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json(parameter("\"periodic_write\":true,\"write_value\":65536"), parsed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json(parameter("\"periodic_write\":true,\"write_value\":-32769", "s16"), parsed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json(parameter("\"periodic_write\":true,\"write_value\":1.5", "bytes"), parsed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json(parameter("\"periodic_write\":true,\"write_value\":128", "f8.8"), parsed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json(parameter("\"periodic_write\":false,\"write_value\":40000", "s16"), parsed) == ESP_OK);
    assert(parsed.sensors[0].opentherm_parameters[0].write_value == 40000);
    SensorSystemConfig read_roundtrip;
    assert(config_store_sensors_from_json(config_store_sensors_to_json(parsed), read_roundtrip) == ESP_OK);
    assert(read_roundtrip.sensors[0].opentherm_parameters[0].write_value == 40000);
    assert(config_store_sensors_from_json(parameter("\"periodic_write\":true,\"write_value\":40000", "s16"), parsed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json(parameter("\"periodic_write\":true,\"write_value\":-100,\"save_state\":true", "s16"), parsed) == ESP_OK);
    assert(parsed.sensors[0].opentherm_parameters[0].save_state);
    assert(config_store_sensors_from_json(parameter("\"periodic_write\":true,\"write_value\":-100,\"save_state\":false", "s16"), parsed) == ESP_OK);
    assert(!parsed.sensors[0].opentherm_parameters[0].save_state);
    assert(config_store_sensors_from_json(parameter("\"periodic_write\":false,\"write_value\":\"1\""), parsed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json(parameter("\"periodic_write\":false,\"write_value\":1e999"), parsed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json(config("[{\"name\":\"p\",\"id\":1,\"read_data\":0,\"interval_ms\":100,\"format\":\"raw16\",\"poll\":false}]"), parsed) == ESP_OK);
    assert(!parsed.sensors[0].opentherm_parameters[0].read);
    uint16_t encoded;
    assert(opentherm_encode_value("f8.8", -5.25, encoded) && encoded == 0xfac0);
    assert(opentherm_decode_value("f8.8", encoded) == -5.25);
    assert(opentherm_encode_value("s16", -32768, encoded) && encoded == 0x8000);
    assert(!opentherm_encode_value("raw16", 1.5, encoded));
    std::string disabled_write = config("[" + entry + "]");
    disabled_write.insert(disabled_write.find("\"opentherm_parameters\""), "\"opentherm_write_enabled\":false,");
    assert(config_store_sensors_from_json(disabled_write, parsed) == ESP_OK);
    assert(!parsed.sensors[0].opentherm_write_enabled);
    SensorSystemConfig disabled_roundtrip;
    assert(config_store_sensors_from_json(config_store_sensors_to_json(parsed), disabled_roundtrip) == ESP_OK);
    assert(!disabled_roundtrip.sensors[0].opentherm_write_enabled);
    std::string invalid_log = config("[" + entry + "]");
    invalid_log.insert(invalid_log.find("\"opentherm_parameters\""), "\"opentherm_log\":1,");
    assert(config_store_sensors_from_json(invalid_log, parsed) == ESP_ERR_INVALID_ARG);
    std::string invalid_immergas = config("[" + entry + "]");
    invalid_immergas.insert(invalid_immergas.find("\"opentherm_parameters\""), "\"opentherm_immergas_fix\":1,");
    assert(config_store_sensors_from_json(invalid_immergas, parsed) == ESP_ERR_INVALID_ARG);
    for (const char *value : {"-1", "256", "1.5", "true"}) {
        std::string invalid_visible = config("[" + entry + "]");
        invalid_visible.insert(invalid_visible.find("\"opentherm_parameters\""),
                               "\"opentherm_status_visible\":" + std::string(value) + ",");
        assert(config_store_sensors_from_json(invalid_visible, parsed) == ESP_ERR_INVALID_ARG);
    }
    assert(config_store_sensors_from_json(config("[" + entry + "," + entry + "]"), parsed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json(config("[" + entry + "]", "4", "4"), parsed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json(config("[{\"name\":\"p\",\"id\":256,\"read_data\":0,"
        "\"interval_ms\":100,\"format\":\"raw16\",\"read\":true,\"write\":false}]"), parsed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json(config("[{\"name\":\"p\",\"id\":1,\"read_data\":0,"
        "\"interval_ms\":99,\"format\":\"raw16\",\"read\":true,\"write\":false}]"), parsed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json(config("[{\"name\":\"p\",\"id\":1.5,\"read_data\":0,"
        "\"interval_ms\":100,\"format\":\"raw16\",\"read\":true,\"write\":false}]"), parsed) == ESP_ERR_INVALID_ARG);
    for (const char *name : {"online", "p_raw", "p_valid", "p_age_ms", "p_high", "p_low", "p_status"}) {
        std::string reserved = "[{\"name\":\"" + std::string(name) +
            "\",\"id\":1,\"read_data\":0,\"interval_ms\":100,\"format\":\"raw16\","
            "\"read\":true,\"write\":false}]";
        assert(config_store_sensors_from_json(config(reserved), parsed) == ESP_ERR_INVALID_ARG);
    }
    assert(config_store_sensors_from_json(config("[" + entry + "]", "4", "5.5"), parsed) == ESP_ERR_INVALID_ARG);
    assert(config_store_sensors_from_json(config("[{\"name\":\"p\",\"id\":1,\"read_data\":65536,"
        "\"interval_ms\":100,\"format\":\"raw16\",\"read\":true,\"write\":false}]"), parsed) == ESP_ERR_INVALID_ARG);
    return 0;
}
