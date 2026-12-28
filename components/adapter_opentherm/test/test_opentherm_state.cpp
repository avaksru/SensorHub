#include "opentherm_state.h"
#include "storage_nvs.h"
#include "nvs.h"
#include <cassert>
#include <cstdlib>
#include <cstring>

static std::string stored;
static unsigned writes;
static bool fail_write;
static bool fail_read;

esp_err_t storage_nvs_read_string(const char *, const char *, char **out) {
    if (fail_read) return ESP_FAIL;
    if (stored.empty()) return ESP_ERR_NVS_NOT_FOUND;
    *out = static_cast<char *>(malloc(stored.size() + 1));
    if (!*out) return ESP_ERR_NO_MEM;
    memcpy(*out, stored.c_str(), stored.size() + 1);
    return ESP_OK;
}

esp_err_t storage_nvs_write_string(const char *, const char *, const char *value) {
    if (fail_write) return ESP_FAIL;
    stored = value;
    ++writes;
    return ESP_OK;
}

static SensorConfig device(const char *id, const OpenThermParameterConfig &p) {
    SensorConfig cfg;
    cfg.id = id;
    cfg.driver = "opentherm";
    cfg.type = "OPENTHERM";
    cfg.opentherm_parameters.push_back(p);
    return cfg;
}

static uint16_t load(const char *sensor, const OpenThermParameterConfig &p, uint16_t initial) {
    assert(opentherm_state_load(sensor, p, initial) == ESP_OK);
    return initial;
}

int main() {
    bool has_records = true;
    assert(opentherm_state_has_records(has_records) == ESP_OK && !has_records);
    OpenThermParameterConfig a;
    a.name = "c";
    a.id = 1;
    a.periodic_write = true;
    OpenThermParameterConfig b = a;
    b.name = "b_c";
    SensorConfig da = device("a_b", a), db = device("a", b);
    assert(opentherm_state_save("a_b", a, 11) == ESP_OK);
    assert(opentherm_state_save("a", b, 22) == ESP_OK);
    assert(opentherm_state_has_records(has_records) == ESP_OK && has_records);
    unsigned before = writes;
    assert(opentherm_state_sync({da, db}) == ESP_OK && writes == before);
    assert(load("a_b", a, 0) == 11 && load("a", b, 0) == 22);

    OpenThermParameterConfig changed = a;
    changed.id = 2;
    assert(load("a_b", changed, 7) == 7);
    assert(load("a_b", a, 7) == 11);
    da.opentherm_parameters[0] = changed;
    assert(opentherm_state_sync({da, db}) == ESP_OK);
    assert(load("a_b", a, 7) == 7 && load("a", b, 0) == 22);

    da.opentherm_parameters[0] = a;
    assert(opentherm_state_save("a_b", a, 33) == ESP_OK);
    changed = a;
    changed.format = "s16";
    da.opentherm_parameters[0] = changed;
    assert(load("a_b", changed, 7) == 7);
    assert(opentherm_state_sync({da, db}) == ESP_OK);
    assert(load("a_b", a, 7) == 7);

    da.opentherm_parameters[0] = a;
    assert(opentherm_state_save("a_b", a, 44) == ESP_OK);
    changed = a;
    changed.save_state = false;
    da.opentherm_parameters[0] = changed;
    assert(load("a_b", changed, 7) == 7);
    assert(load("a_b", a, 7) == 44);
    assert(opentherm_state_sync({da, db}) == ESP_OK);
    assert(load("a_b", a, 7) == 7);
    da.opentherm_parameters[0] = a;
    assert(opentherm_state_sync({da, db}) == ESP_OK);
    assert(load("a_b", a, 7) == 7);
    assert(opentherm_state_save("a_b", a, 45) == ESP_OK);
    changed = a;
    changed.periodic_write = false;
    da.opentherm_parameters[0] = changed;
    assert(load("a_b", a, 7) == 45);
    assert(opentherm_state_sync({da, db}) == ESP_OK);
    assert(load("a_b", a, 7) == 7 && load("a", b, 0) == 22);
    da.opentherm_parameters[0] = a;
    assert(opentherm_state_sync({da, db}) == ESP_OK);
    assert(load("a_b", a, 7) == 7);

    assert(opentherm_state_save("a_b", a, 55) == ESP_OK);
    changed = a;
    changed.name = "renamed";
    da.opentherm_parameters[0] = changed;
    fail_write = true;
    assert(opentherm_state_sync({da, db}) != ESP_OK);
    assert(load("a_b", a, 7) == 55 && load("a", b, 0) == 22);
    fail_write = false;
    fail_read = true;
    assert(opentherm_state_has_records(has_records) != ESP_OK);
    assert(opentherm_state_sync({da, db}) != ESP_OK);
    fail_read = false;
    assert(load("a_b", a, 7) == 55);
    assert(opentherm_state_sync({da, db}) == ESP_OK);
    assert(load("a_b", a, 7) == 7 && load("a", b, 0) == 22);

    assert(opentherm_state_save("a_b", changed, 66) == ESP_OK);
    assert(opentherm_state_sync({db}) == ESP_OK);
    assert(load("a_b", changed, 7) == 7 && load("a", b, 0) == 22);
    assert(opentherm_state_save("a_b", a, 77) == ESP_OK);
    da = device("new_sensor", a);
    assert(opentherm_state_sync({da, db}) == ESP_OK);
    assert(load("a_b", a, 7) == 7 && load("new_sensor", a, 7) == 7);
    assert(load("a", b, 0) == 22);
    assert(opentherm_state_sync({}) == ESP_OK);
    assert(load("a", b, 7) == 7);
    assert(opentherm_state_has_records(has_records) == ESP_OK && !has_records);
    return 0;
}
