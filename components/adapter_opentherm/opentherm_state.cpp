#include "opentherm_state.h"
#include "storage_nvs.h"
#include "nvs.h"
#include "cJSON.h"
#include <cstdlib>
#include <cstring>
#include <mutex>

namespace {
std::mutex state_mutex;
constexpr const char *state_ns = "ot_state";
constexpr const char *state_key = "json";

esp_err_t read_state(cJSON *&root) {
    char *text = nullptr;
    esp_err_t err = storage_nvs_read_string(state_ns, state_key, &text);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        root = cJSON_CreateObject();
        return root ? ESP_OK : ESP_ERR_NO_MEM;
    }
    if (err != ESP_OK) return err;
    root = cJSON_Parse(text);
    free(text);
    if (!cJSON_IsObject(root)) {
        cJSON_Delete(root);
        root = nullptr;
        return ESP_ERR_INVALID_STATE;
    }
    return ESP_OK;
}

esp_err_t write_state(cJSON *root) {
    char *text = cJSON_PrintUnformatted(root);
    if (!text) return ESP_ERR_NO_MEM;
    esp_err_t err = strlen(text) > 3000 ? ESP_ERR_NO_MEM :
        storage_nvs_write_string(state_ns, state_key, text);
    cJSON_free(text);
    return err;
}

bool matches(const cJSON *record, const OpenThermParameterConfig &p, uint16_t *raw) {
    if (!p.periodic_write || !p.save_state || !cJSON_IsObject(record)) return false;
    const cJSON *id = cJSON_GetObjectItemCaseSensitive(record, "id");
    const cJSON *format = cJSON_GetObjectItemCaseSensitive(record, "format");
    const cJSON *value = cJSON_GetObjectItemCaseSensitive(record, "raw");
    if (!cJSON_IsNumber(id) || id->valuedouble != p.id ||
        !cJSON_IsString(format) || !format->valuestring || p.format != format->valuestring ||
        !cJSON_IsNumber(value) || !std::isfinite(value->valuedouble) ||
        value->valuedouble < 0 || value->valuedouble > 65535 ||
        std::floor(value->valuedouble) != value->valuedouble) return false;
    if (raw) *raw = static_cast<uint16_t>(value->valuedouble);
    return true;
}
}

esp_err_t opentherm_state_load(const std::string &sensor, const OpenThermParameterConfig &p,
                              uint16_t &raw) {
    std::lock_guard<std::mutex> lock(state_mutex);
    cJSON *root = nullptr;
    esp_err_t err = read_state(root);
    if (err != ESP_OK) return err;
    cJSON *device = cJSON_GetObjectItemCaseSensitive(root, sensor.c_str());
    cJSON *record = cJSON_GetObjectItemCaseSensitive(device, p.name.c_str());
    matches(record, p, &raw);
    cJSON_Delete(root);
    return ESP_OK;
}

esp_err_t opentherm_state_sync(const std::vector<SensorConfig> &sensors) {
    std::lock_guard<std::mutex> lock(state_mutex);
    cJSON *root = nullptr;
    esp_err_t err = read_state(root);
    if (err != ESP_OK) return err;
    bool changed = false;
    for (cJSON *device = root->child; device;) {
        cJSON *next_device = device->next;
        const SensorConfig *cfg = nullptr;
        for (const auto &sensor : sensors)
            if (device->string && sensor.id == device->string &&
                sensor.driver == "opentherm" && sensor.type == "OPENTHERM") {
                cfg = &sensor;
                break;
            }
        if (!cfg || !cJSON_IsObject(device)) {
            cJSON_Delete(cJSON_DetachItemViaPointer(root, device));
            changed = true;
        } else {
            for (cJSON *record = device->child; record;) {
                cJSON *next_record = record->next;
                const OpenThermParameterConfig *parameter = nullptr;
                for (const auto &p : cfg->opentherm_parameters)
                    if (record->string && p.name == record->string) {
                        parameter = &p;
                        break;
                    }
                if (!parameter || !matches(record, *parameter, nullptr)) {
                    cJSON_Delete(cJSON_DetachItemViaPointer(device, record));
                    changed = true;
                }
                record = next_record;
            }
            if (!device->child) {
                cJSON_Delete(cJSON_DetachItemViaPointer(root, device));
                changed = true;
            }
        }
        device = next_device;
    }
    if (changed) err = write_state(root);
    cJSON_Delete(root);
    return err;
}

esp_err_t opentherm_state_has_records(bool &has_records) {
    std::lock_guard<std::mutex> lock(state_mutex);
    cJSON *root = nullptr;
    esp_err_t err = read_state(root);
    if (err != ESP_OK) return err;
    has_records = root->child != nullptr;
    cJSON_Delete(root);
    return ESP_OK;
}

esp_err_t opentherm_state_save(const std::string &sensor, const OpenThermParameterConfig &p,
                              uint16_t raw) {
    std::lock_guard<std::mutex> lock(state_mutex);
    cJSON *root = nullptr;
    esp_err_t err = read_state(root);
    if (err != ESP_OK) return err;
    cJSON *device = cJSON_GetObjectItemCaseSensitive(root, sensor.c_str());
    if (!cJSON_IsObject(device)) {
        cJSON_DeleteItemFromObjectCaseSensitive(root, sensor.c_str());
        device = cJSON_AddObjectToObject(root, sensor.c_str());
    }
    cJSON *record = device ? cJSON_CreateObject() : nullptr;
    if (!record) {
        cJSON_Delete(root);
        return ESP_ERR_NO_MEM;
    }
    if (!cJSON_AddNumberToObject(record, "id", p.id) ||
        !cJSON_AddStringToObject(record, "format", p.format.c_str()) ||
        !cJSON_AddNumberToObject(record, "raw", raw)) {
        cJSON_Delete(record);
        cJSON_Delete(root);
        return ESP_ERR_NO_MEM;
    }
    cJSON_DeleteItemFromObjectCaseSensitive(device, p.name.c_str());
    if (!cJSON_AddItemToObject(device, p.name.c_str(), record)) {
        cJSON_Delete(record);
        cJSON_Delete(root);
        return ESP_ERR_NO_MEM;
    }
    err = write_state(root);
    cJSON_Delete(root);
    return err;
}
