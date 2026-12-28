#include "adapter_opentherm.h"
#include "opentherm_state.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "soc/soc_caps.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

static const char *TAG = "opentherm";
static constexpr uint32_t RMT_HZ = 1000000;
static std::atomic<uint32_t> s_next_ticket{1};

static const char *reply_name(ot_reply_status_t status)
{
    switch (status) {
    case OT_REPLY_READ_ACK: return "read_ack";
    case OT_REPLY_WRITE_ACK: return "write_ack";
    case OT_REPLY_DATA_INVALID: return "data_invalid";
    case OT_REPLY_UNKNOWN_ID: return "unknown_id";
    case OT_REPLY_BAD_REQUEST: return "bad_request";
    case OT_REPLY_BAD_PARITY: return "bad_parity";
    case OT_REPLY_WRONG_ID: return "wrong_id";
    case OT_REPLY_WRONG_TYPE: return "wrong_type";
    }
    return "bad_reply";
}

static const char *message_name(unsigned int type)
{
    switch (type) {
    case OT_READ_DATA: return "READ";
    case OT_WRITE_DATA: return "WRITE";
    case OT_INVALID_DATA: return "INVALID";
    case OT_READ_ACK: return "READ_ACK";
    case OT_WRITE_ACK: return "WRITE_ACK";
    case OT_DATA_INVALID: return "DATA_INVALID";
    case OT_UNKNOWN_DATA_ID: return "UNKNOWN_ID";
    default: return "RESERVED";
    }
}

bool OpenThermAdapter::txDone(rmt_channel_handle_t, const rmt_tx_done_event_data_t *, void *arg)
{
    auto *self = static_cast<OpenThermAdapter *>(arg);
    int64_t time = esp_timer_get_time();
    BaseType_t woken = pdFALSE;
    xQueueSendFromISR(self->tx_events_, &time, &woken);
    return woken == pdTRUE;
}

bool OpenThermAdapter::rxDone(rmt_channel_handle_t, const rmt_rx_done_event_data_t *event, void *arg)
{
    auto *self = static_cast<OpenThermAdapter *>(arg);
    RxEvent result{event->num_symbols, esp_timer_get_time()};
    BaseType_t woken = pdFALSE;
    xQueueSendFromISR(self->rx_events_, &result, &woken);
    return woken == pdTRUE;
}

bool OpenThermAdapter::init(const SensorConfig &cfg)
{
    shutdown();
    waitForShutdown();
    cfg_ = cfg;
    if (!GPIO_IS_VALID_GPIO(cfg.opentherm_rx_gpio) ||
        !GPIO_IS_VALID_OUTPUT_GPIO(cfg.opentherm_tx_gpio) ||
        cfg.opentherm_rx_gpio == cfg.opentherm_tx_gpio) {
        ESP_LOGE(TAG, "%s: invalid GPIO", cfg.id.c_str());
        return false;
    }
    entries_.clear();
    samples_.assign(cfg.opentherm_parameters.size(), Sample{});
    for (const auto &p : cfg.opentherm_parameters) {
        uint16_t data = (uint16_t)p.read_data;
        if (p.periodic_write && !opentherm_encode_value(p.format, p.write_value, data)) {
            ESP_LOGE(TAG, "%s: invalid initial value for %s", cfg.id.c_str(), p.name.c_str());
            return false;
        }
        esp_err_t state_error = opentherm_state_load(cfg.id, p, data);
        if (state_error != ESP_OK) {
            ESP_LOGE(TAG, "%s: cannot load state for %s: %s", cfg.id.c_str(), p.name.c_str(),
                     esp_err_to_name(state_error));
            return false;
        }
        entries_.push_back({(uint8_t)p.id, data, p.interval_ms, 0,
                            p.periodic_write ? cfg.opentherm_write_enabled && p.id != 0 : p.read,
                            p.periodic_write});
    }
    ot_scheduler_init(&scheduler_, entries_.data(), entries_.size(),
                      (uint16_t)(cfg.opentherm_status_flags << 8), cfg.opentherm_immergas_fix);
    commands_.clear();
    has_response_ = false;
    stopped_ = xSemaphoreCreateBinary();
    tx_events_ = xQueueCreate(1, sizeof(int64_t));
    rx_events_ = xQueueCreate(1, sizeof(RxEvent));
    if (!stopped_ || !tx_events_ || !rx_events_) {
        ESP_LOGE(TAG, "%s: allocation failed", cfg.id.c_str());
        releaseResources();
        return false;
    }
    rmt_tx_channel_config_t tx_cfg{};
    tx_cfg.gpio_num = (gpio_num_t)cfg.opentherm_tx_gpio;
    tx_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
    tx_cfg.resolution_hz = RMT_HZ;
    tx_cfg.mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL;
    tx_cfg.trans_queue_depth = 1;
    tx_cfg.flags.init_level = !cfg.opentherm_tx_invert;
    rmt_rx_channel_config_t rx_cfg{};
    rx_cfg.gpio_num = (gpio_num_t)cfg.opentherm_rx_gpio;
    rx_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
    rx_cfg.resolution_hz = RMT_HZ;
    rx_cfg.mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL;
    rmt_copy_encoder_config_t encoder_cfg{};
    rmt_tx_event_callbacks_t tx_callbacks{};
    tx_callbacks.on_trans_done = txDone;
    rmt_rx_event_callbacks_t rx_callbacks{};
    rx_callbacks.on_recv_done = rxDone;
    esp_err_t err = rmt_new_tx_channel(&tx_cfg, &tx_);
    if (err == ESP_OK) err = rmt_new_rx_channel(&rx_cfg, &rx_);
    if (err == ESP_OK) err = rmt_new_copy_encoder(&encoder_cfg, &encoder_);
    if (err == ESP_OK) err = rmt_tx_register_event_callbacks(tx_, &tx_callbacks, this);
    if (err == ESP_OK) err = rmt_rx_register_event_callbacks(rx_, &rx_callbacks, this);
    if (err == ESP_OK) {
        err = rmt_enable(tx_);
        tx_enabled_ = err == ESP_OK;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: RMT initialization: %s", cfg.id.c_str(), esp_err_to_name(err));
        releaseResources();
        return false;
    }
    stopping_ = false;
    initialized_ = true;
    if (xTaskCreate(taskEntry, "opentherm", 6144, this, 12, &task_) != pdPASS) {
        ESP_LOGE(TAG, "%s: cannot create task", cfg.id.c_str());
        initialized_ = false;
        releaseResources();
        return false;
    }
    return true;
}

OpenThermAdapter::~OpenThermAdapter()
{
    shutdown();
    waitForShutdown();
}

void OpenThermAdapter::shutdown()
{
    stopping_ = true;
}

void OpenThermAdapter::waitForShutdown()
{
    if (task_) {
        xSemaphoreTake(stopped_, portMAX_DELAY);
        task_ = nullptr;
    }
    initialized_ = false;
    releaseResources();
}

void OpenThermAdapter::releaseResources()
{
    if (rx_enabled_) { ESP_ERROR_CHECK(rmt_disable(rx_)); rx_enabled_ = false; }
    if (tx_enabled_) { ESP_ERROR_CHECK(rmt_disable(tx_)); tx_enabled_ = false; }
    if (encoder_) { ESP_ERROR_CHECK(rmt_del_encoder(encoder_)); encoder_ = nullptr; }
    if (rx_) { ESP_ERROR_CHECK(rmt_del_channel(rx_)); rx_ = nullptr; }
    if (tx_) { ESP_ERROR_CHECK(rmt_del_channel(tx_)); tx_ = nullptr; }
    if (rx_events_) { vQueueDelete(rx_events_); rx_events_ = nullptr; }
    if (tx_events_) { vQueueDelete(tx_events_); tx_events_ = nullptr; }
    if (stopped_) { vSemaphoreDelete(stopped_); stopped_ = nullptr; }
}

bool OpenThermAdapter::requestRaw(unsigned int raw_type, unsigned int id, unsigned int data,
                                  uint32_t &ticket, std::string &error)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_ || stopping_) { error = "not_running"; return false; }
    if (raw_type > OT_INVALID_DATA) { error = "invalid_request"; return false; }
    ot_message_type_t type = static_cast<ot_message_type_t>(raw_type);
    if (!cfg_.opentherm_write_enabled &&
        (type != OT_READ_DATA || (id == 0 && (data & 0xff00u) != scheduler_.heartbeat_data))) {
        error = "writes_disabled";
        return false;
    }
    if (commands_.size() >= OT_COMMAND_QUEUE_CAPACITY) {
        error = "results_full";
        return false;
    }
    uint32_t frame;
    if (!ot_build_request(type, id, data, &frame)) { error = "invalid_request"; return false; }
    uint32_t candidate = allocateTicket();
    if (!ot_scheduler_enqueue(&scheduler_, type, id, data, candidate)) {
        error = "queue_full";
        return false;
    }
    RawCommandResult result;
    result.request = frame;
    commands_.emplace(candidate, result);
    ticket = candidate;
    return true;
}

uint32_t OpenThermAdapter::allocateTicket()
{
    uint32_t candidate;
    do { candidate = s_next_ticket.fetch_add(1, std::memory_order_relaxed); }
    while (!candidate || commands_.count(candidate));
    return candidate;
}

bool OpenThermAdapter::requestOpenThermStatus(unsigned int bit, bool value,
                                              uint32_t &ticket, std::string &error)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_ || stopping_) { error = "not_running"; return false; }
    if (!cfg_.opentherm_write_enabled) { error = "writes_disabled"; return false; }
    if (bit >= OPENTHERM_STATUS_ATTRIBUTE_COUNT) { error = "invalid_flag"; return false; }
    if (commands_.size() >= OT_COMMAND_QUEUE_CAPACITY) { error = "results_full"; return false; }
    uint32_t candidate = allocateTicket();
    if (!ot_scheduler_enqueue_status(&scheduler_, bit, value, candidate)) {
        error = "queue_full";
        return false;
    }
    commands_.emplace(candidate, RawCommandResult{});
    ticket = candidate;
    return true;
}

bool OpenThermAdapter::setOpenThermParameter(const std::string &attribute, double value,
                                             double &actual, std::string &error)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_ || stopping_) { error = "not_running"; return false; }
    if (!cfg_.opentherm_write_enabled) { error = "writes_disabled"; return false; }
    for (size_t i = 0; i < cfg_.opentherm_parameters.size(); ++i) {
        const auto &p = cfg_.opentherm_parameters[i];
        if (p.name != attribute) continue;
        if (!p.periodic_write || p.id == 0) { error = "not_writable_parameter"; return false; }
        uint16_t raw;
        if (!opentherm_encode_value(p.format, value, raw)) { error = "invalid_value"; return false; }
        if (entries_[i].data != raw) {
            if (p.save_state && opentherm_state_save(cfg_.id, p, raw) != ESP_OK) {
                error = "save_failed";
                return false;
            }
            entries_[i].data = raw;
            samples_[i].valid = false;
            samples_[i].status = "waiting";
        }
        actual = opentherm_decode_value(p.format, raw);
        return true;
    }
    error = "parameter_not_found";
    return false;
}

bool OpenThermAdapter::rawCommandResult(uint32_t ticket, RawCommandResult &result, bool consume)
{
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = commands_.find(ticket);
    if (it == commands_.end()) return false;
    result = it->second;
    if (consume && result.complete) commands_.erase(it);
    return true;
}

size_t OpenThermAdapter::clearRawCommandResults()
{
    std::lock_guard<std::mutex> lock(mutex_);
    size_t count = 0;
    for (auto it = commands_.begin(); it != commands_.end();) {
        if (it->second.complete) { it = commands_.erase(it); ++count; }
        else ++it;
    }
    return count;
}

bool OpenThermAdapter::isOnline() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    uint64_t now = (uint64_t)esp_timer_get_time() / 1000;
    return has_response_ && now - last_response_ms_ <= 2000;
}

bool OpenThermAdapter::readData(SensorDataMap &out)
{
    std::lock_guard<std::mutex> lock(mutex_);
    uint64_t now = (uint64_t)esp_timer_get_time() / 1000;
    out["online"] = has_response_ && now - last_response_ms_ <= 2000 ? 1 : 0;
    out["ot-ch-active"] = (last_slave_status_ & 0x02) ? 1 : 0;
    out["ot-dhw-active"] = (last_slave_status_ & 0x04) ? 1 : 0;
    out["ot-flame"] = (last_slave_status_ & 0x08) ? 1 : 0;
    out["ot-oem-fault-code"] = (last_fault_response_ >> 8) & 0xFF;
    for (unsigned int bit = 0; bit < OPENTHERM_STATUS_ATTRIBUTE_COUNT; ++bit) {
        // Отопление (бит 0) и ГВС (бит 1) всегда публикуются для HOMEd,
        // остальные статусные флаги — только если включена видимость в карточке.
        if (bit > 1 && !(cfg_.opentherm_status_visible & (1u << bit))) continue;
        bool value = bit == 7 ? scheduler_.immergas_fix :
            (scheduler_.heartbeat_data & (1u << (bit + 8))) != 0;
        out[OPENTHERM_STATUS_ATTRIBUTES[bit]] = value ? 1 : 0;
    }
    for (size_t i = 0; i < samples_.size(); ++i) {
        const auto &p = cfg_.opentherm_parameters[i];
        const auto &sample = samples_[i];
        uint64_t max_age = std::max<uint64_t>((uint64_t)p.interval_ms * 2, 3000);
        bool valid = sample.valid && now - sample.updated_ms <= max_age;
        out[p.name + "_valid"] = valid ? 1 : 0;
        if (p.periodic_write) {
            uint16_t target = entries_[i].data;
            out[p.name] = (float)opentherm_decode_value(p.format, target);
            out[p.name + "_raw"] = target;
            if (p.format == "bytes" || p.format == "flags") {
                out[p.name + "_high"] = target >> 8;
                out[p.name + "_low"] = target & 255;
            }
            if (sample.has_value) out[p.name + "_age_ms"] = (float)(now - sample.updated_ms);
            continue;
        }
        if (!sample.has_value) continue;
        out[p.name + "_raw"] = sample.raw;
        out[p.name + "_age_ms"] = (float)(now - sample.updated_ms);
        if (valid && p.format == "f8.8") out[p.name] = (float)ot_decode_f88(sample.raw);
        else if (valid && p.format == "s16") out[p.name] = sample.raw < 0x8000 ? sample.raw : (int)sample.raw - 65536;
        else if (valid) out[p.name] = sample.raw;
        if (valid && (p.format == "bytes" || p.format == "flags")) {
            out[p.name + "_high"] = sample.raw >> 8;
            out[p.name + "_low"] = sample.raw & 255;
        }
    }
    return true;
}

bool OpenThermAdapter::readTextData(SensorTextDataMap &out)
{
    std::lock_guard<std::mutex> lock(mutex_);
    uint64_t now = (uint64_t)esp_timer_get_time() / 1000;
    for (size_t i = 0; i < samples_.size(); ++i) {
        const auto &p = cfg_.opentherm_parameters[i];
        const auto &sample = samples_[i];
        uint64_t max_age = std::max<uint64_t>((uint64_t)p.interval_ms * 2, 3000);
        out[p.name + "_status"] = sample.valid && now - sample.updated_ms > max_age
            ? "stale" : sample.status;
    }
    bool fault = (last_slave_status_ & 0x01) || (last_slave_status_ & 0x40);
    if (!fault) {
        out["ot-fault-text"] = "нет";
    } else {
        uint8_t flags = last_fault_response_ & 0x3F;
        std::string text;
        if (flags & 0x01) text += "service_required";
        if (flags & 0x02) text += (text.empty() ? "" : ", ") + std::string("lockout_reset");
        if (flags & 0x04) text += (text.empty() ? "" : ", ") + std::string("low_water_pressure");
        if (flags & 0x08) text += (text.empty() ? "" : ", ") + std::string("gas_fault");
        if (flags & 0x10) text += (text.empty() ? "" : ", ") + std::string("air_fault");
        if (flags & 0x20) text += (text.empty() ? "" : ", ") + std::string("water_overtemp");
        if (text.empty()) text = "fault";
        text += " (" + std::to_string((last_fault_response_ >> 8) & 0xFF) + ")";
        out["ot-fault-text"] = text;
    }
    return !out.empty();
}

void OpenThermAdapter::taskEntry(void *arg)
{
    auto *self = static_cast<OpenThermAdapter *>(arg);
    self->run();
    xSemaphoreGive(self->stopped_);
    vTaskDelete(nullptr);
}

void OpenThermAdapter::run()
{
    while (!stopping_) {
        ot_scheduled_request_t request{};
        bool have_request;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            have_request = ot_scheduler_next(&scheduler_, (uint64_t)esp_timer_get_time() / 1000, &request);
        }
        if (!have_request) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
        uint32_t received_frame = 0;
        bool received = false;
        RawCommandResult result = transact(request.frame, received_frame, received);
        uint64_t now = (uint64_t)esp_timer_get_time() / 1000;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ot_scheduler_finish(&scheduler_, now);
            if (result.has_response) {
                ot_frame_t response;
                ot_reply_status_t status = ot_match_reply(request.frame, result.response, &response);
                if (status == OT_REPLY_READ_ACK || status == OT_REPLY_WRITE_ACK ||
                    status == OT_REPLY_DATA_INVALID || status == OT_REPLY_UNKNOWN_ID) {
                    has_response_ = true;
                    last_response_ms_ = now;
                }
                if (status == OT_REPLY_READ_ACK) {
                    unsigned int id = (request.frame >> 16) & 0xffu;
                    if (id == 0) {
                        last_slave_status_ = response.data & 0xFF;
                        bool fault = (last_slave_status_ & 0x01) || (last_slave_status_ & 0x40);
                        if (fault && !fault_query_pending_) {
                            fault_query_pending_ = ot_scheduler_enqueue_fault_query(&scheduler_);
                        }
                    } else if (request.is_fault_query) {
                        last_fault_response_ = response.data;
                        fault_query_pending_ = false;
                    }
                } else if (request.is_fault_query) {
                    fault_query_pending_ = false;
                }
                if (request.is_poll) {
                    auto &sample = samples_[request.poll_index];
                    bool write = cfg_.opentherm_parameters[request.poll_index].periodic_write;
                    bool superseded = write && (request.frame & 0xffffu) != entries_[request.poll_index].data;
                    sample.status = superseded ? "superseded" : result.status;
                    sample.valid = !superseded &&
                        (write ? status == OT_REPLY_WRITE_ACK : status == OT_REPLY_READ_ACK);
                    if (sample.valid) {
                        sample.raw = response.data;
                        sample.updated_ms = now;
                        sample.has_value = true;
                    }
                }
            } else if (request.is_poll) {
                auto &sample = samples_[request.poll_index];
                bool superseded = cfg_.opentherm_parameters[request.poll_index].periodic_write &&
                    (request.frame & 0xffffu) != entries_[request.poll_index].data;
                sample.status = superseded ? "superseded" : result.status;
                sample.valid = false;
            }
            if (!request.is_poll && !request.is_heartbeat) {
                auto it = commands_.find(request.cookie);
                if (it != commands_.end()) it->second = result;
            }
        }
        if (cfg_.opentherm_log) {
            const OpenThermParameterConfig *parameter = request.is_poll
                ? &cfg_.opentherm_parameters[request.poll_index] : nullptr;
            char response[128];
            if (received) {
                unsigned int data = received_frame & 0xffffu;
                char value[32] = "";
                if (parameter && result.status == "read_ack") {
                    if (parameter->format == "f8.8") {
                        int signed_data = data < 0x8000u ? (int)data : (int)data - 65536;
                        unsigned int magnitude = signed_data < 0 ? (unsigned int)-signed_data : (unsigned int)signed_data;
                        unsigned int thousandths = (magnitude * 1000u + 128u) / 256u;
                        snprintf(value, sizeof(value), " =%s%u.%03u", signed_data < 0 ? "-" : "",
                                 thousandths / 1000u, thousandths % 1000u);
                    } else if (parameter->format == "s16") {
                        snprintf(value, sizeof(value), " =%d", data < 0x8000u ? (int)data : (int)data - 65536);
                    } else if (parameter->format == "u16") {
                        snprintf(value, sizeof(value), " =%u", data);
                    }
                }
                snprintf(response, sizeof(response), "%s id=%u data=0x%04X%s [%s raw=%08lX]",
                         message_name((received_frame >> 28) & 7u), (unsigned int)((received_frame >> 16) & 0xffu),
                         data, value, result.status.c_str(), (unsigned long)received_frame);
            } else {
                snprintf(response, sizeof(response), "%s", result.status.c_str());
            }
            ESP_LOGI(TAG, "%.24s: %s id=%u%s%.24s data=0x%04X -> %s", cfg_.id.c_str(),
                     message_name((request.frame >> 28) & 7u), (unsigned int)((request.frame >> 16) & 0xffu),
                     parameter ? " " : "", parameter ? parameter->name.c_str() : "",
                     (unsigned int)(request.frame & 0xffffu), response);
        }
    }
}

RawCommandResult OpenThermAdapter::transact(uint32_t request, uint32_t &received_frame, bool &received)
{
    RawCommandResult result;
    result.complete = true;
    result.request = request;
    result.status = "transport_error";
    if (!tx_enabled_) {
        esp_err_t enable_error = rmt_enable(tx_);
        if (enable_error != ESP_OK) {
            ESP_LOGE(TAG, "%s: cannot enable TX: %s", cfg_.id.c_str(), esp_err_to_name(enable_error));
            vTaskDelay(pdMS_TO_TICKS(900));
            return result;
        }
        tx_enabled_ = true;
    }
    bool levels[OT_FRAME_HALF_BITS];
    ot_encode_manchester(request, !cfg_.opentherm_tx_invert, levels);
    rmt_symbol_word_t symbols[34]{};
    for (size_t i = 0; i < 34; ++i) {
        symbols[i].level0 = levels[i * 2];
        symbols[i].duration0 = 500;
        symbols[i].level1 = levels[i * 2 + 1];
        symbols[i].duration1 = 500;
    }
    xQueueReset(tx_events_);
    xQueueReset(rx_events_);
    rmt_transmit_config_t tx_cfg{};
    tx_cfg.flags.eot_level = !cfg_.opentherm_tx_invert;
    esp_err_t err = rmt_transmit(tx_, encoder_, symbols, sizeof(symbols), &tx_cfg);
    int64_t tx_end = 0;
    if (err != ESP_OK || xQueueReceive(tx_events_, &tx_end, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGE(TAG, "%s: transmission failed: %s", cfg_.id.c_str(),
                 err == ESP_OK ? "completion timeout" : esp_err_to_name(err));
        ESP_ERROR_CHECK(rmt_disable(tx_));
        tx_enabled_ = false;
        vTaskDelay(pdMS_TO_TICKS(900));
        return result;
    }
    err = rmt_enable(rx_);
    if (err == ESP_OK) rx_enabled_ = true;
    rmt_receive_config_t rx_cfg{};
    rx_cfg.signal_range_min_ns = 1000;
    rx_cfg.signal_range_max_ns = 1500000;
    if (err == ESP_OK) err = rmt_receive(rx_, rx_symbols_, sizeof(rx_symbols_), &rx_cfg);
    if (err != ESP_OK || esp_timer_get_time() - tx_end >= 19000) {
        if (err != ESP_OK)
            ESP_LOGE(TAG, "%s: receive start failed: %s", cfg_.id.c_str(), esp_err_to_name(err));
        else
            ESP_LOGE(TAG, "%s: receive started too late", cfg_.id.c_str());
        if (rx_enabled_) { ESP_ERROR_CHECK(rmt_disable(rx_)); rx_enabled_ = false; }
        vTaskDelay(pdMS_TO_TICKS(850));
        result.status = "receive_start_error";
        return result;
    }
    RxEvent event{};
    bool matched = false;
    if (xQueueReceive(rx_events_, &event, pdMS_TO_TICKS(840)) != pdTRUE) {
        result.status = "timeout";
    } else {
        ot_pulse_t pulses[OT_FRAME_HALF_BITS * 2];
        size_t count = 0;
        if (event.symbols <= sizeof(rx_symbols_) / sizeof(rx_symbols_[0])) {
            for (size_t i = 0; i < event.symbols; ++i) {
                auto symbol = rx_symbols_[i];
                if (symbol.duration0) pulses[count++] = {symbol.duration0, symbol.level0 != 0};
                if (symbol.duration1) pulses[count++] = {symbol.duration1, symbol.level1 != 0};
            }
        }
        uint32_t response;
        uint64_t duration = 0;
        for (size_t i = 0; i < count; ++i) duration += pulses[i].duration_us;
        int64_t start_after_tx = event.time_us - (int64_t)duration - tx_end;
        if (!ot_decode_manchester(pulses, count, cfg_.opentherm_rx_invert, &response)) {
            result.status = "bad_frame";
        } else {
            received_frame = response;
            received = true;
            if (start_after_tx < 18000 || start_after_tx > 803000) {
                result.status = "bad_timing";
            } else {
                result.response = response;
                result.has_response = true;
                ot_reply_status_t status = ot_match_reply(request, response, nullptr);
                result.status = reply_name(status);
                matched = status == OT_REPLY_READ_ACK || status == OT_REPLY_WRITE_ACK ||
                          status == OT_REPLY_DATA_INVALID || status == OT_REPLY_UNKNOWN_ID;
            }
        }
    }
    if (rx_enabled_) { ESP_ERROR_CHECK(rmt_disable(rx_)); rx_enabled_ = false; }
    if (!matched) {
        int64_t remaining = tx_end + 840000 - esp_timer_get_time();
        if (remaining > 0) vTaskDelay(pdMS_TO_TICKS((remaining + 9999) / 1000));
    }
    return result;
}
