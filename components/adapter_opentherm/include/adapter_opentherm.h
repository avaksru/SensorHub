#pragma once

#include "sensor_abstraction.h"
#include "opentherm_scheduler.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_rx.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include <atomic>
#include <mutex>
#include <vector>

class OpenThermAdapter final : public GenericSensor {
public:
    ~OpenThermAdapter() override;
    bool init(const SensorConfig &cfg) override;
    bool readData(SensorDataMap &out) override;
    bool readTextData(SensorTextDataMap &out) override;
    std::string id() const override { return cfg_.id; }
    uint32_t intervalMs() const override { return cfg_.poll_interval_ms; }
    bool isOnline() const override;
    bool isInitialized() const override { return initialized_; }
    void shutdown() override;
    void waitForShutdown() override;
    bool requestRaw(unsigned int type, unsigned int id, unsigned int data,
                    uint32_t &ticket, std::string &error) override;
    bool requestOpenThermStatus(unsigned int bit, bool value, uint32_t &ticket,
                                std::string &error) override;
    bool setOpenThermParameter(const std::string &attribute, double value, double &actual,
                               std::string &error) override;
    bool rawCommandResult(uint32_t ticket, RawCommandResult &result, bool consume) override;
    size_t clearRawCommandResults() override;

private:
    struct Sample {
        uint16_t raw = 0;
        uint64_t updated_ms = 0;
        bool has_value = false;
        bool valid = false;
        std::string status = "waiting";
    };
    struct RxEvent {
        size_t symbols;
        int64_t time_us;
    };

    static void taskEntry(void *arg);
    static bool txDone(rmt_channel_handle_t, const rmt_tx_done_event_data_t *, void *arg);
    static bool rxDone(rmt_channel_handle_t, const rmt_rx_done_event_data_t *event, void *arg);
    void run();
    RawCommandResult transact(uint32_t request, uint32_t &received_frame, bool &received);
    void releaseResources();
    uint32_t allocateTicket();

    SensorConfig cfg_;
    mutable std::mutex mutex_;
    std::vector<ot_poll_entry_t> entries_;
    std::vector<Sample> samples_;
    ot_scheduler_t scheduler_{};
    std::map<uint32_t, RawCommandResult> commands_;
    uint64_t last_response_ms_ = 0;
    bool has_response_ = false;
    uint8_t last_slave_status_ = 0;
    uint16_t last_fault_response_ = 0;
    bool fault_query_pending_ = false;
    bool initialized_ = false;
    std::atomic<bool> stopping_{false};
    TaskHandle_t task_ = nullptr;
    SemaphoreHandle_t stopped_ = nullptr;
    QueueHandle_t tx_events_ = nullptr;
    QueueHandle_t rx_events_ = nullptr;
    rmt_channel_handle_t tx_ = nullptr;
    rmt_channel_handle_t rx_ = nullptr;
    rmt_encoder_handle_t encoder_ = nullptr;
    bool tx_enabled_ = false;
    bool rx_enabled_ = false;
    rmt_symbol_word_t rx_symbols_[68]{};
};
