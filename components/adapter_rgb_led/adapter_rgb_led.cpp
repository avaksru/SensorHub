#include "adapter_rgb_led.h"
#include "virtual_state.h"
#include "cJSON.h"
#include "ledc_shared.h"
#include "driver/ledc.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "driver/gpio.h"
#include "soc/soc_caps.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#ifndef SOC_RMT_MEM_WORDS_PER_CHANNEL
#define SOC_RMT_MEM_WORDS_PER_CHANNEL 64
#endif

namespace {
constexpr int kPwmFrequency = 5000;
constexpr uint32_t kRmtHz = 10000000;

struct WsEncoder {
    rmt_encoder_t base;
    rmt_encoder_handle_t bytes = nullptr;
};

size_t wsEncode(rmt_encoder_t *encoder, rmt_channel_handle_t channel,
                const void *data, size_t size, rmt_encode_state_t *state) {
    auto *ws = reinterpret_cast<WsEncoder *>(encoder);
    return ws->bytes->encode(ws->bytes, channel, data, size, state);
}
esp_err_t wsReset(rmt_encoder_t *encoder) {
    auto *ws = reinterpret_cast<WsEncoder *>(encoder);
    return ws->bytes ? rmt_encoder_reset(ws->bytes) : ESP_OK;
}
esp_err_t wsDelete(rmt_encoder_t *encoder) {
    auto *ws = reinterpret_cast<WsEncoder *>(encoder);
    if (ws->bytes) rmt_del_encoder(ws->bytes);
    free(ws);
    return ESP_OK;
}
}

RgbLedAdapter::~RgbLedAdapter() { releaseHardware(); }

void RgbLedAdapter::releaseHardware() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (rmt_channel_) {
        rmt_disable(static_cast<rmt_channel_handle_t>(rmt_channel_));
        rmt_del_channel(static_cast<rmt_channel_handle_t>(rmt_channel_));
        rmt_channel_ = nullptr;
    }
    if (rmt_encoder_) {
        rmt_del_encoder(static_cast<rmt_encoder_handle_t>(rmt_encoder_));
        rmt_encoder_ = nullptr;
    }
    free(ws_frame_);
    ws_frame_ = nullptr;
    for (int &channel : pwm_channels_) {
        if (channel >= 0) ledc_shared_release_channel(channel);
        channel = -1;
    }
    if (pwm_timer_ >= 0) ledc_shared_release_timer(pwm_timer_);
    pwm_timer_ = -1;
    initialized_ = false;
}

bool RgbLedAdapter::init(const SensorConfig &cfg) {
    cfg_ = cfg;
    if (cfg.rgb_mode == "pwm") {
        const int pins[3] = {cfg.rgb_r_gpio, cfg.rgb_g_gpio, cfg.rgb_b_gpio};
        if (pins[0] < 0 || pins[1] < 0 || pins[2] < 0 ||
            pins[0] == pins[1] || pins[0] == pins[2] || pins[1] == pins[2]) return false;
        pwm_timer_ = ledc_shared_claim_timer(kPwmFrequency, &pwm_bits_);
        if (pwm_timer_ < 0) return false;
        for (int i = 0; i < 3; ++i) {
            pwm_channels_[i] = ledc_shared_claim_channel(pins[i]);
            if (pwm_channels_[i] < 0) { releaseHardware(); return false; }
            ledc_shared_bind_timer(pwm_channels_[i], pwm_timer_);
            ledc_channel_config_t channel = {};
            channel.gpio_num = pins[i];
            channel.speed_mode = LEDC_LOW_SPEED_MODE;
            channel.channel = (ledc_channel_t)pwm_channels_[i];
            channel.timer_sel = (ledc_timer_t)pwm_timer_;
            channel.duty = 0;
            if (ledc_channel_config(&channel) != ESP_OK) { releaseHardware(); return false; }
        }
    } else {
        if (cfg.gpio < 0 || cfg.rgb_count < 1 || cfg.rgb_count > 512) return false;
        ws_frame_ = (uint8_t *)calloc((size_t)cfg.rgb_count, 3);
        if (!ws_frame_) return false;
        rmt_tx_channel_config_t channel = {};
        channel.gpio_num = (gpio_num_t)cfg.gpio;
        channel.clk_src = RMT_CLK_SRC_DEFAULT;
        channel.resolution_hz = kRmtHz;
        channel.mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL;
        channel.trans_queue_depth = 1;
        rmt_channel_handle_t handle = nullptr;
        if (rmt_new_tx_channel(&channel, &handle) != ESP_OK) { releaseHardware(); return false; }
        rmt_channel_ = handle;
        if (rmt_enable(handle) != ESP_OK) { releaseHardware(); return false; }
        auto *encoder = (WsEncoder *)calloc(1, sizeof(WsEncoder));
        if (!encoder) { releaseHardware(); return false; }
        rmt_bytes_encoder_config_t bytes = {};
        bytes.bit0 = {3, 1, 9, 0};
        bytes.bit1 = {8, 1, 6, 0};
        bytes.flags.msb_first = 1;
        if (rmt_new_bytes_encoder(&bytes, &encoder->bytes) != ESP_OK) {
            free(encoder); releaseHardware(); return false;
        }
        encoder->base.encode = wsEncode;
        encoder->base.reset = wsReset;
        encoder->base.del = wsDelete;
        rmt_encoder_ = &encoder->base;
    }

    power_ = false;
    brightness_ = cfg.rgb_brightness;
    red_ = green_ = blue_ = 255;
    std::string raw;
    if (cfg.persist && virtual_state_get(cfg.id, raw)) {
        cJSON *saved = cJSON_Parse(raw.c_str());
        if (saved) {
            cJSON *value = cJSON_GetObjectItem(saved, "power");
            if (cJSON_IsBool(value)) power_ = cJSON_IsTrue(value);
            value = cJSON_GetObjectItem(saved, "brightness");
            if (cJSON_IsNumber(value) && value->valuedouble >= 0 && value->valuedouble <= 100)
                brightness_ = (float)value->valuedouble;
            value = cJSON_GetObjectItem(saved, "red"); if (cJSON_IsNumber(value)) red_ = (uint8_t)value->valueint;
            value = cJSON_GetObjectItem(saved, "green"); if (cJSON_IsNumber(value)) green_ = (uint8_t)value->valueint;
            value = cJSON_GetObjectItem(saved, "blue"); if (cJSON_IsNumber(value)) blue_ = (uint8_t)value->valueint;
            cJSON_Delete(saved);
        }
    }
    initialized_ = true;
    return apply();
}

bool RgbLedAdapter::apply() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!initialized_ && !rmt_channel_ && pwm_channels_[0] < 0) return false;
    const float scale = power_ ? brightness_ / 100.0f : 0.0f;
    const uint8_t rgb[3] = {red_, green_, blue_};
    if (cfg_.rgb_mode == "pwm") {
        for (int i = 0; i < 3; ++i) {
            uint32_t duty = (uint32_t)std::lround((double)rgb[i] * scale * ((1u << pwm_bits_) - 1) / 255.0);
            if (cfg_.invert) duty = ((1u << pwm_bits_) - 1) - duty;
            if (ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)pwm_channels_[i], duty) != ESP_OK ||
                ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)pwm_channels_[i]) != ESP_OK) return false;
        }
    } else {
        for (int i = 0; i < cfg_.rgb_count; ++i) {
            ws_frame_[i * 3] = (uint8_t)std::lround(green_ * scale);
            ws_frame_[i * 3 + 1] = (uint8_t)std::lround(red_ * scale);
            ws_frame_[i * 3 + 2] = (uint8_t)std::lround(blue_ * scale);
        }
        rmt_transmit_config_t tx = {};
        tx.loop_count = 0;
        auto channel = static_cast<rmt_channel_handle_t>(rmt_channel_);
        if (rmt_transmit(channel, static_cast<rmt_encoder_handle_t>(rmt_encoder_), ws_frame_,
                         (size_t)cfg_.rgb_count * 3, &tx) != ESP_OK ||
            rmt_tx_wait_all_done(channel, 100) != ESP_OK) return false;
        esp_rom_delay_us(80);
    }
    return true;
}

bool RgbLedAdapter::readData(SensorDataMap &out) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!initialized_) return false;
    out["state"] = power_ ? 1.0f : 0.0f;
    out["level"] = brightness_;
    out["red"] = red_; out["green"] = green_; out["blue"] = blue_;
    return true;
}
bool RgbLedAdapter::readTextData(SensorTextDataMap &out) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!initialized_) return false;
    char color[8]; snprintf(color, sizeof(color), "#%02x%02x%02x", red_, green_, blue_);
    out["color"] = color;
    return true;
}
bool RgbLedAdapter::setControl(int value) { return setRgbControl(true, value != 0, false, 0, false, 0, 0, 0); }
bool RgbLedAdapter::setRgbControl(bool powerSet, bool power, bool brightnessSet, float brightness,
                                  bool colorSet, uint8_t red, uint8_t green, uint8_t blue) {
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!initialized_ || (brightnessSet && (!std::isfinite(brightness) || brightness < 0 || brightness > 100))) return false;
        if (powerSet) power_ = power;
        if (brightnessSet) brightness_ = brightness;
        if (colorSet) { red_ = red; green_ = green; blue_ = blue; }
    }
    return apply();
}
