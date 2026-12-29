#include "onewire_shared.h"
#include "onewire_bus.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "soc/soc_caps.h"
#if SOC_RMT_SUPPORTED
#include "onewire_bus_impl_rmt.h"
#endif

#include <map>
#include <mutex>

static const char *TAG = "onewire_shared";

enum class OwBackend { UART, RMT };

struct BusEntry {
    onewire_bus_handle_t handle = nullptr;
    int refs = 0;
    int uart_port_num = -1;
    OwBackend backend = OwBackend::UART;
};

static std::mutex g_mtx;
static std::map<int, BusEntry> g_buses;   /* ключ — пин GPIO */
static std::map<int, int64_t> g_last_res_warn_us; /* throttle для сообщений об отсутствии ресурсов */

/* UART порты, которые можно использовать для 1-Wire.
   UART_NUM_0 обычно занят консолью/логами, поэтому не трогаем.
   На ESP32-C6 в обычном UART-драйвере доступны только UART_NUM_0 и UART_NUM_1,
   поэтому для 1-Wire остаётся один порт — UART_NUM_1. */
static const int s_uart_candidates[] = { UART_NUM_1 };

static int allocate_uart_port(void)
{
    for (int port : s_uart_candidates) {
        bool used = false;
        for (const auto &kv : g_buses) {
            if (kv.second.uart_port_num == port) {
                used = true;
                break;
            }
        }
        if (!used) {
            return port;
        }
    }
    return -1;
}

static bool should_warn_resource(int gpio)
{
    const int64_t now_us = esp_timer_get_time();
    auto it = g_last_res_warn_us.find(gpio);
    if (it == g_last_res_warn_us.end() || (now_us - it->second) > 5 * 60 * 1000000LL) {
        g_last_res_warn_us[gpio] = now_us;
        return true;
    }
    return false;
}

const OnewireDescriptor *onewire_shared_ensure(const SensorConfig &cfg)
{
    if (cfg.gpio < 0) {
        ESP_LOGW(TAG, "не задан пин 1-Wire");
        return nullptr;
    }

    std::lock_guard<std::mutex> lock(g_mtx);

    auto it = g_buses.find(cfg.gpio);
    if (it == g_buses.end()) {
        BusEntry ne;
        onewire_bus_config_t bus_cfg = {
            .bus_gpio_num = cfg.gpio,
            .flags = { .en_pull_up = true },   /* внутренняя подтяжка, если на плате нет внешней */
        };

        int uart_port = allocate_uart_port();
        if (uart_port >= 0) {
            onewire_bus_uart_config_t uart_cfg = {
                .uart_port_num = uart_port,
            };

            if (onewire_new_bus_uart(&bus_cfg, &uart_cfg, &ne.handle) != ESP_OK) {
                ESP_LOGW(TAG, "не удалось открыть 1-Wire шину на GPIO %d (UART %d)", cfg.gpio, uart_port);
                return nullptr;
            }
            ne.uart_port_num = uart_port;
            ne.backend = OwBackend::UART;
        }
#if SOC_RMT_SUPPORTED
        else {
            /* UART закончились — пробуем RMT. На ESP32-C6 (и других чипах с RMT)
               каждая шина занимает одну пару TX/RX каналов, чего обычно достаточно
               для второй/третьей 1-Wire линии. */
            onewire_bus_rmt_config_t rmt_cfg = {
                .max_rx_bytes = 64,   /* достаточно для ROM (8 байт) и scratchpad DS18B20 (9 байт) */
            };

            if (onewire_new_bus_rmt(&bus_cfg, &rmt_cfg, &ne.handle) != ESP_OK) {
                if (should_warn_resource(cfg.gpio)) {
                    ESP_LOGW(TAG, "нет свободного UART-порта и не удалось открыть RMT для 1-Wire шины на GPIO %d", cfg.gpio);
                }
                return nullptr;
            }
            ne.uart_port_num = -1;
            ne.backend = OwBackend::RMT;
        }
#else
        else {
            if (should_warn_resource(cfg.gpio)) {
                ESP_LOGW(TAG, "нет свободного UART-порта для 1-Wire шины на GPIO %d", cfg.gpio);
            }
            return nullptr;
        }
#endif

        /* Повторно включить подтяжку: драйвер шины мог сбросить
           GPIO-конфигурацию, а для 1-Wire на однопроводной линии подтяжка
           критична. */
        gpio_set_pull_mode((gpio_num_t)cfg.gpio, GPIO_PULLUP_ONLY);
        if (ne.backend == OwBackend::UART) {
            ESP_LOGI(TAG, "1-Wire шина на GPIO %d открыта через UART %d", cfg.gpio, ne.uart_port_num);
        } else {
            ESP_LOGI(TAG, "1-Wire шина на GPIO %d открыта через RMT", cfg.gpio);
        }
        /* Общий инкремент ниже добавит первую ссылку и для новой шины. */
        ne.refs = 0;
        g_buses[cfg.gpio] = ne;
        it = g_buses.find(cfg.gpio);
    }
    it->second.refs++;

    OnewireDescriptor *desc = new OnewireDescriptor();
    desc->gpio = cfg.gpio;
    desc->uart_port_num = it->second.uart_port_num;
    desc->handle = it->second.handle;
    return desc;
}

void onewire_shared_release(const OnewireDescriptor *desc)
{
    if (!desc) return;
    std::lock_guard<std::mutex> lock(g_mtx);
    auto it = g_buses.find(desc->gpio);
    if (it != g_buses.end() && --it->second.refs <= 0) {
        onewire_bus_del(it->second.handle);
        g_buses.erase(it);
    }
    delete desc;
}

void onewire_shared_reset(void)
{
    std::lock_guard<std::mutex> lock(g_mtx);
    for (auto &kv : g_buses) onewire_bus_del(kv.second.handle);
    g_buses.clear();
}
