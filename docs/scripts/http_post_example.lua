-- Пример Lua-скрипта SensorHub: POST-запрос с JSON-телом
-- Сохраните файл в /littlefs/scripts/http_post_example.lua и назначьте элементу с driver="lua".

local URL = "https://httpbin.org/post"

function on_update()
    if not wifi_connected() then
        return { value = -1, error = "no WiFi" }
    end

    local payload = json_encode({
        device = self.id,
        tick = tick,
        temperature = 23.5
    })

    -- http_post возвращает: тело ответа, HTTP-код, текст ошибки (nil при успехе)
    local body, code, err = http_post(URL, payload, {
        timeout_ms = 10000,
        max_size = 4096,
        headers = { ["Content-Type"] = "application/json" }
    })

    if not body then
        log("http_post failed: " .. tostring(err))
        return { value = -1, error = tostring(err) }
    end

    if err then
        log("POST HTTP " .. tostring(code) .. ": " .. tostring(err))
        return { value = 0, http_code = code, error = err }
    end

    return { value = 1, http_code = code }
end
