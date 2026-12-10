-- Пример Lua-скрипта SensorHub: погода из wttr.in
-- Сохраните файл в /littlefs/scripts/wttr_weather.lua и назначьте элементу с driver="lua".

local CITY = "уфа"
local URL = "https://wttr.in/" .. url_encode(CITY) .. "?format=j2"

function on_update()
    if not wifi_connected() then
        return { value = -1, error = "no WiFi" }
    end

    -- http_get возвращает: тело ответа, HTTP-код, текст ошибки (nil при успехе)
    local body, code, err = http_get(URL, { timeout_ms = 10000, max_size = 8192 })
    if not body then
        log("http_get failed: " .. tostring(err))
        return { value = -1, error = tostring(err) }
    end

    if err then
        log("wttr.in HTTP " .. tostring(code) .. ": " .. tostring(err))
    end

    local data = json_decode(body)
    local temp = -999
    local desc = ""

    if data and data.current_condition and data.current_condition[1] then
        local cur = data.current_condition[1]
        temp = tonumber(cur.temp_C) or -999
        desc = tostring(cur.weatherDesc and cur.weatherDesc[1] and cur.weatherDesc[1].value or "")
    end

    return {
        temperature = temp,
        weather = desc,
        http_code = code
    }
end
