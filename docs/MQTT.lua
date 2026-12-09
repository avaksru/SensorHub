local timeout_ms = 20000

local ok, err = mqtt_subscribe("/SensorHUB/fd/custom/6055F9F6F754")
if not ok then
  log("Ошибка MQTT-подписки: " .. tostring(err))
end

function on_mqtt_message(topic, payload, data)
  local humidity = data and data.SCD40x and data.SCD40x.humidity
  if type(humidity) == "number" then
    state.humidity = humidity
    state.humidity_received_at = time_ms()
  end
end

function on_update()
  local received_at = state.humidity_received_at  or 0
  local lastT = (time_ms() - received_at)/1000
  if received_at ~= nil and time_ms() - received_at <= timeout_ms then
    return { humidity = state.humidity, valid = 1, last = lastT }
  end

  state.humidity = nil
  return { valid = 0, last = lastT }
end
