-- Сохраните как builtin_led_effects.lua в разделе «Скрипты» и нажмите «Тест».
-- Для автоматического запуска после перезагрузки назначьте файл Lua-элементу.
-- Создайте виртуальный переключатель с ID LED-on: 1 — включено, 0 — выключено.
local initialized = false
local lastState = nil
local count = 0
local bright = 20

function on_update()
  local state = virtual_get("LED-on")
  if state ~= 0 and state ~= 1 then
    error("Создайте виртуальный переключатель LED-on со значением 0 или 1")
  end

  if not initialized then
    rgb_setup{
      mode = "ws2812", pin = 4, cols = 8, rows = 8,
      layout = "snake", brightness = 20, gamma = true
      -- Другие layout: "rows", "snake_col", "cols"; также доступны flipx и flipy.
    }
    initialized = true
  end

  if state ~= lastState then
    if state == 1 then
      count = 0
      bright = 20
      -- Выберите один эффект:
      -- Пока переключатель включён, яркость изменяется циклом ниже.
      rgb_effect("aurora", {period = 8000, brightness = 30, gamma = true})
      -- rgb_effect("aurora_warm", {period = 8000, brightness = 30, gamma = true})
      -- rgb_effect("fire", {frequency = 0.5, brightness = 20})
      -- rgb_effect("lava", {period = 8000, brightness = 30})
      -- rgb_effect("waterfall", {period = 8000, brightness = 30})
      -- rgb_effect("ripple", {period = 8000, brightness = 30})
      -- rgb_effect("wave_2d", {period = 8000, brightness = 40})
      -- rgb_effect("rainbow_waves", {period = 4000, brightness = 20})
      -- rgb_effect("sunrise", {duration = 60000, brightness = 30})
      -- rgb_effect("sunset", {duration = 60000, brightness = 30})
      -- rgb_effect("stairs_on", {duration = 4000, steps = 8, color = "#ffcc88"})
      -- rgb_effect("stairs_off", {duration = 4000, steps = 8, reverse = true})
      -- rgb_effect("fadein", {duration = 2000, color = "#ffcc88", brightness = 20})
      -- rgb_effect("fadeout", {duration = 2000})
    else
      rgb_effect("fadeout", {duration = 5000})
    end
    lastState = state
  end

  if state == 1 then
    count = count + 1
    if count <= 15 then
      bright = bright + 2
    else
      bright = bright - 2
    end
    if count == 30 then count = 0 end
    rgb_brightness(bright)
    log(bright, count)
  end

  return {value = state, label = "LED effect"}
end
