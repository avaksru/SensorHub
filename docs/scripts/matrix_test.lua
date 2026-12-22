-- Проверка матрицы WS2812 8x8, вход данных на GPIO4.
-- Сохраните как matrix_test.lua в разделе «Скрипты» и нажмите «Тест».
-- При необходимости измените layout: snake, rows, snake_col или cols.
-- Яркость ограничена 10%; питание матрицы должно соответствовать её току.

local started = false
local colors = {
  {255, 0, 0},
  {0, 255, 0},
  {0, 0, 255},
  {255, 255, 255},
}

function on_update()
  if not started then
    rgb_setup{
      mode = "ws2812", pin = 4,
      cols = 8, rows = 8, layout = "snake",
      brightness = 10, power = true
    }
    rgb_effect("fx:matrix_test", 0)
    started = true
  end
  return {value = 1, label = "Matrix test"}
end

function on_frame(fx)
  local cycle = 4 * 1000 + fx.count * 150
  local t = fx.t % cycle
  if t < 4000 then
    local c = colors[math.floor(t / 1000) + 1]
    fx.clear(c[1], c[2], c[3])
  else
    fx.clear(0, 0, 0)
    local i = math.floor((t - 4000) / 150)
    fx.set(i, 255, 255, 255)
  end
end
