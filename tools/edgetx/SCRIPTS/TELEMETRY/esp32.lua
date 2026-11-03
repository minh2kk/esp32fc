-- Màn hình telemetry cho ESP32-S3 FC trên tay EdgeTX màn đen trắng 128x64 (Radiomaster Pocket, Zorro, TX12, Boxer...)
-- Chép vào thẻ SD: /SCRIPTS/TELEMETRY/esp32.lua
-- Bật: Model -> Display (Telemetry screens) -> Screen 1: Script -> esp32. Ngoài màn hình chính giữ nút PAGE / TELE để xem.
--
-- Dùng các cảm biến CRSF do FC gửi (Model -> Telemetry -> Discover new sensors):
--   FM (chế độ + "57m@4" khoảng cách / hướng về home kiểu kim đồng hồ, xen kẽ "3:20" thời gian pin còn lại),
--   RxBt (V mỗi cell khi CRSF_CELL_V = 1), Bat%, Alt, VSpd, GSpd, Sats, Roll, Ptch; RQly / 1RSS / TPWR do receiver gửi.
-- Không có cảm biến nào thì hiện "--". Chỉ đọc, không gửi gì ra.

local home, clock, remain = "--", nil, "--"
local lastFm = ""

-- "POSH 57m@4" / "RTH 1.2k@11" / "POSH 3:20" / "ANGL*"
local function parseFm(fm)
  if type(fm) ~= "string" or fm == "" then return "--" end
  if fm == lastFm then return string.match(fm, "^(%S+)") or fm end
  lastFm = fm
  local mode, rest = string.match(fm, "^(%S+)%s*(.*)$")
  if rest and rest ~= "" then
    local d, c = string.match(rest, "^(%S+)@(%d+)$")
    if d then home = d; clock = tonumber(c) else remain = rest end
  end
  return mode or fm
end

local function fmt(f, v)
  if type(v) ~= "number" then return "--" end
  if string.find(f, "%d", 1, true) then v = math.floor(v + 0.5) end   -- %d cần số nguyên (Lua 5.3+ báo lỗi với số thực)
  return string.format(f, v)
end

-- mũi tên chỉ hướng về home: 12 giờ = thẳng trước mũi máy
local function arrow(cx, cy, r, c)
  if not c then return end
  local a = math.rad(c * 30)
  local dx, dy = math.sin(a), -math.cos(a)
  local tx, ty = cx + dx * r, cy + dy * r
  lcd.drawLine(cx - dx * r, cy - dy * r, tx, ty, SOLID, FORCE)
  local lx, ly = tx - dx * 4 - dy * 3, ty - dy * 4 + dx * 3
  local rx, ry = tx - dx * 4 + dy * 3, ty - dy * 4 - dx * 3
  lcd.drawLine(tx, ty, lx, ly, SOLID, FORCE)
  lcd.drawLine(tx, ty, rx, ry, SOLID, FORCE)
end

-- đường chân trời nhỏ từ Roll / Ptch (độ)
local function horizon(x, y, w, h, roll, pitch)
  lcd.drawRectangle(x, y, w, h, SOLID)
  if type(roll) ~= "number" or type(pitch) ~= "number" then return end
  local cx, cy = x + w / 2, y + h / 2 + math.max(-h / 2 + 1, math.min(h / 2 - 1, pitch * h / 60))
  local a = math.rad(roll)
  local dx, dy = math.cos(a) * (w / 2 - 1), -math.sin(a) * (w / 2 - 1)
  lcd.drawLine(cx - dx, cy - dy, cx + dx, cy + dy, SOLID, FORCE)
  lcd.drawLine(x + w / 2 - 2, y + h / 2, x + w / 2 + 2, y + h / 2, SOLID, FORCE)
end

local function run(event)
  lcd.clear()
  local mode = parseFm(getValue("FM"))
  local armed = lastFm ~= "" and not string.find(lastFm, "*", 1, true)
  local rq, rss, tp = getValue("RQly"), getValue("1RSS"), getValue("TPWR")

  -- dòng trên: chế độ (đảo màu khi đã ARM) + chất lượng sóng
  lcd.drawText(0, 0, mode, armed and INVERS or 0)
  local low = type(rq) == "number" and rq < 70
  lcd.drawText(LCD_W, 0, fmt("LQ%d", rq) .. " " .. fmt("%ddB", rss), RIGHT + SMLSIZE + (low and BLINK or 0))

  -- pin: V mỗi cell (lớn), % ; nhấp nháy khi thấp
  local v = getValue("RxBt")
  local cellV = v
  if type(v) == "number" and v > 5 then cellV = nil end            -- đang gửi cả pin (CRSF_CELL_V = 0)
  local bflag = DBLSIZE + ((type(cellV) == "number" and cellV > 0 and cellV < 3.5) and BLINK or 0)
  lcd.drawText(0, 11, type(cellV) == "number" and string.format("%.1fV", cellV) or fmt("%.1fV", v), bflag)
  lcd.drawText(0, 29, fmt("%d%%", getValue("Bat%")) .. "  " .. remain, SMLSIZE)

  -- độ cao + vario
  local alt, vs = getValue("Alt"), getValue("VSpd")
  lcd.drawText(LCD_W - 1, 11, fmt("%.1fm", alt), MIDSIZE + RIGHT)
  local vsTxt = type(vs) == "number" and string.format("%+.1fm/s", vs) or "--"
  lcd.drawText(LCD_W - 1, 25, vsTxt, SMLSIZE + RIGHT)

  -- đường chân trời giữa màn hình
  horizon(56, 11, 22, 22, getValue("Roll"), getValue("Ptch"))

  -- dòng dưới: home (khoảng cách + mũi tên), tốc độ, vệ tinh, công suất phát
  lcd.drawLine(0, 37, LCD_W - 1, 37, SOLID, FORCE)
  lcd.drawText(0, 41, "Home", SMLSIZE)
  lcd.drawText(0, 49, home, MIDSIZE)
  arrow(52, 51, 9, clock)
  local sats = getValue("Sats")
  lcd.drawText(LCD_W - 1, 41, fmt("%d sat", sats), SMLSIZE + RIGHT + ((type(sats) == "number" and sats < 6) and BLINK or 0))
  lcd.drawText(LCD_W - 1, 49, fmt("%.0fkm/h", getValue("GSpd")), SMLSIZE + RIGHT)
  lcd.drawText(LCD_W - 1, 57, fmt("%dmW", tp), SMLSIZE + RIGHT)
  return 0
end

return { run = run }
