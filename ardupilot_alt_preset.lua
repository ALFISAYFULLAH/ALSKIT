--[[
  SAFMC 2027 — ArduCopter Altitude Preset Switch (0.20m Pickup / 1.00m Cruise)
  Simpan ke SD card Flight Controller: APM/scripts/alt_preset.lua
  Wajib aktifkan: SCR_ENABLE = 1 (lalu reboot FC)

  Hardware:
  - Downward Laser/ToF Rangefinder (mis. TF-Luna / TFMini-S / VL53L1X)
  - RNGFND1_ORIENT = 25 (Downward), pasang di lengan luar (JANGAN di atas hex ring magnet!)
  - Rekomendasi mode: ALT_HOLD (atau LOITER jika pakai Optical Flow)

  Switch RC (contoh CH7, 3-posisi):
  - LOW  (< 1300 / -1)   : MANUAL (pilot pegang throttle sendiri)
  - MID  (1300-1700 / 0) : PRESET 1.00 m (Cruise)
  - HIGH (> 1700 / +1)   : PRESET 0.15 m (Pickup)

  PERINGATAN: WAJIB tes di SITL / Mission Planner dulu sebelum terbang asli!
--]]

local RC_SW_CH     = 7      -- Channel switch 3-posisi di remote (CH7)
local THR_CH       = 3      -- Channel throttle
local MODE_ALTHOLD = 2      -- ArduCopter ALT_HOLD = 2
local MODE_LOITER  = 5      -- ArduCopter LOITER  = 5
local RNG_DOWN     = 25     -- Orientasi menghadap bawah

local ALT_CRUISE_M = 1.00   -- Target tinggi cruise (m) — switch 0 / MID
local ALT_PICKUP_M = 0.15   -- Target tinggi pickup (m) — switch +1 / HIGH
local RNG_OFFSET_M = 0.00   -- Koreksi jika sensor dipasang lebih tinggi dari skid/magnet (m)

-- Tuning controller sederhana (mulai pelan dulu!)
local KP_Z         = 220    -- PWM per meter error (mis. 0.5m error -> +110 PWM dari 1500)
local MAX_OFFSET   = 260    -- Maks deviasi throttle dari 1500 PWM (±260 -> 1240..1760)
local MAX_SPIKE_M  = 0.35   -- Abaikan lonjakan jarak >35 cm dalam 1 tick (mis. kena beanbag)
local LOOP_MS      = 50     -- 20 Hz

local thr_ch = rc:get_channel(THR_CH)
local last_dist = nil
local last_state = "MANUAL"

local function release_override()
  if thr_ch then
    thr_ch:set_override(0) -- 0 = lepas override segera
  end
end

local function clamp(v, lo, hi)
  if v < lo then return lo end
  if v > hi then return hi end
  return v
end

local function update()
  -- Hanya aktif saat ARMED & di mode ALT_HOLD / LOITER
  local mode = vehicle:get_mode()
  if not arming:is_armed() or (mode ~= MODE_ALTHOLD and mode ~= MODE_LOITER) then
    release_override()
    last_dist = nil
    last_state = "MANUAL"
    return update, LOOP_MS
  end

  local sw_pwm = rc:get_pwm(RC_SW_CH)
  if not sw_pwm then
    release_override()
    return update, LOOP_MS
  end

  -- Baca target ketinggian dari switch 3-posisi
  local target_m = nil
  local state = "MANUAL"
  if sw_pwm >= 1300 and sw_pwm <= 1700 then
    target_m = ALT_CRUISE_M
    state = "CRUISE 1.00m"
  elseif sw_pwm > 1700 then
    target_m = ALT_PICKUP_M
    state = "PICKUP 0.15m"
  end

  if state ~= last_state then
    gcs:send_text(6, string.format("ALT PRESET -> %s", state))
    last_state = state
  end

  -- Jika MANUAL, lepas override & serahkan throttle penuh ke pilot
  if not target_m then
    release_override()
    return update, LOOP_MS
  end

  -- Baca sensor rangefinder bawah + filter spike
  if not rangefinder:has_data_orient(RNG_DOWN) then
    release_override()
    gcs:send_text(4, "ALT PRESET: Rangefinder NO DATA!")
    return update, LOOP_MS
  end

  local raw_m = rangefinder:distance_orient(RNG_DOWN) - RNG_OFFSET_M
  if last_dist and math.abs(raw_m - last_dist) > MAX_SPIKE_M then
    -- Kemungkinan sinar mengenai beanbag/carrier di bawah -> tahan nilai lama
    raw_m = last_dist
  else
    last_dist = raw_m
  end

  -- Controller P sederhana untuk override throttle di sekitar hover 1500 PWM
  local err_m = target_m - raw_m
  local thr_offset = clamp(err_m * KP_Z, -MAX_OFFSET, MAX_OFFSET)
  local out_pwm = math.floor(1500 + thr_offset)

  -- Override CH3 sementara selama switch aktif
  if thr_ch then
    thr_ch:set_override(out_pwm)
  end

  return update, LOOP_MS
end

gcs:send_text(6, "alt_preset.lua loaded (CH7: -1 MAN / 0 = 1.00m / +1 = 0.15m)")
return update()
