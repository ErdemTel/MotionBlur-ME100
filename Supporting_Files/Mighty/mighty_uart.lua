-- mighty_uart.lua - paste into mightycamera.com/code, then "Save + Reload".
-- Sends to the arm ESP32 over UART (230400 baud, 8N1):
--   POSE,<timestamp_ns>,<sequence>,x,y,z,qx,qy,qz,qw,<confidence>
--        every fresh, valid pose (also while degraded: then translation is held, not measured)
--   VIO,<state_code>,<state_name>,<pose_confidence>,<degraded_reason_flags>,<feature_count>
--        on every VIO state change, and every 200 ms
-- State codes: 0 off, 1 initializing, 2 tracking, 3 degraded, 4 lost, 5 low_light, 6 recovering

local last_seq = -1
local last_code = -1
local since_vio = 0

function setup()
  Serial.begin(230400)
  Mighty.set_loop_closure_enabled(false)   -- raw VIO: no map corrections hiding drift
  Mighty.set_high_rate_pose_enabled(true)
  Mighty.start_vio()
end

local function num(v)
  if v == nil then return 0 end
  return v
end

function loop(dt_ms)
  local p = Mighty.pose()
  if p.valid and p.sequence ~= last_seq and p.age_ms <= 50 then
    last_seq = p.sequence
    local q = p.orientation_xyzw
    Serial.println(string.format("POSE,%s,%s,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.2f",
      tostring(p.timestamp_ns), tostring(p.sequence),
      p.position.x, p.position.y, p.position.z, q.x, q.y, q.z, q.w, num(p.confidence)))
  end

  since_vio = since_vio + num(dt_ms)
  local name, code = Mighty.vio_state()
  if code ~= last_code or since_vio >= 200 then
    last_code = code
    since_vio = 0
    local s = Mighty.state()
    Serial.println(string.format("VIO,%s,%s,%.2f,%s,%s",
      tostring(code), tostring(name), num(s.pose_confidence),
      tostring(num(s.degraded_reason_flags)), tostring(num(s.feature_count))))
  end
end
