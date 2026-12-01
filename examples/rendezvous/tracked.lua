-- The guidance of the made-up supply craft when it learns where it is from the station's radar
-- (radar_approach.jsonc) rather than from the truth. It flies to the same hold point as
-- approach.lua, 100 m behind the station, with the same spring and damper.
--
-- The radar's track comes by radio as a message: track_position, where the radar measured the
-- craft in the station's local orbit frame (x along the motion, y against the orbit's angular
-- momentum, z towards the Earth's centre), and track_time, when. Messages arrive late, some
-- never, and the measurements are noisy, more so far away. The craft keeps an estimate of its
-- position and velocity with an alpha-beta filter: when a new message has come, the estimate
-- goes forward to the measurement's time and part of the way towards it; then it goes forward
-- to now, which makes up for the message's delay. The estimate is kept in stored variables, so
-- it is recorded and a saved run keeps it.

local track_position = flukt.variable("track_position")
local track_time = flukt.variable("track_time")
local estimate_position = flukt.variable("estimate_position")
local estimate_velocity = flukt.variable("estimate_velocity")
local estimate_time = flukt.variable("estimate_time")
local command = flukt.variable("command") -- m/s^2, the station's local orbit frame
local position = flukt.variable("state.position")
local velocity = flukt.variable("state.velocity")
local mass = flukt.variable("vehicle.mass")
local thrust = flukt.variable("thrust")

local hold = { -100, 0, 0 } -- m, in the station's local orbit frame
local stiffness = 4e-5      -- 1/s^2
local damping = 0.012       -- 1/s
local most = 0.02           -- the thrusters' largest acceleration, m/s^2
local alpha = 0.2           -- the filter's gains, for measurements a second apart
local beta = alpha * alpha / (2 - alpha)

-- Where a position and velocity are dt later, under the commanded acceleration (the relative
-- motion of the orbits is left out: its acceleration is some 1e-5 m/s^2 here).
local function ahead(p, v, c, dt)
  return { p[1] + v[1] * dt + 0.5 * c[1] * dt * dt, p[2] + v[2] * dt + 0.5 * c[2] * dt * dt,
           p[3] + v[3] * dt + 0.5 * c[3] * dt * dt },
         { v[1] + c[1] * dt, v[2] + c[2] * dt, v[3] + c[3] * dt }
end

function approach()
  local now = flukt.time()
  local p = { flukt.get(estimate_position) }
  local v = { flukt.get(estimate_velocity) }
  local c = { flukt.get(command) }
  local t = flukt.get(estimate_time)
  local measured = flukt.get(track_time)
  if measured > t then
    local z = { flukt.get(track_position) }
    if t < 0 then
      -- The first measurement: the estimate starts there, at rest.
      p, v = z, { 0, 0, 0 }
    else
      local dt = measured - t
      p, v = ahead(p, v, c, dt)
      for i = 1, 3 do
        local residual = z[i] - p[i]
        p[i] = p[i] + alpha * residual
        v[i] = v[i] + beta / dt * residual
      end
    end
    t = measured
    flukt.set(estimate_position, p[1], p[2], p[3])
    flukt.set(estimate_velocity, v[1], v[2], v[3])
    flukt.set(estimate_time, t)
  end
  if t < 0 then
    return -- nothing measured yet
  end
  -- The estimate now, and the command from it.
  local pn, vn = ahead(p, v, c, now - t)
  local a = { 0, 0, 0 }
  for i = 1, 3 do
    a[i] = -stiffness * (pn[i] - hold[i]) - damping * vn[i]
  end
  local size = math.sqrt(a[1] * a[1] + a[2] * a[2] + a[3] * a[3])
  if size > most then
    for i = 1, 3 do
      a[i] = a[i] * most / size
    end
  end
  flukt.set(command, a[1], a[2], a[3])
  -- Into the integration frame through the craft's own local orbit frame, which differs from
  -- the station's by well under a milliradian this close.
  local rx, ry, rz = flukt.get(position)
  local ux, uy, uz = flukt.get(velocity)
  local hx, hy, hz = ry * uz - rz * uy, rz * ux - rx * uz, rx * uy - ry * ux
  local r = math.sqrt(rx * rx + ry * ry + rz * rz)
  local h = math.sqrt(hx * hx + hy * hy + hz * hz)
  local zx, zy, zz = -rx / r, -ry / r, -rz / r
  local yx, yy, yz = -hx / h, -hy / h, -hz / h
  local xx, xy, xz = yy * zz - yz * zy, yz * zx - yx * zz, yx * zy - yy * zx
  local m = flukt.get(mass)
  flukt.set(thrust, m * (a[1] * xx + a[2] * yx + a[3] * zx), m * (a[1] * xy + a[2] * yy + a[3] * zy),
            m * (a[1] * xz + a[2] * yz + a[3] * zz))
end
