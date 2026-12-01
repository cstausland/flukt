-- The guidance of the made-up supply craft in chaser.jsonc: it flies to a hold point 100 m
-- behind the station and stays there.
--
-- rel_position and rel_velocity are where the craft is relative to the station, in the
-- station's local orbit frame (x along the motion, y against the orbit's angular momentum, z
-- towards the Earth's centre). The command is a spring and a damper towards the hold point,
-- limited to what the thrusters can give, turned into the integration frame through the
-- craft's own local orbit frame, which differs from the station's by well under a milliradian
-- this close.

local rel_position = flukt.variable("rel_position")
local rel_velocity = flukt.variable("rel_velocity")
local position = flukt.variable("state.position")
local velocity = flukt.variable("state.velocity")
local mass = flukt.variable("vehicle.mass")
local thrust = flukt.variable("thrust")

local hold = { -100, 0, 0 } -- m, in the station's local orbit frame
local stiffness = 4e-5      -- 1/s^2
local damping = 0.012       -- 1/s
local most = 0.02           -- the thrusters' largest acceleration, m/s^2

function approach()
  local px, py, pz = flukt.get(rel_position)
  local vx, vy, vz = flukt.get(rel_velocity)
  local ax = -stiffness * (px - hold[1]) - damping * vx
  local ay = -stiffness * (py - hold[2]) - damping * vy
  local az = -stiffness * (pz - hold[3]) - damping * vz
  local a = math.sqrt(ax * ax + ay * ay + az * az)
  if a > most then
    ax, ay, az = ax * most / a, ay * most / a, az * most / a
  end
  -- The craft's own local orbit frame: z towards the centre, y against the angular momentum.
  local rx, ry, rz = flukt.get(position)
  local ux, uy, uz = flukt.get(velocity)
  local hx, hy, hz = ry * uz - rz * uy, rz * ux - rx * uz, rx * uy - ry * ux
  local r = math.sqrt(rx * rx + ry * ry + rz * rz)
  local h = math.sqrt(hx * hx + hy * hy + hz * hz)
  local zx, zy, zz = -rx / r, -ry / r, -rz / r
  local yx, yy, yz = -hx / h, -hy / h, -hz / h
  local xx, xy, xz = yy * zz - yz * zy, yz * zx - yx * zz, yx * zy - yy * zx
  local m = flukt.get(mass)
  flukt.set(thrust, m * (ax * xx + ay * yx + az * zx), m * (ax * xy + ay * yy + az * zy),
            m * (ax * xz + ay * yz + az * zz))
end
