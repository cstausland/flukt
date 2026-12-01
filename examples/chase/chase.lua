-- The station-keeping controller of the made-up camera drone in drone.jsonc.
--
-- target_position and target_velocity are the aircraft's, in the Earth-fixed frame. The drone
-- keeps a point 40 m west of the aircraft and 15 m above it: its rotor force is a spring and a
-- damper towards that point, in the local north-east-down frame, plus the force that carries
-- its weight. The rotors give at most four times the drone's weight, as a racing drone's do.

local position = flukt.variable("geo.position_fixed")
local velocity = flukt.variable("geo.velocity_fixed")
local c_int_ned = flukt.variable("frame.c_int_ned") -- north-east-down to the Earth-fixed frame
local target = flukt.variable("target_position")
local target_velocity = flukt.variable("target_velocity")
local rotor_force = flukt.variable("rotor_force")
local mass = flukt.variable("vehicle.mass")

local offset = { 0, -40, -15 } -- north, east, down (m)
local stiffness = 1.0          -- 1/s^2
local damping = 2.0            -- 1/s
local g = 9.81
local most = 4.0               -- the largest rotor force, in weights

-- A vector of the Earth-fixed frame in north-east-down components.
local function to_ned(c, x, y, z)
  return c[1] * x + c[4] * y + c[7] * z, c[2] * x + c[5] * y + c[8] * z,
         c[3] * x + c[6] * y + c[9] * z
end

function station_keeping()
  local c = { flukt.get(c_int_ned) }
  local px, py, pz = flukt.get(position)
  local vx, vy, vz = flukt.get(velocity)
  local tx, ty, tz = flukt.get(target)
  local ux, uy, uz = flukt.get(target_velocity)
  local dn, de, dd = to_ned(c, tx - px, ty - py, tz - pz)
  local wn, we, wd = to_ned(c, ux - vx, uy - vy, uz - vz)
  local m = flukt.get(mass)
  local an = stiffness * (dn + offset[1]) + damping * wn
  local ae = stiffness * (de + offset[2]) + damping * we
  local ad = stiffness * (dd + offset[3]) + damping * wd - g
  local force = m * math.sqrt(an * an + ae * ae + ad * ad)
  local scale = 1.0
  if force > most * m * g then
    scale = most * m * g / force
  end
  flukt.set(rotor_force, m * an * scale, m * ae * scale, m * ad * scale)
end
