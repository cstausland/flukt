-- The station-keeping controller of the made-up camera drone in camera_drone.jsonc.
--
-- The host program sets target_position and target_velocity between steps. The drone keeps a
-- point 20 m east of the target, at the same height: its rotor force is a spring and a damper
-- towards that point, plus the force that carries its weight. The rotors give at most twice
-- the drone's weight. Positions and velocities are north-east-down, so "down" is positive.

local position = flukt.variable("state.position")
local velocity = flukt.variable("state.velocity")
local target = flukt.variable("target_position")
local target_velocity = flukt.variable("target_velocity")
local rotor_force = flukt.variable("rotor_force")
local mass = flukt.variable("vehicle.mass")

local offset = { 0, 20, 0 } -- north, east, down (m)
local stiffness = 2.0       -- 1/s^2
local damping = 2.4         -- 1/s
local g = 9.80665
local most = 2.0            -- the largest rotor force, in weights

function station_keeping()
  local px, py, pz = flukt.get(position)
  local vx, vy, vz = flukt.get(velocity)
  local tx, ty, tz = flukt.get(target)
  local ux, uy, uz = flukt.get(target_velocity)
  local m = flukt.get(mass)
  local ax = stiffness * (tx + offset[1] - px) + damping * (ux - vx)
  local ay = stiffness * (ty + offset[2] - py) + damping * (uy - vy)
  local az = stiffness * (tz + offset[3] - pz) + damping * (uz - vz) - g
  local force = m * math.sqrt(ax * ax + ay * ay + az * az)
  local scale = 1.0
  if force > most * m * g then
    scale = most * m * g / force
  end
  flukt.set(rotor_force, m * ax * scale, m * ay * scale, m * az * scale)
end
