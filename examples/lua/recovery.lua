-- Recovery of the small rocket in lua_recovery.jsonc. All data is made up.
--
-- Handles to variables are looked up once, when the script loads. A function used as a
-- definition receives its inputs as arguments and returns a number (or true or false).
-- Actions read and assign variables with flukt.get and flukt.set.

local altitude = flukt.variable("geo.altitude")
local speed = flukt.variable("geo.speed")
local dynamic_pressure = flukt.variable("aero.dynamic_pressure")
local max_q = flukt.variable("max_dynamic_pressure")
local chute_area = flukt.variable("chute_area")

local drogue_area = 0.3   -- m^2
local main_area = 2.5     -- m^2
local main_altitude = 250 -- m

-- Definitions ------------------------------------------------------------------------------

-- The body's drag coefficient: a made-up fit with a rise near the speed of sound, which
-- would be awkward to write as an expression.
function body_cd(mach)
  if mach < 0.6 then
    return 0.40
  elseif mach < 1.1 then
    return 0.40 + 0.25 * (mach - 0.6) / 0.5
  else
    return 0.65 / math.sqrt(mach / 1.1)
  end
end

-- True once the rocket falls below the main parachute's altitude. A phase ends when it does.
function main_chute_ready(h, vz)
  return h < main_altitude and vz > 0 -- vz > 0 is downwards: north-east-down
end

-- Actions -------------------------------------------------------------------------------------

function log_burnout()
  flukt.log(string.format("burnout at %.0f m, %.1f m/s", flukt.get(altitude), flukt.get(speed)))
end

-- After each step: keep the highest dynamic pressure seen at the end of a step.
function track_max_q()
  local q = flukt.get(dynamic_pressure)
  if q > flukt.get(max_q) then
    flukt.set(max_q, q)
  end
end

function open_drogue()
  flukt.set(chute_area, drogue_area)
  flukt.log(string.format("drogue open at %.0f m, %.1f m/s", flukt.get(altitude), flukt.get(speed)))
end

function open_main()
  flukt.set(chute_area, main_area)
  flukt.log(string.format("main parachute open at %.0f m, %.1f m/s", flukt.get(altitude), flukt.get(speed)))
end
