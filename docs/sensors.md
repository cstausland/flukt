# Sensors

A flight computer does not know the true state of its vehicle; it knows what its instruments measure. Flukt has six sensors that measure the flight the way such instruments do, with their errors:

| Type | Measures |
|---|---|
| `imu` | Specific force and inertial rotation along the body axes (accelerometers and gyros) |
| `gnss` | Position (geodetic and body-fixed) and velocity relative to the surface |
| `barometric_altimeter` | Static pressure, and the pressure altitude from it |
| `star_tracker` | The attitude relative to the inertial frame |
| `magnetometer` | The magnetic field along the body axes |
| `sun_sensor` | The direction to the Sun in the body axes |

Sensors are controllers (`guidance_and_control.md`): each runs at its `rate` or `period`, takes a sample of the truth, adds its errors, and writes the result to stored variables named after it (`imu.specific_force`, `gnss.altitude`, ...). The measurements hold until its next sample. A flight computer written as a Lua controller or a callback reads them as it reads any variable. `examples/rocket_sensors.jsonc` flies a small rocket with an IMU, a barometric altimeter and a GNSS receiver, and records what they measure next to the truth:

```jsonc
"controllers": {
  "imu": {
    "type": "imu", "rate": 200,
    "accel_bias_sd": [0.196, 0.196, 0.196], "accel_noise_density": [0.00147, 0.00147, 0.00147],
    "gyro_bias_sd": [0.0035, 0.0035, 0.0035], "gyro_noise_density": [0.000175, 0.000175, 0.000175]
  },
  "baro": { "type": "barometric_altimeter", "rate": 50, "noise": 2.0 },
  "gnss": { "type": "gnss", "rate": 10, "position_error_sd": [1.5, 1.5, 3.0], "correlation_time": 30 }
}
```

Every error parameter defaults to zero: a sensor without them measures the truth exactly. Parameters are definitions like any other, so they can be expressions, or a vehicle's parameters (`vehicles.md`), and sensors can be part of a vehicle file.

## When a sensor measures

- A sensor takes its first sample as soon as it becomes active (at the start of the run, or when a phase switches it on), then one at each multiple of its period. Before its first sample its measurements are NaN.
- Controllers due at the same time run in name order, and each sees what those before it assigned. A flight computer sees the sample taken at the same instant only if its name comes after the sensor's (`nav` after `imu`); otherwise it sees the previous one, a period older.
- A recorder row at the moment a sensor samples shows the values from before the sample, like every jump of a stored variable: the row holds the previous sample, and the row at the start of the run shows NaN. Record often enough, or at the sensor's own times, to see each sample.
- A sensor measures the state at the instant of its sample. Delays in delivering the measurement (a receiver's latency, a bus) are left out; a flight computer can keep older samples itself if it needs them.

## Random errors and seeds

The random errors come from the run's random numbers: `run.seed` (default 1), which the simulation keeps as `random.seed`. Each sensor draws from its own stream, named after the sensor, and each sample from its own place in that stream:

- The same seed gives the same errors, whatever the integrator, the step sizes, the recorders or the other sensors do. Two sensors of the same type with different names have independent errors.
- Each run of a Monte Carlo study has its own seed, drawn from the study's seed and the run's number, and listed with the run's dispersions as `random.seed`. To repeat one run of a study by itself, give that number as `run.seed`.
- A bias "drawn when the unit is switched on" (`bias_sd`) is drawn once per run, from the seed. Over a Monte Carlo study it varies from run to run, as between flights of the same unit.

A fixed error that should be the same in every run, such as a known misalignment, is given as such (`accel_bias`, `misalignment`). An error that should be dispersed in a particular way across a study can be a parameter dispersed by the study (`batch_runs_and_optimisation.md`).

## The IMU

```jsonc
"imu": { "type": "imu", "rate": 200, "position": [-0.5, 0, 0], "misalignment": [0.001, -0.002, 0.001],
         "accel_bias_sd": [0.196, 0.196, 0.196], "accel_noise_density": [0.00147, 0.00147, 0.00147],
         "gyro_noise_density": [0.000175, 0.000175, 0.000175], "gyro_range": 34.9 }
```

**What it measures.** The accelerometers measure the specific force: the acceleration from all forces but gravity, which is what an accelerometer at rest on the ground reads as 1 g upwards. The gyros measure the rotation relative to inertial space, so they also see the Earth's rotation. Both are along the body axes, turned by the misalignment.

- With `position` (body frame, from the vehicle's reference point), the accelerometers are away from the centre of mass and also measure the acceleration of the rotation about it: α × r + ω × (ω × r), with r from the centre of mass to the unit. Without it they are at the centre of mass.
- `misalignment` is a small rotation of the sensor axes from the body axes, in radians: a vector v along the body axes reads v − m × v.
- In a three-degree-of-freedom phase the body has no rotational dynamics: the gyros measure only the rotation of the Earth-fixed frame, and the lever arm sees no angular acceleration.

**Its errors.** For each of the six axes, at sample k with the sample interval T:

```
measured = (1 + scale_factor) truth + bias + turn_on_bias + walk_k + noise_k
turn_on_bias = bias_sd N            (once per run)
walk_k = walk_(k-1) + bias_walk sqrt(T) N     (walk_0 = 0)
noise_k = noise_density / sqrt(T) N
```

with N a standard normal number, new for each axis and sample. The result is then limited to ±`range` (when given) and rounded to `resolution` (when not zero). The random walk so far is kept in `<name>.accel_walk` and `<name>.gyro_walk`.

| Parameters (`accel_` m/s², `gyro_` rad/s) | Meaning |
|---|---|
| `_bias` | Fixed bias |
| `_bias_sd` | Standard deviation of the turn-on bias |
| `_bias_walk` | Random walk of the bias, per root second (rate random walk for gyros, acceleration random walk for accelerometers) |
| `_noise_density` | White noise density (velocity random walk, angle random walk) |
| `_scale_factor` | Scale factor error, as a fraction |
| `_range`, `_resolution` | Largest value measured, and the quantization step |

The noise density is the noise per root hertz of bandwidth. Each sample averages it over its interval, so its standard deviation is the density over the root of the interval: faster sampling gives noisier samples, and the same noise integrated over time. Data sheets give these quantities in other units:

| Data sheet | Flukt | Multiply by |
|---|---|---|
| Accelerometer noise in µg/√Hz | m/s²/√Hz | 9.80665e-6 |
| Velocity random walk in m/s/√h | m/s²/√Hz | 1/60 |
| Gyro noise in °/s/√Hz | rad/s/√Hz | π/180 |
| Angle random walk in °/√h | rad/s/√Hz | π/180 / 60 |
| Rate random walk in °/h/√h | rad/s/√s | π/180 / 3600 / 60 |
| Bias in mg, °/h | m/s², rad/s | 9.80665e-3, π/180 / 3600 |

A data sheet's "bias instability" (the floor of the Allan deviation) is flicker noise, which Flukt does not model. A random walk with `_bias_walk` of about the bias instability divided by the root of the time over which it matters gives a bias of that size after that time.

Outputs: `specific_force` and `angular_velocity` (sensor axes), `accel_walk`, `gyro_walk`, `samples`.

## The GNSS receiver

```jsonc
"gnss": { "type": "gnss", "rate": 10, "position_error_sd": [1.5, 1.5, 3.0], "correlation_time": 30,
          "position_noise": [0.3, 0.3, 0.6], "velocity_noise": [0.05, 0.05, 0.1] }
```

It measures where the vehicle is, and its velocity relative to the surface, in north-east-down components. The position has two errors: a slowly changing one, as from the satellites' orbits and clocks and the atmosphere, and white noise. The slow one is a first-order Gauss-Markov process with standard deviation `position_error_sd` and correlation time τ, stationary from the first sample:

```
error_0 = sd N
error_k = a error_(k-1) + sqrt(1 - a²) sd N,    a = exp(-T / τ)
```

With `correlation_time` 0 it is white too. The error's current value is kept in `<name>.position_error`.

Outputs: `latitude`, `longitude` and `altitude` (geodetic, height above the ellipsoid), `position_fixed` (the body-fixed frame), `velocity_ned`, `position_error`, `samples`. Over a flat Earth there is no latitude and longitude; they stay NaN.

The receiver is at the centre of mass, and it always has a fix: no antenna lever arm, satellite geometry, outages, multipath or latency.

## The barometric altimeter

```jsonc
"baro": { "type": "barometric_altimeter", "rate": 50, "noise": 2.0, "bias_sd": 10.0, "setting": 101325 }
```

It measures the static pressure of the atmosphere model at the vehicle (`atmosphere.pressure`), with a fixed bias, a turn-on bias and white noise (all in pascals), and converts it as an altimeter does: to the pressure altitude of the standard atmosphere (ICAO up to 32 km; the US Standard Atmosphere 1976 to 84.852 km, continued beyond), less the pressure altitude of its `setting`.

- With the setting at 101325 Pa (the default, "standard") it reads the pressure altitude; at the sea-level pressure of the day (QNH) it reads about the height above sea level; at the pressure on the ground (QFE) it reads about the height above the ground.
- The pressure altitude is in geopotential metres, as altimeters are calibrated. In the `us1976` atmosphere itself it is r₀ h / (r₀ + h), with r₀ = 6356.766 km: 16 m below the geometric altitude at 10 km, 0.4 km at 50 km. In any other atmosphere, or air warmer or colder than the standard, it differs further, as a real altimeter's reading does.
- One pascal is about 8 cm near sea level, 25 cm at 10 km and over a metre at 20 km.

Outputs: `pressure`, `altitude`, `samples`. `resolution` rounds the altitude.

The altimeter measures the pressure of the undisturbed air: the errors of the static port from the flow around the vehicle (position error) are left out. They can be added as a bias that is an expression, for example of `aero.mach`.

## The star tracker

```jsonc
"tracker": { "type": "star_tracker", "rate": 4, "noise": [2e-5, 2e-5, 2e-4] }
```

It measures the attitude of the body axes relative to the inertial frame, as the quaternion q_inertial_body, which maps body components to inertial ones (`conventions.md`). The inertial frame is Flukt's (the GCRS with an epoch and ERFA; see `frames_and_time.md`). Its error is a small rotation about the body axes: `misalignment` plus white noise with standard deviation `noise` per axis, `q_measured = q_true ⊗ q(error)`. About the boresight a tracker is usually several times less accurate than across it; give the three axes their own values. The quaternion's scalar part is kept positive.

Outputs: `attitude` (a quaternion), `samples`.

A tracker always sees stars: there is no field of view, no exclusion of the Sun, the Earth or the Moon, no limit on the rate at which it tracks, and no latency.

## The magnetometer

```jsonc
"mag": { "type": "magnetometer", "rate": 10, "field_bias": [2e-7, -1e-7, 3e-7],
         "field_noise_density": [1e-8, 1e-8, 1e-8], "field_resolution": 1e-9 }
```

It measures the field of the `magnetic` model (`spacecraft.md`) along its axes. The vehicle's own iron changes what it sees: the hard iron, magnetised parts and currents nearby, adds a constant field, which is the bias `field_bias`; the soft iron, which the field magnetises, distorts it by the matrix `soft_iron` (default the identity), `B_seen = S B + bias`. The other errors are the IMU's, with the prefix `field_`: a bias drawn at switch-on (`field_bias_sd`), its random walk (`field_bias_walk`), white noise (`field_noise_density`), scale factors, `misalignment`, `field_range` and `field_resolution`, all in tesla. Calibrating a magnetometer means finding the soft iron and the bias, so a study of calibration sets them and a filter estimates them.

Outputs: `field` (T, sensor axes), `field_walk`, `samples`.

## The sun sensor

```jsonc
"sun_sensor": { "type": "sun_sensor", "rate": 5, "boresight": [0, 0, -1], "field_of_view": 1.05, "noise": 0.002 }
```

It measures the direction to the Sun given by a `sunlight` model (`spacecraft.md`, named by `"sunlight"`, default `sunlight`) as a unit vector in the body axes, when the Sun lies within `field_of_view` (the half-angle of its cone, about `boresight`) and at least `min_illumination` of its disk is visible (default a half). Its error is a small rotation: `misalignment` plus white noise of standard deviation `noise` about each axis. When it does not see the Sun, its `direction` is zero and `visible` is 0.

Outputs: `direction`, `visible`, `samples`.

## What is left out

`simplifications.md` lists these with their effects. The main ones: no latency, outages or bandwidth (each sample is of the state at its instant); no flicker noise; IMU errors without g-sensitivity, cross-coupling beyond the misalignment, temperature or vibration effects; a GNSS without antenna lever arm or satellite geometry; a barometer without the static port's position error; and a star tracker without exclusion zones. Sensors with other models can be written as controllers in C++, Python or Lua (`guidance_and_control.md`) and draw from `random.seed` the same way.
