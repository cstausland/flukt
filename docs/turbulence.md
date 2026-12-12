# Turbulence and gusts

Two model types move the air on top of the wind:

- `turbulence`: continuous random turbulence as MIL-F-8785C defines it, with the Dryden or von Kármán spectrum.
- `discrete_gust`: a single gust of one-minus-cosine shape.

Both have the role `gust`: any number of them, with names of your choice, add to the wind. The air data include them (`aero.velocity`, `aero.airspeed`, `aero.alpha` and the rest), and so do all aerodynamic models. Turbulence can also turn the air. `aero.angular_velocity` is the vehicle's rotation relative to the air, its rotation relative to the ground less the air's, and the `axisymmetric` model's damping uses it. Models written as expressions, such as NASA's F-16 in `examples/vehicles/f16`, should take their body rates from it too.

They describe the world, not the vehicle, so they belong in a scenario, not in a vehicle file (`vehicles.md`). `examples/f16_turbulence.jsonc` flies NASA's F-16 on its autopilot in moderate turbulence.

## Turbulence

```jsonc
"turbulence": { "type": "turbulence", "severity": "moderate", "span": 9.144 }
```

| Option | Default | Meaning |
|---|---|---|
| `spectrum` | `von_karman` | `von_karman` or `dryden` |
| `intensity` | `mil_f_8785c` | Intensities and scale lengths from MIL-F-8785C by altitude, or `custom` |
| `severity` | `light` | `light`, `moderate` or `severe`: sets the defaults of the two below |
| `probability_of_exceedance` | 1e-2, 1e-3 or 1e-5 by severity | The intensity's curve from 2000 ft: 0.2, 0.1, 1e-2, 1e-3, 1e-4, 1e-5 or 1e-6 |
| `span` | none | The vehicle's span in metres. With it, the turbulence also turns the air |
| `shortest_wavelength`, `longest_wavelength` | 10 m, 1000 km | The band of wavelengths |
| `lines_per_decade` | 20 | Sinusoids per factor of ten in wavelength, per component |
| `stream` | the model's name | The name of its random stream |

| Parameter | Default | Meaning |
|---|---|---|
| `wind_speed_20ft` | 15, 30 or 45 knots by severity | Wind speed 20 ft (6 m) above the ground, which sets the low-altitude intensities |
| `from_direction` | 0 | Direction the mean wind blows from, clockwise from north: the axes of the low-altitude model |
| `sigma`, `scale_length` | none | With `"intensity": "custom"`: the intensities (m/s) and scale lengths (m) of u, v and w |

Outputs: `velocity` (integration frame, added to the wind), `velocity_path` (u, v and w along the flight path's axes), `angular_velocity` (the air's rotation, integration frame), `intensity` and `scale_lengths` (what the vehicle meets now), and `speed` (its speed through the mean air). The state `distance` is the distance flown through the air.

### What MIL-F-8785C prescribes

The components are u along the flight path, v across it to the right, and w across it, completing them (down in level flight). Each has a one-sided spectrum per unit of spatial frequency Ω (rad/m) that integrates to its variance σ²:

| | Dryden | von Kármán (a = 1.339) |
|---|---|---|
| u | σ² (2L/π) / (1 + (LΩ)²) | σ² (2L/π) / (1 + (aLΩ)²)^(5/6) |
| v, w | σ² (L/π) (1 + 3(LΩ)²) / (1 + (LΩ)²)² | σ² (L/π) (1 + (8/3)(aLΩ)²) / (1 + (aLΩ)²)^(11/6) |

Flukt uses a = Γ(1/3) / (√π Γ(5/6)) = 1.3389853, which MIL-F-8785C rounds to 1.339; with it each spectrum integrates to σ² exactly. MIL-HDBK-1797 writes the transverse spectra with half the scale length and correspondingly changed constants: the same spectra, so either document's scale lengths can be given, converted.

**Low altitude** (up to 1000 ft, with h in feet, clamped at 10 ft): u is along the mean wind, v across it, w down.

| | Value |
|---|---|
| Scale lengths | L_u = L_v = h / (0.177 + 0.000823 h)^1.2 ft; L_w = h ft |
| Intensities | σ_w = 0.1 W20; σ_u = σ_v = σ_w / (0.177 + 0.000823 h)^0.4 |

W20 is the wind speed at 20 ft: 15 knots for light turbulence, 30 for moderate and 45 for severe.

**Medium and high altitude** (from 2000 ft): u, v and w are along the flight path's axes.

| | Value |
|---|---|
| Scale lengths | 1750 ft for Dryden, 2500 ft for von Kármán |
| Intensities | σ_u = σ_v = σ_w, from figure 7 of MIL-F-8785C for the probability of exceedance: 1e-2 for light, 1e-3 for moderate, 1e-5 for severe turbulence |

The figure is interpolated linearly in altitude and held beyond 80,000 ft. Flukt uses the figure's curves as JSBSim digitised them.

**From 1000 to 2000 ft**, the velocities and rotations of both models, the low one at 1000 ft and the high one at 2000 ft, are weighted linearly by altitude.

**Custom intensities** give σ and L of u, v and w along the flight path's axes, as numbers or expressions; for a rocket, say, or for turbulence measured elsewhere.

### The rotation of the air

With `span` b, the turbulence also turns the air, as MIL-F-8785C prescribes from the gradients of the gust field over the airframe:

| | Rotation | Spectrum |
|---|---|---|
| p | About the flight path: the spanwise gradient of w, a random process of its own | σ_w² / L_w · 0.8 (π L_w / 4b)^(1/3) / (1 + (4bΩ/π)²) |
| q | Across it: −∂w/∂x along the path | The same field, through the filter jΩ / (1 + j 4bΩ/π) |
| r | Across it: +∂v/∂x along the path | The same field, through the filter jΩ / (1 + j 3bΩ/π) |

The signs make the vehicle's rotation relative to the air its own rotation less the air's, as for a body turning in still air. MIL-F-8785C defines q and r with the opposite signs, and the various implementations differ (MathWorks offers three combinations); the spectra are the same.

### How the turbulence is made

MIL-F-8785C takes the turbulence as a field frozen in the air, which the vehicle flies through. Flukt does the same: each component is a function of the distance s flown through the air (the model's state `distance`, integrated from the speed through the mean air). It is a sum of cosines,

  u(s) = Σ A_k cos(Ω_k s + φ_k),   with A_k = √(2 Φ(Ω_k) ΔΩ_k),

over lines spaced evenly in the logarithm of the wavelength (20 per factor of ten), each at a random frequency within its band ΔΩ_k and with a random phase. This is the spectral representation of a random process (Shinozuka's method). The sum's variance is the spectrum's variance within the band, and with many lines its values are close to Gaussian.

Compared with the usual alternative, white noise sampled at fixed steps and passed through the Dryden filters, it has three advantages:
- **It is smooth.** The adaptive integrators step through it as through any other force, with no fixed sampling rate.
- **It follows either spectrum exactly**, at the lines' frequencies. The von Kármán spectra need no rational approximations.
- **The realisation depends only on the distance and the run's seed**, not on how the integrator steps.

**The cost.** Each evaluation sums some 500 to 1000 sinusoids, a few microseconds. Turbulence is a rough input, and the integrator takes the steps it needs to follow it. `examples/f16_turbulence.jsonc` takes 29,000 steps for three minutes, about 3.6 s, against 3,400 steps in calm air. Tight tolerances cost much and gain little here. A longer `shortest_wavelength` costs less: 30 m halves the time of the example.

**The band.** Wavelengths outside the band are left out. With the defaults, 10 m to 1000 km, the variance left out is:

| | High altitude | 300 m | 100 m | 10 m |
|---|---|---|---|---|
| von Kármán, u | 1.3 % | 1.9 % | 2.1 % | 4.9 % |
| von Kármán, w | 1.4 % | 2.4 % | 5.0 % | 23 % |
| Dryden, u | 0.4 % | 0.5 % | 0.5 % | 1.5 % |
| Dryden, w | 0.4 % | 0.6 % | 1.5 % | 15 % |

Near the ground the scale lengths shrink with the altitude, so take a shorter `shortest_wavelength` for take-offs and landings. With 1 m, the von Kármán w loses 5 % at 10 m and 1.1 % at 100 m.

## Seeds and Monte Carlo studies

Every run has a seed for its random numbers, the stored variable `random.seed`. It starts from `run.seed` (default 1). Each turbulence model draws its frequencies and phases from the stream named by its own name (or `stream`), so two models are independent, and the same name gives the same turbulence.

- **Another realisation:** another seed, `"run": {"seed": 7}`. From Python: `model.simulation({"random.seed": 7})`.
- **Monte Carlo studies** give every run its own seed, derived from the study's seed and the run's number. The results file lists it as the column `random.seed`, so a single run can be repeated by starting from it.

The random numbers come from a counter: each is a hash of the seed, the stream and its index (`include/flukt/math/random.hpp`). They are therefore the same on every platform and with any number of threads, up to the last bit of the cosines.

## Discrete gusts

```jsonc
"gust": { "type": "discrete_gust", "amplitude": [0, 0, -10], "length": 60, "start": 20 }
```

From `start` (s), the air's velocity rises over the distance x flown into the gust as (1 − cos(π x / length)) / 2 of `amplitude`. With `"shape": "pulse"` (the default) it falls back over the next `length`, as the gusts of the certification rules (CS-25, FAR 25). With `"ramp"` it holds, as MIL-F-8785C's discrete gust. `amplitude` is north-east-down, or with `"frame": "path"` along the flight path's axes.

The gust rises from zero with zero slope, so the integrator needs no care at its edges. Flukt stops exactly at the start.

## Checks

`tests/unit/test_turbulence.cpp`; `validation.md` summarises them.
- **The spectra** integrate to σ², and the roll spectrum to its exact variance.
- **The intensities and scale lengths** follow MIL-F-8785C's formulas and figure.
- **A Dryden realisation 2000 km long** has the variances of its spectra within 1 %. Its correlations match the exact functions e^(−x/L) along the path and e^(−x/L)(1 − x/2L) across it, within the sampling error. The components are uncorrelated.
- **The rotation of the air** follows −∂w/∂x and +∂v/∂x with a correlation of 0.99999.
- **The rolling gust** has the variance of its spectrum within 1 %.
- **The one-minus-cosine gust** has its shape at the quarter, half and end points.
