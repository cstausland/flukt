# Sensing between members

In a group (`groups.md`) a member can be told the truth about another: its position, its velocity, the geometry between them. Real vehicles seldom know it. They learn where another is from a sensor, often someone else's: with errors, at intervals, not at all when the other is out of reach, and later still when the measurement comes by radio. A group models this with three things beside its members:

- **Sites**: fixed points on the central body, such as a radar on a hill.
- **Sensors**: radars on a site or on a member, observing a member. Their measurements are group variables.
- **Links with time**: a link may deliver its values late (`latency`), lose some (`dropouts`), and carry several values as one message that arrives whole or not at all.

```
chaser (truth) --> station's radar (measures, with errors) --> radio link --> chaser.track_position
```

A member's configuration does not change: it still has a stored variable such as `track_position`, and does not know whether the value comes from the truth, a radar or a radio. Only the group file says. What the member makes of noisy, late or old measurements (a tracking filter, a guess while the track is lost) belongs to its guidance, in Lua or a callback.

Two examples: `examples/airport_radar.jsonc`, a surveillance radar 70 km away that follows the light aircraft while it is above the radar's horizon, and `examples/rendezvous/radar_approach.jsonc`, where the supply craft of the rendezvous example steers by the station's radar, told by radio, through an alpha-beta filter (`examples/rendezvous/tracked.lua`).

## Sites

```jsonc
"sites": {
  "hill": { "latitude": { "value": 57.37, "unit": "deg" },
            "longitude": { "value": 12.0, "unit": "deg" }, "altitude": 70 }
}
```

A site is a point fixed to the central body: geodetic `latitude`, `longitude` (radians unless a unit is given) and `altitude` above the ellipsoid (metres, default 0). Over a flat Earth a site is placed by `north`, `east` and `altitude` from the origin instead. A site does not move and is not integrated; its position, in the central body's fixed frame, is the group variable `<site>.position_fixed`. Sites, members, pairs and sensors share one set of names.

## Sensors

```jsonc
"sensors": {
  "radar": {
    "on": "hill", "observes": "plane", "period": 4.8, "frame": "local",
    "max_range": { "value": 110, "unit": "km" },
    "range_noise": "15 + 2e-4 * radar.true_range",
    "azimuth_noise": { "value": 0.15, "unit": "deg" },
    "elevation_noise": { "value": 0.3, "unit": "deg" },
    "range_resolution": 5,
    "detection_probability": "0.99 - 0.4 * (radar.true_range / 110000)^4"
  }
}
```

A sensor (`"type": "radar"`, the default and for now the only type) measures the range and direction of a member from where it is. It is `on` a site, or on another member, and `observes` a member.

| Key | Meaning |
|---|---|
| `on` | The site or the member it is on |
| `observes` | The member it observes |
| `rate` or `period` | Measurements per second, or seconds between them |
| `frame` | The axes of its outputs (below): on a site `local` (default) or `fixed`; on a member `body` (default), `local`, `lvlh`, `inertial` or `fixed` |
| `position` | Where it is on a member, body frame (m); default the centre of mass |
| `boresight`, `field_of_view` | The direction it looks along, in its frame (default x), and the half-angle of its view about it; without `field_of_view` it sees all round |
| `min_range`, `max_range` | The ranges it sees within; without `max_range`, any |
| `elevation_mask` | The lowest elevation it sees, in its frame |
| `range_noise`, `azimuth_noise`, `elevation_noise`, `range_rate_noise` | The standard deviations of its noise (below) |
| `range_bias`, `azimuth_bias`, `elevation_bias`, `range_rate_bias` | Constant errors added to what it measures |
| `range_resolution`, `angle_resolution` | The steps of the range and of the angles it reports |
| `detection_probability` | The probability that it detects a target it can see, at each measurement; default 1 |

**Frames.** A sensor measures in axes centred on itself:

| `frame` | Axes |
|---|---|
| `local` | North, east and down at the sensor (at a site, or at the member's position below it). The azimuth is the bearing from north, towards east; the elevation is above the local horizontal. |
| `fixed` | The central body's fixed frame |
| `inertial` | The inertial frame (the GCRS with `frozen` and `full` Earth orientation) |
| `lvlh` | The member's local orbit frame, as for a pair (`groups.md`): the frame of rendezvous |
| `body` | The member's body axes |

The azimuth is `atan2(y, x)` in the frame and the elevation the angle above its xy plane: towards up (−z) in `local`, `lvlh` and `body`, whose z points down, and towards +z in `fixed` and `inertial`, as for a pair. A sensor on a member at a `position` away from its centre of mass moves with the body's rotation, which its range rate includes.

### What a sensor gives

Its outputs are group variables, named after it: `radar.range`, `radar.valid`.

| Output | Meaning |
|---|---|
| `position` | Measured position of the target relative to the sensor, in its frame (from the measured range and angles) |
| `position_fixed` | The same, as a position in the central body's fixed frame |
| `range`, `azimuth`, `elevation` | What it measured |
| `range_rate` | The measured range rate; NaN unless it has a `range_rate_noise` (a radar without Doppler measures none) |
| `valid` | 1 if the last measurement saw the target, 0 if not |
| `age` | The time since the last measurement that saw the target |
| `measured_at` | The group time of the last measurement that saw the target |
| `true_position`, `true_range`, `true_azimuth`, `true_elevation`, `true_range_rate` | The truth at the last measurement, seen or not: what the errors are measured against |
| `visible` | 1 if the target was in view at the last measurement (whether or not it was detected) |

When a measurement does not see the target, the measured values keep those of the last one that did, `valid` becomes 0 and `age` grows: the track is held, not erased. Before the first measurement that sees the target, the measured values, `age` and `measured_at` are NaN.

### When it sees its target

At each measurement, the sensor sees the target when all of these hold:

- the range is within `min_range` and `max_range`;
- the elevation is at least the `elevation_mask`;
- the angle between the line of sight and the `boresight` is at most the `field_of_view`;
- the central body is not in the way: the straight line from the sensor to the target does not pass through its ellipsoid (over a flat Earth nothing is in the way).

Then it detects the target with the `detection_probability`, which may be a number or a definition in group variables (such as the fall of a radar's echo with the fourth power of the range). The ellipsoid's line of sight is geometric: refraction, terrain and other members do not change it (`simplifications.md`).

### Its errors

What it reports is the truth plus noise and a bias, in steps of its resolution:

```
range = resolution * round((true range + bias + sd * n) / resolution)
```

and likewise for the azimuth, the elevation (with the `angle_resolution`) and the range rate. `n` is a normal random number, a new one for each quantity and each measurement. A standard deviation is a number (in the quantity's unit, or with a unit of its own) or a definition in group variables, worked out at each measurement with the truth of that measurement: `"15 + 2e-4 * radar.true_range"` grows with the range, `"0.5 + 0.002 * radar.true_range"` is half a metre close by and 4.5 m at 2 km.

**Random numbers.** Each sensor draws from its own stream of random numbers, named after it, from the group's `seed` (a whole number, default 1). A group runs the same way every time; another `seed` gives other noise. In a Monte Carlo study of the group (`groups.md`), each run's seed is the group's seed, so its sensors' noise and its links' dropouts differ from run to run.

### When it measures

A sensor measures at time 0 and every `period` after, in group time. The members are stepped to each of its times, as for a group's controller, so a fast sensor adds stops to their integration. At a moment when several things happen, they happen in this order:

1. The group's recorders record, with the values from before the moment.
2. The group's controllers that are due run.
3. The sensors that are due measure, and the links they feed send what they measured.
4. At an exchange, the other links are passed on.
5. Values on their way that are due are delivered.
6. The events, the stop condition and the joins whose conditions this moment made true take place.

A sensor's outputs change only when it measures (except `age`, which grows with time), so a condition such as `"radar.valid < 0.5"` becomes true at the measurement that loses the target, and an event on it takes place then:

```jsonc
"events": {
  "below_horizon": { "when": "radar.visible < 0.5", "message": "the aircraft sinks below the radar's horizon" }
}
```

A recorder's row at a measurement's time shows the values from before it, as a row shows a controller's assignment only from the next row.

## Links with time

Any held link (not a continuous one) may have:

| Key | Meaning |
|---|---|
| `latency` | Seconds from the moment a value is sent to its delivery. The members are stepped to each delivery time. |
| `dropouts` | The fraction of values that never arrive, each lost or not at random, independently of the others |
| `message` | A name: the links of one message arrive, or are lost, together |

A link from a sensor's output is sent as the sensor measures, not at exchanges; any other link is sent at each exchange. Values due at the same moment are delivered in the order they were sent.

A **message** keeps values together that belong together, such as a measurement and its time:

```jsonc
"links": {
  "chaser.track_position": { "from": "radar.position", "message": "track", "latency": 0.5, "dropouts": 0.1 },
  "chaser.track_time": { "from": "radar.measured_at", "message": "track", "latency": 0.5, "dropouts": 0.1 }
}
```

Without the message, each link would be lost on its own draws, and a position could arrive with the time of another. The links of a message come from the same sensor (or are all sent at exchanges) and have the same `latency` and `dropouts`; they may go to different members, which then all receive it or none does. Each link's or message's dropouts come from its own stream of random numbers, from the group's `seed`.

A saved group (`group.save()`) keeps the values on their way and the sensors' last measurements, and continues bit for bit after `Group.restore`.

## The examples

**The airport's radar** (`examples/airport_radar.jsonc`). A surveillance radar on a hill 70 km south of the light aircraft's field, 70 m above the ellipsoid, turns once every 4.8 s. On the runway, 50 m up, the aircraft is below the radar's horizon. The radar sees it from 43.2 s, in the climb about 100 m above the field, follows it through the cruise at 300 m, and loses it at 216 s on the approach, some 130 m above the field and 79 km away. The standard deviation of its range grows from 29 m to 31 m over that distance, and it misses about one echo in ten at these ranges.

**Steering by the station's radar** (`examples/rendezvous/radar_approach.jsonc`). The supply craft of the rendezvous example is no longer told the truth. A radar on the station measures it once a second in the station's local orbit frame, with 4.5 m of noise in range at 2 km and 0.7 m at 100 m; the station radios each measurement with its time, half a second late, and one message in ten is lost. The craft's guidance (`tracked.lua`) keeps an estimate of its position and velocity with an alpha-beta filter, brings it forward to the present to make up for the delay, and steers by it to the hold point 100 m behind the station. It holds there within 0.75 m, against 0.5 m when told the truth.

## How it is checked

`tests/unit/test_sensing.cpp`, and the examples in `tests/unit/test_examples.cpp`:

- A radar at a site measures a target's range, azimuth and elevation as the geometry gives them, within 1e-14; between measurements its values hold and its age grows.
- On the equator, a site 30 m up sees a target 500 m up out to the angle the geometry of the ellipsoid's circle gives, and not 1e-4 rad beyond it.
- Noise whose standard deviation grows with the range, a bias and an azimuth noise have the spread and mean their definitions give, over 2000 measurements; the same seed gives the same numbers, another seed others.
- A maximum range, a field of view and a probability of detection of one half let the sensor see as they should.
- A sensor on a member sees, in the local orbit, inertial and fixed frames, what the group's pairs give for the same two satellites: the same position within 1e-6 m and the same range rate and angles.
- Links from a sensor deliver its measurements at their times plus the latency; a group saved with values on their way continues as the original; 30 % dropouts lose 30 % of 2000 values. The links of a message arrive together or not at all: every message that arrives carries the position measured at the time it carries.
- Losing a track is an event at the measurement that loses it; so are a stop condition and a join on it.
- The examples: the surveillance radar sees the aircraft at the measurement times in the climb and the approach, with its range's noise as defined; the supply craft steering by the radar holds within 1.5 m of its hold point, its estimate within 1.5 m of the truth.
