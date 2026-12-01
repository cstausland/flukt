# Groups of simulations: design

Status: agreed on 25 November 2026 for milestone 26, with all the recommendations of section 13. All three parts are built (milestone 26); `docs/groups.md` is the user's documentation. Section 15, added on 25 November 2026, describes sensing between members (sites, radars, links with latency and dropouts), agreed as milestone 27 and built; `docs/sensing.md` is the user's documentation. Section 16 records what was decided while building both.

A **group** flies several vehicles together: satellites in formation, a spacecraft meeting a station, a chase aircraft beside a test aircraft, a launcher and the stages it drops. Flukt stays a simulator of one rigid body: a group is made of ordinary single-body simulations, its **members**, which it steps to common times, lets see each other, and records together. It is the layer that `examples/camera_drone.py` writes by hand today, made part of Flukt so that tools built on it (and their users) need not write it again.

The members only exchange information: what one knows of another's position, velocity or anything else. There is no contact between them, no docking forces, tethers or wakes (section 12).

## 1. What a group does

- It owns its members, each built from its own configuration (or vehicle file and scenario), and checks that they live in the same world: the same central body, the same Earth orientation and ephemerides, compatible epochs (section 3).
- It steps them to common times, the **exchange times**, in parallel where it can, and in between passes values from one member to another: held until the next exchange by default, or continuously for tighter coupling (section 4).
- It computes the geometry between members: relative position and velocity in a frame chosen, range, range rate, line of sight and its rate (section 5).
- It finds events between members, such as a closest approach or a distance crossed, at their exact times, and acts on them (section 6).
- Members join it during the run, from the bodies another member releases, and leave it when their runs end (section 7).
- It records on one time grid, saves and restores, and runs Monte Carlo studies as a whole (sections 8 and 9).

## 2. A group file

A group is described by a file of its own, which names its members' configurations; the same group can be built in code (section 10). A rendezvous, abridged:

```jsonc
{
  "format_version": 1,
  "kind": "group",
  "description": "A made-up supply craft approaches a made-up station to a hold point 100 m behind it",

  "members": {
    "station": { "configuration": "station.jsonc" },
    "chaser":  { "configuration": "chaser.jsonc",
                 "changes": { "setup": { "initial_state": { /* 2 km behind, 500 m below */ } } } }
  },

  // Values are exchanged every second; the chaser's guidance reads the station's state.
  "exchange": { "every": 1.0 },
  "links": {
    "chaser.target_position": { "from": "station.inertial.position" },
    "chaser.target_velocity": { "from": "station.inertial.velocity", "coupling": "continuous" }
  },

  // The geometry between members, by name.
  "relative": {
    "approach": { "from": "station", "to": "chaser", "frame": "lvlh" }
  },

  "events": {
    "closest": { "when": "approach.range_rate > 0" },
    "keep_out": { "when": "approach.range < 200", "stop": true }
  },

  "stop": "time >= 7200",

  "record": {
    "approach": { "variables": ["time", "approach.position", "approach.range", "chaser.thrust.magnitude"],
                  "every": 5, "file": "rendezvous.json" }
  }
}
```

**Names.** In a group, a member's variables are named with the member first, `chaser.geo.altitude`, and the geometry with the name of its pair, `approach.range`. `time` is the group's time. Expressions in a group file (`when`, `stop`, recorded variables) use these names.

**A member's configuration does not know the group.** It is an ordinary configuration that runs alone too. What the group gives it arrives in stored variables (`{"initial": ...}`) that the group assigns, as a host program does today; what the group reads from it are its variables. So a member can be tested alone, with the values it would be given written in.

## 3. Time and frames

**Time.** The group's time is seconds since the group's epoch, in TAI. Members that start with the group share its epoch and its time zero; their own times are the group's. A member that joins later (section 7) has its own epoch, the moment it joins, and its time is the group's less that offset. Members without an epoch (a flat Earth, or the Earth without a date) are allowed only if no member has one; they then share time zero.

**The same world.** At setup the group compares the members' resolved `run` settings and refuses a group whose members differ in the central body and its data, the Earth orientation mode and its data, the ephemerides, or the terrain. Integration frames may differ: one member may fly in the Earth-fixed frame and another in the inertial frame.

**One frame for the geometry.** The group compares members through the Earth-fixed frame (or the body-fixed frame of another central body), which is the same for all of them whatever their epoch and integration frame, and expresses the result in the frame asked (section 5). In the `full` orientation mode this is exact. In `simple` and `frozen`, a member that joins at another epoch has its inertial frame frozen at that epoch; the Earth-fixed frames still agree to the accuracy of those modes (`frames_and_time.md`), a few metres per day between epochs in `frozen`.

**Linked vectors.** A link copies numbers: a position linked from one member's `inertial.position` into another member's stored variable is in the source's inertial frame. Where frames could differ, the group's own outputs (`approach.position`, in a frame named) are the safe source; the group refuses links between the built-in variables that are in the integration frame (`state.position`, `aero.velocity` and the like) when the two members integrate in different frames.

## 4. Stepping and exchanges

**Intervals.** The group advances from one exchange time to the next (`exchange.every`, or a list of times). Within an interval each member integrates on its own, with its own steps, events and controllers; at the end each lands exactly on the exchange time. Then the links are applied and the next interval begins. Exchanges are like controllers: a linked value jumps at the exchange and the receiving member's integration restarts there.

**Held values** (`"coupling": "hold"`, the default). At each exchange the receiving stored variable takes the source's value at that time and holds it until the next. This is what a real system does when a message is sent at intervals, and it is how `camera_drone.py` works now; the group reproduces that program's results exactly.

**Continuous values** (`"coupling": "continuous"`). The receiving member sees the source's value at every moment of its integration, not a held sample: the source is integrated over the interval first, its steps are kept, and the group computes the linked value from them at whatever time the receiver asks (the integrator's dense output for states; the source's model evaluated at the interpolated state for other variables). The receiving variable becomes a definition that the group fills. This needs an order: a member that reads another continuously is integrated after it. A cycle of continuous links (each reading the other continuously) is refused; held links may go both ways.

**Parallel members.** Members that do not read each other continuously integrate an interval at the same time, on the threads of the batch machinery; continuous links make an order of stages, each stage in parallel. Results do not depend on the number of threads: within an interval the members are independent, and exchanges happen in name order.

**Group controllers.** Code may act at exchange times with a function that sees all members (`get`, `set`, `log`, `stop`): a C++ or Python callback, as for a single simulation's controllers. This is for coupling that links cannot express, such as a ground station that schedules commands to several satellites.

## 5. Relative geometry

A pair (`"relative"`) names an observer (`from`) and a target (`to`), and a frame:

| `frame` | Axes |
|---|---|
| `inertial` | The inertial frame of the group's epoch |
| `fixed` | The central body's fixed frame |
| `lvlh` | The observer's local orbit frame (z towards the centre, y against the orbit's angular momentum, x completing; as `attitude.lvlh`), the frame of rendezvous and of the Clohessy-Wiltshire equations |
| `body` | The observer's body axes, for sensors and pointing |

Its outputs, all of the target relative to the observer: `position`, `velocity` (the derivative in the frame chosen, so that in `lvlh` it is the relative velocity of rendezvous, with the frame's rotation taken out), `range`, `range_rate`, `direction` (unit vector), the line of sight's `azimuth` and `elevation` in the frame and their rates, and `closing_speed` (minus the range rate). They are computed from the members' states at any time the group needs them: at exchanges, for recording, and for events.

## 6. Events between members

A group event has a condition in group variables, `"approach.range < 200"`, `"approach.range_rate > 0"` (a closest approach, where the range stops falling), `"chaser.geo.altitude < station.geo.altitude"`. Its time is found as exactly as a single simulation's events: after each interval, the group evaluates the condition along both members' kept steps, and if it changed inside the interval, it locates the moment by root finding on the interpolated states, to within 1e-12 of the time scale.

What an event does:

- it is always logged, with the group's time and the values of the group's snapshot variables;
- `"stop": true` ends the group there;
- `"set"` assigns stored variables of members (`"chaser.mode": 2`), in the units of each, as a single simulation's events do.

An event that stops or assigns must act at its own time, not at the end of the interval. Each member therefore keeps a **checkpoint** at the start of every interval: its state, stored values, phase, schedules and events, with its recordings cut back rather than copied. When an event inside an interval acts, every member returns to the checkpoint, advances to the event time, the event acts, and the interval continues from there. An event that only logs costs nothing of the kind.

## 7. Members that join and leave

**Joining.** A member's phase may release bodies (`releases`, `vehicles.md`), each with a record of its state at the release. In a group, a release can make a new member: the group file says which configuration flies the released body, and the new member starts from the record, at the release's time, with its own epoch then:

```jsonc
"members": {
  "launcher": { "configuration": "launch_to_orbit.jsonc" },
  "first_stage": { "joins_from": "launcher", "release": "first_stage",
                   "configuration": "first_stage_descent.jsonc" }
}
```

A member can also be added from code at any time, with its simulation and the group time it starts at.

**Leaving.** A member whose run has ended (a stop condition, the end of its last phase, landing) stays in the group with its last values, which the geometry and links go on using; it is no longer stepped. A member whose run fails stops the group with its message, unless the group says `"on_failure": "continue"`. The group ends at its own stop condition, when all members have ended, or at an event that stops it.

## 8. Recording

A group recorder records group variables (members' variables, pairs' outputs, `time`) on one grid of group times (`every`), and at events and phase changes of members as a single simulation's recorders do. Values at grid times come from the members' kept steps, so the grid adds no stops to the integration. The members' own recorders go on as configured, in their own time. Results files are the same formats as for simulations (`results.md`), with the provenance of every member's configuration.

## 9. Save, restore and Monte Carlo

**Save and restore.** A group saves as JSON: the group's own state (time, the held values, the event conditions, the recorders) and each member's saved run. Restored, it continues bit for bit as the original would.

**Monte Carlo.** A group file may have a `monte_carlo` section as a configuration does, whose dispersions name members' variables (`chaser.thrust_factor`) and whose outputs are group variables at the end or at events (`approach.range` at `closest`: the miss distance at the hold point). Each run of the study is one group, and the runs share the work across threads as single simulations do; within a run of a study the members step in order, not in parallel.

## 10. Interfaces

- **C++:** `flukt::Group`, built from a group file or text, or from simulations in code (`Group::add(name, Simulation, join_time)`); `advance_to`, `run`, `get`, `set`, `member(name)` (the member's `Simulation`), `results`, `write_recording`, `save`, `restore`, and controllers as callbacks.
- **Python:** `flukt.Group`, the same, with `group.member("chaser")` a `flukt.Simulation`; `flukt.monte_carlo` takes group files.
- **The program:** `flukt run`, `flukt check` and `flukt monte-carlo` accept group files (`"kind": "group"`), and `flukt schema` has a schema for them.
- **C and JavaScript:** a group from a file or text, stepped, read and recorded, as for simulations.

## 11. Examples

All made up, and none of them weapons:

- `rendezvous.jsonc`: a supply craft approaches a station from 2 km behind and 500 m below to a hold point 100 m behind it, with guidance in the station's local orbit frame from held values of the station's state; a keep-out sphere and the closest approach as events.
- `chase_aircraft.jsonc`: a chase aircraft keeps station beside the light aircraft (`light_aircraft.jsonc`) through its climb and turns, its autopilot fed the leader's position continuously.
- `launch_and_stages.jsonc`: the launcher of `launch_to_orbit.jsonc` with its first stage joining the group at separation and falling to the sea, recorded together (what `first_stage_impact.py` does in steps today).
- `camera_drone.jsonc` as a group file, beside the Python program, giving the same result.

## 12. Out of scope

- Forces between members: contact, docking and berthing mechanics, tethers, towing, wakes and downwash, plumes impinging on another vehicle. Each would make the members one coupled system, which is the several-body simulation that Flukt leaves out by design.
- Bandwidth and the contents of messages on communication links. Latency and dropouts on links come with milestone 27 (section 15).
- Groups of groups, and members that are not Flukt simulations (other than through a group controller in code).

## 13. Questions for review

Decided on 25 November 2026: all six as recommended.

1. **Coupling.** Held values (default) and one-way continuous values, with cycles of continuous links refused; no iteration between members that read each other continuously (waveform relaxation). *Recommended.* Tight two-way coupling is then approximated by a short exchange interval.
2. **Group files and code.** A group described by its own file (runs from the program, Monte Carlo, schema), and the same built in code. *Recommended*, as both kinds of users (tools on Flukt, and engineers with files) need it.
3. **Exact events with checkpoints.** Events between members that stop the group or assign values act at their own time, through each member's checkpoint at the start of the interval (section 6). *Recommended.* The alternative, acting at the next exchange, is simpler but inexact by up to an interval.
4. **Group controllers in Lua.** Callbacks in code only for now; Lua at the group level later if wanted. *Recommended*, since a group-level Lua state would be separate from the members' and needs a design of its own.
5. **C and JavaScript.** Thin bindings in this milestone, as for simulations. *Recommended*, to keep the bindings in step.
6. **Examples.** The four of section 11. *Recommended*; any could be swapped for formation flying of two satellites under differential drag.

## 14. Plan

In three parts, each committed and tested on its own:

1. **The core.** `Group` in C++ and Python, group files with members, time and frame checks, exchanges with held links, the relative geometry, group recorders, `flukt run` and `check`, the schema. Example: the rendezvous.
2. **Coupling and events.** Kept steps and continuous links (ordering, refusal of cycles), events between members with exact location and checkpoints, group controllers, parallel stepping. Examples: the chase aircraft and the camera drone as a group.
3. **Joining, saving and studies.** Members joining from releases and leaving, save and restore, Monte Carlo of groups, the C and JavaScript bindings, the documentation (`groups.md`) and validation. Example: the launcher and its stages.

**How it will be checked.** A group of members that do not interact gives each member's results bit for bit as when it runs alone, at any number of threads. The camera drone as a group gives the Python program's results bit for bit. Continuous coupling to a target whose motion is known in closed form (a Kepler orbit) agrees with a single simulation that computes the target itself, to the integration tolerance. The relative motion of two nearby orbits in the `lvlh` frame agrees with the Clohessy-Wiltshire solution, with a difference that shrinks as the square of the separation. Closest approaches between two Kepler orbits are found at the time and distance of an independent computation. A saved and restored group continues bit for bit.

## 16. Decided while building

- **Frames are the observer's.** Every frame of a pair is centred on its observer (`from`), the local orbit frame too: the chaser's position in the station's local orbit frame is the pair `{"from": "station", "to": "chaser", "frame": "lvlh"}`, as rendezvous is usually described. (The first draft gave the target's local orbit frame.)
- **Members in name order.** Group files are JSON objects, whose keys have no order that survives parsing, so members are kept, and exchanges made, in the order of their names; except that a member comes after those it reads continuously, since its first evaluation, at time zero, asks them.
- **Continuous links as external inputs.** A continuous link turns the receiving stored variable into a definition that asks the simulation's `ExternalInputs` (`SetupOptions::external_inputs`), which the group binds to its own members; callbacks could not do it, since a model, and so its callbacks, is shared by every copy of a simulation, and a copy of a group must read its own members. The group rebinds its members' inputs when it is copied or moved.
- **Kept steps and `values_at`.** A member keeps the dense output of each step of the current interval, with its stored values and phase, so that its values at any moment of the interval can be had without disturbing the run. Members keep steps only where they are needed: sources of continuous links, and every member when the group has events, a stop condition other than a time, or recorders between exchanges.
- **Checkpoints** copy a member without its recordings, log and Lua state (which return_to cuts back or keeps), so taking one at each interval is cheap. Lua globals are not returned, as in any copy.
- **Recording** takes rows between exchanges from the kept steps (part 1 recorded at exchanges only); **the stop condition** is located as an event is (part 1 checked it at exchanges).
- **Threads** step only the members that read no other continuously, since a member being read must not step while another reads it.
- **Joining** is written `"joins": {"from": member, "release": name}` or `"joins": {"when": condition, "values": {...}}` (the draft had `joins_from`), and covers members that join when a condition holds, which the camera drone needs. A joining member's model is set up at the start, for its variables, and again when it joins, with its epoch and state then; it catches up to the end of the interval, so the others need no checkpoint. Without an epoch, members that join later turn their central body from their own time zero, so the geometry is computed through the inertial frame, which they share, instead of the fixed frame.
- **The camera drone as a group** comes close to `camera_drone.py` but is not the same bit for bit, as the group joins at the moment the parachute opens and exchanges on its own grid of times; held links against a program are checked bit for bit with satellites instead.
- **Studies** give each member its own random seed per run, the run's seed told apart by the member's place. `flukt run --save-at` stays with single configurations; groups save and restore through the interfaces.

Milestone 27:

- **Events at a moment.** A condition that becomes true because of what happens at a moment (a sensor that loses its target, a value a link delivers, a group controller's assignment) takes place at that moment. Milestone 26 took the conditions after the moment as the start of the next interval and so missed such changes; this holds for links and controllers too.
- **Messages, not lists.** Values that belong together, such as a measurement and its time, travel as the links of one `message`, which share their random numbers and so arrive or are lost together. A link from a list of sources into one stored variable was tried first and dropped: stored variables are scalars or vectors, so a position and its time cannot be one. The random number of a sending is picked by the moment (the sensor's measurement, or the exchange), so links of a message stay together even when one of them is not sent (its member has ended).
- **No measured velocity.** A radar measures the range rate along the line of sight, and only with a `range_rate_sd`; a velocity is for the consumer's filter to estimate, as `tracked.lua` does.
- **The truth beside the measurement** is that of the last measurement, seen or not, so that the measured minus the true value is the error of that measurement.
- **Detection** is drawn afresh at each measurement, independently, with a probability that may be a definition of the truth.
- **Frames.** A site's sensor measures in the site's north-east-down axes or the fixed frame; a member's in its body axes, the local north-east-down axes, its local orbit frame, the inertial or the fixed frame. A flat Earth's sites are placed by `north`, `east` and `altitude`.
- **Seeds.** The group has a `seed` of its own; each sensor and each link or message draws from a stream named after it. In a study, the run's seed is the group's.

## 15. Sensing between members (milestone 27)

In the systems that tools on Flukt describe, a vehicle rarely knows another's true position: it learns it from a sensor, often someone else's, with errors, at intervals, and not at all when the other is out of reach. A chaser may follow what a radar on the ground reports of a target, noisier near the edge of the radar's range and frozen when the target leaves it. Milestone 27 adds this as a third kind of thing in a group, beside members (the truth) and links (who is told what): **sensors** that observe a member from somewhere and produce measurements.

```
station (truth) --> radar (measures, with errors) --> link --> chaser.target_position
```

The receiving member does not change: its configuration still has a stored `target_position` and does not know whether it comes from the truth, a radar or a radio message. Only the group file says.

**Where a sensor sits.**

- On a member: a radar or a camera on the chaser, measuring in its body axes, with a field of view.
- At a **site**: a fixed point on the central body (latitude, longitude, altitude), such as a ground radar or a ground station, with an elevation mask. A site is not a flying body and is not integrated; it is placed. Sites are useful beyond sensors, for example as the ends of links to the ground.
- On a third member: a radar aircraft that observes two others.

```jsonc
"sites": {
  "approach_radar": { "latitude": { "value": 59.9, "unit": "deg" },
                      "longitude": { "value": 10.6, "unit": "deg" }, "altitude": 30 }
},
"sensors": {
  "radar": { "type": "radar", "on": "approach_radar", "observes": "light_aircraft",
             "rate": 1, "max_range": 80000, "elevation_mask": { "value": 2, "unit": "deg" },
             "range_sd": "10 + 2e-9 * radar.true_range^2",
             "azimuth_sd": 0.002, "elevation_sd": 0.002, "frame": "fixed" }
},
"links": {
  "chase.target_position": { "from": "radar.position", "latency": 0.5 }
}
```

**What a sensor does,** in the manner of Flukt's sensors on a vehicle (`sensors.md`):

- It measures at its own rate, from the group's geometry between where it sits and what it observes, at those moments.
- It sees the target only when it can: within its range and its field of view or above its elevation mask, with the central body not in the way; later perhaps with a probability of detection that falls towards the edge of its range.
- Its errors are noise in what it measures (range, azimuth, elevation, and range rate if it measures it), biases, and resolution. Their sizes are ordinary definitions, so they can be expressions or tables of the true geometry (`radar.true_range`): growing with range, or as the radar equation has it, with the noise growing as the square of the range.
- Its random numbers come from the group's seeded streams, so a run repeats exactly and the runs of a Monte Carlo study differ.
- When it loses the target, its measurement keeps its last value, `valid` becomes 0, and `age` (the time since the last measurement) grows. Losing and regaining a track can be group events.
- Its outputs are the measured position (and velocity, if it measures range rate) in the frame asked, the raw measurements, `valid`, `age`, and the true geometry beside them for analysis.

**Links with time.** A sensor's measurement times are the delivery times of the links it feeds, so a measurement arrives when it is made, not at the next exchange. A link may add **latency** (the value arrives some time after it was sampled) and **dropouts** (a given fraction of values never arrive, drawn from the seeded streams).

**What stays outside.** What a vehicle makes of noisy, late or stale measurements (a tracking filter, extrapolation, fusion of several sensors) belongs to its guidance, in Lua or a callback, or to the tool built on Flukt; Flukt may later offer a simple tracking filter. Building scenarios, access and coverage analysis, networks of communication and the views are the tool's.

**Examples,** civilian as all of Flukt's: an air-traffic radar at a site that tracks the light aircraft and loses it behind the horizon, feeding a chase aircraft; a rendezvous radar on the chaser of the rendezvous example, whose noise shrinks as it closes in.
