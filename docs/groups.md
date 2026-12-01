# Groups: several vehicles flown together

Flukt simulates one rigid body per simulation. A **group** flies several of them together: a supply craft and the station it approaches, satellites in formation, a camera drone beside an aircraft. Each vehicle, a **member** of the group, is an ordinary simulation of its own configuration; the group steps the members to common times, tells them about each other (at intervals, or at every moment), measures the geometry between them, finds the moments that concern several of them, such as their closest approach, and records them together.

The members only exchange information: what one is told of another's position or anything else. Nothing in a group pushes on a member: there is no contact, no docking, no tether and no wake. `docs/design/groups.md` explains the design and the decisions behind it.

Four examples are complete groups: `examples/rendezvous/` (a supply craft approaches a station), `examples/chase/` (a camera drone keeps station beside the light aircraft), `examples/stages/` (a launcher and the first stage it drops, which joins the group at separation) and `examples/camera_drone_group.jsonc` (a drone that joins when a rocket's parachute opens, and films its descent). Run them with `flukt run examples/rendezvous/rendezvous.jsonc`.

Members may also learn of each other through sensors: radars on sites or members, with noise, limited range and a horizon, whose measurements links deliver late or not at all. `sensing.md` describes them, with two more examples: `examples/airport_radar.jsonc` and `examples/rendezvous/radar_approach.jsonc`.

## A group file

```jsonc
{
  "format_version": 1,
  "kind": "group",
  "description": "A supply craft approaches a station to a hold point 100 m behind it",

  "members": {
    "station": { "configuration": "station.jsonc" },
    "chaser": { "configuration": "chaser.jsonc" }
  },

  "exchange": { "every": 1 },

  "relative": {
    "approach": { "from": "station", "to": "chaser", "frame": "lvlh" }
  },

  "links": {
    "chaser.rel_position": { "from": "approach.position" },
    "chaser.rel_velocity": { "from": "approach.velocity" }
  },

  "stop": "time >= 3600",

  "record": {
    "approach": { "variables": ["time", "approach.position", "approach.range", "chaser.thrust"],
                  "every": 10, "file": "rendezvous.json" }
  }
}
```

| Key | What it is |
|---|---|
| `format_version`, `kind` | `1` and `"group"`: what makes the file a group file |
| `members` | The members, by name: each with its `configuration` (a file name, relative to the group file, or the configuration itself), optional `changes`, and `joins` if it joins later |
| `exchange` | `every`: seconds between the moments at which the members are stepped to a common time and the links are passed on |
| `relative` | Pairs of members whose geometry the group computes (below) |
| `links` | What the group passes to members (below) |
| `events` | Moments that concern members, such as a closest approach (below) |
| `controllers` | Functions of the host program that act on the members (below) |
| `stop` | A condition in group variables that ends the group |
| `record` | The group's recorders |
| `threads` | How many threads step the members (default 1) |
| `monte_carlo` | A Monte Carlo study of the group (below) |
| `sites`, `sensors`, `seed` | Fixed points on the central body, sensors that observe members, and the seed of the group's random numbers (`sensing.md`) |

A group file may also have a `description`, `extensions` (as configurations have) and a `$schema`: `schema/flukt-group.schema.json`, which `flukt schema --group` writes, lets an editor complete and check group files.

**Names.** In a group, a member's variables have the member's name in front, `chaser.geo.altitude`; the outputs of a pair, a site or a sensor have its name in front, `approach.range`, `radar.valid`; and `time` is the group's time. The names of members, pairs, sites, sensors and recorders are letters, digits and underscores, starting with a letter or underscore, and members, pairs, sites and sensors share one set of names.

## Members

A member is a configuration like any other, and runs alone too. It does not know that it is in a group: what the group tells it arrives in its stored variables (`{"initial": ...}`), and what the group reads from it are its variables. A member can therefore be tested alone, with the values it would be told written in as their initial values.

`changes` are merged onto the member's configuration as a vehicle's changes are (`vehicles.md`): objects key by key, a `null` removes a key, anything else replaces. File names in them are relative to the member's configuration. The same configuration can so serve several members:

```jsonc
"members": {
  "leader": { "configuration": "satellite.jsonc" },
  "follower": { "configuration": "satellite.jsonc",
                "changes": { "setup": { "initial_state": { "orbit": { "true_anomaly": -0.001 } } } } }
}
```

**The same world.** The members of a group fly in one world: the group refuses members that differ in the central body, the epoch (those that start with the group start together at the same moment), the orientation of the central body and its Earth orientation data, the ephemerides or the terrain. Their integration frames, models, integrators and recorders may differ.

### Members that join later

A member may join the group during the run: from another member's release, or when a condition becomes true.

```jsonc
"members": {
  "launcher": { "configuration": "../launch_to_orbit.jsonc" },
  "first_stage": { "configuration": "first_stage.jsonc",
                   "joins": { "from": "launcher", "release": "first_stage" } },
  "drone": { "configuration": "camera_drone.jsonc",
             "joins": { "when": "rocket.chute_area > 2",
                        "values": { "start_north": "rocket.state.position.x" } } }
}
```

- **From a release** (`vehicles.md`): when the member `from` releases the body `release`, the member starts from the release's record: its state, and its epoch, at the moment of the release. Its configuration flies the released body (its vehicle, world, recorders and stop); its own initial state and epoch are replaced. `examples/stages/stages.jsonc` flies a launcher to orbit and its first stage to the ground in one group, as `examples/first_stage_impact.py` does in two runs.
- **When a condition holds**: the member starts when a condition in group variables becomes true, at that moment as an event is found, with its stored variables starting from `values`, expressions in group variables at that moment (a number works too). With an epoch, its epoch is the group's at that moment.

A member that has not joined has no values: its variables and the pairs it is in are not a number, so conditions on them are false, and links to and from it wait. When it joins, its time starts at zero (its `time` is the group's less the moment it joined), the links that go to it are passed on at once, and it catches up with the others to the end of the interval. The others go on as they were, so no checkpoint is needed.

Each member's central body turns from its own epoch. With an epoch, the central body's fixed frame is therefore the same for every member, and the group compares members through it. Without one, the body of a member that joins later starts turning at its own time zero, so its Earth-fixed frame is turned from the others'; the inertial frame is then the one they share, and the group compares members through it. A position linked from one member to another through an Earth-fixed variable then needs an epoch.

**The members' order.** Members are kept in the order of their names, except that a member that reads another continuously comes after it (below); everything the group does to them at an exchange happens in that order.

## Exchanges and links

The group advances from one exchange time to the next: 0, `every`, 2 `every`, and so on from the start. In between, each member integrates on its own, with its own steps, events and controllers, and lands exactly on the exchange time. Then the group passes on its links, and the next interval begins.

A **link** passes a group variable to a member's stored variable:

```jsonc
"links": {
  "chaser.rel_position": { "from": "approach.position" },
  "chaser.target_altitude": "station.geo.altitude"
}
```

At each exchange, the stored variable takes the value its source has at that moment, and holds it until the next exchange: the way a value sent by radio at intervals arrives. A held link may also deliver late, lose values, and carry several values as one message (`latency`, `dropouts` and `message`, `sensing.md`); a link from a sensor's output is sent as the sensor measures. The source and the stored variable must have the same number of values. Assigning a member's variable restarts its integration, as a controller's assignment does, so the exchange interval is a trade between how fresh the values are and how much the restarts cost.

What happens at an exchange, in order:

1. The members arrive at the exchange time.
2. The group's recorders record, with the values from before the exchange (as a recorder shows a controller's assignment only from its next row).
3. The group's stop condition is checked.
4. The group's controllers that are due run (below).
5. The sensors that are due measure (`sensing.md`).
6. The links are passed on, in the members' order.
7. Values on their way through links with latency that are due are delivered (`sensing.md`).
8. The events and joins whose conditions this moment made true take place.

Between exchanges, at the times of the group's controllers and sensors and of deliveries, steps 3 to 8 happen without the links of step 6.

At the start, time zero is an exchange too: the members begin with their configured values, and the links are passed on before the first step.

### Continuous links

A link with `"coupling": "continuous"` gives the source's value at every moment, not a value held from the last exchange:

```jsonc
"links": {
  "drone.target_position": { "from": "plane.geo.position_fixed", "coupling": "continuous" }
}
```

Over each interval the group first integrates the source, keeping its steps; then it integrates the member that reads it, and each time that member's integrator wants the value, the group computes it from the source's steps at that moment (the integrator's dense output for the state, the source's models for the rest). The receiving variable is a stored variable in the member's configuration, so that the member still runs alone; in the group it becomes a definition the group fills, and cannot be assigned. A continuous link gives a whole variable, not one component.

The order matters: a member is integrated after the members it reads continuously. A member cannot read itself, and continuous links that go round in a circle (a reads b, b reads a) are refused, since neither could be integrated first; make one of them `hold`, with a short exchange interval if it must be fresh. After a source's run has ended, its last values are read.

Continuous links cost the source's models once more for each evaluation of the reader's, and the source's steps are kept; they are for values that change too quickly to hold, such as another vehicle's absolute position.

**Frames.** A link copies numbers. A vector in a member's integration frame (`state.position`, `aero.velocity` and the others whose description says "integration frame") means something else in a member that integrates in another frame, and the group refuses such a link. A vector in a named frame, such as `inertial.position`, or a pair's output, means the same to every member.

**Values that change quickly.** A held value is as old as the time since the last exchange. A craft's own position changes by kilometres in a second of orbit, but its position relative to a neighbour hardly at all, so links of relative geometry (a pair's outputs) work with longer intervals than links of absolute positions.

## Relative geometry

A pair names an observer (`from`), a target (`to`) and a frame centred on the observer:

| `frame` | Axes |
|---|---|
| `inertial` (default) | The observer's inertial frame (the GCRS with `frozen` and `full` Earth orientation) |
| `fixed` | The central body's fixed frame |
| `lvlh` | The observer's local orbit frame: z towards the central body's centre, y against the orbit's angular momentum, x completing the triad (along the motion on a circular orbit). The frame of rendezvous: Clohessy and Wiltshire's equations hold in it. |
| `body` | The observer's body axes |

Its outputs, all of the target relative to the observer, in that frame:

| Output | Meaning |
|---|---|
| `position` | Where the target is |
| `velocity` | How fast that changes, as seen in the frame: the derivative in the turning frame, with the frame's own rotation taken out. In `lvlh` this is the relative velocity of rendezvous. |
| `range`, `range_rate` | The distance, and its rate (positive while it grows) |
| `closing_speed` | Minus the range rate |
| `direction` | The unit vector along the line of sight |
| `azimuth`, `elevation` | The line of sight's angles: the azimuth `atan2(y, x)`, the elevation above the frame's xy plane, towards -z in `lvlh` and `body` (whose z points down) and towards +z in `inertial` and `fixed` |
| `azimuth_rate`, `elevation_rate` | Their rates |
| `line_of_sight_rate` | How fast the line of sight turns, `|position x velocity| / range^2` |

The local orbit frame turns with the observer's orbit: about the orbit's normal at `h / r^2`, and about the radius as the acceleration out of the orbit's plane (J2, a third body, thrust) turns the plane. Both are in the velocity. The body frame turns with the observer's angular velocity (`state.angular_velocity`); in three degrees of freedom, where the body has no rotation of its own, it is taken as not turning.

The geometry is computed from the members' positions and velocities in the central body's fixed frame, the same for all of them whatever their integration frames.

## Events between members

An event is a moment that concerns the group, where a condition in group variables becomes true:

```jsonc
"events": {
  "closest": { "when": "approach.range_rate > 0" },
  "keep_out": { "when": "approach.range < 200", "stop": true, "message": "inside the keep-out sphere" },
  "slow": { "when": "approach.range < 500", "set": { "chaser.mode": 2 } }
}
```

The group finds it at its own time, inside the exchange interval, to within 1e-12 of the time scale: after each interval it compares the condition at its start and end, and where it became true, locates the moment from the members' kept steps. An event is logged (with its `message`, or its condition); `"stop": true` ends the group there; `set` assigns members' stored variables there (in their units, or with a unit of their own), as a simulation's events do.

An event that stops or sets acts at its own time, not at the end of the interval: each member keeps a checkpoint at the start of every interval, and when such an event falls inside one, the members return to the checkpoint, advance to the event's time, and the event acts there. The rows recorded and the log entries made after the checkpoint are removed; values kept in Lua globals are not returned (as for a copy, `lua.md`), so anything a member must keep belongs in a stored variable.

A condition is compared at the start and the end of each interval, so one that becomes true and false again within an interval is not seen (`simplifications.md`); a shorter exchange interval sees more. A condition that becomes true at a moment, because of what a link, a controller or a sensor did then, takes place at that moment.

## The group's controllers

A controller of the group is a function of the host program (`guidance_and_control.md`) that runs at its rate and sees the whole group:

```jsonc
"controllers": { "ground_station": { "callback": "schedule", "period": 10 } }
```

```python
def schedule(c):                              # a flukt.ControllerContext
    if c.get("approach.range") < 500:
        c.set("chaser.mode", 2)

group = flukt.Group.from_file("group.jsonc", callbacks={"schedule": schedule})
```

It reads any group variable and assigns members' stored variables, logs and stops the group (`c.stop`), as a simulation's controllers do; it may return the time until it runs next. It runs at the start and then every `period` (or 1 / `rate`), at exchanges and between them: the members are stepped to each of its times. It is for what links cannot express, such as a ground station that schedules commands to several satellites. Controllers in Lua belong to members; the group has callbacks only.

## Stopping

A group ends when:

- its `stop` condition becomes true. The condition is in group variables, such as `"time >= 3600"` or `"approach.range < 150"`, and is found at its own time as an event is; `time >= T` stops the group at exactly T;
- an event with `"stop": true` happens, or a controller stops it;
- every member's run has ended (by its own stop condition or the end of its last phase): a member that ends stays in the group with its last values, and the others go on;
- a member's run fails: the group fails too, with the member's message.

`run()` needs a way to end: a `stop`, an event that stops, or members that all end by themselves. `advance_to(t)` runs any group to a time.

## Recording

A group recorder records group variables, at the start, every `every` seconds and at the end:

```jsonc
"record": {
  "approach": { "variables": ["time", "approach.position", "chaser.geo.altitude"],
                "every": 10, "units": { "approach.position": "km" }, "file": "approach.json" }
}
```

A vector is recorded as its components, `approach.position.x` and so on; `units` records variables in other units, as for a simulation's recorders (`units.md`). Without `every`, the group records at every exchange. Rows between exchanges come from the members' kept steps, as the members' own recorders interpolate theirs, so they add no stops to the integration. The members' own recorders go on as their configurations say. The results files are those of simulations (`results.md`); their provenance holds the group file's SHA-256 and each member's provenance.

## Threads

`"threads": n` steps the members that read no other continuously on n threads at once, each member on one; the members that read others are then stepped one after the other. Within an interval the members share nothing, so the results are the same, bit for bit, on any number of threads. Threads pay where the members are costly and the exchanges far apart; for members of a few microseconds an interval, starting the threads costs more than it saves.

## Saving, restoring and studies

**Save and restore.** `group.save()` gives everything the group holds, as JSON: its own state, its recorders' rows and each member's saved run (`analysis.md`); `Group.restore` sets the same group file up again and continues from it, bit for bit as the original would have, members that joined included. The group file must be the same (its SHA-256 is checked), with the same members' configurations and data. Save between calls of `advance_to`, as the group is between intervals then.

**Monte Carlo studies.** A group file may have a `monte_carlo` section, as a configuration does (`batch_runs_and_optimisation.md`), whose dispersions are members' stored variables and whose outputs and event outputs are group variables:

```jsonc
"monte_carlo": {
  "runs": 200, "seed": 7,
  "dispersions": { "chaser.thrust_factor": { "normal": { "mean": 1, "sd": 0.02 } } },
  "outputs": ["approach.range"], "event_outputs": ["approach.range"]
}
```

Each run is the group afresh, its members starting from the values drawn for it; each member has a random seed of its own for each run (`random.seed`), so that its sensors and turbulence differ from run to run and from the other members'. The runs share the study's threads; the results are the same on any number. `flukt monte-carlo group.jsonc` writes the table of runs and the table of the group's log entries with the event outputs (an event's values are those at its own time); `group.monte_carlo()` in Python gives the same as arrays, and `Group::study` in C++.

## Running a group

```
flukt check examples/rendezvous/rendezvous.jsonc
flukt run examples/rendezvous/rendezvous.jsonc --out results
```

`flukt check` sets the group and its members up and reports any problem. `flukt run` runs it, prints the group's log and each member's statistics, and writes into the folder the group recorders' files and `<name>.resolved.json` (the group file with its provenance); each member's recorder files and resolved configuration go into a folder of its own, `results/<member>`. `--all` and `--format` work as for configurations.

From Python:

```python
group = flukt.Group.from_file("examples/rendezvous/rendezvous.jsonc")
group.run()
approach = group.results("approach")          # a dictionary of NumPy arrays
group.get("approach.range")                    # any group variable
group.member("chaser").get("geo.altitude")     # a member's simulation, to read
group.write_outputs("results")
```

`flukt.Group.from_dict` takes the group as a dictionary, and a member's `configuration` may be a dictionary too, so a program can build a group without files. `advance_to`, `time`, `status`, `members`, `variables`, `set` (a member's stored variable, `"chaser.mode"`), `events`, `provenance` and `clone` work as for a simulation. A member's simulation is there to read; running a member by itself would take it away from the group's time.

In C++, `flukt::Group` (`flukt/sim/group.hpp`) has the same functions: `Group::from_file`, `from_text` and `from_config`, `run`, `advance_to`, `get`, `get_values`, `set`, `member`, `results`, `write_recording`, `save`, `Group::restore`, `restart`, `study`, and `write_group_outputs` (`flukt/io/output.hpp`) for the files. C and JavaScript have groups too (`c_and_javascript.md`).

## How it is checked

`tests/unit/test_group.cpp` and `tests/python/test_groups.py`:

- Members that do not interact fly in a group exactly as they do alone, stepped to the same times: the same states, bit for bit.
- A group with links gives, bit for bit, what a program gives that steps the members and passes the values by hand, as `examples/camera_drone.py` does.
- In every frame, the velocity of a pair is the derivative of its position: against differences of the positions over a second, within 1e-8 m/s, for two satellites in different orbits under J2, one of them integrated in the Earth-fixed frame with a turning body. The range, range rate, direction and the angles' rates agree with their definitions.
- In the local orbit frame, two satellites a distance d apart move as Clohessy and Wiltshire's equations say, with a difference that grows as d squared: 1.7 cm after 1500 s at 100 m, 6.9 cm at 200 m.
- The rendezvous example brings the supply craft to its hold point within 0.5 m and to rest relative to the station.
- A continuous link from a satellite on a circular orbit gives what the reader would compute from the orbit's closed form: the reader ends within 2.6e-8 m of a simulation that does so, after 300 s; the same link held for a second puts it 7.4 km away.
- Events between two bodies that drift past each other are found at their own times, inside exchange intervals of 3 s: the closest approach at 55 s and a stop at 80 m at 52.354 s, both within 1e-11 of the exact times; an event at 100 m that stops one body leaves it exactly where it was then.
- Rows recorded between exchanges are those the member's own recorder writes at the same times, bit for bit. Three members give the same results on one thread and on three. A group's controller runs at its times and assigns what it should, also from Python.
- The chase example keeps the camera drone between 42.5 and 43.6 m from the light aircraft (its station is 42.7 m away) through takeoff, circuit and landing.
- The first stage that joins from the launcher's release in `examples/stages` joins at the release's time and flies, bit for bit, as it does alone from the release's record, stepped to the same times. A member that joins when a condition holds starts at that moment with its start values from the group.
- A group saved after a member joined and restored continues bit for bit as the original: the states, the recorded rows and the log. A study of a group gives the same results on one thread and on four, and a run of it is the group set up with that run's values.
- The camera drone as a group (`examples/camera_drone_group.jsonc`) joins when the main parachute opens and is 1.7 m from its station at the landing, as `examples/camera_drone.py` keeps it within 1.9 m by hand; the two are close but not the same, as the group joins at the moment the parachute opens and exchanges on its own grid.
