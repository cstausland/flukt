// Milestone 12: the JavaScript interface (bindings/wasm), under Node.js.
//
//   node tests/wasm/test_flukt.mjs <folder with flukt.js and flukt-single.js> <source folder>

import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createRequire } from "node:module";
import { join, resolve } from "node:path";
import { pathToFileURL } from "node:url";

const [web, source] = process.argv.slice(2);
const examples = join(source, "examples");
const read = (path) => readFileSync(join(examples, path), "utf8");

let checks = 0;
async function check(name, body) {
    await body();
    ++checks;
    console.log(`ok ${checks} - ${name}`);
}

const createFlukt = (await import(pathToFileURL(join(web, "flukt.js")).href)).default;
const flukt = await createFlukt();

await check("version", () => {
    assert.match(flukt.version(), /^\d+\.\d+\.\d+$/);
    assert.equal(typeof flukt.hasErfa(), "boolean");
});

await check("a rocket flight from text, with its tables in memory", () => {
    const files = {
        "data/small_motor.csv": read("data/small_motor.csv"),
        "data/small_rocket_cd.csv": read("data/small_rocket_cd.csv"),
    };
    const model = flukt.Model.fromText(read("flat_earth_rocket.jsonc"), { files });
    // The files read, with their SHA-256, for tracing the results.
    const provenance = JSON.parse(model.provenance());
    assert.equal(provenance.files.length, 2);
    assert.equal(provenance.files[0].sha256.length, 64);
    const sim = model.simulation();
    assert.equal(sim.status, "running");
    // A linear model a second into the flight, as an object with its matrices as rows.
    sim.advanceTo(1.0);
    const linear = sim.linearize({ outputs: ["geo.altitude"] });
    assert.ok(linear.states.includes("state.velocity.z"));
    assert.equal(linear.A.length, linear.states.length);
    assert.equal(linear.C.length, 1);
    assert.ok(linear.eigenvalues.length === linear.states.length);
    assert.throws(() => sim.linearize({ inputs: ["geo.altitude"] }), /stored variables/);
    // Sensitivities from here on.
    sim.startSensitivities([]);
    sim.advanceTo(2.0);
    const s = sim.sensitivities();
    assert.equal(s.start_time, 1.0);
    assert.equal(s.state_transition.length, s.states.length);
    // Saved and restored, it goes on as the original.
    const restored = model.restore(sim.save());
    assert.equal(restored.time, sim.time);
    assert.equal(restored.run(), "finished");
    assert.equal(sim.run(), "finished");
    assert.equal(sim.time, restored.time);
    restored.delete();
    assert.match(sim.message, /geo\.altitude < 0/);
    assert.ok(Math.abs(sim.get("geo.altitude")) < 1e-6);
    assert.ok(sim.time > 10);
    const names = sim.recorderNames();
    assert.ok(names.length >= 1);
    const track = sim.results(names[0]);
    assert.ok(track.columns.includes("geo.altitude"));
    assert.ok(track.data["geo.altitude"] instanceof Float64Array);
    assert.equal(track.data["geo.altitude"].length, track.rows);
    assert.ok(Math.max(...track.data["geo.altitude"]) > 500);
    assert.match(sim.csv(names[0]), /geo\.altitude/);
    assert.equal(flukt.convert(35000, "ft", "m"), 35000 * 0.3048);
    assert.throws(() => flukt.convert(1, "ft", "s"), /a length and 's' a time/);
    const recorded = JSON.parse(sim.recording(names[0], "json"));
    assert.deepEqual(recorded.columns, track.columns);
    assert.deepEqual(recorded.data["geo.altitude"], Array.from(track.data["geo.altitude"]));
    const parquet = sim.recording(names[0], "parquet");
    assert.ok(parquet instanceof Uint8Array);
    assert.equal(new TextDecoder().decode(parquet.slice(0, 4)), "PAR1");
    assert.throws(() => sim.recording(names[0], "xlsx"), /json, csv, parquet and mat/);
    assert.ok(sim.events().some((e) => e.text.includes("started")));
    assert.ok(sim.statistics().steps > 10);
    sim.delete();
    model.delete();
});

await check("a configuration object gives the same flight as its text", () => {
    const files = {
        "data/small_motor.csv": read("data/small_motor.csv"),
        "data/small_rocket_cd.csv": read("data/small_rocket_cd.csv"),
    };
    const text = read("flat_earth_rocket.jsonc").replace(/^\s*\/\/.*$/gm, "");
    const a = flukt.Model.fromText(text, { files });
    const b = flukt.Model.fromObject(JSON.parse(text), { files });
    const sa = a.simulation(), sb = b.simulation();
    sa.run(); sb.run();
    assert.equal(sa.time, sb.time);
    [sa, sb, a, b].forEach((o) => o.delete());
});

await check("start values, set, getValues and clone", () => {
    const model = flukt.Model.fromObject({
        format_version: 1,
        run: { central_body: "flat_earth" },
        setup: {
            variables: { thrust: { initial: 0 } },
            initial_state: { velocity: { launch: { speed: 40, azimuth: 0, elevation: 0.9 } } },
            vehicle: { mass: 1 },
            models: { gravity: { type: "constant" },
                      push: { type: "force", frame: "ned", components: ["thrust", 0, 0] } },
            stop: "geo.altitude < 0",
        },
    });
    const sim = model.simulation({ thrust: 2 });
    assert.equal(sim.get("thrust"), 2);
    sim.advanceTo(1);
    const copy = sim.clone();
    sim.set("thrust", 0);
    const v = sim.getValues("state.velocity");
    assert.equal(v.length, 3);
    sim.run();
    copy.run();
    assert.ok(copy.get("state.position.x") > sim.get("state.position.x")); // pushed longer
    [sim, copy, model].forEach((o) => o.delete());
});

await check("errors are JavaScript Errors with Flukt's messages", () => {
    assert.throws(() => flukt.Model.fromText('{"format_version": 1, "setup": {"vehicle": {"mas": 1}}}'),
                  (e) => e instanceof Error && /mass/.test(e.message));
    assert.throws(() => flukt.Model.fromText(read("flat_earth_rocket.jsonc")),
                  (e) => e instanceof Error && /cannot open the file 'data\/small_/.test(e.message));
    const model = flukt.Model.fromObject({ format_version: 1, run: { central_body: "flat_earth" },
                                           setup: { stop: "time > 1" } });
    const sim = model.simulation();
    assert.throws(() => sim.get("geo.altitud"), /geo\.altitude/);
    [sim, model].forEach((o) => o.delete());
});

await check("functions and controllers written in JavaScript", () => {
    let calls = 0;
    const model = flukt.Model.fromObject({
        format_version: 1,
        run: { central_body: "flat_earth" },
        setup: {
            variables: { gain: { callback: "gain", inputs: ["time"] }, runs: { initial: 0 } },
            initial_state: { velocity: { launch: { speed: 30, azimuth: 0, elevation: 1.0 } } },
            vehicle: { mass: 1 },
            models: { gravity: { type: "constant" },
                      lift: { type: "force", frame: "ned", components: [0, 0, "-gain"] } },
            controllers: { counter: { callback: "count", rate: 4 } },
            stop: "geo.altitude < 0",
        },
    }, {
        functions: { gain: (inputs) => { ++calls; return inputs.length === 1 ? 4.0 : NaN; } },
        controllers: {
            count: (ctx) => {
                ctx.set("runs", ctx.get("runs") + 1);
                if (ctx.get("runs") === 1) ctx.log(`counter first ran at ${ctx.time} s in ${ctx.phase}`);
            },
        },
    });
    const sim = model.simulation();
    assert.equal(sim.run(), "finished");
    assert.ok(calls > 0);
    assert.ok(sim.get("runs") >= Math.floor(sim.time * 4));
    assert.ok(sim.events().some((e) => e.text.startsWith("counter first ran at 0 s")));
    [sim, model].forEach((o) => o.delete());
});

await check("NASA's F-16 example, with its vehicle file and models in memory, trims and flies", () => {
    const files = { "vehicles/f16/vehicle.jsonc": read("vehicles/f16/vehicle.jsonc") };
    for (const m of ["aero", "prop", "inertia", "control", "gnc"]) {
        files[`vehicles/f16/data/f16_${m}.jsonc`] = read(`vehicles/f16/data/f16_${m}.jsonc`);
    }
    const model = flukt.Model.fromText(read("f16.jsonc"), { files });
    const provenance = JSON.parse(model.provenance());
    assert.equal(provenance.vehicle.name, "NASA F-16");
    assert.equal(provenance.vehicle.profile, "control");
    const sim = model.simulation();
    assert.ok(sim.events().some((e) => e.text.startsWith("trim: ")));
    assert.equal(sim.advanceTo(20), "running");
    assert.ok(Math.abs(sim.get("geo.altitude") / 0.3048 - 10013) < 10);
    [sim, model].forEach((o) => o.delete());

    const vehicle = JSON.parse(flukt.readVehicle("vehicles/f16/vehicle.jsonc", { files }));
    assert.equal(vehicle.default_profile, "control");
    assert.deepEqual(Object.keys(vehicle.profiles), ["control", "navigation"]);
    assert.equal(vehicle.parameters["f16_inertia.CG_PCT_MAC"].value, 25);
    assert.equal(vehicle.sha256.length, 64);
    assert.throws(() => flukt.readVehicle("vehicles/none.jsonc", { files }), /none/);
});

await check("the launcher releases its first stage, and its check case passes", () => {
    const files = {};
    for (const f of ["vehicles/example_launcher/vehicle.jsonc",
                     "vehicles/example_launcher/data/drag_coefficient.csv",
                     "vehicles/example_launcher/checks/ascent.jsonc",
                     "vehicles/example_launcher/checks/ascent_reference.csv"]) {
        files[f] = read(f);
    }
    const model = flukt.Model.fromText(read("launch_to_orbit.jsonc"), { files });
    const sim = model.simulation();
    assert.equal(sim.run(), "finished");
    const releases = JSON.parse(sim.releases());
    assert.equal(releases.length, 1);
    assert.equal(releases[0].vehicle, "vehicles/example_first_stage/vehicle.jsonc");
    [sim, model].forEach((o) => o.delete());
    const report = JSON.parse(flukt.checkVehicle("vehicles/example_launcher/vehicle.jsonc", { files, run: true }));
    assert.equal(report.passed, true);
});

await check("a group of two bodies that drift past each other stops where they are 80 m apart", () => {
    const body = (north, east, vNorth, vEast) => ({
        format_version: 1,
        run: { central_body: "flat_earth" },
        setup: {
            vehicle: { mass: 1 },
            initial_state: {
                position: { local: { north, east, altitude: 1000 } },
                velocity: { ned: [vNorth, vEast, 0] },
            },
        },
    });
    const config = {
        format_version: 1, kind: "group",
        members: { a: { configuration: body(0, 0, 10, 0) }, b: { configuration: body(500, -600, 0, 10) } },
        exchange: { every: 3 },
        relative: { gap: { from: "a", to: "b" } },
        sites: { tower: { north: 0, east: 0, altitude: 0 } },
        sensors: { radar: { on: "tower", observes: "b", rate: 1, range_noise: 1 } },
        stop: "gap.range < 80",
        record: { r: { variables: ["time", "gap.range"] } },
    };
    const group = flukt.Group.fromObject(config);
    assert.deepEqual(group.members(), ["a", "b"]);
    group.advanceTo(30);
    const saved = group.save();
    const restored = flukt.Group.restore(JSON.stringify(config), saved);
    assert.equal(group.run(), "finished");
    assert.equal(restored.run(), "finished");
    assert.ok(Math.abs(group.time - (1100 - Math.sqrt(2800)) / 20) < 1e-9);
    assert.equal(restored.time, group.time);
    assert.ok(Math.abs(group.get("gap.range") - 80) < 1e-6);
    assert.ok(group.results("r").columns.includes("gap.range"));
    // The radar on the tower, and its noise again after the restore.
    assert.equal(group.get("radar.valid"), 1);
    assert.ok(Math.abs(group.get("radar.range") - group.get("radar.true_range")) < 6);
    assert.notEqual(group.get("radar.range"), group.get("radar.true_range"));
    assert.equal(restored.get("radar.range"), group.get("radar.range"));
    assert.throws(() => group.get("no.such"), /no group variable/);
});

await check("the reference and the schemas come from the module itself", () => {
    const reference = flukt.reference();
    const altitude = reference.variables.find((v) => v.name === "geo.altitude");
    assert.deepEqual(altitude, { name: "geo.altitude", shape: "scalar", origin: "computed", unit: "m",
                                 description: altitude.description });
    assert.ok(altitude.description.length > 0);
    assert.ok(reference.models.some((m) => m.type === "drag_only"));
    assert.ok(reference.controllers.length > 0);
    assert.ok(reference.methods.includes("dopri5"));
    // The same schemas as the command-line program writes into schema/.
    for (const [kind, file] of [["configuration", "flukt.schema.json"], ["vehicle", "flukt-vehicle.schema.json"],
                                ["group", "flukt-group.schema.json"]]) {
        assert.deepEqual(flukt.schema(kind), JSON.parse(readFileSync(join(source, "schema", file), "utf8")), kind);
    }
    assert.throws(() => flukt.schema("plane"), /"configuration", "vehicle" and "group"/);
});

await check("a model's variables with their shape, origin, unit and description", () => {
    const files = {
        "data/small_motor.csv": read("data/small_motor.csv"),
        "data/small_rocket_cd.csv": read("data/small_rocket_cd.csv"),
    };
    const model = flukt.Model.fromText(read("flat_earth_rocket.jsonc"), { files });
    const sim = model.simulation();
    const info = model.variableInfo();
    assert.deepEqual(info.map((v) => v.name), [...sim.variables()].sort());
    assert.deepEqual(sim.variableInfo(), info);
    const byName = Object.fromEntries(info.map((v) => [v.name, v]));
    assert.equal(byName["geo.altitude"].unit, "m");
    assert.equal(byName["state.velocity"].shape, "vector");
    assert.equal(byName["launch_elevation"].origin, "stored");
    assert.equal(byName["drag.cd"].origin, "defined"); // a table in the configuration
    assert.equal(byName["aero.mach"].origin, "computed");
    [sim, model].forEach((o) => o.delete());
});

await check("the rows recorded since a given row, as a run goes on", () => {
    const files = {
        "data/small_motor.csv": read("data/small_motor.csv"),
        "data/small_rocket_cd.csv": read("data/small_rocket_cd.csv"),
    };
    const model = flukt.Model.fromText(read("flat_earth_rocket.jsonc"), { files });
    const sim = model.simulation();
    const name = sim.recorderNames()[0];
    const parts = [];
    let rows = 0;
    while (sim.advanceBy(3) === "running") {
        const part = sim.results(name, rows);
        rows += part.rows;
        parts.push(part);
    }
    parts.push(sim.results(name, rows));
    const whole = sim.results(name);
    assert.ok(parts.length > 5);
    for (const column of whole.columns) {
        const joined = parts.flatMap((p) => Array.from(p.data[column]));
        assert.deepEqual(joined, Array.from(whole.data[column]), column);
    }
    assert.equal(sim.results(name, whole.rows + 10).rows, 0);
    assert.throws(() => sim.results(name, -1), /whole number of at least 0/);
    assert.throws(() => sim.results(name, 1.5), /whole number of at least 0/);
    [sim, model].forEach((o) => o.delete());
});

await check("errors carry their place: where, a JSON pointer into the configuration, line and column", () => {
    const caught = (f) => {
        try {
            f();
        } catch (e) {
            return e;
        }
        assert.fail("no error");
    };
    // A misspelt key, in the one phase that setup makes.
    let e = caught(() => flukt.Model.fromText('{"format_version": 1, "setup": {"vehicle": {"mas": 1}}}'));
    assert.ok(e instanceof Error);
    assert.deepEqual(e.place, { where: "phase 'main': vehicle", pointer: "/setup/vehicle", exact: true });
    // A setting in a phase, found where the phase is.
    const phased = {
        format_version: 1, run: { central_body: "flat_earth" },
        setup: { vehicle: { mass: 1 }, models: { gravity: { type: "constant" } } },
        phases: [{ name: "up", until: "time > 1" },
                 { name: "down", models: { drag: { type: "drag_only", cd: 0.5, reference_area: "no.such" } } }],
    };
    e = caught(() => flukt.Model.fromObject(phased));
    assert.match(e.message, /no\.such/);
    assert.ok(e.place.pointer.startsWith("/phases/1/models/drag"), e.place.pointer);
    assert.equal(e.place.line, undefined);
    // Text that is not JSON: its line and column.
    e = caught(() => flukt.Model.fromText('{\n  "format_version": 1,\n  "setup": ]\n}'));
    assert.deepEqual(e.place, { where: "configuration", line: 3, column: 12 });
    assert.match(e.message, /line 3, column 12/);
    // Errors that are not about the configuration have no place.
    const model = flukt.Model.fromObject({ format_version: 1, run: { central_body: "flat_earth" },
                                           setup: { stop: "time > 1" } });
    const sim = model.simulation();
    e = caught(() => sim.get("no.such"));
    assert.equal(e.place, undefined);
    [sim, model].forEach((o) => o.delete());
});

await check("files that are not text are given as bytes: JPL's ephemerides", () => {
    // tests/data/jpl/de440s_extract.bsp covers 28 May to 8 June 2027, among other windows.
    const bsp = new Uint8Array(readFileSync(join(source, "tests", "data", "jpl", "de440s_extract.bsp")));
    const config = (ephemerides) => JSON.stringify({
        format_version: 1,
        run: { central_body: "earth", integration_frame: "earth_inertial",
               epoch: "2027-06-01T00:00:00Z", ...(ephemerides ? { ephemerides } : {}) },
        setup: {
            models: { gravity: { type: "point_mass" }, sun: { type: "third_body", body: "sun" },
                      moon: { type: "third_body", body: "moon" } },
            vehicle: { mass: 100 },
            initial_state: { position: { cartesian: [7e6, 0, 0], frame: "inertial" },
                             velocity: { cartesian: [0, 7546, 0], frame: "inertial" } },
            stop: "time >= 3600",
            record: { r: { variables: ["time", "sun.position.x", "sun.position.y", "sun.position.z"] } },
        },
    });
    const sun = (ephemerides, files) => {
        const model = flukt.Model.fromText(config(ephemerides), { files });
        const sim = model.simulation();
        sim.run();
        assert.equal(sim.status, "finished", sim.message);
        const d = sim.results("r").data;
        const at = d.time.length - 1;
        const out = [d["sun.position.x"][at], d["sun.position.y"][at], d["sun.position.z"][at]];
        [sim, model].forEach((o) => o.delete());
        return out;
    };
    const jpl = sun("de440s_extract.bsp", { "de440s_extract.bsp": bsp });
    const erfa = sun(null, {});
    // DE440 and ERFA's analytic Sun differ by 2 to 5 km (simplifications.md).
    const apart = Math.hypot(...jpl.map((v, i) => v - erfa[i]));
    assert.ok(apart > 500 && apart < 10000, `${apart} m`);
    // The same bytes as text would not be the same file. Which check refuses it first depends on
    // the bytes of the extract (tests/data/jpl/make_extracts.py), so any refusal will do.
    const text = new TextDecoder("latin1").decode(bsp);
    assert.throws(() => sun("de440s_extract.bsp", { "de440s_extract.bsp": text }),
                  /cannot read the file 'de440s_extract\.bsp'/);
});

await check("TypeScript definitions of the module, with types for the values it passes", () => {
    const tsd = readFileSync(join(web, "flukt.d.ts"), "utf8");
    assert.match(tsd, /export default function MainModuleFactory/);
    for (const member of ["fromText(", "advanceBy(", "results(", "recording(", "checkVehicle("]) {
        assert.ok(tsd.includes(member), member);
    }
    assert.match(tsd, /readonly status: "running" \| "finished" \| "failed";/);
    assert.match(tsd, /save\(\): string;/);
    assert.ok(tsd.includes("files?: Record<string, string | Uint8Array>"));
    // Only the linear model and the sensitivities, whose objects analysis.md describes, are `any`.
    const untyped = tsd.split("\n").filter((l) => /\bany\b/.test(l)).map((l) => l.trim().split("(")[0]);
    assert.deepEqual(untyped, ["linearize", "sensitivities"]);
});

await check("the single-file build is the same library", () => {
    const require = createRequire(import.meta.url);
    const createSingle = require(resolve(web, "flukt-single.js"));
    return createSingle().then((single) => {
        assert.equal(single.version(), flukt.version());
    });
});

console.log(`${checks} checks passed`);
