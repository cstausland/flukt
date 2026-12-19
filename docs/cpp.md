# Flukt from C++

Flukt is a C++20 library. The command-line program, Python, C and JavaScript are built on it; a C++ program can use it directly, with the most control and no copying between languages. This page shows how. The headers are the reference: every public class and function is documented where it is declared, under `include/flukt`.

## Building it into a program

You need a C++20 compiler: GCC 11, Clang 14, Visual Studio 2022 or Xcode 16, or newer (the automated builds test these and current versions), and CMake 3.25. Add Flukt to a CMake project as a subfolder, or fetch it:

```cmake
include(FetchContent)
FetchContent_Declare(flukt GIT_REPOSITORY https://github.com/cstausland/flukt.git GIT_TAG v0.6.1)
set(FLUKT_BUILD_TESTS OFF)
set(FLUKT_BUILD_CLI OFF)
FetchContent_MakeAvailable(flukt)

target_link_libraries(my_program PRIVATE flukt::flukt)
```

Or install Flukt (`cmake --install <build folder> --prefix <folder>`) and find it as a package:

```cmake
find_package(flukt 0.6 REQUIRED)          # with the folder in CMAKE_PREFIX_PATH
target_link_libraries(my_program PRIVATE flukt::flukt)
flukt_add_plugin(my_plugin my_plugin.c)   # a plugin (plugins.md), which needs flukt::plugin only
```

The installed package has the library, its headers, the `flukt` program, the C interface and `flukt_add_plugin`. Its version check accepts the same minor version (0.6.x), since the C++ interface may change between minor versions before 1.0.

The target `flukt::flukt` brings its include folder and its need for C++20 with it. One header has everything: `#include <flukt/flukt.hpp>`. Problems in a configuration throw `flukt::ConfigError` (with `where()`, the place in the configuration, and `message()`), other errors `flukt::Error`.

Flukt's units are also a library of their own, `flukt::units`, for a program that wants them without the rest of Flukt (`#include <flukt/core/units.hpp>`: reading units, converting and naming dimensions, as [units.md](units.md) describes). It needs only the standard library: `src/core/units.cpp`, `include/flukt/core/units.hpp` and `include/flukt/core/error_base.hpp` (`flukt::Error`, which it throws) can also be copied into another project unchanged. Flukt's tests build them with nothing else of Flukt, and its functions may be called from several threads at once.

## A first program

```cpp
#include <flukt/flukt.hpp>

#include <algorithm>
#include <cstdio>

int main() {
    flukt::Simulation sim = flukt::Simulation::from_file("examples/flat_earth_rocket.jsonc");
    sim.run();
    std::printf("landed after %.1f s\n", sim.time());
    const flukt::Recording& track = sim.results("trajectory");
    std::printf("apogee %.0f m\n", *std::max_element(track.column("geo.altitude").begin(),
                                                     track.column("geo.altitude").end()));
}
```

A `Model` is what setting up a configuration makes: immutable, and shared by any number of simulations, also on different threads. A `Simulation` is one run: `run()`, `advance_to(t)`, `advance_by(dt)` and `step()` move it on; `get`, `get_values`, `set` and `set_values` read and assign variables between steps; `clone()` copies it to continue separately.

```cpp
const std::shared_ptr<const flukt::Model> model =
    flukt::build_model(flukt::parse_json(text, "rocket"), "configurations");
flukt::Simulation a(model), b(model, {{"thrust_factor", 1.05}});   // another starting value
```

## Options

Options are plain structures with a default for every field, so a designated initializer names only what differs:

```cpp
const flukt::LinearModel lm = sim.linearize({.inputs = {"elevator"}, .outputs = {"aero.alpha"}});

const flukt::Batch batch(model);
const auto results = batch.run(
    {flukt::Variant{.start_values = {{"thrust", 30.0}}},
     flukt::Variant{.start_values = {{"thrust", 50.0}}}},
    flukt::BatchOptions{.outputs = {"geo.altitude"}, .threads = 2});

const auto model2 = flukt::build_model(config, "", flukt::SetupOptions{.callbacks = callbacks});
```

The fields keep their order of declaration, which designated initializers must follow.

## Arrays

Functions that take several numbers take a `std::span`: a `std::vector`, a `std::array`, a C array, or numbers in braces all fit, without copying, and the length is checked:

```cpp
const std::array<double, 3> wind{4.0, 0.0, 0.0};
sim.set_values("wind_vector", wind);
sim.set_values("wind_vector", {4.0, 0.0, 0.0});
std::vector<double> y = sim.state();
y[2] -= 10.0;
sim.set_state(y);
const std::vector<double> dydt = sim.derivative(sim.time(), y);
```

Functions that give numbers back return a `std::vector`, which the caller owns: a view into the simulation would change, or vanish, as it runs on.

## Host functions and controllers

A configuration can use functions of your program, `{"callback": name}`, given through `SetupOptions::callbacks`:

```cpp
auto callbacks = std::make_shared<flukt::Callbacks>();
// {"callback": "drag_scale", "inputs": ["aero.mach"]}: the inputs' values, all components in order
callbacks->functions["drag_scale"] = [](std::span<const double> inputs) {
    return 1.0 + 0.1 * inputs[0];
};
// {"callback": "cutoff", "rate": 10} under "controllers"
callbacks->controllers["cutoff"] = [](flukt::ActionContext& c) {
    if (c.get("geo.altitude") > 3000.0) {
        c.set("thrust", 0.0);
    }
    return std::numeric_limits<double>::quiet_NaN();   // keep the schedule
};
```

A function must be a pure function of its inputs; it runs at every integrator stage where its value is needed. A controller runs at its times, reads any variable and assigns stored variables (`guidance_and_control.md`). Either may throw; the run then fails with the message.

## Analysis

`linearize`, the sensitivities and saving and restoring a run are members of `Simulation` (`analysis.md`):

```cpp
sim.start_sensitivities({"drag_coefficient"});
sim.advance_to(3600.0);
const flukt::Sensitivities s = sim.sensitivities();   // s.state_transition, s.parameter_sensitivity
const flukt::json snapshot = sim.save();
flukt::Simulation later = flukt::Simulation::restore(model, snapshot);
```

## Checking indices

Spans and the standard containers can check every index. The CMake option `FLUKT_BOUNDS_CHECKS` turns on the standard library's own checks (libstdc++, libc++ and Microsoft's), which stop the program at an index out of range instead of reading or writing beyond the end; the sanitizer build has them too. They cost little and are worth having while a program is developed.

## Configurations from someone else

A program that sets up configurations it did not write, such as an AI agent's, can keep them to one folder and away from the Lua libraries that reach outside the simulation, as `flukt --confine` does (`agents.md`):

```cpp
flukt::SetupOptions options;
// Files only inside "work" (and in the data folder FLUKT_DATA); no io, os, package or debug.
options.files = std::make_shared<flukt::ConfinedFileProvider>("work");
options.allowed_lua_libraries = std::vector<std::string>{};
flukt::Simulation sim = flukt::Simulation::from_file("work/flight.jsonc", options);
```

The files your program writes are its own to check: `flukt::is_inside(path, folder)` tells whether a path, however it is written, lies in the folder.

## Your own models

Model types and controller types for other programs to load are best written as plugins (`plugins.md`): their interface is plain C and keeps its version, so a plugin works with any build of Flukt, whatever its compiler.

A program that builds Flukt in can also write types in C++ and register them in a `ModelRegistry` (`include/flukt/models/registry.hpp`), as Flukt's own models are, and pass it in `SetupOptions::registry`. That interface gives full access (blocks, kinks, memory), but it may still change before version 1.0.
