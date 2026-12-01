# C++20 in Flukt

Flukt is written in C++20. This note says which of its features the code uses, which it avoids and why, and which compilers it supports. It is for those who change Flukt; `cpp.md` is for those who use it.

## Supported compilers

| Compiler | Oldest supported | Tested |
|---|---|---|
| GCC | 11 | 11 (Ubuntu 22.04) and Ubuntu 24.04's current |
| Clang | 14 | 14 (Ubuntu 22.04) and Ubuntu 24.04's current |
| MSVC | Visual Studio 2022 | The current Visual Studio 2022 on Windows |
| Apple Clang | Xcode 16 | macOS's current |

The oldest are tested in the full set of automated builds (`.github/workflows/ci.yml`, job `oldest`). A feature that needs a newer compiler than these may not be used; raising the minimum is a decision of its own, recorded here.

## What the code uses

- **`std::span`** for arrays passed in: the simulation's interface (`set_state`, `set_values`, `derivative`), host functions, controller contexts, the integrator's system, and the interface of blocks (`EvalContext`, expressions, tables, the memory of models). A span carries its length, so a mismatch is an error with a message rather than a read past the end, and with `FLUKT_BOUNDS_CHECKS` (or the sanitizers) every index is checked. Inside a model that lays out its own scratch memory, a pointer from `.data()` at that one boundary is fine. Results are returned as `std::vector`, which the caller owns.
- **Designated initializers** for option structures: every field has a default member initializer (`{}` at least), so that a designated initializer may leave any of them out without a warning, and fields are ordered as callers most often set them.
- **Concepts** for the callables that public templates take (`ScalarFunction`, `TimePredicate`, `TableValues`), so that a wrong argument gives a short error at the call.
- **`[[nodiscard]]`** on functions whose result is the point of calling them: factories, getters, `linearize`, `save`, `restore`. Tests that call one only to see that it throws write `(void)`.
- **`starts_with`** and **`contains`** rather than `rfind(prefix, 0) == 0` and `count(key) != 0`.
- **`std::numbers`** for π and other constants.
- **`std::u8string`** to turn UTF-8 file names into paths on Windows.

## What it avoids

| Feature | Why |
|---|---|
| `std::format` | Needs GCC 13; `snprintf` and streams do |
| Modules | Not supported well enough by the compilers and CMake above |
| Coroutines | No need for them |
| Heavy use of ranges and views | Slow to compile, and patchy in GCC 11's library; plain loops and `<algorithm>` do |
| Spans or views returned from the simulation | The simulation's storage changes as it runs |
| Lambdas that use a structured binding of the enclosing scope (`for (auto& [k, v] : m) { ... [&] { k ... } }`) | Clang supports it only from 16; bind a named reference instead |

## Checking

- `FLUKT_WARNINGS_AS_ERRORS` in the automated builds (not for the oldest compilers, which raise false alarms).
- `FLUKT_SANITIZE` (address and undefined-behaviour sanitizers, with the standard library's index checks) in the automated sanitizer build.
- `FLUKT_BOUNDS_CHECKS` for the index checks alone, in any build.
- `tests/unit/test_cpp_api.cpp` uses the C++ interface as `cpp.md` shows it, so that the examples there keep compiling.
