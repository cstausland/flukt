#pragma once

// Counter-based random numbers for the stochastic models (turbulence, sensors): each number is
// a function of a stream's key and its index alone. A stream therefore gives the same numbers
// whatever order they are asked for in, however the integrator steps, on any number of threads
// and on every platform (up to the last bit of the logarithm and cosine of the normal numbers).

#include <cmath>
#include <cstdint>
#include <numbers>
#include <string_view>

namespace flukt::rng {

/// The finaliser of splitmix64: a bijective mixing of 64 bits.
constexpr std::uint64_t mix(std::uint64_t z) noexcept {
    z += 0x9e3779b97f4a7c15ULL;
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31);
}

/// The key of a named stream of a run: from the run's seed and the stream's name.
constexpr std::uint64_t stream(std::uint64_t seed, std::string_view name) noexcept {
    std::uint64_t h = 0xcbf29ce484222325ULL; // FNV-1a
    for (const char c : name) {
        h ^= static_cast<unsigned char>(c);
        h *= 0x100000001b3ULL;
    }
    return mix(seed ^ mix(h));
}

/// A stream within a stream, such as one component of a model.
constexpr std::uint64_t substream(std::uint64_t key, std::uint64_t index) noexcept {
    return mix(key ^ mix(index ^ 0x632be59bd9b4e019ULL));
}

/// The index-th number of a stream, uniform in [0, 1).
constexpr double uniform(std::uint64_t key, std::uint64_t index) noexcept {
    return static_cast<double>(mix(key ^ mix(index)) >> 11) * 0x1.0p-53;
}

/// The index-th number of a stream, standard normal (Box-Muller from two uniform numbers).
inline double normal(std::uint64_t key, std::uint64_t index) noexcept {
    const double u1 = 1.0 - uniform(key, 2 * index); // in (0, 1]
    const double u2 = uniform(key, 2 * index + 1);
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * std::numbers::pi * u2);
}

/// The largest seed a run variable holds exactly: seeds are whole numbers below 2^53.
inline constexpr double max_seed = 9007199254740991.0;

/// A seed from the value of a run variable: its whole part, within [0, 2^53).
inline std::uint64_t seed_of(double value) noexcept {
    if (!(value > 0.0)) {
        return 0;
    }
    return static_cast<std::uint64_t>(std::floor(value < max_seed ? value : max_seed));
}

/// The seed of run `index` of a study with seed `seed`, as a run variable holds it.
constexpr double run_seed(std::uint64_t seed, std::uint64_t index) noexcept {
    return static_cast<double>(mix(seed ^ mix(index ^ 0xd1b54a32d192ed03ULL)) >> 11);
}

} // namespace flukt::rng
