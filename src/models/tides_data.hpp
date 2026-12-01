// Tables of IERS Conventions (2010), chapter 6, for the tide models.
#pragma once

#include <array>

namespace flukt::tides {

/// A term of the frequency-dependent corrections to the solid Earth tides (Tables 6.5a to c):
/// the multipliers of Doodson's arguments (tau, s, h, p, N', ps), and the in-phase and
/// out-of-phase amplitudes, in units of 1e-12.
struct FrequencyTerm {
    std::array<int, 6> doodson;
    double ip, op;
};

/// A wave of Table 6.7: the multipliers of Doodson's arguments, the astronomical amplitude H in
/// metres, and, for a secondary wave, the Doodson numbers (such as 145555) of its two pivot waves.
struct AstronomicalWave {
    std::array<int, 6> doodson;
    double h;
    int pivot1, pivot2;
};

extern const std::array<FrequencyTerm, 21> k20_terms;
extern const std::array<FrequencyTerm, 48> k21_terms;
extern const std::array<FrequencyTerm, 2> k22_terms;
extern const std::array<AstronomicalWave, 81> astronomical_waves;

} // namespace flukt::tides
