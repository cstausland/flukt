// The coefficients of NRLMSISE-00, from BLOCK DATA GTD7BK of NRL's Fortran source
// (third_party/nrlmsise00). The arrays keep the Fortran's layout: pd[k][i] is PD(i+1,k+1).
#pragma once

#include <array>

namespace flukt::msis {

struct Coefficients {
    std::array<double, 150> pt;                  // exospheric temperature
    std::array<std::array<double, 150>, 9> pd;   // He, O, N2, TLB, O2, Ar, H, N, hot O
    std::array<double, 150> ps;                  // temperature gradient at 120 km
    std::array<std::array<double, 25>, 2> pdl;   // turbopause and chemistry
    std::array<std::array<double, 100>, 4> ptl;  // temperatures at 110, 100, 90 and 72.5 km
    std::array<std::array<double, 100>, 10> pma; // middle and lower atmosphere
    std::array<double, 100> sam;                 // semiannual multiplier (unused)
    std::array<double, 10> ptm;                  // lower boundary
    std::array<std::array<double, 10>, 8> pdm;   // lower boundary of each species
    std::array<double, 10> pavgm;                // middle atmosphere averages
};

extern const Coefficients coefficients;

} // namespace flukt::msis
