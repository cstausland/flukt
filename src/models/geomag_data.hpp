#pragma once

// The coefficients of the geomagnetic field models (third_party/geomag).

namespace flukt::geomag {

/// A spherical-harmonic model of the main field: Schmidt semi-normalised coefficients in nT
/// (index n (n + 1) / 2 + m) at each epoch, and their secular variation in nT/year after the
/// last epoch.
struct ModelData {
    const char* name;
    int degree;
    int epoch_count;
    const double* epochs;   ///< Decimal years.
    const double* g;        ///< epoch_count rows of (degree + 1)(degree + 2) / 2.
    const double* h;
    const double* sv_g;     ///< nT/year, after the last epoch.
    const double* sv_h;
    double valid_from, valid_to; ///< Decimal years.
};

const ModelData& igrf14() noexcept;
const ModelData& wmm2025() noexcept;

} // namespace flukt::geomag
