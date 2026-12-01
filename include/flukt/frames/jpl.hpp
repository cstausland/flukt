#pragma once

// JPL's ephemerides and orientation files, in NAIF's binary DAF format: SPK files of positions
// (such as de440s.bsp, with segments of types 2 and 3: Chebyshev polynomials of position, or of
// position and velocity) and binary PCK files of orientation (such as moon_pa_de440_200625.bpc,
// type 2: Chebyshev polynomials of three Euler angles). Files in either byte order are read.
// The whole file is kept in memory; it is shared by every run of a model.
//
// Times are TDB seconds since J2000.0 (12:00 TDB on 1 January 2000), which SPICE calls ET.

#include <string>
#include <utility>
#include <vector>

namespace flukt {

namespace detail {
/// One segment of a DAF file: its summary and the directory of its Chebyshev records.
struct DafSegment {
    double start = 0.0, end = 0.0; ///< Coverage, TDB seconds since J2000.0.
    int id = 0;                    ///< SPK: the target body. PCK: the frame.
    int center = 0;                ///< SPK: the centre body. PCK: the reference frame.
    int frame = 0;                 ///< SPK: the reference frame (1 is J2000/ICRF).
    int type = 0;
    double init = 0.0, interval = 0.0; ///< Start and length of the records.
    int record_size = 0, records = 0;
    std::size_t first = 0; ///< Index of the first record in the file's data.
};
} // namespace detail

/// An SPK file of positions.
class JplEphemeris {
public:
    /// Reads the content of an SPK file; `name` is for messages. Throws flukt::Error for other
    /// files, and for segments of other types than 2 and 3 or in other frames than J2000.
    JplEphemeris(const std::string& bytes, std::string name);

    const std::string& name() const noexcept { return name_; }
    /// True if the file has positions of the body (a NAIF id, such as 301 for the Moon).
    bool has(int id) const noexcept;
    /// Position (km) and velocity (km/s) of `target` relative to `center`, along the ICRF axes,
    /// at `et`. Throws flukt::Error if the file does not cover them at that time.
    void state(int target, int center, double et, double out[6]) const;
    /// The time span over which the file covers the body and everything it is given relative
    /// to, as (first, last); empty if it lacks the body.
    std::pair<double, double> coverage(int id) const;

private:
    /// The segment of `id` that covers `et` (the last one in the file, as in SPICE), or null.
    const detail::DafSegment* find(int id, double et) const noexcept;
    /// The state of `id` relative to the centre of its segment at `et`; returns that centre.
    int relative(int id, double et, double out[6]) const;

    std::string name_;
    std::vector<detail::DafSegment> segments_;
    std::vector<double> data_;
};

/// A binary PCK file of orientation.
class JplOrientation {
public:
    /// Reads the content of a binary PCK file; `name` is for messages. Throws flukt::Error for
    /// other files, and for segments of other types than 2 or relative to other frames than
    /// J2000.
    JplOrientation(const std::string& bytes, std::string name);

    const std::string& name() const noexcept { return name_; }
    /// The frames the file orients (NAIF frame class ids, such as 31008 for the Moon's
    /// principal axes in DE440), each once.
    std::vector<int> frames() const;
    /// The Euler angles (phi, theta, psi) of `frame` at `et`, and their first and second rates:
    /// the rotation from the ICRF to the frame is R3(psi) R1(theta) R3(phi). Throws
    /// flukt::Error if the file does not cover the frame at that time.
    void angles(int frame, double et, double angle[3], double rate[3], double acceleration[3]) const;
    std::pair<double, double> coverage(int frame) const;

private:
    std::string name_;
    std::vector<detail::DafSegment> segments_;
    std::vector<double> data_;
};

} // namespace flukt
