#include <flukt/core/error.hpp>
#include <flukt/frames/jpl.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <sstream>

namespace flukt {

namespace {

using detail::DafSegment;

constexpr std::size_t record_bytes = 1024;

/// Reads numbers from the file's bytes in the file's byte order.
class Reader {
public:
    Reader(const std::string& bytes, bool swap) : b_(bytes), swap_(swap) {}

    std::int32_t int32(std::size_t at) const {
        need(at, 4);
        std::uint32_t u;
        std::memcpy(&u, b_.data() + at, 4);
        if (swap_) {
            u = ((u & 0xffu) << 24) | ((u & 0xff00u) << 8) | ((u >> 8) & 0xff00u) | (u >> 24);
        }
        std::int32_t i;
        std::memcpy(&i, &u, 4);
        return i;
    }
    double float64(std::size_t at) const {
        need(at, 8);
        std::uint64_t u;
        std::memcpy(&u, b_.data() + at, 8);
        if (swap_) {
            std::uint64_t r = 0;
            for (int k = 0; k < 8; ++k) {
                r = (r << 8) | ((u >> (8 * k)) & 0xffu);
            }
            u = r;
        }
        double d;
        std::memcpy(&d, &u, 8);
        return d;
    }
    void need(std::size_t at, std::size_t n) const {
        if (at + n > b_.size()) {
            throw Error("the file ends too early");
        }
    }

private:
    const std::string& b_;
    bool swap_;
};

/// Reads the segments of a DAF file of the given kind ("SPK" or "PCK") and their data.
void read_daf(const std::string& bytes, const std::string& name, const std::string& kind,
              std::vector<DafSegment>& segments, std::vector<double>& data) {
    const std::string where = "the file '" + name + "'";
    try {
        if (bytes.size() < record_bytes) {
            throw Error("it is too short");
        }
        const std::string id = bytes.substr(0, 8);
        if (id != "DAF/" + kind + " ") {
            const std::string wanted = kind == "SPK" ? "an SPK file of positions (.bsp)"
                                                     : "a binary PCK file of orientation (.bpc)";
            throw Error("it is not " + wanted + "; it starts with \"" + id + "\"");
        }
        const std::string format = bytes.substr(88, 8);
        bool swap = false;
        constexpr bool little = std::endian::native == std::endian::little;
        if (format == "LTL-IEEE") {
            swap = !little;
        } else if (format == "BIG-IEEE") {
            swap = little;
        } else {
            throw Error("its number format \"" + format + "\" is not IEEE");
        }
        const Reader r(bytes, swap);
        const int nd = r.int32(8);
        const int ni = r.int32(12);
        const int expected_ni = kind == "SPK" ? 6 : 5;
        if (nd != 2 || ni != expected_ni) {
            throw Error("its summaries have an unexpected layout");
        }
        const std::size_t summary_doubles = static_cast<std::size_t>(nd + (ni + 1) / 2);
        int record = r.int32(76);
        int guard = 0;
        while (record > 0) {
            if (++guard > 100000) {
                throw Error("its list of summaries does not end");
            }
            const std::size_t base = static_cast<std::size_t>(record - 1) * record_bytes;
            const int next = static_cast<int>(r.float64(base));
            const int count = static_cast<int>(r.float64(base + 16));
            for (int s = 0; s < count; ++s) {
                const std::size_t at = base + 24 + static_cast<std::size_t>(s) * summary_doubles * 8;
                DafSegment seg;
                seg.start = r.float64(at);
                seg.end = r.float64(at + 8);
                const std::size_t ints = at + 16;
                int begin = 0, end = 0;
                if (kind == "SPK") {
                    seg.id = r.int32(ints);
                    seg.center = r.int32(ints + 4);
                    seg.frame = r.int32(ints + 8);
                    seg.type = r.int32(ints + 12);
                    begin = r.int32(ints + 16);
                    end = r.int32(ints + 20);
                } else {
                    seg.id = r.int32(ints);
                    seg.center = r.int32(ints + 4); // the reference frame
                    seg.frame = seg.center;
                    seg.type = r.int32(ints + 8);
                    begin = r.int32(ints + 12);
                    end = r.int32(ints + 16);
                }
                const int components = kind == "PCK" ? 3 : (seg.type == 2 ? 3 : 6);
                if ((kind == "SPK" && seg.type != 2 && seg.type != 3) ||
                    (kind == "PCK" && seg.type != 2)) {
                    std::ostringstream m;
                    m << "it has a segment of type " << seg.type << " (for " << seg.id
                      << "); Flukt reads types " << (kind == "SPK" ? "2 and 3" : "2");
                    throw Error(m.str());
                }
                if (seg.frame != 1) {
                    std::ostringstream m;
                    m << "a segment (for " << seg.id << ") is in frame " << seg.frame
                      << "; Flukt reads segments in J2000 (frame 1) only";
                    throw Error(m.str());
                }
                if (begin < 1 || end < begin + 3) {
                    throw Error("a segment has bad addresses");
                }
                // The directory: the last four numbers of the segment.
                const auto addr = [](int a) { return static_cast<std::size_t>(a - 1) * 8; };
                seg.init = r.float64(addr(end - 3));
                seg.interval = r.float64(addr(end - 2));
                seg.record_size = static_cast<int>(r.float64(addr(end - 1)));
                seg.records = static_cast<int>(r.float64(addr(end)));
                if (seg.record_size < 2 + components || (seg.record_size - 2) % components != 0 ||
                    seg.records < 1 || !(seg.interval > 0.0) ||
                    begin + seg.records * seg.record_size + 3 != end) {
                    throw Error("a segment's directory does not fit its data");
                }
                seg.first = data.size();
                const std::size_t n =
                    static_cast<std::size_t>(seg.records) * static_cast<std::size_t>(seg.record_size);
                r.need(addr(begin), n * 8);
                data.reserve(data.size() + n);
                for (std::size_t k = 0; k < n; ++k) {
                    data.push_back(r.float64(addr(begin) + k * 8));
                }
                segments.push_back(seg);
            }
            record = next;
        }
        if (segments.empty()) {
            throw Error("it has no segments");
        }
    } catch (const Error& e) {
        throw Error("cannot read " + where + ": " + e.what());
    }
}

/// A Chebyshev series sum c_k T_k(s) and its first and second derivatives in s.
void chebyshev(const double* c, int n, double s, double& f, double& df, double& ddf) noexcept {
    double t0 = 1.0, t1 = s;    // T_k
    double d0 = 0.0, d1 = 1.0;  // T_k'
    double e0 = 0.0, e1 = 0.0;  // T_k''
    f = c[0];
    df = 0.0;
    ddf = 0.0;
    if (n > 1) {
        f += c[1] * t1;
        df += c[1] * d1;
    }
    for (int k = 2; k < n; ++k) {
        const double t2 = 2.0 * s * t1 - t0;
        const double d2 = 2.0 * t1 + 2.0 * s * d1 - d0;
        const double e2 = 4.0 * d1 + 2.0 * s * e1 - e0;
        f += c[k] * t2;
        df += c[k] * d2;
        ddf += c[k] * e2;
        t0 = t1;
        t1 = t2;
        d0 = d1;
        d1 = d2;
        e0 = e1;
        e1 = e2;
    }
}

/// The record of a segment that covers et.
const double* record_at(const DafSegment& seg, const std::vector<double>& data, double et) {
    int i = static_cast<int>(std::floor((et - seg.init) / seg.interval));
    i = std::clamp(i, 0, seg.records - 1);
    return data.data() + seg.first + static_cast<std::size_t>(i) * seg.record_size;
}

std::string date_text(double et) {
    std::ostringstream m;
    m << et / 86400.0 / 365.25 + 2000.0;
    return "year " + m.str().substr(0, 7);
}

} // namespace

// ---------------------------------------------------------------------------------------------

JplEphemeris::JplEphemeris(const std::string& bytes, std::string name) : name_(std::move(name)) {
    read_daf(bytes, name_, "SPK", segments_, data_);
}

bool JplEphemeris::has(int id) const noexcept {
    if (id == 0) {
        return true;
    }
    return std::any_of(segments_.begin(), segments_.end(),
                       [&](const DafSegment& s) { return s.id == id; });
}

const detail::DafSegment* JplEphemeris::find(int id, double et) const noexcept {
    for (auto it = segments_.rbegin(); it != segments_.rend(); ++it) {
        if (it->id == id && et >= it->start && et <= it->end) {
            return &*it;
        }
    }
    return nullptr;
}

int JplEphemeris::relative(int id, double et, double out[6]) const {
    const DafSegment* seg = find(id, et);
    if (seg == nullptr) {
        std::ostringstream m;
        m << "the ephemeris file '" << name_ << "' "
          << (has(id) ? "does not cover body " + std::to_string(id) + " at " + date_text(et)
                      : "has no body " + std::to_string(id));
        throw Error(m.str());
    }
    const double* rec = record_at(*seg, data_, et);
    const double mid = rec[0], radius = rec[1];
    const double s = (et - mid) / radius;
    const int components = seg->type == 2 ? 3 : 6;
    const int n = (seg->record_size - 2) / components;
    for (int k = 0; k < 3; ++k) {
        double f, df, ddf;
        chebyshev(rec + 2 + k * n, n, s, f, df, ddf);
        out[k] = f;
        if (seg->type == 2) {
            out[3 + k] = df / radius;
        } else {
            double v, dv, ddv;
            chebyshev(rec + 2 + (3 + k) * n, n, s, v, dv, ddv);
            out[3 + k] = v;
        }
    }
    return seg->center;
}

void JplEphemeris::state(int target, int center, double et, double out[6]) const {
    // The states of the target relative to each body on its way to the barycentre, and the
    // same for the centre; they meet at the first body they share.
    struct Node {
        int id;
        double s[6]; // of the starting body relative to this one
    };
    auto chain = [&](int start) {
        std::vector<Node> nodes;
        Node n{start, {0, 0, 0, 0, 0, 0}};
        nodes.push_back(n);
        int guard = 0;
        while (n.id != 0) {
            if (++guard > 20) {
                throw Error("the ephemeris file '" + name_ + "' has a loop of centres");
            }
            double step[6];
            const int next = relative(n.id, et, step);
            for (int k = 0; k < 6; ++k) {
                n.s[k] += step[k];
            }
            n.id = next;
            nodes.push_back(n);
        }
        return nodes;
    };
    const std::vector<Node> t = chain(target);
    const std::vector<Node> c = chain(center);
    for (const Node& a : c) {
        for (const Node& b : t) {
            if (a.id == b.id) {
                for (int k = 0; k < 6; ++k) {
                    out[k] = b.s[k] - a.s[k];
                }
                return;
            }
        }
    }
    throw Error("the ephemeris file '" + name_ + "' does not connect the bodies");
}

std::pair<double, double> JplEphemeris::coverage(int id) const {
    double first = -1e300, last = 1e300;
    int guard = 0;
    while (id != 0 && ++guard < 20) {
        double lo = 1e300, hi = -1e300;
        int next = -1;
        for (const DafSegment& s : segments_) {
            if (s.id == id) {
                lo = std::min(lo, s.start);
                hi = std::max(hi, s.end);
                next = s.center;
            }
        }
        if (next < 0) {
            return {};
        }
        first = std::max(first, lo);
        last = std::min(last, hi);
        id = next;
    }
    return {first, last};
}

// ---------------------------------------------------------------------------------------------

JplOrientation::JplOrientation(const std::string& bytes, std::string name)
    : name_(std::move(name)) {
    read_daf(bytes, name_, "PCK", segments_, data_);
}

std::vector<int> JplOrientation::frames() const {
    std::vector<int> out;
    for (const DafSegment& s : segments_) {
        if (std::find(out.begin(), out.end(), s.id) == out.end()) {
            out.push_back(s.id);
        }
    }
    return out;
}

void JplOrientation::angles(int frame, double et, double angle[3], double rate[3],
                            double acceleration[3]) const {
    const DafSegment* seg = nullptr;
    for (auto it = segments_.rbegin(); it != segments_.rend(); ++it) {
        if (it->id == frame && et >= it->start && et <= it->end) {
            seg = &*it;
            break;
        }
    }
    if (seg == nullptr) {
        throw Error("the orientation file '" + name_ + "' does not cover frame " +
                    std::to_string(frame) + " at " + date_text(et));
    }
    const double* rec = record_at(*seg, data_, et);
    const double mid = rec[0], radius = rec[1];
    const double s = (et - mid) / radius;
    const int n = (seg->record_size - 2) / 3;
    for (int k = 0; k < 3; ++k) {
        double f, df, ddf;
        chebyshev(rec + 2 + k * n, n, s, f, df, ddf);
        angle[k] = f;
        rate[k] = df / radius;
        acceleration[k] = ddf / (radius * radius);
    }
}

std::pair<double, double> JplOrientation::coverage(int frame) const {
    double lo = 1e300, hi = -1e300;
    for (const DafSegment& s : segments_) {
        if (s.id == frame) {
            lo = std::min(lo, s.start);
            hi = std::max(hi, s.end);
        }
    }
    if (lo > hi) {
        return {};
    }
    return {lo, hi};
}

} // namespace flukt
