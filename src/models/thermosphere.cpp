// Atmospheres that follow the Sun: NRLMSISE-00, driven by solar and geomagnetic activity given
// as numbers or read from CelesTrak's space weather file.

#include <flukt/core/error.hpp>
#include <flukt/frames/bodies.hpp>
#include <flukt/frames/ephemeris.hpp>
#include <flukt/frames/orientation.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/models/nrlmsise00.hpp>
#include <flukt/models/registry.hpp>
#include <flukt/models/space_weather.hpp>
#include <flukt/time/time.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <string>

namespace flukt {

namespace {

constexpr double nan = std::numeric_limits<double>::quiet_NaN();
constexpr double boltzmann = 1.380649e-23; // J/K
/// Years ahead of the epoch over which the integrator is told where the model's inputs change
/// (at each UTC midnight, and every 3 hours with the 3-hour history of Ap).
constexpr int breakpoint_years = 10;
/// Seconds between the points of the Sun's ephemeris that are interpolated, for the local time.
constexpr double sun_interval = 3600.0;

class Nrlmsise00Block final : public Block {
public:
    Nrlmsise00Block(const ModelContext& c, std::shared_ptr<const SpaceWeather> weather,
                    bool history, bool anomalous, bool apparent)
        : Block("model '" + c.name() + "'"), weather_(std::move(weather)), history_(history),
          anomalous_(anomalous), epoch_(*c.frames().epoch) {
        auto read = [&](std::string_view name) {
            const VarRef r = c.var(name);
            add_read(r);
            return r.offset;
        };
        altitude_ = read("geo.altitude");
        latitude_ = read("geo.latitude");
        longitude_ = read("geo.longitude");
        time_ = read("time");
        if (has_time_scales()) {
            utc_ = read("time.mjd_utc");
        }
        if (apparent) {
            // The local apparent solar time, from the Sun's direction in the Earth-fixed frame.
            const FrameSetup& f = c.frames();
            try {
                sun_.emplace(f.ephemeris, *find_body("sun"), *f.body.data, *f.epoch, sun_interval);
            } catch (const Error& e) {
                throw ConfigError(c.where(), e.what());
            }
            to_inertial_ =
                f.orientation ? transpose(f.orientation->icrf_from_inertial()) : Mat3::identity();
            c_inertial_fixed_ = read("frame.c_inertial_fixed");
            set_memory_size(EphemerisTrack::memory_doubles);
        }
        auto param = [&](std::string_view name) {
            if (!c.is_set(name)) {
                return -1;
            }
            const VarRef r = c.param(name);
            add_read(r);
            return r.offset;
        };
        f107_ = param("f107");
        f107a_ = param("f107a");
        ap_ = param("ap");
        auto output = [&](std::string_view name) {
            const VarRef r = c.output(name);
            add_write(r);
            return r.offset;
        };
        density_ = output("density");
        pressure_ = output("pressure");
        temperature_ = output("temperature");
        speed_of_sound_ = output("speed_of_sound");
        exospheric_ = output("exospheric_temperature");
        for (std::size_t i = 0; i < species_.size(); ++i) {
            species_[i] = output(species_names[i]);
        }
        local_time_ = output("local_time");
        flux_ = output("solar_flux");
        mean_flux_ = output("mean_solar_flux");
        index_ = output("geomagnetic_index");
    }

    static constexpr std::array<const char*, 8> species_names{
        "n_he", "n_o", "n_n2", "n_o2", "n_ar", "n_h", "n_n", "n_anomalous_o"};

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        // The UTC date: from the time scales, or, in a build without them, counting the run's
        // seconds as UTC seconds.
        const double mjd = utc_ >= 0 ? v[utc_] : epoch_.utc.plus_seconds(v[time_]).mjd();
        Nrlmsise00Input in;
        const double day = std::floor(mjd);
        const CivilDate date = civil_from_mjd(static_cast<long>(day));
        in.day_of_year = day_of_year(date);
        in.seconds = (mjd - day) * 86400.0;
        in.altitude = v[altitude_] / 1000.0;
        in.latitude = v[latitude_] * 180.0 / std::numbers::pi;
        in.longitude = v[longitude_] * 180.0 / std::numbers::pi;
        double lst = in.seconds / 3600.0 + in.longitude / 15.0;
        if (sun_) {
            // Noon where the Sun crosses the meridian.
            const Vec3 sun =
                transpose_times(Mat3::load(v.subspan(c_inertial_fixed_)),
                                to_inertial_ * sun_->position(v[time_], memory(ctx), ctx.error));
            lst = 12.0 + (v[longitude_] - std::atan2(sun.y, sun.x)) * 12.0 / std::numbers::pi;
        }
        in.local_solar_time = lst - 24.0 * std::floor(lst / 24.0);
        v[local_time_] = in.local_solar_time;
        SolarActivity a;
        a.f107 = a.f107a = nan;
        a.ap.fill(nan);
        if (weather_) {
            a = weather_->at(mjd);
        }
        if (f107_ >= 0) {
            a.f107 = v[f107_];
        }
        if (f107a_ >= 0) {
            a.f107a = v[f107a_];
        }
        if (ap_ >= 0) {
            a.ap.fill(v[ap_]);
        }
        in.f107 = a.f107;
        in.f107a = a.f107a;
        in.ap = a.ap;
        in.ap_history = history_;
        v[flux_] = a.f107;
        v[mean_flux_] = a.f107a;
        v[index_] = a.ap[0];
        bool missing = !std::isfinite(a.f107) || !std::isfinite(a.f107a);
        const std::size_t used = history_ ? 7 : 1;
        for (std::size_t i = 0; i < used; ++i) {
            missing = missing || !std::isfinite(a.ap[i]);
        }
        if (missing) {
            fail(ctx, a, date);
            return;
        }
        const Nrlmsise00Output out = nrlmsise00(in);
        const std::array<double, 8> n{out.he, out.o, out.n2, out.o2,
                                      out.ar, out.h, out.n,  out.anomalous_o};
        for (std::size_t i = 0; i < n.size(); ++i) {
            v[species_[i]] = n[i];
        }
        v[density_] = anomalous_ ? out.effective_density : out.density;
        v[temperature_] = out.temperature;
        v[exospheric_] = out.exospheric_temperature;
        // Pressure and the speed of sound of the gas at the local temperature: anomalous oxygen,
        // hot or ionized, is left out. N2 and O2 are molecules; the others are atoms.
        const double thermal = out.he + out.o + out.n2 + out.o2 + out.ar + out.h + out.n;
        const double diatomic = out.n2 + out.o2;
        v[pressure_] = thermal * boltzmann * out.temperature;
        const double heat = (2.5 * diatomic + 1.5 * (thermal - diatomic)) / thermal; // c_v / k
        const double gamma = 1.0 + 1.0 / heat;
        v[speed_of_sound_] = std::sqrt(gamma * v[pressure_] / out.density);
    }

    void time_breakpoints(int /*time_slot*/, int /*phase_time_slot*/, std::vector<double>& absolute,
                          std::vector<double>& /*relative*/) const override {
        // At each UTC midnight the day of the year and the daily indices change; with the 3-hour
        // history of Ap from a file, Ap changes every 3 hours.
        const auto first = static_cast<long>(std::floor(epoch_.utc.mjd()));
        long last = first + static_cast<long>(breakpoint_years * 366);
        long last_3_hour = first - 1;
        if (weather_) {
            last = std::min(last, weather_->last_day() + 1);
            if (history_ && ap_ < 0) {
                last_3_hour = std::min(last, weather_->last_day_with_ap() + 3);
            }
        }
        for (long d = first; d <= last; ++d) {
            const int parts = d <= last_3_hour ? 8 : 1;
            for (int k = 0; k < parts; ++k) {
                const JulianDate utc{2400000.5 + static_cast<double>(d), k / 8.0};
                double t = 0.0;
                if (epoch_.scales) {
                    t = to_tai({utc, TimeScale::utc}).seconds_since(epoch_.tai);
                } else {
                    t = utc.seconds_since(epoch_.utc);
                }
                if (t > 0.0) {
                    absolute.push_back(t);
                }
            }
        }
    }

private:
    void fail(EvalContext& ctx, const SolarActivity& a, const CivilDate& date) const {
        const std::span<double> v = ctx.values;
        for (int slot : {density_, pressure_, temperature_, speed_of_sound_, exospheric_}) {
            v[slot] = nan;
        }
        for (int slot : species_) {
            v[slot] = nan;
        }
        if (ctx.error == nullptr || !ctx.error->empty()) {
            return;
        }
        const char* what = !std::isfinite(a.f107)    ? "F10.7 of the day before"
                           : !std::isfinite(a.f107a) ? "the 81-day mean of F10.7"
                                                     : "Ap";
        const char* param = !std::isfinite(a.f107)    ? "f107"
                            : !std::isfinite(a.f107a) ? "f107a"
                                                      : "ap";
        char text[16];
        std::snprintf(text, sizeof text, "%04d-%02d-%02d", date.year, date.month, date.day);
        *ctx.error =
            label() + ": " +
            (weather_ ? "the space weather file has no " + std::string(what) + " for " + text
                      : std::string("no ") + what) +
            "; set the parameter " + param;
    }

    std::shared_ptr<const SpaceWeather> weather_;
    bool history_, anomalous_;
    Epoch epoch_;
    std::optional<EphemerisTrack> sun_;
    Mat3 to_inertial_ = Mat3::identity();
    int c_inertial_fixed_ = -1, local_time_ = 0;
    int altitude_ = 0, latitude_ = 0, longitude_ = 0, time_ = 0, utc_ = -1;
    int f107_ = -1, f107a_ = -1, ap_ = -1;
    int density_ = 0, pressure_ = 0, temperature_ = 0, speed_of_sound_ = 0, exospheric_ = 0;
    std::array<int, 8> species_{};
    int flux_ = 0, mean_flux_ = 0, index_ = 0;
};

class Nrlmsise00Model final : public ModelType {
public:
    std::string type() const override { return "nrlmsise00"; }
    ModelRole role() const override { return ModelRole::atmosphere; }
    std::string description() const override {
        return "NRLMSISE-00, the Naval Research Laboratory's model of the air from the ground to "
               "the exosphere, which follows the Sun's activity, the Earth's magnetic activity, "
               "the time of day, the season and the place.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {
            {"f107", Shape::scalar, json(), "sfu",
             "F10.7 solar flux of the day before (observed, not adjusted to 1 au); if not "
             "set, from the file of the option space_weather"},
            {"f107a", Shape::scalar, json(), "sfu",
             "81-day mean of the observed F10.7, centred on the day; if not set, from the file"},
            {"ap", Shape::scalar, json(), "",
             "Daily Ap index of geomagnetic activity (with the 3-hour history: all seven "
             "values); if not set, from the file"}};
    }
    std::vector<OptionSpec> options() const override {
        return {
            {"space_weather",
             json(),
             false,
             {},
             "CelesTrak's space weather file (SW-All.csv; \"flukt download space_weather\"), "
             "for the parameters that are not set"},
            {"geomagnetic",
             "daily",
             false,
             {"daily", "3_hour"},
             "Ap as the daily value, or as the history of 3-hour values over the last 57 hours"},
            {"local_time",
             "apparent",
             false,
             {"apparent", "mean"},
             "Local solar time from the Sun's direction (as the model defines it), or from "
             "UT and longitude alone (as NRL's examples compute it)"},
            {"anomalous_oxygen",
             true,
             false,
             {},
             "Include anomalous oxygen (hot O and O+, above 500 km) in the density, as the "
             "model's authors advise for drag"}};
    }
    std::vector<OutputSpec> outputs() const override {
        std::vector<OutputSpec> out{
            {"density", Shape::scalar, "kg/m^3", "Air density"},
            {"pressure", Shape::scalar, "Pa", "Static pressure (without anomalous oxygen)"},
            {"temperature", Shape::scalar, "K", "Temperature"},
            {"speed_of_sound", Shape::scalar, "m/s",
             "Speed of sound, from the mix of molecules (N2, O2) and atoms"},
            {"exospheric_temperature", Shape::scalar, "K",
             "Temperature far above, where it no longer changes with height"}};
        const char* names[][2] = {
            {"n_he", "helium"},         {"n_o", "atomic oxygen"},
            {"n_n2", "nitrogen"},       {"n_o2", "oxygen"},
            {"n_ar", "argon"},          {"n_h", "atomic hydrogen"},
            {"n_n", "atomic nitrogen"}, {"n_anomalous_o", "anomalous oxygen"}};
        for (const auto& n : names) {
            out.push_back({n[0], Shape::scalar, "1/m^3", std::string("Number density of ") + n[1]});
        }
        out.push_back({"local_time", Shape::scalar, "h", "Local solar time used, 0 to 24"});
        out.push_back({"solar_flux", Shape::scalar, "sfu", "F10.7 used (of the day before)"});
        out.push_back({"mean_solar_flux", Shape::scalar, "sfu", "81-day mean of F10.7 used"});
        out.push_back({"geomagnetic_index", Shape::scalar, "", "Daily Ap used"});
        return out;
    }
    void check(const FrameSetup& f, const std::string& where) const override {
        if (f.flat() || !f.body.earth()) {
            throw ConfigError(where, "NRLMSISE-00 describes the Earth's air, and the central body "
                                     "is " +
                                         f.body.name);
        }
        if (!f.epoch) {
            throw ConfigError(where, "NRLMSISE-00 needs the date: set run.epoch");
        }
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        const json& o = c.options();
        std::shared_ptr<const SpaceWeather> weather;
        if (o.contains("space_weather") && !o.at("space_weather").is_null()) {
            const json& file = o.at("space_weather");
            if (!file.is_string()) {
                throw ConfigError(c.where() + ".space_weather", "must be the name of a file");
            }
            const std::string name = file.get<std::string>();
            const std::string text = c.read_file(name);
            try {
                weather = std::make_shared<const SpaceWeather>(SpaceWeather::parse_celestrak(text));
            } catch (const Error& e) {
                throw ConfigError(c.where() + ".space_weather", name + ": " + e.what());
            }
            if (weather->first_predicted_day() <= weather->last_day()) {
                const CivilDate d = civil_from_mjd(weather->first_predicted_day());
                char date[16];
                std::snprintf(date, sizeof date, "%04d-%02d-%02d", d.year, d.month, d.day);
                c.note_file(name, "predictions_from", date);
            }
        } else {
            for (const char* p : {"f107", "f107a", "ap"}) {
                if (!c.is_set(p)) {
                    throw ConfigError(c.where(),
                                      std::string("set the parameter ") + p +
                                          ", or give the option space_weather (CelesTrak's file, "
                                          "fetched with \"flukt download space_weather\")");
                }
            }
        }
        const bool history = o.value("geomagnetic", std::string("daily")) == "3_hour";
        const json& anomalous =
            o.contains("anomalous_oxygen") ? o.at("anomalous_oxygen") : json(true);
        if (!anomalous.is_boolean()) {
            throw ConfigError(c.where() + ".anomalous_oxygen", "must be true or false");
        }
        const bool apparent = o.value("local_time", std::string("apparent")) == "apparent";
        if (apparent && !c.frames().ephemeris) {
            throw ConfigError(c.where(), "the apparent local time needs the Sun's position: this "
                                         "build of Flukt has no ERFA, so give a JPL file in "
                                         "run.ephemerides, or set \"local_time\": \"mean\"");
        }
        return std::make_unique<Nrlmsise00Block>(c, std::move(weather), history,
                                                 anomalous.get<bool>(), apparent);
    }
};

} // namespace

void register_thermosphere_models(ModelRegistry& r) {
    r.add(std::make_shared<Nrlmsise00Model>());
}

} // namespace flukt
