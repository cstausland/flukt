// Sensors: controllers that measure the flight at their own rate, with errors drawn from the
// run's random numbers (docs/sensors.md). Each writes its measurements to stored variables,
// which hold until its next sample, as a flight computer reads its instruments.

#include <flukt/core/error.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/math/quat.hpp>
#include <flukt/math/random.hpp>
#include <flukt/models/registry.hpp>
#include <flukt/sim/action.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>

namespace flukt {

namespace {

constexpr double nan = std::numeric_limits<double>::quiet_NaN();

/// A component of a vector variable, for ActionContext's scalar access.
VarRef component(const VarRef& r, int k) {
    return VarRef{r.variable, r.offset + k, 1, k};
}

Vec3 read3(ActionContext& c, const VarRef& r) {
    return {c.get(component(r, 0)), c.get(component(r, 1)), c.get(component(r, 2))};
}

void write3(ActionContext& c, const VarRef& r, const Vec3& v) {
    c.set(component(r, 0), v.x);
    c.set(component(r, 1), v.y);
    c.set(component(r, 2), v.z);
}

Mat3 read33(ActionContext& c, const VarRef& r) {
    std::array<double, 9> m{};
    for (int k = 0; k < 9; ++k) {
        m[static_cast<std::size_t>(k)] = c.get(component(r, k));
    }
    return Mat3::load(m.data());
}

Vec3 times(const Vec3& a, const Vec3& b) {
    return {a.x * b.x, a.y * b.y, a.z * b.z};
}

/// The errors of a triad of sensors: accelerometers, gyros or magnetometers.
struct Triad {
    VarRef bias, bias_sd, bias_walk, noise_density, scale_factor, range, resolution;
    VarRef walk; ///< The random walk of the bias so far (memory).
    bool has_range = false;
    std::uint64_t turn_on = 0, walk_stream = 0, noise_stream = 0;

    Triad(const ControllerSetup& s, const std::string& p, std::uint64_t first_stream)
        : bias(s.param(p + "_bias")), bias_sd(s.param(p + "_bias_sd")),
          bias_walk(s.param(p + "_bias_walk")), noise_density(s.param(p + "_noise_density")),
          scale_factor(s.param(p + "_scale_factor")), resolution(s.param(p + "_resolution")),
          walk(s.memory(p + "_walk")), turn_on(first_stream), walk_stream(first_stream + 1),
          noise_stream(first_stream + 2) {
        if (s.is_set(p + "_range")) {
            range = s.param(p + "_range");
            has_range = true;
        }
    }
};

/// What every sensor shares: its random streams this run, and its sample counter.
class Sensor : public Controller {
protected:
    explicit Sensor(const ControllerSetup& s)
        : name_(s.name()), period_(s.period()), seed_(s.var("random.seed")),
          samples_(s.memory("samples")) {}

    /// The sensor's stream `which` this run.
    std::uint64_t stream(ActionContext& c, std::uint64_t which) const {
        return rng::substream(rng::stream(rng::seed_of(c.get(seed_)), name_), which);
    }
    /// Three standard normal numbers of a stream, at a sample.
    Vec3 normal3(std::uint64_t key, std::uint64_t sample) const {
        return {rng::normal(key, 3 * sample), rng::normal(key, 3 * sample + 1),
                rng::normal(key, 3 * sample + 2)};
    }
    /// The number of this sample, counting from zero, and counts it.
    std::uint64_t next_sample(ActionContext& c) const {
        const double n = c.get(samples_);
        c.set(samples_, n + 1.0);
        return static_cast<std::uint64_t>(n);
    }

    /// A triad's measurement of the truth at sample n: its bias (given, drawn at switch-on, and
    /// its random walk), white noise, scale factor, range and resolution.
    Vec3 measure(ActionContext& c, const Triad& t, const Vec3& truth, std::uint64_t n) const {
        // The bias: given, plus one drawn when the unit is switched on, plus its random walk.
        Vec3 walk = read3(c, t.walk);
        if (n > 0) {
            walk += std::sqrt(period_) *
                    times(read3(c, t.bias_walk), normal3(stream(c, t.walk_stream), n));
        }
        write3(c, t.walk, walk);
        const Vec3 bias =
            read3(c, t.bias) + times(read3(c, t.bias_sd), normal3(stream(c, t.turn_on), 0)) + walk;
        // White noise averaged over the sample: its density over the root of the interval.
        const Vec3 noise = times(read3(c, t.noise_density), normal3(stream(c, t.noise_stream), n)) /
                           std::sqrt(period_);
        Vec3 out = truth + times(read3(c, t.scale_factor), truth) + bias + noise;
        const double res = c.get(t.resolution);
        const double range = t.has_range ? c.get(t.range) : 0.0;
        for (double* x : {&out.x, &out.y, &out.z}) {
            if (t.has_range) {
                *x = std::clamp(*x, -range, range);
            }
            if (res > 0.0) {
                *x = res * std::round(*x / res);
            }
        }
        return out;
    }


    std::string name_;
    double period_;
    VarRef seed_, samples_;
};

MemorySpec samples_memory() {
    return {"samples", 0.0, "", "Samples taken so far"};
}

// ---------------------------------------------------------------------------------------------
// Inertial measurement unit

class Imu final : public Sensor {
public:
    explicit Imu(const ControllerSetup& s)
        : Sensor(s), accel_(s, "accel", 1), gyro_(s, "gyro", 4),
          misalignment_(s.param("misalignment")), specific_force_(s.var("motion.specific_force")),
          c_int_body_(s.var("body.c_int_body")), rates_(s.var("body.angular_velocity_earth")),
          frame_rate_(s.var("frame.angular_velocity")), out_force_(s.memory("specific_force")),
          out_rates_(s.memory("angular_velocity")) {
        if (s.is_set("position")) {
            position_ = s.param("position");
            center_of_mass_ = s.var("vehicle.center_of_mass");
            angular_acceleration_ = s.var("motion.angular_acceleration");
            lever_arm_ = true;
        }
    }

    double run(ActionContext& c) const override {
        const std::uint64_t n = next_sample(c);
        const Mat3 cib = read33(c, c_int_body_);
        // The truth: specific force and inertial rotation, body axes.
        Vec3 f = transpose_times(cib, read3(c, specific_force_));
        const Vec3 w = read3(c, rates_) + transpose_times(cib, read3(c, frame_rate_));
        if (lever_arm_) {
            // Away from the centre of mass the body's rotation adds its own acceleration.
            const Vec3 r = read3(c, position_) - read3(c, center_of_mass_);
            Vec3 alpha{};
            try {
                alpha = read3(c, angular_acceleration_);
            } catch (const Error&) {
                // Without integrated rotation (3-DOF) there is no angular acceleration.
            }
            f += cross(alpha, r) + cross(w, cross(w, r));
        }
        // Into the sensor's axes, turned by the misalignment's small angles.
        const Vec3 m = read3(c, misalignment_);
        write3(c, out_force_, measure(c, accel_, f - cross(m, f), n));
        write3(c, out_rates_, measure(c, gyro_, w - cross(m, w), n));
        return nan;
    }

private:
    Triad accel_, gyro_;
    VarRef misalignment_, specific_force_, c_int_body_, rates_, frame_rate_;
    VarRef out_force_, out_rates_;
    VarRef position_, center_of_mass_, angular_acceleration_;
    bool lever_arm_ = false;
};

std::vector<ParamSpec> triad_params(const std::string& p, const std::string& unit,
                                    const std::string& what) {
    const json zero = json::array({0.0, 0.0, 0.0});
    return {{p + "_bias", Shape::vec3, zero, unit, "Fixed bias of the " + what},
            {p + "_bias_sd", Shape::vec3, zero, unit,
             "Standard deviation of the bias drawn when the unit is switched on (per run)"},
            {p + "_bias_walk", Shape::vec3, zero, unit + " / sqrt(s)",
             "Random walk of the bias, per root second (rate or acceleration random walk)"},
            {p + "_noise_density", Shape::vec3, zero, unit + " / sqrt(Hz)",
             "White noise density; each sample averages it over the sample interval"},
            {p + "_scale_factor", Shape::vec3, zero, "", "Scale factor error, as a fraction"},
            {p + "_range", Shape::scalar, nullptr, unit, "Largest value measured (optional)"},
            {p + "_resolution", Shape::scalar, 0.0, unit, "Quantization step (0 for none)"}};
}

class ImuType final : public ControllerType {
public:
    std::string type() const override { return "imu"; }
    std::string description() const override {
        return "An inertial measurement unit: accelerometers measure the specific force and gyros "
               "the inertial rotation, along the body axes, with biases, random walks, white "
               "noise, scale factors, misalignment, range and resolution; at its position, with "
               "the lever arm's acceleration. See sensors.md.";
    }
    std::vector<ParamSpec> parameters() const override {
        std::vector<ParamSpec> p = triad_params("accel", "m/s^2", "accelerometers");
        for (const ParamSpec& g : triad_params("gyro", "rad/s", "gyros")) {
            p.push_back(g);
        }
        p.push_back({"misalignment", Shape::vec3, json::array({0.0, 0.0, 0.0}), "rad",
                     "Small rotation of the sensor axes from the body axes"});
        p.push_back({"position", Shape::vec3, nullptr, "m",
                     "Where the unit is, body frame from the reference point; default the centre "
                     "of mass"});
        return p;
    }
    std::vector<MemorySpec> memory() const override {
        return {
            {"specific_force", nan, "m/s^2", "Measured specific force, sensor axes", Shape::vec3},
            {"angular_velocity", nan, "rad/s", "Measured inertial rotation, sensor axes",
             Shape::vec3},
            {"accel_walk", 0.0, "m/s^2", "Random walk of the accelerometer bias so far",
             Shape::vec3},
            {"gyro_walk", 0.0, "rad/s", "Random walk of the gyro bias so far", Shape::vec3},
            samples_memory()};
    }
    std::unique_ptr<Controller> create(const ControllerSetup& s) const override {
        return std::make_unique<Imu>(s);
    }
};

// ---------------------------------------------------------------------------------------------
// GNSS receiver

class Gnss final : public Sensor {
public:
    explicit Gnss(const ControllerSetup& s)
        : Sensor(s), position_noise_(s.param("position_noise")),
          position_error_sd_(s.param("position_error_sd")),
          correlation_time_(s.param("correlation_time")),
          velocity_noise_(s.param("velocity_noise")), latitude_(s.var("geo.latitude")),
          longitude_(s.var("geo.longitude")), altitude_(s.var("geo.altitude")),
          position_fixed_(s.var("geo.position_fixed")), velocity_ned_(s.var("geo.velocity_ned")),
          c_int_ned_(s.var("frame.c_int_ned")), c_int_fixed_(s.var("frame.c_int_fixed")),
          out_latitude_(s.memory("latitude")), out_longitude_(s.memory("longitude")),
          out_altitude_(s.memory("altitude")), out_position_(s.memory("position_fixed")),
          out_velocity_(s.memory("velocity_ned")), error_(s.memory("position_error")) {}

    double run(ActionContext& c) const override {
        const std::uint64_t n = next_sample(c);
        // A correlated error (first-order Gauss-Markov), and white noise, north-east-down.
        const Vec3 sd = read3(c, position_error_sd_);
        const Vec3 z = normal3(stream(c, 1), n);
        Vec3 error = read3(c, error_);
        const double tau = c.get(correlation_time_);
        if (n == 0) {
            error = times(sd, z);
        } else if (tau > 0.0) {
            const double a = std::exp(-period_ / tau);
            error = a * error + std::sqrt(1.0 - a * a) * times(sd, z);
        } else {
            error = times(sd, z);
        }
        write3(c, error_, error);
        const Vec3 e = error + times(read3(c, position_noise_), normal3(stream(c, 2), n));

        const Mat3 c_fixed_ned = transpose(read33(c, c_int_fixed_)) * read33(c, c_int_ned_);
        const Vec3 r = read3(c, position_fixed_);
        write3(c, out_position_, r + c_fixed_ned * e);
        c.set(out_altitude_, c.get(altitude_) - e.z);
        try {
            // The north and east errors as angles, on a sphere through the vehicle.
            const double radius = norm(r);
            const double lat = c.get(latitude_);
            c.set(out_latitude_, lat + e.x / radius);
            c.set(out_longitude_, c.get(longitude_) + e.y / (radius * std::cos(lat)));
        } catch (const Error&) {
            // A flat Earth has no latitude and longitude.
        }
        write3(c, out_velocity_,
               read3(c, velocity_ned_) +
                   times(read3(c, velocity_noise_), normal3(stream(c, 3), n)));
        return nan;
    }

private:
    VarRef position_noise_, position_error_sd_, correlation_time_, velocity_noise_;
    VarRef latitude_, longitude_, altitude_, position_fixed_, velocity_ned_, c_int_ned_,
        c_int_fixed_;
    VarRef out_latitude_, out_longitude_, out_altitude_, out_position_, out_velocity_, error_;
};

class GnssType final : public ControllerType {
public:
    std::string type() const override { return "gnss"; }
    std::string description() const override {
        return "A satellite navigation receiver: position (geodetic and body-fixed) and velocity "
               "(north-east-down), with white noise and a correlated position error. See "
               "sensors.md.";
    }
    std::vector<ParamSpec> parameters() const override {
        const json zero = json::array({0.0, 0.0, 0.0});
        return {{"position_noise", Shape::vec3, zero, "m",
                 "Standard deviation of the white noise of the position: north, east, down"},
                {"position_error_sd", Shape::vec3, zero, "m",
                 "Standard deviation of the correlated position error: north, east, down"},
                {"correlation_time", Shape::scalar, 0.0, "s",
                 "Correlation time of that error (0 makes it white)"},
                {"velocity_noise", Shape::vec3, zero, "m/s",
                 "Standard deviation of the white noise of the velocity: north, east, down"}};
    }
    std::vector<MemorySpec> memory() const override {
        return {{"latitude", nan, "rad", "Measured geodetic latitude"},
                {"longitude", nan, "rad", "Measured longitude"},
                {"altitude", nan, "m", "Measured height above the ellipsoid"},
                {"position_fixed", nan, "m", "Measured position, body-fixed frame", Shape::vec3},
                {"velocity_ned", nan, "m/s",
                 "Measured velocity relative to the surface, "
                 "north-east-down",
                 Shape::vec3},
                {"position_error", 0.0, "m", "The correlated position error, north-east-down",
                 Shape::vec3},
                samples_memory()};
    }
    std::unique_ptr<Controller> create(const ControllerSetup& s) const override {
        return std::make_unique<Gnss>(s);
    }
};

// ---------------------------------------------------------------------------------------------
// Barometric altimeter

/// The geopotential pressure altitude of the US Standard Atmosphere 1976 (the ICAO standard
/// atmosphere up to 32 km) at a static pressure, up to 84.852 km and continued beyond.
double pressure_altitude(double p) {
    struct Layer {
        double base, lapse; // geopotential m, K/m
    };
    static constexpr std::array<Layer, 7> layers{{{0.0, -0.0065},
                                                  {11000.0, 0.0},
                                                  {20000.0, 0.001},
                                                  {32000.0, 0.0028},
                                                  {47000.0, 0.0},
                                                  {51000.0, -0.0028},
                                                  {71000.0, -0.002}}};
    constexpr double g0 = 9.80665;
    constexpr double r = 8314.32 / 28.9644; // US 1976: R* / M0
    double t = 288.15, pb = 101325.0;
    for (std::size_t i = 0; i < layers.size(); ++i) {
        const Layer& l = layers[i];
        const double top = i + 1 < layers.size() ? layers[i + 1].base : 84852.0;
        // The pressure at the top of this layer.
        const double tt = t + l.lapse * (top - l.base);
        const double pt = l.lapse == 0.0 ? pb * std::exp(-g0 * (top - l.base) / (r * t))
                                         : pb * std::pow(tt / t, -g0 / (r * l.lapse));
        if (p > pt || i + 1 == layers.size()) {
            if (l.lapse == 0.0) {
                return l.base + r * t / g0 * std::log(pb / p);
            }
            return l.base + t / l.lapse * (std::pow(p / pb, -r * l.lapse / g0) - 1.0);
        }
        t = tt;
        pb = pt;
    }
    return nan;
}

class Altimeter final : public Sensor {
public:
    explicit Altimeter(const ControllerSetup& s)
        : Sensor(s), noise_(s.param("noise")), bias_(s.param("bias")), bias_sd_(s.param("bias_sd")),
          setting_(s.param("setting")), resolution_(s.param("resolution")),
          pressure_(s.var("atmosphere.pressure")), out_pressure_(s.memory("pressure")),
          out_altitude_(s.memory("altitude")) {}

    double run(ActionContext& c) const override {
        const std::uint64_t n = next_sample(c);
        const double p = c.get(pressure_) + c.get(bias_) +
                         c.get(bias_sd_) * rng::normal(stream(c, 1), 0) +
                         c.get(noise_) * rng::normal(stream(c, 2), n);
        c.set(out_pressure_, p);
        double h = pressure_altitude(std::max(p, 1e-9)) - pressure_altitude(c.get(setting_));
        const double res = c.get(resolution_);
        if (res > 0.0) {
            h = res * std::round(h / res);
        }
        c.set(out_altitude_, h);
        return nan;
    }

private:
    VarRef noise_, bias_, bias_sd_, setting_, resolution_, pressure_, out_pressure_, out_altitude_;
};

class AltimeterType final : public ControllerType {
public:
    std::string type() const override { return "barometric_altimeter"; }
    std::string description() const override {
        return "A barometric altimeter: it measures the static pressure, with a bias and white "
               "noise, and gives the pressure altitude of the standard atmosphere above its "
               "setting. See sensors.md.";
    }
    std::vector<ParamSpec> parameters() const override {
        return {{"noise", Shape::scalar, 0.0, "Pa", "Standard deviation of the white noise"},
                {"bias", Shape::scalar, 0.0, "Pa", "Fixed bias of the pressure"},
                {"bias_sd", Shape::scalar, 0.0, "Pa",
                 "Standard deviation of the bias drawn when the unit is switched on (per run)"},
                {"setting", Shape::scalar, 101325.0, "Pa",
                 "Altimeter setting: the pressure that reads zero altitude (QNH or QFE)"},
                {"resolution", Shape::scalar, 0.0, "m", "Quantization step of the altitude"}};
    }
    std::vector<MemorySpec> memory() const override {
        return {{"pressure", nan, "Pa", "Measured static pressure"},
                {"altitude", nan, "m",
                 "Pressure altitude above the setting (geopotential metres of the standard "
                 "atmosphere)"},
                samples_memory()};
    }
    std::unique_ptr<Controller> create(const ControllerSetup& s) const override {
        return std::make_unique<Altimeter>(s);
    }
};

// ---------------------------------------------------------------------------------------------
// Star tracker

class StarTracker final : public Sensor {
public:
    explicit StarTracker(const ControllerSetup& s)
        : Sensor(s), noise_(s.param("noise")), misalignment_(s.param("misalignment")),
          c_int_body_(s.var("body.c_int_body")), c_int_fixed_(s.var("frame.c_int_fixed")),
          c_inertial_fixed_(s.var("frame.c_inertial_fixed")), out_(s.memory("attitude")) {}

    double run(ActionContext& c) const override {
        const std::uint64_t n = next_sample(c);
        const Mat3 c_inertial_int =
            read33(c, c_inertial_fixed_) * transpose(read33(c, c_int_fixed_));
        const Quat truth = from_matrix(c_inertial_int * read33(c, c_int_body_));
        // A small rotation about the body axes: the misalignment and white noise.
        const Vec3 e = read3(c, misalignment_) + times(read3(c, noise_), normal3(stream(c, 1), n));
        const double angle = norm(e);
        const Quat error =
            angle > 0.0 ? from_axis_angle(e / angle, angle) : Quat{1.0, 0.0, 0.0, 0.0};
        Quat q = normalized(truth * error);
        if (q.w < 0.0) {
            q = q * -1.0;
        }
        const VarRef& r = out_;
        c.set(component(r, 0), q.w);
        c.set(component(r, 1), q.x);
        c.set(component(r, 2), q.y);
        c.set(component(r, 3), q.z);
        return nan;
    }

private:
    VarRef noise_, misalignment_, c_int_body_, c_int_fixed_, c_inertial_fixed_, out_;
};

class StarTrackerType final : public ControllerType {
public:
    std::string type() const override { return "star_tracker"; }
    std::string description() const override {
        return "A star tracker: the attitude of the body axes relative to the inertial frame, as "
               "a quaternion, with a misalignment and white noise about each body axis. See "
               "sensors.md.";
    }
    std::vector<ParamSpec> parameters() const override {
        const json zero = json::array({0.0, 0.0, 0.0});
        return {{"noise", Shape::vec3, zero, "rad",
                 "Standard deviation of the white noise about the body x, y and z axes (about "
                 "the boresight it is usually several times larger)"},
                {"misalignment", Shape::vec3, zero, "rad",
                 "Fixed small rotation of the tracker from the body axes"}};
    }
    std::vector<MemorySpec> memory() const override {
        return {{"attitude", nan, "",
                 "Measured attitude q_inertial_body: maps body components to the inertial frame",
                 Shape::quat},
                samples_memory()};
    }
    std::unique_ptr<Controller> create(const ControllerSetup& s) const override {
        return std::make_unique<StarTracker>(s);
    }
};


// ---------------------------------------------------------------------------------------------
// Magnetometer

class Magnetometer final : public Sensor {
public:
    explicit Magnetometer(const ControllerSetup& s)
        : Sensor(s), field_(s, "field", 1), misalignment_(s.param("misalignment")),
          soft_iron_(s.param("soft_iron")), truth_(s.var("magnetic.field_body")),
          out_(s.memory("field")) {}

    double run(ActionContext& c) const override {
        const std::uint64_t n = next_sample(c);
        // The vehicle's soft iron distorts the field; the sensor axes are misaligned.
        const Vec3 b = read33(c, soft_iron_) * read3(c, truth_);
        const Vec3 m = read3(c, misalignment_);
        write3(c, out_, measure(c, field_, b - cross(m, b), n));
        return nan;
    }

private:
    Triad field_;
    VarRef misalignment_, soft_iron_, truth_, out_;
};

class MagnetometerType final : public ControllerType {
public:
    std::string type() const override { return "magnetometer"; }
    std::string description() const override {
        return "A three-axis magnetometer: measures the magnetic field (\"magnetic\") along the "
               "body axes, distorted by the vehicle's soft iron and offset by its hard iron (the "
               "bias), with random walk, white noise, scale factors, misalignment, range and "
               "resolution. See sensors.md.";
    }
    std::vector<ParamSpec> parameters() const override {
        std::vector<ParamSpec> p = triad_params("field", "T", "magnetometer");
        p.push_back({"misalignment", Shape::vec3, json::array({0.0, 0.0, 0.0}), "rad",
                     "Small rotation of the sensor axes from the body axes"});
        p.push_back({"soft_iron", Shape::mat3, json::array({1.0, 1.0, 1.0}), "",
                     "How the vehicle's soft iron distorts the field: the matrix that maps the "
                     "true field to the field at the sensor (identity when there is none)"});
        return p;
    }
    std::vector<MemorySpec> memory() const override {
        return {{"field", nan, "T", "Measured magnetic field, sensor axes", Shape::vec3},
                {"field_walk", 0.0, "T", "Random walk of the bias so far", Shape::vec3},
                samples_memory()};
    }
    std::unique_ptr<Controller> create(const ControllerSetup& s) const override {
        return std::make_unique<Magnetometer>(s);
    }
};

// ---------------------------------------------------------------------------------------------
// Sun sensor

class SunSensor final : public Sensor {
public:
    SunSensor(const ControllerSetup& s, const std::string& sunlight)
        : Sensor(s), boresight_(s.param("boresight")), fov_(s.param("field_of_view")),
          noise_(s.param("noise")), misalignment_(s.param("misalignment")),
          threshold_(s.param("min_illumination")), truth_(s.var(sunlight + ".direction_body")),
          lit_(s.var(sunlight + ".illumination")), out_(s.memory("direction")),
          visible_(s.memory("visible")) {}

    double run(ActionContext& c) const override {
        const std::uint64_t n = next_sample(c);
        const Vec3 e = read3(c, truth_);
        const Vec3 axis = normalized(read3(c, boresight_));
        const bool seen = c.get(lit_) >= c.get(threshold_) &&
                          dot(e, axis) >= std::cos(c.get(fov_));
        if (!seen) {
            write3(c, out_, Vec3{});
            c.set(visible_, 0.0);
            return nan;
        }
        // A small rotation: the misalignment and white noise about each axis.
        const Vec3 turn = read3(c, misalignment_) + normal3(stream(c, 1), n) * c.get(noise_);
        write3(c, out_, normalized(e + cross(turn, e)));
        c.set(visible_, 1.0);
        return nan;
    }

private:
    VarRef boresight_, fov_, noise_, misalignment_, threshold_, truth_, lit_, out_, visible_;
};

class SunSensorType final : public ControllerType {
public:
    std::string type() const override { return "sun_sensor"; }
    std::string description() const override {
        return "A sun sensor: the direction to the Sun in the body axes, from a \"sunlight\" "
               "model, when the Sun is in its field of view and not eclipsed; with "
               "misalignment and white noise. See sensors.md.";
    }
    std::vector<ParamSpec> parameters() const override {
        return {{"boresight", Shape::vec3, json::array({1.0, 0.0, 0.0}), "",
                 "The direction the sensor looks, body frame"},
                {"field_of_view", Shape::scalar, 1.0472, "rad",
                 "Half-angle of its cone of view (60 degrees)"},
                {"noise", Shape::scalar, 0.0, "rad",
                 "Standard deviation of the error about each axis, per sample"},
                {"misalignment", Shape::vec3, json::array({0.0, 0.0, 0.0}), "rad",
                 "Small rotation of the sensor axes from the body axes"},
                {"min_illumination", Shape::scalar, 0.5, "",
                 "The fraction of the Sun's disk it needs to see the Sun"}};
    }
    std::vector<OptionSpec> options() const override {
        return {{"sunlight", "sunlight", false, {},
                 "The name of the \"sunlight\" model that gives the Sun's direction"}};
    }
    std::vector<MemorySpec> memory() const override {
        return {{"direction", 0.0, "", "Measured direction to the Sun, body axes (zero when "
                                       "not seen)", Shape::vec3},
                {"visible", 0.0, "", "1 when the sensor sees the Sun, 0 when not"},
                samples_memory()};
    }
    std::unique_ptr<Controller> create(const ControllerSetup& s) const override {
        const json& name = s.options().at("sunlight");
        if (!name.is_string()) {
            throw ConfigError(s.where() + ".sunlight", "expected the name of a \"sunlight\" model");
        }
        return std::make_unique<SunSensor>(s, name.get<std::string>());
    }
};

} // namespace

void register_sensor_models(ModelRegistry& r) {
    r.add(std::make_shared<MagnetometerType>());
    r.add(std::make_shared<SunSensorType>());
    r.add(std::make_shared<ImuType>());
    r.add(std::make_shared<GnssType>());
    r.add(std::make_shared<AltimeterType>());
    r.add(std::make_shared<StarTrackerType>());
}

} // namespace flukt
