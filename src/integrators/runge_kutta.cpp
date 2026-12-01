#include <flukt/integrators/runge_kutta.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace flukt {

namespace {

/// The system's derivatives, with the integrator's buffers as spans of the state's length.
void call(OdeSystem& system, int n, double t, const double* y, double* dydt) {
    const auto un = static_cast<std::size_t>(n);
    system.derivatives(t, std::span<const double>(y, un), std::span<double>(dydt, un));
}

} // namespace

namespace {

// Step-size control constants (Hairer, Norsett and Wanner, Solving ODEs I, section II.4).
constexpr double safety = 0.9;
constexpr double factor_min = 0.2;
constexpr double factor_max = 5.0;

const ButcherTableau euler{"euler",
                           "Forward Euler, first order, fixed step",
                           1,
                           1,
                           0,
                           false,
                           {0.0},
                           {0.0},
                           {1.0},
                           {},
                           DenseOutput::hermite,
                           {}};

const ButcherTableau midpoint{"midpoint",
                              "Explicit midpoint, second order, fixed step",
                              2,
                              2,
                              0,
                              false,
                              {0.0, 0.5},
                              {0.0, 0.0, 0.5, 0.0},
                              {0.0, 1.0},
                              {},
                              DenseOutput::hermite,
                              {}};

const ButcherTableau rk4{"rk4",
                         "Classic Runge-Kutta, fourth order, fixed step",
                         4,
                         4,
                         0,
                         false,
                         {0.0, 0.5, 0.5, 1.0},
                         {0.0, 0.0, 0.0, 0.0, //
                          0.5, 0.0, 0.0, 0.0, //
                          0.0, 0.5, 0.0, 0.0, //
                          0.0, 0.0, 1.0, 0.0},
                         {1.0 / 6.0, 1.0 / 3.0, 1.0 / 3.0, 1.0 / 6.0},
                         {},
                         DenseOutput::hermite,
                         {}};

const ButcherTableau bs32{
    "bs32",
    "Bogacki-Shampine 3(2), adaptive",
    4,
    3,
    2,
    true,
    {0.0, 0.5, 0.75, 1.0},
    {0.0, 0.0, 0.0, 0.0,  //
     0.5, 0.0, 0.0, 0.0,  //
     0.0, 0.75, 0.0, 0.0, //
     2.0 / 9.0, 1.0 / 3.0, 4.0 / 9.0, 0.0},
    {2.0 / 9.0, 1.0 / 3.0, 4.0 / 9.0, 0.0},
    // b - b_embedded, with b_embedded = (7/24, 1/4, 1/3, 1/8)
    {2.0 / 9.0 - 7.0 / 24.0, 1.0 / 3.0 - 1.0 / 4.0, 4.0 / 9.0 - 1.0 / 3.0, -1.0 / 8.0},
    DenseOutput::hermite,
    {}};

const ButcherTableau dopri5{
    "dopri5",
    "Dormand-Prince 5(4), adaptive, with fourth-order dense output",
    7,
    5,
    4,
    true,
    {0.0, 1.0 / 5.0, 3.0 / 10.0, 4.0 / 5.0, 8.0 / 9.0, 1.0, 1.0},
    {0.0,
     0.0,
     0.0,
     0.0,
     0.0,
     0.0,
     0.0, //
     1.0 / 5.0,
     0.0,
     0.0,
     0.0,
     0.0,
     0.0,
     0.0, //
     3.0 / 40.0,
     9.0 / 40.0,
     0.0,
     0.0,
     0.0,
     0.0,
     0.0, //
     44.0 / 45.0,
     -56.0 / 15.0,
     32.0 / 9.0,
     0.0,
     0.0,
     0.0,
     0.0, //
     19372.0 / 6561.0,
     -25360.0 / 2187.0,
     64448.0 / 6561.0,
     -212.0 / 729.0,
     0.0,
     0.0,
     0.0, //
     9017.0 / 3168.0,
     -355.0 / 33.0,
     46732.0 / 5247.0,
     49.0 / 176.0,
     -5103.0 / 18656.0,
     0.0,
     0.0, //
     35.0 / 384.0,
     0.0,
     500.0 / 1113.0,
     125.0 / 192.0,
     -2187.0 / 6784.0,
     11.0 / 84.0,
     0.0},
    {35.0 / 384.0, 0.0, 500.0 / 1113.0, 125.0 / 192.0, -2187.0 / 6784.0, 11.0 / 84.0, 0.0},
    {71.0 / 57600.0, 0.0, -71.0 / 16695.0, 71.0 / 1920.0, -17253.0 / 339200.0, 22.0 / 525.0,
     -1.0 / 40.0},
    DenseOutput::dopri5,
    {}};

// DOP853 (Hairer, Norsett and Wanner), as tabulated in SciPy 1.18.1
// (scipy/integrate/_ivp/dop853_coefficients.py), printed with full double precision.
const std::vector<double> dop853_c{0.0,
                                   0.05260015195876773,
                                   0.0789002279381516,
                                   0.1183503419072274,
                                   0.2816496580927726,
                                   0.3333333333333333,
                                   0.25,
                                   0.3076923076923077,
                                   0.6512820512820513,
                                   0.6,
                                   0.8571428571428571,
                                   1.0,
                                   1.0};

const std::vector<double> dop853_a{0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.05260015195876773,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0197250569845379,
                                   0.0591751709536137,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.02958758547680685,
                                   0.0,
                                   0.08876275643042054,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.2413651341592667,
                                   0.0,
                                   -0.8845494793282861,
                                   0.924834003261792,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.037037037037037035,
                                   0.0,
                                   0.0,
                                   0.17082860872947386,
                                   0.12546768756682242,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.037109375,
                                   0.0,
                                   0.0,
                                   0.17025221101954405,
                                   0.06021653898045596,
                                   -0.017578125,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.03709200011850479,
                                   0.0,
                                   0.0,
                                   0.17038392571223998,
                                   0.10726203044637328,
                                   -0.015319437748624402,
                                   0.008273789163814023,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.6241109587160757,
                                   0.0,
                                   0.0,
                                   -3.3608926294469414,
                                   -0.868219346841726,
                                   27.59209969944671,
                                   20.154067550477894,
                                   -43.48988418106996,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.47766253643826434,
                                   0.0,
                                   0.0,
                                   -2.4881146199716677,
                                   -0.590290826836843,
                                   21.230051448181193,
                                   15.279233632882423,
                                   -33.28821096898486,
                                   -0.020331201708508627,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   -0.9371424300859873,
                                   0.0,
                                   0.0,
                                   5.186372428844064,
                                   1.0914373489967295,
                                   -8.149787010746927,
                                   -18.52006565999696,
                                   22.739487099350505,
                                   2.4936055526796523,
                                   -3.0467644718982196,
                                   0.0,
                                   0.0,
                                   0.0,
                                   2.273310147516538,
                                   0.0,
                                   0.0,
                                   -10.53449546673725,
                                   -2.0008720582248625,
                                   -17.9589318631188,
                                   27.94888452941996,
                                   -2.8589982771350235,
                                   -8.87285693353063,
                                   12.360567175794303,
                                   0.6433927460157636,
                                   0.0,
                                   0.0,
                                   0.054293734116568765,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   4.450312892752409,
                                   1.8915178993145003,
                                   -5.801203960010585,
                                   0.3111643669578199,
                                   -0.1521609496625161,
                                   0.20136540080403034,
                                   0.04471061572777259,
                                   0.0};

const std::vector<double> dop853_b{0.054293734116568765,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   4.450312892752409,
                                   1.8915178993145003,
                                   -5.801203960010585,
                                   0.3111643669578199,
                                   -0.1521609496625161,
                                   0.20136540080403034,
                                   0.04471061572777259,
                                   0.0};

const std::vector<double> dop853_e5{0.01312004499419488,
                                    0.0,
                                    0.0,
                                    0.0,
                                    0.0,
                                    -1.2251564463762044,
                                    -0.4957589496572502,
                                    1.6643771824549864,
                                    -0.35032884874997366,
                                    0.3341791187130175,
                                    0.08192320648511571,
                                    -0.022355307863886294,
                                    0.0};

const std::vector<double> dop853_e3{-0.18980075407240762,
                                    0.0,
                                    0.0,
                                    0.0,
                                    0.0,
                                    4.450312892752409,
                                    1.8915178993145003,
                                    -5.801203960010585,
                                    -0.4226823213237919,
                                    -0.1521609496625161,
                                    0.20136540080403034,
                                    0.02265179219836082,
                                    0.0};

const std::vector<double> dop853_c_extra{0.1, 0.2, 0.7777777777777778};

const std::vector<double> dop853_a_extra{0.056167502283047954,
                                         0.0,
                                         0.0,
                                         0.0,
                                         0.0,
                                         0.0,
                                         0.25350021021662483,
                                         -0.2462390374708025,
                                         -0.12419142326381637,
                                         0.15329179827876568,
                                         0.00820105229563469,
                                         0.007567897660545699,
                                         -0.008298,
                                         0.0,
                                         0.0,
                                         0.0,
                                         0.03183464816350214,
                                         0.0,
                                         0.0,
                                         0.0,
                                         0.0,
                                         0.028300909672366776,
                                         0.053541988307438566,
                                         -0.05492374857139099,
                                         0.0,
                                         0.0,
                                         -0.00010834732869724932,
                                         0.0003825710908356584,
                                         -0.00034046500868740456,
                                         0.1413124436746325,
                                         0.0,
                                         0.0,
                                         -0.42889630158379194,
                                         0.0,
                                         0.0,
                                         0.0,
                                         0.0,
                                         -4.697621415361164,
                                         7.683421196062599,
                                         4.06898981839711,
                                         0.3567271874552811,
                                         0.0,
                                         0.0,
                                         0.0,
                                         -0.0013990241651590145,
                                         2.9475147891527724,
                                         -9.15095847217987,
                                         0.0};

const std::vector<double> dop853_d{-8.428938276109013,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.5667149535193777,
                                   -3.0689499459498917,
                                   2.38466765651207,
                                   2.117034582445028,
                                   -0.871391583777973,
                                   2.2404374302607883,
                                   0.6315787787694688,
                                   -0.08899033645133331,
                                   18.148505520854727,
                                   -9.194632392478356,
                                   -4.436036387594894,
                                   10.427508642579134,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   242.28349177525817,
                                   165.20045171727028,
                                   -374.5467547226902,
                                   -22.113666853125306,
                                   7.733432668472264,
                                   -30.674084731089398,
                                   -9.332130526430229,
                                   15.697238121770845,
                                   -31.139403219565178,
                                   -9.35292435884448,
                                   35.81684148639408,
                                   19.985053242002433,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   -387.0373087493518,
                                   -189.17813819516758,
                                   527.8081592054236,
                                   -11.57390253995963,
                                   6.8812326946963,
                                   -1.0006050966910838,
                                   0.7777137798053443,
                                   -2.778205752353508,
                                   -60.19669523126412,
                                   84.32040550667716,
                                   11.99229113618279,
                                   -25.69393346270375,
                                   0.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   -154.18974869023643,
                                   -231.5293791760455,
                                   357.6391179106141,
                                   93.40532418362432,
                                   -37.45832313645163,
                                   104.0996495089623,
                                   29.8402934266605,
                                   -43.53345659001114,
                                   96.32455395918828,
                                   -39.17726167561544,
                                   -149.72683625798564};

// sum b = 1.0000000000000004  rows of a sum to c: True

const ButcherTableau dop853{"dop853",
                            "Dormand-Prince 8(5,3), adaptive, with seventh-order dense output",
                            13,
                            8,
                            7,
                            true,
                            dop853_c,
                            dop853_a,
                            dop853_b,
                            dop853_e5,
                            DenseOutput::dop853,
                            dop853_e3};

const std::array<const ButcherTableau*, 6> all_methods{&euler, &midpoint, &rk4,
                                                       &bs32,  &dopri5,   &dop853};

// Coefficients of the dense output of Dormand-Prince 5(4) (Hairer's DOPRI5).
constexpr double d1 = -12715105075.0 / 11282082432.0;
constexpr double d3 = 87487479700.0 / 32700410799.0;
constexpr double d4 = -10690763975.0 / 1880347072.0;
constexpr double d5 = 701980252875.0 / 199316789632.0;
constexpr double d6 = -1453857185.0 / 822651844.0;
constexpr double d7 = 69997945.0 / 29380423.0;

} // namespace

const ButcherTableau* find_method(std::string_view name) noexcept {
    for (const ButcherTableau* m : all_methods) {
        if (m->name == name) {
            return m;
        }
    }
    return nullptr;
}

std::vector<std::string> method_names() {
    std::vector<std::string> out;
    for (const ButcherTableau* m : all_methods) {
        out.emplace_back(m->name);
    }
    return out;
}

RungeKuttaState RungeKutta::save() const {
    RungeKuttaState s;
    if (method_ == nullptr) {
        return s;
    }
    s.method = std::string(method_->name);
    s.settings = settings_;
    s.size = n_;
    s.t = t_;
    s.t_previous = t_prev_;
    s.h = h_;
    s.h_last = h_last_;
    s.has_k1 = has_k1_;
    s.has_dense = has_dense_;
    s.rejected_last = rejected_last_;
    s.dense_ready = dense_ready_;
    s.y = y_;
    s.y_previous = y_prev_;
    s.k = k_;
    s.k_last = k_last_;
    s.dense = dense_;
    s.atol = atol_;
    s.rtol = rtol_;
    s.evaluations = evaluations_;
    s.accepted = accepted_;
    s.rejected = rejected_;
    return s;
}

RungeKutta RungeKutta::restore(const RungeKuttaState& s) {
    if (s.method.empty()) {
        return {};
    }
    const ButcherTableau* method = find_method(s.method);
    if (method == nullptr) {
        throw std::invalid_argument("unknown integration method '" + s.method + "'");
    }
    RungeKutta r(*method, s.settings, s.size);
    auto fit = [](const std::vector<double>& from, std::vector<double>& to, const char* what) {
        if (from.size() != to.size()) {
            throw std::invalid_argument(std::string("the integrator's ") + what +
                                        " has the wrong size");
        }
        to = from;
    };
    fit(s.y, r.y_, "state");
    fit(s.y_previous, r.y_prev_, "previous state");
    fit(s.k, r.k_, "stages");
    fit(s.k_last, r.k_last_, "last stages");
    fit(s.dense, r.dense_, "dense output");
    if ((!s.atol.empty() && s.atol.size() != static_cast<std::size_t>(s.size)) ||
        s.atol.size() != s.rtol.size()) {
        throw std::invalid_argument("the integrator's tolerances have the wrong size");
    }
    r.atol_ = s.atol;
    r.rtol_ = s.rtol;
    r.t_ = s.t;
    r.t_prev_ = s.t_previous;
    r.h_ = s.h;
    r.h_last_ = s.h_last;
    r.has_k1_ = s.has_k1;
    r.has_dense_ = s.has_dense;
    r.rejected_last_ = s.rejected_last;
    r.dense_ready_ = s.dense_ready;
    r.evaluations_ = s.evaluations;
    r.accepted_ = s.accepted;
    r.rejected_ = s.rejected;
    return r;
}

RungeKutta::RungeKutta(const ButcherTableau& method, const IntegratorSettings& settings, int size)
    : method_(&method), settings_(settings), n_(size) {
    if (size < 0) {
        throw std::invalid_argument("the state size cannot be negative");
    }
    if (method.adaptive()) {
        if (!(settings.rtol >= 0.0) || !(settings.atol >= 0.0) ||
            (settings.rtol == 0.0 && settings.atol == 0.0)) {
            throw std::invalid_argument("the tolerances must be non-negative and not both zero");
        }
    } else if (!(settings.step > 0.0) || !std::isfinite(settings.step)) {
        throw std::invalid_argument("the fixed-step method '" + std::string(method.name) +
                                    "' needs a positive step size");
    }
    if (!(settings.max_step > 0.0)) {
        throw std::invalid_argument("the maximum step size must be positive");
    }
    const auto un = static_cast<std::size_t>(n_);
    y_.assign(un, 0.0);
    y_prev_.assign(un, 0.0);
    y_new_.assign(un, 0.0);
    y_tmp_.assign(un, 0.0);
    err_.assign(un, 0.0);
    k_.assign(un * static_cast<std::size_t>(method.stages), 0.0);
    const std::size_t dense_rows = method.dense == DenseOutput::dopri5   ? 5u
                                   : method.dense == DenseOutput::dop853 ? 7u
                                                                         : 4u;
    dense_.assign(un * dense_rows, 0.0);
    if (method.dense == DenseOutput::dop853) {
        k_last_.assign(un * 16u, 0.0);
    }
    if (!method.e_low.empty()) {
        err_low_.assign(un, 0.0);
    }
    atol_.assign(un, settings.atol);
    rtol_.assign(un, settings.rtol);
    h_ = settings.initial_step;
}

void RungeKutta::reset(double t, std::span<const double> y) {
    if (y.size() != y_.size()) {
        throw std::invalid_argument("the state has " + std::to_string(y_.size()) +
                                    " values, not " + std::to_string(y.size()));
    }
    t_ = t;
    t_prev_ = t;
    std::copy(y.begin(), y.end(), y_.begin());
    has_k1_ = false;
    has_dense_ = false;
    rejected_last_ = false;
}

void RungeKutta::set_tolerances(std::vector<double> atol, std::vector<double> rtol) {
    if (atol.size() != y_.size() || rtol.size() != y_.size()) {
        throw std::invalid_argument("one tolerance per state is needed");
    }
    atol_ = std::move(atol);
    rtol_ = std::move(rtol);
}

double RungeKutta::error_norm(const double* y_old, const double* y_new) const {
    if (n_ == 0) {
        return 0.0;
    }
    double sum = 0.0;
    for (int i = 0; i < n_; ++i) {
        const auto ui = static_cast<std::size_t>(i);
        const double scale =
            atol_[ui] + rtol_[ui] * std::max(std::abs(y_old[i]), std::abs(y_new[i]));
        const double r = err_[ui] / scale;
        sum += r * r;
    }
    return std::sqrt(sum / n_);
}

double RungeKutta::combined_error(const double* y_old, const double* y_new, double h) {
    // Hairer's DOP853: the fifth-order estimate, damped where the third-order one is small.
    double e5 = 0.0, e3 = 0.0;
    for (int i = 0; i < n_; ++i) {
        const auto ui = static_cast<std::size_t>(i);
        const double scale =
            atol_[ui] + rtol_[ui] * std::max(std::abs(y_old[i]), std::abs(y_new[i]));
        e5 += (err_[ui] / scale) * (err_[ui] / scale);
        e3 += (err_low_[ui] / scale) * (err_low_[ui] / scale);
    }
    (void)h;
    if (e5 == 0.0 && e3 == 0.0) {
        return 0.0;
    }
    return e5 / std::sqrt((e5 + 0.01 * e3) * static_cast<double>(std::max(n_, 1)));
}

double RungeKutta::initial_step(OdeSystem& system, double t_stop) {
    // Hairer's HINIT: a step whose explicit Euler error is about the tolerance.
    const double* f0 = stage(0);
    double norm_y = 0.0, norm_f = 0.0;
    for (int i = 0; i < n_; ++i) {
        const auto ui = static_cast<std::size_t>(i);
        const double sc = atol_[ui] + rtol_[ui] * std::abs(y_[ui]);
        norm_y += (y_[ui] / sc) * (y_[ui] / sc);
        norm_f += (f0[i] / sc) * (f0[i] / sc);
    }
    const double nn = n_ > 0 ? static_cast<double>(n_) : 1.0;
    norm_y = std::sqrt(norm_y / nn);
    norm_f = std::sqrt(norm_f / nn);
    const double span = t_stop - t_;
    double h0 = (norm_y < 1e-5 || norm_f < 1e-5) ? 1e-6 : 0.01 * norm_y / norm_f;
    h0 = std::min({h0, settings_.max_step, span});
    double* f1 = stage(1);
    for (int i = 0; i < n_; ++i) {
        y_tmp_[static_cast<std::size_t>(i)] = y_[static_cast<std::size_t>(i)] + h0 * f0[i];
    }
    call(system, n_, t_ + h0, y_tmp_.data(), f1);
    ++evaluations_;
    double norm_df = 0.0;
    for (int i = 0; i < n_; ++i) {
        const auto ui = static_cast<std::size_t>(i);
        const double sc = atol_[ui] + rtol_[ui] * std::abs(y_[ui]);
        norm_df += ((f1[i] - f0[i]) / sc) * ((f1[i] - f0[i]) / sc);
    }
    norm_df = std::sqrt(norm_df / nn) / h0;
    const double dmax = std::max(norm_f, norm_df);
    const double p = static_cast<double>(method_->order);
    const double h1 = dmax <= 1e-15 ? std::max(1e-6, h0 * 1e-3) : std::pow(0.01 / dmax, 1.0 / p);
    return std::min({100.0 * h0, h1, settings_.max_step});
}

StepStatus RungeKutta::step(OdeSystem& system, double t_stop) {
    const ButcherTableau& m = *method_;
    const int stages = m.stages;
    if (!has_k1_) {
        call(system, n_, t_, y_.data(), stage(0));
        ++evaluations_;
        has_k1_ = true;
    }
    for (int i = 0; i < n_; ++i) {
        if (!std::isfinite(stage(0)[i])) {
            return StepStatus::not_finite;
        }
    }
    const double remaining = t_stop - t_;
    if (!(remaining > 0.0)) {
        return StepStatus::ok; // already there
    }

    if (m.adaptive() && !(h_ > 0.0)) {
        h_ = initial_step(system, t_stop);
    }

    while (true) {
        const double proposal = m.adaptive() ? std::min(h_, settings_.max_step)
                                             : std::min(settings_.step, settings_.max_step);
        double h = proposal;
        bool lands = false;
        // Land exactly on the stop time, and avoid leaving a sliver of a step before it.
        if (h >= remaining * (1.0 - 1e-9)) {
            h = remaining;
            lands = true;
        }
        if (t_ + h == t_) {
            return StepStatus::step_too_small;
        }

        // Stages 2..s (stage 1 is the derivative at the current point).
        const double* y = y_.data();
        const int last_explicit = m.fsal ? stages - 1 : stages;
        for (int s = 1; s < last_explicit; ++s) {
            const double* a =
                m.a.data() + static_cast<std::size_t>(s) * static_cast<std::size_t>(stages);
            for (int i = 0; i < n_; ++i) {
                double sum = 0.0;
                for (int j = 0; j < s; ++j) {
                    sum += a[j] * stage(j)[i];
                }
                y_tmp_[static_cast<std::size_t>(i)] = y[i] + h * sum;
            }
            call(system, n_, t_ + m.c[static_cast<std::size_t>(s)] * h, y_tmp_.data(), stage(s));
            ++evaluations_;
        }
        // The new solution. For FSAL methods the last weight is zero and that stage has not
        // been evaluated yet, so it is left out of the sum.
        for (int i = 0; i < n_; ++i) {
            double sum = 0.0;
            for (int j = 0; j < last_explicit; ++j) {
                sum += m.b[static_cast<std::size_t>(j)] * stage(j)[i];
            }
            y_new_[static_cast<std::size_t>(i)] = y[i] + h * sum;
        }
        const double t_new = lands ? t_stop : t_ + h;
        if (m.fsal) {
            call(system, n_, t_new, y_new_.data(), stage(stages - 1));
            ++evaluations_;
        }

        double err = 0.0;
        if (m.adaptive()) {
            for (int i = 0; i < n_; ++i) {
                double sum = 0.0;
                for (int j = 0; j < stages; ++j) {
                    sum += m.e[static_cast<std::size_t>(j)] * stage(j)[i];
                }
                err_[static_cast<std::size_t>(i)] = h * sum;
            }
            if (m.e_low.empty()) {
                err = error_norm(y, y_new_.data());
            } else {
                for (int i = 0; i < n_; ++i) {
                    double sum = 0.0;
                    for (int j = 0; j < stages; ++j) {
                        sum += m.e_low[static_cast<std::size_t>(j)] * stage(j)[i];
                    }
                    err_low_[static_cast<std::size_t>(i)] = h * sum;
                }
                err = combined_error(y, y_new_.data(), h);
            }
        }

        if (!m.adaptive() || err <= 1.0) {
            // Accept.
            t_prev_ = t_;
            h_last_ = t_new - t_;
            std::swap(y_prev_, y_);
            std::swap(y_, y_new_);
            t_ = t_new;
            // Keep the derivative at the old point for the dense output, then move the
            // derivative at the new point into stage 1.
            if (m.dense == DenseOutput::hermite) {
                const auto un = static_cast<std::size_t>(n_);
                std::copy(stage(0), stage(0) + n_,
                          dense_.begin() + static_cast<std::ptrdiff_t>(2 * un));
            }
            if (m.dense == DenseOutput::dopri5) {
                prepare_dense(h_last_);
            }
            if (m.dense == DenseOutput::dop853) {
                // Keep the stages; the dense output is completed only if it is needed.
                std::copy(k_.begin(), k_.end(), k_last_.begin());
                dense_ready_ = false;
            }
            if (m.fsal) {
                std::copy(stage(stages - 1), stage(stages - 1) + n_, stage(0));
            } else {
                call(system, n_, t_, y_.data(), stage(0));
                ++evaluations_;
            }
            if (m.dense == DenseOutput::hermite) {
                prepare_dense(h_last_);
            }
            has_dense_ = true;
            ++accepted_;

            if (m.adaptive()) {
                const double q = static_cast<double>(std::min(m.order, m.error_order)) + 1.0;
                double factor = err > 0.0 ? safety * std::pow(err, -1.0 / q) : factor_max;
                factor = std::clamp(factor, factor_min, rejected_last_ ? 1.0 : factor_max);
                const double h_next = h * factor;
                // A step shortened to land on a stop time says little about the next one.
                h_ = (lands && h < proposal) ? std::max(proposal, h_next) : h_next;
            }
            rejected_last_ = false;
            return StepStatus::ok;
        }

        // Reject and retry with a smaller step.
        ++rejected_;
        rejected_last_ = true;
        const double q = static_cast<double>(std::min(m.order, m.error_order)) + 1.0;
        const double factor = std::isfinite(err)
                                  ? std::max(factor_min, safety * std::pow(err, -1.0 / q))
                                  : factor_min;
        h_ = h * factor;
    }
}

void RungeKutta::prepare_dense(double h) {
    const auto un = static_cast<std::size_t>(n_);
    double* r1 = dense_.data();
    double* r2 = r1 + un;
    double* r3 = r2 + un;
    double* r4 = r3 + un;
    if (method_->dense == DenseOutput::dopri5) {
        // Called before stage 7 is moved into stage 1, so stage(0) is still k1.
        double* r5 = r4 + un;
        const double* k1 = k_.data();
        const double* k3 = k1 + 2 * un;
        const double* k4 = k1 + 3 * un;
        const double* k5 = k1 + 4 * un;
        const double* k6 = k1 + 5 * un;
        const double* k7 = k1 + 6 * un;
        for (std::size_t i = 0; i < un; ++i) {
            const double ydiff = y_[i] - y_prev_[i];
            const double bspl = h * k1[i] - ydiff;
            r1[i] = y_prev_[i];
            r2[i] = ydiff;
            r3[i] = bspl;
            r4[i] = ydiff - h * k7[i] - bspl;
            r5[i] =
                h * (d1 * k1[i] + d3 * k3[i] + d4 * k4[i] + d5 * k5[i] + d6 * k6[i] + d7 * k7[i]);
        }
    } else {
        // Hermite: y0, y1, f0 (already stored in r3), f1 (the derivative at the new point).
        std::copy(y_prev_.begin(), y_prev_.end(), r1);
        std::copy(y_.begin(), y_.end(), r2);
        std::copy(k_.data(), k_.data() + n_, r4);
    }
}

void RungeKutta::prepare_interpolation(OdeSystem& system) {
    if (method_->dense != DenseOutput::dop853 || dense_ready_ || !has_dense_) {
        return;
    }
    const auto un = static_cast<std::size_t>(n_);
    const double h = h_last_;
    auto k = [&](std::size_t s) {
        return k_last_.data() + s * un;
    };
    // Stages 14 to 16, from all earlier ones (stage 13 is the derivative at the new point).
    for (std::size_t s = 13; s < 16; ++s) {
        const double* a = dop853_a_extra.data() + (s - 13) * 16;
        for (std::size_t i = 0; i < un; ++i) {
            double sum = 0.0;
            for (std::size_t j = 0; j < s; ++j) {
                sum += a[j] * k(j)[i];
            }
            y_tmp_[i] = y_prev_[i] + h * sum;
        }
        call(system, n_, t_prev_ + dop853_c_extra[s - 13] * h, y_tmp_.data(), k(s));
        ++evaluations_;
    }
    double* f = dense_.data();
    for (std::size_t i = 0; i < un; ++i) {
        const double dy = y_[i] - y_prev_[i];
        const double f_old = k(0)[i];
        const double f_new = k(12)[i];
        f[i] = dy;
        f[un + i] = h * f_old - dy;
        f[2 * un + i] = 2.0 * dy - h * (f_new + f_old);
        for (std::size_t r = 0; r < 4; ++r) {
            double sum = 0.0;
            for (std::size_t j = 0; j < 16; ++j) {
                sum += dop853_d[r * 16 + j] * k(j)[i];
            }
            f[(3 + r) * un + i] = h * sum;
        }
    }
    dense_ready_ = true;
}

namespace {

/// The dense output of a step from t0 of length h at t: y0 is the state at t0, `dense` the
/// coefficients of the method's continuous extension.
void interpolate_step(DenseOutput kind, double t0, double h, const double* y0,
                      const double* dense, std::size_t un, double t, double* out) noexcept {
    if (kind == DenseOutput::dop853) {
        const double x = (t - t0) / h;
        const double x1 = 1.0 - x;
        for (std::size_t i = 0; i < un; ++i) {
            const double* c = dense + i;
            const double inner =
                c[2 * un] + x1 * (c[3 * un] + x * (c[4 * un] + x1 * (c[5 * un] + x * c[6 * un])));
            out[i] = y0[i] + x * (c[0] + x1 * (c[un] + x * inner));
        }
        return;
    }
    const double s = (t - t0) / h;
    const double* r1 = dense;
    const double* r2 = r1 + un;
    const double* r3 = r2 + un;
    const double* r4 = r3 + un;
    if (kind == DenseOutput::dopri5) {
        const double* r5 = r4 + un;
        const double s1 = 1.0 - s;
        for (std::size_t i = 0; i < un; ++i) {
            out[i] = r1[i] + s * (r2[i] + s1 * (r3[i] + s * (r4[i] + s1 * r5[i])));
        }
    } else {
        const double s2 = s * s, s3 = s2 * s;
        const double h00 = 2 * s3 - 3 * s2 + 1;
        const double h10 = s3 - 2 * s2 + s;
        const double h01 = -2 * s3 + 3 * s2;
        const double h11 = s3 - s2;
        for (std::size_t i = 0; i < un; ++i) {
            out[i] = h00 * r1[i] + h10 * h * r3[i] + h01 * r2[i] + h11 * h * r4[i];
        }
    }
}

} // namespace

void DenseStep::interpolate(double t, std::span<double> y) const noexcept {
    const double h = t1 - t0;
    if (h <= 0.0 || coefficients.empty()) {
        std::copy(y0.begin(), y0.end(), y.begin());
        return;
    }
    interpolate_step(kind, t0, h, y0.data(), coefficients.data(), y0.size(), t, y.data());
}

DenseStep RungeKutta::dense_step(OdeSystem& system) {
    prepare_interpolation(system);
    DenseStep d;
    d.kind = method_->dense;
    d.t0 = t_prev_;
    d.t1 = t_;
    d.y0 = y_prev_;
    if (has_dense_) {
        d.coefficients = dense_;
    }
    return d;
}

void RungeKutta::interpolate(double t, std::span<double> y_out) const {
    const auto un = static_cast<std::size_t>(n_);
    if (y_out.size() != un) {
        throw std::invalid_argument("interpolate: the state has " + std::to_string(un) +
                                    " values, not " + std::to_string(y_out.size()));
    }
    double* out = y_out.data();
    const double h = t_ - t_prev_;
    if (!has_dense_ || h <= 0.0) {
        std::copy(y_.begin(), y_.end(), out);
        return;
    }
    if (method_->dense == DenseOutput::dop853 && !dense_ready_) {
        throw std::logic_error("prepare_interpolation() must be called before interpolate()");
    }
    interpolate_step(method_->dense, t_prev_, h, y_prev_.data(), dense_.data(), un, t, out);
}

} // namespace flukt
