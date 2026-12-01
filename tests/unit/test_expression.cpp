#include <flukt/core/error.hpp>
#include <flukt/core/expression.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <numbers>
#include <vector>

using namespace flukt;

namespace {

struct Fixture {
    VariableTable vars;
    std::vector<double> values;
    Fixture() {
        vars.add("time", Shape::scalar, Origin::stored);
        vars.add("phase.time", Shape::scalar, Origin::stored);
        vars.add("a", Shape::scalar, Origin::defined);
        vars.add("b", Shape::scalar, Origin::defined);
        vars.add("state.velocity", Shape::vec3, Origin::stored);
        values.assign(static_cast<std::size_t>(vars.value_count()), 0.0);
        set("time", 10.0);
        set("phase.time", 2.0);
        set("a", 3.0);
        set("b", -0.5);
        set("state.velocity.x", 1.0);
        set("state.velocity.y", 2.0);
        set("state.velocity.z", -4.0);
    }
    void set(const std::string& name, double v) {
        values[static_cast<std::size_t>(vars.resolve(name, "").offset)] = v;
    }
    double eval(const std::string& text) {
        return Expression::compile(text, vars, "test").evaluate(values);
    }
};

} // namespace

TEST_CASE("arithmetic, precedence and associativity") {
    Fixture f;
    CHECK(f.eval("1 + 2 * 3") == 7.0);
    CHECK(f.eval("(1 + 2) * 3") == 9.0);
    CHECK(f.eval("2 ^ 3 ^ 2") == 512.0);
    CHECK(f.eval("-2 ^ 2") == -4.0);
    CHECK(f.eval("2 ^ -1") == 0.5);
    CHECK(f.eval("10 - 4 - 3") == 3.0);
    CHECK(f.eval("12 / 4 / 3") == 1.0);
    CHECK(f.eval("1.5e2 + .5 + 2.") == 152.5);
    CHECK(f.eval("a * b + state.velocity.z") == doctest::Approx(-5.5));
    CHECK(f.eval("--a") == 3.0);
    CHECK(f.eval("+a") == 3.0);
}

TEST_CASE("functions and constants") {
    Fixture f;
    CHECK(f.eval("sin(pi / 2)") == doctest::Approx(1.0));
    CHECK(f.eval("atan2(1, 1)") == doctest::Approx(std::numbers::pi / 4));
    CHECK(f.eval("min(a, b)") == -0.5);
    CHECK(f.eval("max(a, b)") == 3.0);
    CHECK(f.eval("clamp(a, 0, 1)") == 1.0);
    CHECK(f.eval("clamp(b, 0, 1)") == 0.0);
    CHECK(f.eval("hypot(3, 4)") == 5.0);
    CHECK(f.eval("sqrt(16) + abs(b) + sign(b) + floor(2.7) + ceil(2.1)") ==
          doctest::Approx(4 + 0.5 - 1 + 2 + 3));
    CHECK(f.eval("mod(7, 3)") == 1.0);
    CHECK(f.eval("exp(log(2))") == doctest::Approx(2.0));
    CHECK(f.eval("log10(1000)") == doctest::Approx(3.0));
    CHECK(std::isinf(f.eval("inf")));
}

TEST_CASE("comparisons, logic and if") {
    Fixture f;
    CHECK(f.eval("a > b") == 1.0);
    CHECK(f.eval("a <= b") == 0.0);
    CHECK(f.eval("a == 3") == 1.0);
    CHECK(f.eval("a != 3") == 0.0);
    CHECK(f.eval("a > 0 && b > 0") == 0.0);
    CHECK(f.eval("a > 0 || b > 0") == 1.0);
    CHECK(f.eval("a > 0 and not (b > 0)") == 1.0);
    CHECK(f.eval("!true") == 0.0);
    CHECK(f.eval("if(a > 2, 10, 20)") == 10.0);
    CHECK(f.eval("if(b > 2, 10, 20)") == 20.0);
    // The branch not taken may be undefined.
    CHECK(f.eval("if(b < 0, 1, sqrt(b))") == 1.0);
}

TEST_CASE("constant parts are folded at setup") {
    Fixture f;
    const Expression e = Expression::compile("2 * pi * 3 + sin(0)", f.vars, "t");
    CHECK(e.is_constant());
    CHECK(e.constant_value() == doctest::Approx(6 * std::numbers::pi));
    CHECK(Expression::compile("a * (2 + 3)", f.vars, "t").reads().size() == 1);
    CHECK_FALSE(Expression::compile("a * (2 + 3)", f.vars, "t").is_constant());
    CHECK(Expression().evaluate({}) == 0.0);
    CHECK(Expression::constant(4.5).evaluate({}) == 4.5);
}

TEST_CASE("each variable is listed once in reads") {
    Fixture f;
    const Expression e =
        Expression::compile("a + a * b + state.velocity.x + state.velocity.y", f.vars, "t");
    CHECK(e.reads().size() == 4);
}

TEST_CASE("mistakes are reported with position and suggestion") {
    Fixture f;
    auto fails_with = [&](const std::string& text, const std::string& part) {
        CHECK_THROWS_WITH((void)Expression::compile(text, f.vars, "setup.variables.x"),
                          doctest::Contains(part.c_str()));
    };
    fails_with("a +", "ends too early");
    fails_with("(a + b", "expected ')'");
    fails_with("a + c", "unknown variable 'c'");
    fails_with("aa + 1", "Did you mean 'a'?");
    fails_with("sinn(a)", "Did you mean 'sin'?");
    fails_with("min(a)", "takes 2 arguments, not 1");
    fails_with("if(a, b)", "takes 3 arguments");
    fails_with("state.velocity * 2", "use one of its components, such as state.velocity.x");
    fails_with("a = 2", "'=' is not an operator");
    fails_with("a < b < 1", "cannot be chained");
    fails_with("2a", "add an operator");
    fails_with("sin + 1", "is a function");
    fails_with("a $ b", "unexpected character '$'");
    fails_with("a b", "unexpected 'b'");
    fails_with("a + c", "setup.variables.x:");
    fails_with("a + c", "at character 5");
}

TEST_CASE("conditions: comparisons become sign functions") {
    Fixture f;
    const Condition c1 = Condition::compile("a >= 2", f.vars, "t");
    CHECK(c1.is_comparison());
    CHECK_FALSE(c1.strict());
    CHECK(c1.value(f.values) == 1.0);
    CHECK(c1.is_true(f.values));

    const Condition c2 = Condition::compile("a < 2", f.vars, "t");
    CHECK(c2.strict());
    CHECK(c2.value(f.values) == -1.0); // 2 - a
    CHECK_FALSE(c2.is_true(f.values));

    const Condition c3 = Condition::compile("a > 0 && b > 0", f.vars, "t");
    CHECK_FALSE(c3.is_comparison());
    CHECK(c3.value(f.values) == -1.0);
    CHECK_FALSE(c3.is_true(f.values));
    CHECK(Condition::compile("a > 0 || b > 0", f.vars, "t").value(f.values) == 1.0);

    CHECK_THROWS_WITH((void)Condition::compile("a == 2", f.vars, "t"), doctest::Contains("use <= or >="));
}

TEST_CASE("conditions recognise rising thresholds for exact stop times") {
    Fixture f;
    const int phase_time = f.vars.find("phase.time");
    const auto t1 = Condition::compile("phase.time >= 6", f.vars, "t").rising_threshold();
    REQUIRE(t1.has_value());
    CHECK(t1->variable == phase_time);
    CHECK(t1->value == 6.0);
    const auto t2 = Condition::compile("2 * 20 < time", f.vars, "t").rising_threshold();
    REQUIRE(t2.has_value());
    CHECK(t2->value == 40.0);
    CHECK_FALSE(Condition::compile("time <= 40", f.vars, "t").rising_threshold().has_value());
    CHECK_FALSE(Condition::compile("time >= a", f.vars, "t").rising_threshold().has_value());
    CHECK_FALSE(Condition::compile("2 * time >= 4", f.vars, "t").rising_threshold().has_value());
}

TEST_CASE("the rate of an expression follows the rules of differentiation") {
    // Every function and operator, against a central difference along a path in which a and b
    // change at rates 0.7 and -1.3.
    Fixture f;
    f.set("a", 0.4);
    f.set("b", 0.9);
    const char* texts[] = {
        "a + b",        "a - 2 * b",     "a * b",          "a / b",          "a ^ 3",
        "b ^ a",        "-a",            "sin(a)",         "cos(a * b)",     "tan(a)",
        "asin(a)",      "acos(a)",       "atan(a / b)",    "sinh(a)",        "cosh(b)",
        "tanh(a)",      "exp(a)",        "log(b)",         "log10(b)",       "sqrt(b)",
        "abs(a - b)",   "atan2(a, b)",   "min(a, b)",      "max(a, b)",      "hypot(a, b)",
        "pow(b, a)",    "mod(3 * a, b)", "clamp(a, 0, b)", "clamp(2, a, b)", "if(a < b, a * a, b)",
        "a * a * a - b", "(a > b) + a",  "floor(a) + a"};
    const double da = 0.7, db = -1.3, h = 1e-6;
    for (const char* text : texts) {
        CAPTURE(text);
        const Expression e = Expression::compile(text, f.vars, "test");
        std::vector<double> load_rates;
        const int a = f.vars.resolve("a", "").offset;
        for (int slot : e.load_slots()) {
            load_rates.push_back(slot == a ? da : db);
        }
        const double rate = e.rate(f.values, load_rates);
        auto at = [&](double t) {
            Fixture g;
            g.set("a", 0.4 + da * t);
            g.set("b", 0.9 + db * t);
            return e.evaluate(g.values);
        };
        CHECK(rate == doctest::Approx((at(h) - at(-h)) / (2 * h)).epsilon(1e-7));
    }
}
