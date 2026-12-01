// Simple expressions are evaluated by dedicated blocks; they must give exactly what the
// general stack machine gives.

#include <flukt/core/definition.hpp>
#include <flukt/core/expression.hpp>

#include <doctest/doctest.h>

#include <vector>

using namespace flukt;
using Kind = Expression::Pattern::Kind;

TEST_CASE("simple expressions are recognised and evaluated exactly like the general form") {
    VariableTable vars;
    vars.add("x", Shape::scalar, Origin::stored);
    vars.add("y", Shape::scalar, Origin::stored);
    vars.add("out", Shape::scalar, Origin::defined);
    std::vector<double> values(static_cast<std::size_t>(vars.value_count()), 0.0);
    values[0] = 0.1 + 0.2; // not exactly representable, to catch any change in rounding
    values[1] = -7.3e-5;
    const VarRef out = vars.resolve("out", "");

    const struct {
        const char* text;
        Kind kind;
    } cases[] = {
        {"x", Kind::copy},           {"-x", Kind::negate},     {"3.7 * x", Kind::scale},
        {"x * 3.7", Kind::scale},    {"x * y", Kind::product}, {"x + y", Kind::sum},
        {"x - y", Kind::difference}, {"x / 3", Kind::general}, {"x * y + 1", Kind::general},
    };
    for (const auto& c : cases) {
        CAPTURE(c.text);
        const Expression e = Expression::compile(c.text, vars, "t");
        CHECK(e.pattern().kind == c.kind);
        ScalarDefinition d;
        d.kind = ScalarDefinition::Kind::expression;
        d.expression = c.text;
        CompiledDefinition compiled = compile_definition(d, out, vars, "test");
        REQUIRE(compiled.block);
        EvalContext ctx{values, {}, nullptr};
        compiled.block->evaluate(ctx);
        CHECK(values[static_cast<std::size_t>(out.offset)] == e.evaluate(values));
        CHECK(compiled.block->reads().size() == e.reads().size());
    }
}
