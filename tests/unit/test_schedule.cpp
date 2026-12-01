// A toy model of chained blocks: the milestone 1 check that blocks are chosen and ordered by
// their dependencies, whatever order they are created in.

#include <flukt/core/block.hpp>
#include <flukt/core/definition.hpp>
#include <flukt/core/error.hpp>
#include <flukt/core/schedule.hpp>

#include <doctest/doctest.h>

#include <memory>
#include <vector>

using namespace flukt;

namespace {

struct Toy {
    VariableTable vars;
    std::vector<std::unique_ptr<Block>> blocks;
    std::vector<double> constants_at; // slot -> NaN or constant

    std::unique_ptr<Block> compile(const std::string& name, const json& def) {
        const ScalarDefinition d = parse_scalar_definition(def, name, {});
        CompiledDefinition c =
            compile_definition(d, vars.resolve(name, ""), vars, "the definition of " + name);
        REQUIRE(c.block);
        return std::move(c.block);
    }

    ScheduleInputs inputs(std::vector<std::string> derivative, std::vector<std::string> output) {
        ScheduleInputs in;
        for (const auto& b : blocks) {
            in.blocks.push_back(b.get());
        }
        for (const auto& n : derivative) {
            in.derivative_needs.push_back(vars.resolve(n, ""));
        }
        for (const auto& n : output) {
            in.output_needs.push_back(vars.resolve(n, ""));
        }
        const int x = vars.find("x");
        in.is_provided = [this, x](int slot) {
            return slot == vars[x].offset;
        };
        return in;
    }
};

} // namespace

TEST_CASE("a chain of blocks is ordered by dependency and evaluates correctly") {
    Toy toy;
    toy.vars.add("x", Shape::scalar, Origin::stored);
    toy.vars.add("a", Shape::scalar, Origin::defined);
    toy.vars.add("b", Shape::scalar, Origin::defined);
    toy.vars.add("c", Shape::scalar, Origin::defined);
    toy.vars.add("d", Shape::scalar, Origin::defined);
    toy.vars.add("unused", Shape::scalar, Origin::defined);
    toy.vars.add("report", Shape::scalar, Origin::defined);

    // Created in reverse order of dependency on purpose.
    toy.blocks.push_back(toy.compile("d", "b + c"));
    toy.blocks.push_back(toy.compile("unused", "d * 100"));
    toy.blocks.push_back(
        toy.compile("c", json::parse(R"({"table": {"axes": [[0, 10]], "values": [0, 100]},
                                                          "inputs": ["b"]})")));
    toy.blocks.push_back(toy.compile("report", "d + 1"));
    toy.blocks.push_back(toy.compile("b", "2 * a"));
    toy.blocks.push_back(toy.compile("a", "x + 1"));

    const Schedule s = make_schedule(toy.inputs({"d"}, {"report"}), toy.vars);
    REQUIRE(s.derivative.size() == 4);
    CHECK(s.derivative == std::vector<int>{5, 4, 2, 0}); // a, b, c, d
    CHECK(s.output == std::vector<int>{3});              // report; "unused" is left out

    // Evaluate: x = 1 -> a = 2 -> b = 4 -> c = 40 -> d = 44 -> report = 45.
    std::vector<double> values(static_cast<std::size_t>(toy.vars.value_count()), 0.0);
    values[0] = 1.0;
    int cache_size = 0;
    for (auto& b : toy.blocks) {
        b->set_cache_offset(cache_size);
        cache_size += b->cache_size();
    }
    std::vector<int> cache(static_cast<std::size_t>(cache_size), 0);
    Diagnostics diag;
    EvalContext ctx{values, cache, &diag};
    for (int i : s.derivative) {
        toy.blocks[static_cast<std::size_t>(i)]->evaluate(ctx);
    }
    for (int i : s.output) {
        toy.blocks[static_cast<std::size_t>(i)]->evaluate(ctx);
    }
    auto get = [&](const char* n) {
        return values[static_cast<std::size_t>(toy.vars.resolve(n, "").offset)];
    };
    CHECK(get("d") == doctest::Approx(44.0));
    CHECK(get("report") == doctest::Approx(45.0));
    CHECK(get("unused") == 0.0);
    CHECK(diag.outside == nullptr);

    // Push b outside the table: the diagnostics name the table and the input.
    values[0] = 9.0; // b = 20
    for (int i : s.derivative) {
        toy.blocks[static_cast<std::size_t>(i)]->evaluate(ctx);
    }
    REQUIRE(diag.outside != nullptr);
    CHECK(diag.outside->explain_outside(values, toy.vars)
              .find("input b = 20 is outside [0, 10]") != std::string::npos);
}

TEST_CASE("circular dependencies are reported with the chain") {
    Toy toy;
    toy.vars.add("x", Shape::scalar, Origin::stored);
    toy.vars.add("a", Shape::scalar, Origin::defined);
    toy.vars.add("b", Shape::scalar, Origin::defined);
    toy.blocks.push_back(toy.compile("a", "b + 1"));
    toy.blocks.push_back(toy.compile("b", "a * 2"));
    CHECK_THROWS_WITH((void)make_schedule(toy.inputs({"a"}, {}), toy.vars),
                      doctest::Contains("circular dependency"));
}

TEST_CASE("two blocks writing one variable are rejected") {
    Toy toy;
    toy.vars.add("x", Shape::scalar, Origin::stored);
    toy.vars.add("a", Shape::scalar, Origin::defined);
    toy.blocks.push_back(toy.compile("a", "x + 1"));
    toy.blocks.push_back(toy.compile("a", "x + 2"));
    CHECK_THROWS_WITH((void)make_schedule(toy.inputs({"a"}, {}), toy.vars),
                      doctest::Contains("computed by both"));
}

TEST_CASE("a needed variable that nothing provides is reported") {
    Toy toy;
    toy.vars.add("x", Shape::scalar, Origin::stored);
    toy.vars.add("a", Shape::scalar, Origin::defined);
    toy.vars.add("drag.cd", Shape::scalar, Origin::defined);
    toy.blocks.push_back(toy.compile("a", "drag.cd * x"));
    ScheduleInputs in = toy.inputs({"a"}, {});
    in.on_missing = [&](int slot, const std::string& by) {
        throw ConfigError("phases[1]",
                          toy.vars.name_of_slot(slot) + " is needed by " + by + " but not defined");
    };
    CHECK_THROWS_WITH(
        (void)make_schedule(in, toy.vars),
        doctest::Contains("phases[1]: drag.cd is needed by the definition of a but not defined"));
}

TEST_CASE("blocks that lead back to a torn variable form a loop, which is solved") {
    // force = 10 - 0.5 acc and acc = force / 2: acc = 4. Torn at acc, the circle is a loop.
    Toy toy;
    toy.vars.add("x", Shape::scalar, Origin::stored);
    toy.vars.add("force", Shape::scalar, Origin::defined);
    toy.vars.add("acc", Shape::scalar, Origin::defined);
    toy.vars.add("after", Shape::scalar, Origin::defined);
    toy.blocks.push_back(toy.compile("after", "acc + x"));
    toy.blocks.push_back(toy.compile("acc", "force / 2"));
    toy.blocks.push_back(toy.compile("force", "10 - 0.5 * acc"));
    ScheduleInputs in = toy.inputs({"after"}, {});
    CHECK_THROWS_WITH((void)make_schedule(in, toy.vars), doctest::Contains("circular dependency"));
    in.torn.push_back(toy.vars.resolve("acc", ""));
    const Schedule s = make_schedule(in, toy.vars);
    REQUIRE(s.loops.size() == 1);
    CHECK(s.loops[0].blocks == std::vector<int>{2, 1}); // force, then acc
    CHECK(s.loops[0].unknowns == std::vector<int>{toy.vars.resolve("acc", "").offset});
    CHECK(s.derivative == std::vector<int>{2, 1, 0});
    const std::unique_ptr<Block> loop =
        make_loop_block({toy.blocks[2].get(), toy.blocks[1].get()}, s.loops[0].unknowns, toy.vars);
    std::vector<double> values(static_cast<std::size_t>(toy.vars.value_count()), 0.0);
    EvalContext ctx{values, {}, nullptr};
    loop->evaluate(ctx);
    CHECK(values[static_cast<std::size_t>(toy.vars.resolve("acc", "").offset)] ==
          doctest::Approx(4.0).epsilon(1e-15));
    CHECK(values[static_cast<std::size_t>(toy.vars.resolve("force", "").offset)] ==
          doctest::Approx(8.0).epsilon(1e-15));
}
