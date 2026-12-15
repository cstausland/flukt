#include <flukt/core/variables.hpp>
#include <flukt/io/tables.hpp>
#include <flukt/sim/group.hpp>
#include <flukt/sim/model.hpp>
#include <flukt/sim/simulation.hpp>
#include <flukt/sim/summary.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <string_view>

namespace flukt {

namespace {

/// A number for JSON, which has no NaN or infinity: those are null.
json number(double v) {
    return std::isfinite(v) ? json(v) : json();
}

std::string short_number(double v) {
    char text[64];
    std::snprintf(text, sizeof text, "%.6g", v);
    return text;
}

std::string_view status_name(const RunStatus& s) {
    return s.finished() ? "finished" : s.failed() ? "failed" : "running";
}

json events_json(const std::vector<LogEntry>& log) {
    json out = json::array();
    for (const LogEntry& e : log) {
        out.push_back({{"time", number(e.time)}, {"phase", e.phase}, {"text", e.text}});
    }
    return out;
}

/// Built-in variables that hold one value for a whole run by their nature, so that never
/// changing says nothing.
bool constant_by_nature(std::string_view name) {
    return name.starts_with("phase.") || name.starts_with("random.") ||
           name.starts_with("launch.");
}

/// The columns of a recording that never changed although the recording went on, among those
/// that should change in a flight: integrated values, and values the simulation computes,
/// unless they stay at zero (a force that never acts, such as a tail skid's that never touches
/// the ground). Values the configuration defines or assigns, such as a trimmed control, are
/// left out. Each as "name (always 25 kg)".
std::vector<std::string> unchanged_columns(const Recording& r, const VariableTable& vars,
                                           const std::function<bool(int)>& integrated) {
    std::vector<std::string> found;
    if (r.rows() < 3) {
        return found;
    }
    const auto time_column = std::find(r.columns.begin(), r.columns.end(), "time");
    if (time_column != r.columns.end()) {
        const auto& t = r.data[static_cast<std::size_t>(time_column - r.columns.begin())];
        if (!(t.back() != t.front())) {
            return found; // the recording did not go on
        }
    }
    for (std::size_t c = 0; c < r.columns.size(); ++c) {
        const std::string& name = r.columns[c];
        const auto ref = vars.try_resolve(name);
        if (!ref || constant_by_nature(name)) {
            continue;
        }
        const VariableInfo& info = vars[ref->variable];
        if (info.shape != Shape::scalar || info.origin == Origin::defined) {
            continue;
        }
        const std::vector<double>& column = r.data[c];
        const double first = column.front();
        if (std::isnan(first) ||
            !std::all_of(column.begin(), column.end(), [&](double v) { return v == first; })) {
            continue;
        }
        const bool state = integrated(ref->variable);
        if ((info.origin == Origin::stored && !state) ||
            (info.origin == Origin::computed && first == 0.0)) {
            continue;
        }
        const std::string unit = c < r.units.size() ? r.units[c] : std::string();
        found.push_back(name + " (always " + short_number(first) + (unit.empty() ? "" : " ") +
                        unit + ")");
    }
    return found;
}

std::string joined(const std::vector<std::string>& items) {
    std::string out;
    for (std::size_t i = 0; i < items.size(); ++i) {
        out += (i == 0 ? "" : i + 1 == items.size() ? " and " : ", ") + items[i];
    }
    return out;
}

void add(std::vector<Warning>& warnings, Warning w) {
    if (std::find(warnings.begin(), warnings.end(), w) == warnings.end()) {
        warnings.push_back(std::move(w));
    }
}

/// The warning about recorded values that never changed, if there are any.
void warn_unchanged(std::vector<Warning>& warnings, const std::vector<std::string>& recorders,
                    const std::function<const Recording&(const std::string&)>& recording,
                    const VariableTable& vars, const std::function<bool(int)>& integrated) {
    for (const std::string& name : recorders) {
        const std::vector<std::string> columns =
            unchanged_columns(recording(name), vars, integrated);
        if (columns.empty()) {
            continue;
        }
        add(warnings,
            {"unchanged_values", "record." + name,
             std::string(columns.size() == 1 ? "This recorded value" : "These recorded values") +
                 " never changed during the flight: " + joined(columns) +
                 ". If " + (columns.size() == 1 ? "it" : "they") +
                 " should have, check what computes " + (columns.size() == 1 ? "it" : "them") +
                 ": a model that is switched off, a table whose input stays outside its range "
                 "(\"clamp\" holds the last value), a thrust or a control that never acts."});
    }
}

} // namespace

json to_json(const Warning& warning) {
    return {{"code", warning.code}, {"where", warning.where}, {"message", warning.message}};
}

json to_json(const std::vector<Warning>& warnings) {
    json out = json::array();
    for (const Warning& w : warnings) {
        out.push_back(to_json(w));
    }
    return out;
}

std::vector<Warning> run_warnings(const Simulation& sim) {
    const Model& m = sim.model();
    std::vector<Warning> out = m.warnings;
    if (m.recorders.empty()) {
        add(out, {"nothing_recorded", "",
                  "Nothing is recorded: add a recorder under \"record\" to keep values of the "
                  "flight, such as {\"flight\": {\"variables\": [\"time\", \"geo.altitude\"], "
                  "\"every\": 1, \"file\": \"flight.json\"}}."});
    }
    if (sim.status().running()) {
        return out;
    }
    const std::vector<LogEntry>& log = sim.events();
    const double start = log.empty() ? 0.0 : log.front().time;
    if (sim.status().finished() &&
        std::abs(sim.time() - start) <= 1e-9 * std::max(1.0, std::abs(start))) {
        add(out, {"ended_at_start", "",
                  "The run ended as it began, at " + short_number(start) + " s: " +
                      sim.status().message +
                      " already held at the start. Check the initial state (the position, and "
                      "a speed if the vehicle should move) and the condition itself."});
    }
    warn_unchanged(
        out, sim.recorder_names(),
        [&](const std::string& name) -> const Recording& { return sim.results(name); }, m.vars,
        [&](int variable) {
            return std::any_of(m.states.begin(), m.states.end(),
                               [&](const StateEntry& e) { return e.variable == variable; });
        });
    const auto outside = std::count_if(log.begin(), log.end(), [](const LogEntry& e) {
        return e.text.starts_with("outside the vehicle's envelope") ||
               e.text.starts_with("end: outside the vehicle's envelope");
    });
    if (outside > 0) {
        add(out, {"outside_envelope", "",
                  "The flight left the vehicle's envelope " + std::to_string(outside) +
                      (outside == 1 ? " time" : " times") +
                      ", where its data may not hold (see the events)."});
    }
    return out;
}

json recording_summary(const Recording& r) {
    const auto time_at = std::find(r.columns.begin(), r.columns.end(), "time");
    const std::vector<double>* times =
        time_at == r.columns.end() ? nullptr
                                   : &r.data[static_cast<std::size_t>(time_at - r.columns.begin())];
    json columns = json::object();
    for (std::size_t c = 0; c < r.columns.size(); ++c) {
        const std::vector<double>& v = r.data[c];
        std::size_t nans = 0;
        std::size_t lo = v.size(), hi = v.size();
        for (std::size_t i = 0; i < v.size(); ++i) {
            if (std::isnan(v[i])) {
                ++nans;
                continue;
            }
            if (lo == v.size() || v[i] < v[lo]) {
                lo = i;
            }
            if (hi == v.size() || v[i] > v[hi]) {
                hi = i;
            }
        }
        json column = {{"unit", c < r.units.size() ? r.units[c] : std::string()},
                       {"first", v.empty() ? json() : number(v.front())},
                       {"last", v.empty() ? json() : number(v.back())},
                       {"min", lo == v.size() ? json() : number(v[lo])},
                       {"max", hi == v.size() ? json() : number(v[hi])}};
        if (times != nullptr) {
            column["min_time"] = lo == v.size() ? json() : number((*times)[lo]);
            column["max_time"] = hi == v.size() ? json() : number((*times)[hi]);
        }
        column["nan_count"] = nans;
        columns[r.columns[c]] = std::move(column);
    }
    return {{"rows", r.rows()}, {"names", r.columns}, {"columns", std::move(columns)}};
}

json run_summary(const Simulation& sim) {
    const Model& m = sim.model();
    const std::vector<LogEntry>& log = sim.events();
    const RunStatistics stats = sim.statistics();
    json end_values = json::object();
    for (const char* name : {"geo.altitude", "geo.speed", "vehicle.mass"}) {
        const auto ref = m.vars.try_resolve(name);
        if (ref && m.vars[ref->variable].shape == Shape::scalar) {
            end_values[name] = {{"value", number(sim.get(*ref))},
                                {"unit", m.vars[ref->variable].unit}};
        }
    }
    json recorders = json::object();
    for (const std::string& name : sim.recorder_names()) {
        recorders[name] = recording_summary(sim.results(name));
    }
    return {{"status", status_name(sim.status())},
            {"message", sim.status().message},
            {"start_time", log.empty() ? json(0.0) : number(log.front().time)},
            {"time", number(sim.time())},
            {"phase", sim.phase()},
            {"events", events_json(log)},
            {"statistics",
             {{"steps", stats.steps},
              {"rejected_steps", stats.rejected_steps},
              {"evaluations", stats.evaluations}}},
            {"end_values", std::move(end_values)},
            {"recorders", std::move(recorders)},
            {"warnings", to_json(run_warnings(sim))}};
}

json group_summary(const Group& group) {
    const bool group_records = !group.recorder_names().empty();
    std::vector<Warning> warnings;
    json members = json::object();
    for (const std::string& name : group.member_names()) {
        const Simulation& member = group.member(name);
        json s = run_summary(member);
        json kept = json::array();
        for (const json& w : s.at("warnings")) {
            if (group_records && w.at("code") == "nothing_recorded") {
                continue;
            }
            kept.push_back(w);
            const std::string where = w.at("where").get<std::string>();
            add(warnings, {w.at("code").get<std::string>(),
                           "member '" + name + "'" + (where.empty() ? "" : ": " + where),
                           w.at("message").get<std::string>()});
        }
        s["warnings"] = std::move(kept);
        members[name] = std::move(s);
    }
    json recorders = json::object();
    for (const std::string& name : group.recorder_names()) {
        recorders[name] = recording_summary(group.results(name));
    }
    if (!group.status().running()) {
        warn_unchanged(
            warnings, group.recorder_names(),
            [&](const std::string& name) -> const Recording& { return group.results(name); },
            group.variables(), [](int) { return false; });
    }
    return {{"status", status_name(group.status())},
            {"message", group.status().message},
            {"time", number(group.time())},
            {"events", events_json(group.events())},
            {"members", std::move(members)},
            {"recorders", std::move(recorders)},
            {"warnings", to_json(warnings)}};
}

json table_summary(const ResultTable& table) {
    json out = json::object();
    for (const ResultColumn& c : table.columns) {
        if (c.kind != ResultColumn::Kind::number || c.name == "random.seed") {
            continue; // a run's seed names its random numbers; it is not a quantity
        }
        std::vector<double> v;
        for (double x : c.numbers) {
            if (!std::isnan(x)) {
                v.push_back(x);
            }
        }
        std::sort(v.begin(), v.end());
        const std::size_t n = v.size();
        auto percentile = [&](double p) -> json {
            if (n == 0) {
                return json();
            }
            const double at = p * static_cast<double>(n - 1);
            const auto i = static_cast<std::size_t>(std::floor(at));
            const double f = at - static_cast<double>(i);
            return number(i + 1 < n ? v[i] + f * (v[i + 1] - v[i]) : v[i]);
        };
        json mean, sd;
        if (n > 0) {
            double sum = 0.0;
            for (double x : v) {
                sum += x;
            }
            const double m = sum / static_cast<double>(n);
            double squares = 0.0;
            for (double x : v) {
                squares += (x - m) * (x - m);
            }
            mean = number(m);
            sd = n > 1 ? number(std::sqrt(squares / static_cast<double>(n - 1))) : json();
        }
        out[c.name] = {{"unit", c.unit},
                       {"count", n},
                       {"mean", mean},
                       {"sd", sd},
                       {"min", n == 0 ? json() : number(v.front())},
                       {"p5", percentile(0.05)},
                       {"p50", percentile(0.5)},
                       {"p95", percentile(0.95)},
                       {"max", n == 0 ? json() : number(v.back())}};
    }
    return out;
}

namespace {

/// A number as people read it ("%.6g", without "-0"); "NaN" for null.
std::string short_number(const json& v) {
    if (!v.is_number()) {
        return "NaN";
    }
    const double x = v.get<double>();
    char text[64];
    std::snprintf(text, sizeof text, "%.6g", x == 0.0 ? 0.0 : x);
    return text;
}

/// Text padded with spaces to a width, as printf's "%-16s" does.
std::string padded(std::string text, std::size_t width) {
    if (text.size() < width) {
        text.append(width - text.size(), ' ');
    }
    return text;
}

double time_of(const json& v) {
    return v.is_number() ? v.get<double>() : std::nan("");
}

std::string events_report(const json& events) {
    std::string out;
    for (const json& e : events) {
        char time[64];
        std::snprintf(time, sizeof time, "%14.6f", time_of(e.at("time")));
        out += std::string(time) + " s  " + padded(e.at("phase").get<std::string>(), 16) + " " +
               e.at("text").get<std::string>() + "\n";
    }
    return out;
}

std::string statistics_text(const json& s) {
    return std::to_string(s.at("steps").get<long long>()) + " steps (" +
           std::to_string(s.at("rejected_steps").get<long long>()) + " rejected), " +
           std::to_string(s.at("evaluations").get<long long>()) + " evaluations";
}

/// The summary of one recording (recording_summary), column by column.
std::string recording_report(const std::string& title, const json& r) {
    const json& columns = r.at("columns");
    const bool timed = columns.contains("time");
    const std::size_t rows = r.at("rows").get<std::size_t>();
    std::string out = title + ": " + std::to_string(rows) + " rows";
    if (timed && rows > 0) {
        out += ", from " + short_number(columns.at("time").at("first")) + " to " +
               short_number(columns.at("time").at("last")) + " s";
    }
    out += "\n";
    if (rows == 0) {
        return out;
    }
    for (const json& n : r.at("names")) {
        const std::string name = n.get<std::string>();
        const json& c = columns.at(name);
        if (name == "time") {
            continue;
        }
        const std::string unit = c.at("unit").get<std::string>();
        out += "  " + name + (unit.empty() ? "" : " [" + unit + "]") + ": " +
               short_number(c.at("first")) + " to " + short_number(c.at("last")) + "; min " +
               short_number(c.at("min"));
        if (timed && c.at("min").is_number()) {
            out += " at " + short_number(c.at("min_time")) + " s";
        }
        out += ", max " + short_number(c.at("max"));
        if (timed && c.at("max").is_number()) {
            out += " at " + short_number(c.at("max_time")) + " s";
        }
        if (c.at("nan_count").get<std::size_t>() > 0) {
            out += "; " + std::to_string(c.at("nan_count").get<std::size_t>()) + " not numbers";
        }
        out += "\n";
    }
    return out;
}

/// The end of a run and its recordings (run_summary), after the events.
std::string end_report(const json& s) {
    std::string out = "At the end, " + short_number(s.at("time")) + " s in phase '" +
                      s.at("phase").get<std::string>() + "'";
    std::string values;
    for (const auto& [name, v] : s.at("end_values").items()) {
        const std::string unit = v.at("unit").get<std::string>();
        values += (values.empty() ? ": " : ", ") + name + " " + short_number(v.at("value")) +
                  (unit.empty() ? "" : " " + unit);
    }
    out += values + "\n";
    for (const auto& [name, r] : s.at("recorders").items()) {
        out += recording_report("Recorder '" + name + "'", r);
    }
    return out;
}

std::string files_report(const std::vector<std::string>& files) {
    std::string out;
    for (const std::string& f : files) {
        out += "wrote " + f + "\n";
    }
    return out;
}

} // namespace

std::string warnings_report(const json& warnings) {
    std::string out;
    for (const json& w : warnings) {
        const std::string where = w.at("where").get<std::string>();
        out += "Warning (" + w.at("code").get<std::string>() + "): " +
               (where.empty() ? std::string() : where + ": ") +
               w.at("message").get<std::string>() + "\n";
    }
    return out;
}

std::string run_report(const json& summary, const std::vector<std::string>& files) {
    std::string out = events_report(summary.at("events"));
    out += "\n" + statistics_text(summary.at("statistics")) + "\n\n";
    out += end_report(summary);
    out += "\n" + files_report(files);
    out += warnings_report(summary.at("warnings"));
    return out;
}

std::string group_report(const Group& group, const json& summary,
                         const std::vector<std::string>& files) {
    std::string out = events_report(summary.at("events"));
    out += "\n";
    const json& members = summary.at("members");
    for (const std::string& name : group.member_names()) {
        out += "member " + padded(name, 16) + " " +
               statistics_text(members.at(name).at("statistics")) + "\n";
    }
    for (const auto& [name, r] : summary.at("recorders").items()) {
        out += "\n" + recording_report("Group recorder '" + name + "'", r);
    }
    for (const auto& [name, s] : members.items()) {
        out += "\nMember " + name + ". " + end_report(s);
    }
    out += "\n" + files_report(files);
    out += warnings_report(summary.at("warnings"));
    return out;
}

} // namespace flukt
