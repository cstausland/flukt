// Saving a run and restoring it (docs/analysis.md): everything a simulation holds, so that a
// restored run continues exactly as the saved one would have, bit for bit.

#include <flukt/core/error.hpp>
#include <flukt/sim/simulation.hpp>
#include <flukt/version.hpp>

#include <cmath>
#include <limits>
#include <string>

namespace flukt {

namespace {

constexpr int snapshot_format = 1;

// Numbers that JSON cannot hold (NaN, infinities) are written as strings.
json number(double v) {
    if (std::isfinite(v)) {
        return v;
    }
    if (std::isnan(v)) {
        return "nan";
    }
    return v > 0.0 ? "inf" : "-inf";
}

double number_from(const json& j) {
    if (j.is_number()) {
        return j.get<double>();
    }
    const std::string s = j.get<std::string>();
    if (s == "nan") {
        return std::numeric_limits<double>::quiet_NaN();
    }
    if (s == "inf") {
        return std::numeric_limits<double>::infinity();
    }
    if (s == "-inf") {
        return -std::numeric_limits<double>::infinity();
    }
    throw Error("restore: '" + s + "' is not a number");
}

json numbers(const std::vector<double>& v) {
    json out = json::array();
    for (double x : v) {
        out.push_back(number(x));
    }
    return out;
}

std::vector<double> numbers_from(const json& j) {
    std::vector<double> out;
    out.reserve(j.size());
    for (const json& x : j) {
        out.push_back(number_from(x));
    }
    return out;
}

json matrix(const Matrix& m) {
    return {{"rows", m.rows()}, {"cols", m.cols()}, {"data", numbers(m.data())}};
}

Matrix matrix_from(const json& j) {
    Matrix m(j.at("rows").get<std::size_t>(), j.at("cols").get<std::size_t>());
    m.data() = numbers_from(j.at("data"));
    if (m.data().size() != m.rows() * m.cols()) {
        throw Error("restore: a matrix has the wrong size");
    }
    return m;
}

json integrator(const RungeKuttaState& s) {
    return {{"method", s.method},
            {"settings",
             {{"method", s.settings.method},
              {"rtol", number(s.settings.rtol)},
              {"atol", number(s.settings.atol)},
              {"step", number(s.settings.step)},
              {"max_step", number(s.settings.max_step)},
              {"initial_step", number(s.settings.initial_step)}}},
            {"size", s.size},
            {"t", number(s.t)},
            {"t_previous", number(s.t_previous)},
            {"h", number(s.h)},
            {"h_last", number(s.h_last)},
            {"has_k1", s.has_k1},
            {"has_dense", s.has_dense},
            {"rejected_last", s.rejected_last},
            {"dense_ready", s.dense_ready},
            {"y", numbers(s.y)},
            {"y_previous", numbers(s.y_previous)},
            {"k", numbers(s.k)},
            {"k_last", numbers(s.k_last)},
            {"dense", numbers(s.dense)},
            {"atol", numbers(s.atol)},
            {"rtol", numbers(s.rtol)},
            {"evaluations", s.evaluations},
            {"accepted", s.accepted},
            {"rejected", s.rejected}};
}

RungeKuttaState integrator_from(const json& j) {
    RungeKuttaState s;
    s.method = j.at("method").get<std::string>();
    const json& st = j.at("settings");
    s.settings.method = st.at("method").get<std::string>();
    s.settings.rtol = number_from(st.at("rtol"));
    s.settings.atol = number_from(st.at("atol"));
    s.settings.step = number_from(st.at("step"));
    s.settings.max_step = number_from(st.at("max_step"));
    s.settings.initial_step = number_from(st.at("initial_step"));
    s.size = j.at("size").get<int>();
    s.t = number_from(j.at("t"));
    s.t_previous = number_from(j.at("t_previous"));
    s.h = number_from(j.at("h"));
    s.h_last = number_from(j.at("h_last"));
    s.has_k1 = j.at("has_k1").get<bool>();
    s.has_dense = j.at("has_dense").get<bool>();
    s.rejected_last = j.at("rejected_last").get<bool>();
    s.dense_ready = j.at("dense_ready").get<bool>();
    s.y = numbers_from(j.at("y"));
    s.y_previous = numbers_from(j.at("y_previous"));
    s.k = numbers_from(j.at("k"));
    s.k_last = numbers_from(j.at("k_last"));
    s.dense = numbers_from(j.at("dense"));
    s.atol = numbers_from(j.at("atol"));
    s.rtol = numbers_from(j.at("rtol"));
    s.evaluations = j.at("evaluations").get<long long>();
    s.accepted = j.at("accepted").get<long long>();
    s.rejected = j.at("rejected").get<long long>();
    return s;
}

/// What a snapshot must match: the configuration and the data files it was made with.
json identity(const Model& m) {
    json files = json::array();
    for (const json& f : m.provenance.value("files", json::array())) {
        files.push_back({{"file", f.value("file", "")}, {"sha256", f.value("sha256", "")}});
    }
    return {{"configuration_sha256", m.provenance.value("configuration_sha256", "")},
            {"files", files}};
}

} // namespace

json Simulation::save(bool with_recordings) const {
    if (!initialized_) {
        throw Error("save: the simulation has not started");
    }
    json s;
    s["flukt_snapshot"] = snapshot_format;
    s["software"] = {{"version", std::string(version())},
                     {"revision", std::string(git_revision())}};
    s["model"] = identity(*model_);
    s["time"] = number(time());
    s["phase"] = phase();

    json start = json::array();
    for (const auto& [slot, value] : start_values_) {
        start.push_back({slot, number(value)});
    }
    s["start_values"] = start;
    s["snapshot_variables"] = snapshot_names_;
    s["values"] = numbers(values_);
    s["cache"] = cache_;
    s["memory"] = numbers(memory_);
    s["frame_memory"] = numbers(frame_memory_);
    s["integrator"] = integrator(integrator_.save());
    s["integrator_ready"] = integrator_ready_;
    s["integrator_atol"] = numbers(integrator_atol_);
    s["integrator_rtol"] = numbers(integrator_rtol_);
    s["kink_stop"] = number(kink_stop_);
    s["kink_g"] = numbers(kink_g_);
    s["kink_y0"] = numbers(kink_y0_);
    s["kink_step_backs"] = kink_step_backs_;
    s["values_moved"] = values_moved_;
    s["entered_once"] = entered_once_;
    s["status"] = {{"code", static_cast<int>(status_.code)}, {"message", status_.message}};
    s["phase_index"] = phase_;
    s["phase_start"] = number(phase_start_);
    s["epoch"] = epoch_;
    s["last_entry_time"] = number(last_entry_time_);
    s["entries_at_same_time"] = entries_at_same_time_;
    s["ends_g"] = numbers(ends_g_);
    s["stops_g"] = numbers(stops_g_);
    s["events_g"] = numbers(events_g_);
    json recs = json::array();
    for (const Recording& r : recordings_) {
        json data = json::array();
        for (const std::vector<double>& column : r.data) {
            data.push_back(with_recordings ? numbers(column) : json::array());
        }
        recs.push_back(
            {{"name", r.name}, {"columns", r.columns}, {"units", r.units}, {"data", data}});
    }
    s["recordings"] = recs;
    s["with_recordings"] = with_recordings;
    s["sample_origin"] = numbers(sample_origin_);
    s["sample_count"] = sample_count_;
    s["last_row_time"] = numbers(last_row_time_);
    s["last_row_epoch"] = last_row_epoch_;
    json log = json::array();
    for (const LogEntry& e : log_) {
        log.push_back({{"time", number(e.time)},
                       {"phase", e.phase},
                       {"text", e.text},
                       {"values", numbers(e.values)}});
    }
    s["log"] = log;
    s["releases"] = releases_;
    s["controller_next"] = numbers(controller_next_);
    json active = json::array();
    for (char c : controller_active_) {
        active.push_back(static_cast<int>(c));
    }
    s["controller_active"] = active;
    s["phase_entries"] = phase_entries_;
    s["steps"] = steps_;
    s["rejected_before"] = rejected_before_;
    s["evaluations_before"] = evaluations_before_;
    if (sens_.active) {
        json held = json::array();
        for (char c : sens_.held) {
            held.push_back(static_cast<int>(c));
        }
        s["sensitivities"] = {{"start_time", number(sens_.start_time)},
                              {"states", sens_.states},
                              {"parameters", sens_.parameters},
                              {"parameter_slots", sens_.parameter_slots},
                              {"parameter_values", numbers(sens_.parameter_values)},
                              {"held", held},
                              {"m", matrix(sens_.m)},
                              {"notes", sens_.notes}};
    }
    return s;
}

Simulation::Simulation(std::shared_ptr<const Model> model, RestoreTag) : model_(std::move(model)) {
    if (!model_) {
        throw Error("a simulation needs a model");
    }
}

Simulation Simulation::restore(std::shared_ptr<const Model> model, const json& s) {
    if (!model) {
        throw Error("restore: a simulation needs a model");
    }
    if (!s.is_object() || !s.contains("flukt_snapshot")) {
        throw Error("restore: this is not a saved simulation");
    }
    if (s.at("flukt_snapshot") != snapshot_format) {
        throw Error("restore: the snapshot is of format " + s.at("flukt_snapshot").dump() +
                    "; this version of Flukt reads format " + std::to_string(snapshot_format));
    }
    const std::string saved_version = s.at("software").at("version").get<std::string>();
    if (saved_version != std::string(version())) {
        throw Error("restore: the snapshot was saved by Flukt " + saved_version + ", this is " +
                    std::string(version()) + "; restore it with the version that saved it");
    }
    const json expected = identity(*model);
    const json& saved = s.at("model");
    if (saved.at("configuration_sha256") != expected.at("configuration_sha256")) {
        throw Error("restore: the snapshot was saved from another configuration (SHA-256 " +
                    saved.at("configuration_sha256").get<std::string>() +
                    "); restore it with the configuration that made it");
    }
    if (saved.at("files") != expected.at("files")) {
        throw Error("restore: the snapshot was saved with other data files; restore it with the "
                    "files that its run read (see the provenance of its results)");
    }

    try {
        Simulation sim(model, RestoreTag{});
        const Model& m = *model;
        sim.lua_.reset(m.lua ? std::make_unique<LuaRuntime>(m.lua, m.vars) : nullptr);
        for (const json& sv : s.at("start_values")) {
            sim.start_values_.emplace_back(sv.at(0).get<int>(), number_from(sv.at(1)));
        }
        sim.values_ = numbers_from(s.at("values"));
        sim.cache_ = s.at("cache").get<std::vector<int>>();
        sim.memory_ = numbers_from(s.at("memory"));
        sim.frame_memory_ = numbers_from(s.at("frame_memory"));
        if (sim.values_.size() != static_cast<std::size_t>(m.vars.value_count()) ||
            sim.cache_.size() != static_cast<std::size_t>(m.cache_size) ||
            sim.memory_.size() != static_cast<std::size_t>(m.memory_size)) {
            throw Error("the sizes do not fit the model");
        }
        sim.scratch_.assign(static_cast<std::size_t>(m.state_size), 0.0);
        sim.integrator_ = RungeKutta::restore(integrator_from(s.at("integrator")));
        sim.integrator_ready_ = s.at("integrator_ready").get<bool>();
        sim.integrator_atol_ = numbers_from(s.at("integrator_atol"));
        sim.integrator_rtol_ = numbers_from(s.at("integrator_rtol"));
        sim.kink_stop_ = number_from(s.at("kink_stop"));
        sim.kink_g_ = numbers_from(s.at("kink_g"));
        sim.kink_y0_ = numbers_from(s.at("kink_y0"));
        sim.kink_step_backs_ = s.at("kink_step_backs").get<int>();
        sim.values_moved_ = s.at("values_moved").get<bool>();
        sim.entered_once_ = s.at("entered_once").get<bool>();
        sim.initialized_ = true;
        sim.status_.code = static_cast<RunStatus::Code>(s.at("status").at("code").get<int>());
        sim.status_.message = s.at("status").at("message").get<std::string>();
        sim.phase_ = s.at("phase_index").get<int>();
        if (sim.phase_ < 0 || sim.phase_ >= static_cast<int>(m.phases.size())) {
            throw Error("the phase does not fit the model");
        }
        sim.phase_start_ = number_from(s.at("phase_start"));
        sim.epoch_ = s.at("epoch").get<long long>();
        sim.last_entry_time_ = number_from(s.at("last_entry_time"));
        sim.entries_at_same_time_ = s.at("entries_at_same_time").get<int>();
        sim.ends_g_ = numbers_from(s.at("ends_g"));
        sim.stops_g_ = numbers_from(s.at("stops_g"));
        sim.events_g_ = numbers_from(s.at("events_g"));
        const bool with_recordings = s.at("with_recordings").get<bool>();
        for (const json& r : s.at("recordings")) {
            Recording rec;
            rec.name = r.at("name").get<std::string>();
            rec.columns = r.at("columns").get<std::vector<std::string>>();
            rec.units = r.at("units").get<std::vector<std::string>>();
            for (const json& column : r.at("data")) {
                rec.data.push_back(with_recordings ? numbers_from(column) : std::vector<double>{});
            }
            sim.recordings_.push_back(std::move(rec));
        }
        if (sim.recordings_.size() != m.recorders.size()) {
            throw Error("the recorders do not fit the model");
        }
        sim.sample_origin_ = numbers_from(s.at("sample_origin"));
        sim.sample_count_ = s.at("sample_count").get<std::vector<long long>>();
        sim.last_row_time_ = numbers_from(s.at("last_row_time"));
        sim.last_row_epoch_ = s.at("last_row_epoch").get<std::vector<long long>>();
        for (const json& e : s.at("log")) {
            sim.log_.push_back({number_from(e.at("time")), e.at("phase").get<std::string>(),
                                e.at("text").get<std::string>(), numbers_from(e.at("values"))});
        }
        sim.releases_ = s.at("releases");
        sim.controller_next_ = numbers_from(s.at("controller_next"));
        for (const json& c : s.at("controller_active")) {
            sim.controller_active_.push_back(static_cast<char>(c.get<int>()));
        }
        if (sim.controller_next_.size() != m.controller_names.size() ||
            sim.controller_active_.size() != m.controller_names.size()) {
            throw Error("the controllers do not fit the model");
        }
        sim.phase_entries_ = s.at("phase_entries").get<long long>();
        sim.steps_ = s.at("steps").get<long long>();
        sim.rejected_before_ = s.at("rejected_before").get<long long>();
        sim.evaluations_before_ = s.at("evaluations_before").get<long long>();
        sim.set_snapshot_variables(s.at("snapshot_variables").get<std::vector<std::string>>());
        if (s.contains("sensitivities")) {
            const json& j = s.at("sensitivities");
            SensitivityState& st = sim.sens_;
            st.active = true;
            st.start_time = number_from(j.at("start_time"));
            st.states = j.at("states").get<std::vector<std::string>>();
            st.parameters = j.at("parameters").get<std::vector<std::string>>();
            st.parameter_slots = j.at("parameter_slots").get<std::vector<int>>();
            st.parameter_values = numbers_from(j.at("parameter_values"));
            for (const json& c : j.at("held")) {
                st.held.push_back(static_cast<char>(c.get<int>()));
            }
            st.m = matrix_from(j.at("m"));
            st.notes = j.at("notes").get<std::vector<std::string>>();
        }
        return sim;
    } catch (const json::exception& e) {
        throw Error(std::string("restore: the snapshot is damaged: ") + e.what());
    } catch (const std::invalid_argument& e) {
        throw Error(std::string("restore: the snapshot is damaged: ") + e.what());
    } catch (const Error& e) {
        const std::string what = e.what();
        if (what.starts_with("restore:")) {
            throw;
        }
        throw Error("restore: the snapshot does not fit this model: " + what);
    }
}

} // namespace flukt
