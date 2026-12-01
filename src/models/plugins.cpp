// Loading plugins and adapting the types they add (flukt_plugin.h) to Flukt's model and
// controller types.

#define FLUKT_PLUGIN_HOST
#include <flukt/flukt_plugin.h>

#include <flukt/core/error.hpp>
#include <flukt/io/json.hpp>
#include <flukt/io/sha256.hpp>
#include <flukt/models/plugins.hpp>
#include <flukt/models/registry.hpp>
#include <flukt/sim/action.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <mutex>
#include <set>
#include <sstream>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#elif !defined(__EMSCRIPTEN__)
#include <dlfcn.h>
#endif

namespace flukt {

namespace {

namespace fs = std::filesystem;

/// The most values of one kind (parameters, inputs, states or outputs) a plugin's model reads
/// or writes: they are gathered on the stack for each evaluation.
constexpr std::size_t max_values = 256;
constexpr std::size_t error_size = 512;

std::string text(const char* s) {
    return s == nullptr ? std::string() : std::string(s);
}

/// A variable of a plugin's type, copied.
struct Variable {
    std::string name;
    int size = 1;
    std::string unit;
    std::string description;
    json default_value; // null if none
    std::string rate;
};

Shape shape_of(int size) {
    return size == 3 ? Shape::vec3 : Shape::scalar;
}

std::size_t total(const std::vector<Variable>& vs) {
    std::size_t n = 0;
    for (const Variable& v : vs) {
        n += static_cast<std::size_t>(v.size);
    }
    return n;
}

json parse_default(const char* s, const std::string& what) {
    if (s == nullptr) {
        return json();
    }
    try {
        return json::parse(s);
    } catch (const json::exception&) {
        throw Error(what + ": its default '" + s + "' is not JSON");
    }
}

std::vector<Variable> copy_variables(const flukt_plugin_variable* vs, std::size_t n,
                                     const std::string& what) {
    if (n > 0 && vs == nullptr) {
        throw Error(what + ": the list is missing");
    }
    std::vector<Variable> out;
    std::set<std::string> names;
    for (std::size_t i = 0; i < n; ++i) {
        const flukt_plugin_variable& v = vs[i];
        Variable c;
        c.name = text(v.name);
        const std::string w = what + " '" + c.name + "'";
        if (c.name.empty()) {
            throw Error(what + " " + std::to_string(i) + " has no name");
        }
        if (!names.insert(c.name).second) {
            throw Error(w + " is given twice");
        }
        if (v.size != 1 && v.size != 3) {
            throw Error(w + " has size " + std::to_string(v.size) +
                        "; a variable is a scalar (1) or a vector (3)");
        }
        c.size = v.size;
        c.unit = text(v.unit);
        c.description = text(v.description);
        c.default_value = parse_default(v.default_value, w);
        c.rate = text(v.rate);
        out.push_back(std::move(c));
    }
    if (total(out) > max_values) {
        throw Error(what + "s: more than " + std::to_string(max_values) + " values");
    }
    return out;
}

struct Option {
    std::string name;
    json default_value;
    std::string description;
};

std::vector<Option> copy_options(const flukt_plugin_option* os, std::size_t n,
                                 const std::string& what) {
    if (n > 0 && os == nullptr) {
        throw Error(what + ": the list of options is missing");
    }
    std::vector<Option> out;
    for (std::size_t i = 0; i < n; ++i) {
        Option o;
        o.name = text(os[i].name);
        if (o.name.empty()) {
            throw Error(what + ": option " + std::to_string(i) + " has no name");
        }
        o.default_value = parse_default(os[i].default_value, what + ", option '" + o.name + "'");
        o.description = text(os[i].description);
        out.push_back(std::move(o));
    }
    return out;
}

std::vector<OptionSpec> option_specs(const std::vector<Option>& options) {
    std::vector<OptionSpec> out;
    for (const Option& o : options) {
        out.push_back({o.name, o.default_value, o.default_value.is_null(), {}, o.description});
    }
    return out;
}

std::vector<ParamSpec> param_specs(const std::vector<Variable>& params) {
    std::vector<ParamSpec> out;
    for (const Variable& p : params) {
        out.push_back({p.name, shape_of(p.size), p.default_value, p.unit, p.description});
    }
    return out;
}

/// The options of one model or controller as JSON text: each option given, or its default.
std::string options_text(const std::vector<Option>& declared, const json& given) {
    json out = json::object();
    for (const Option& o : declared) {
        out[o.name] = given.is_object() && given.contains(o.name) ? given.at(o.name)
                                                                  : o.default_value;
    }
    return out.dump();
}

/// An instance made by a plugin, destroyed by it.
using Instance = std::shared_ptr<void>;

Instance make_instance(void* p, void (*destroy)(void*)) {
    return Instance(p, [destroy](void* q) {
        if (destroy != nullptr && q != nullptr) {
            destroy(q);
        }
    });
}

// ---------------------------------------------------------------------------------------------
// Model types

class PluginModelBlock final : public Block {
public:
    using Evaluate = int (*)(const void*, double, const double*, const double*, const double*,
                             double*, char*, std::size_t);

    PluginModelBlock(std::string label, Instance instance, Evaluate evaluate_function, int time,
                     std::vector<int> params, std::vector<int> inputs, std::vector<int> states,
                     std::vector<int> outputs)
        : Block(std::move(label)), instance_(std::move(instance)), evaluate_(evaluate_function),
          time_(time), params_(std::move(params)), inputs_(std::move(inputs)),
          states_(std::move(states)), outputs_(std::move(outputs)) {}

    void read(const VarRef& r) { add_read(r); }
    void write(const VarRef& r) { add_write(r); }

    void evaluate(EvalContext& ctx) const override {
        std::array<double, max_values> p{};
        std::array<double, max_values> in{};
        std::array<double, max_values> st{};
        std::array<double, max_values> out{};
        const std::span<double> v = ctx.values;
        auto gather = [&](const std::vector<int>& slots, std::array<double, max_values>& to) {
            for (std::size_t k = 0; k < slots.size(); ++k) {
                to[k] = v[static_cast<std::size_t>(slots[k])];
            }
        };
        gather(params_, p);
        gather(inputs_, in);
        gather(states_, st);
        std::array<char, error_size> error{};
        const int failed = evaluate_(instance_.get(), v[static_cast<std::size_t>(time_)],
                                     p.data(), in.data(), st.data(), out.data(), error.data(),
                                     error.size());
        if (failed != 0) {
            for (int slot : outputs_) {
                v[static_cast<std::size_t>(slot)] = std::numeric_limits<double>::quiet_NaN();
            }
            if (ctx.error != nullptr && ctx.error->empty()) {
                error.back() = '\0';
                *ctx.error = label() + " failed" +
                             (error[0] != '\0' ? ": " + std::string(error.data()) : std::string());
            }
            return;
        }
        for (std::size_t k = 0; k < outputs_.size(); ++k) {
            v[static_cast<std::size_t>(outputs_[k])] = out[k];
        }
    }

private:
    Instance instance_;
    Evaluate evaluate_;
    int time_;
    std::vector<int> params_;
    std::vector<int> inputs_;
    std::vector<int> states_;
    std::vector<int> outputs_;
};

/// The outputs a role needs: name and size.
std::vector<std::pair<const char*, int>> role_outputs(int role) {
    switch (role) {
    case FLUKT_ROLE_FORCE:
        return {{"force", 3}};
    case FLUKT_ROLE_GRAVITY:
    case FLUKT_ROLE_PERTURBATION:
        return {{"acceleration", 3}};
    case FLUKT_ROLE_ATMOSPHERE:
        return {{"density", 1}, {"pressure", 1}, {"temperature", 1}, {"speed_of_sound", 1}};
    case FLUKT_ROLE_WIND:
        return {{"velocity", 3}};
    case FLUKT_ROLE_GUST:
        return {{"velocity", 3}, {"angular_velocity", 3}};
    default:
        return {};
    }
}

class PluginModelType final : public ModelType {
public:
    PluginModelType(const flukt_plugin_model_type& t, std::shared_ptr<const PluginInfo> plugin)
        : plugin_(std::move(plugin)) {
        type_ = text(t.type);
        const std::string what = "the model type '" + type_ + "'";
        if (type_.empty()) {
            throw Error("a model type has no name");
        }
        if (t.create == nullptr || t.evaluate == nullptr) {
            throw Error(what + " has no create or evaluate function");
        }
        if (t.role < FLUKT_ROLE_FORCE || t.role > FLUKT_ROLE_GUST) {
            throw Error(what + " has an unknown role " + std::to_string(t.role));
        }
        description_ = text(t.description);
        role_ = static_cast<ModelRole>(t.role);
        params_ = copy_variables(t.parameters, t.parameter_count, what + ", parameter");
        inputs_ = copy_variables(t.inputs, t.input_count, what + ", input");
        outputs_ = copy_variables(t.outputs, t.output_count, what + ", output");
        states_ = copy_variables(t.states, t.state_count, what + ", state");
        options_ = copy_options(t.options, t.option_count, what);
        type_data_ = t.type_data;
        create_ = t.create;
        evaluate_ = t.evaluate;
        destroy_ = t.destroy;
        for (const auto& needed : role_outputs(t.role)) {
            // Named, not bound: Clang 14 cannot capture a structured binding in a lambda.
            const std::string name = needed.first;
            const int size = needed.second;
            const auto it = std::find_if(outputs_.begin(), outputs_.end(),
                                         [&](const Variable& o) { return o.name == name; });
            if (it == outputs_.end() || it->size != size) {
                throw Error(what + " has the role " + std::string(to_string(role_)) +
                            ", which needs the output '" + name + "' (" +
                            (size == 3 ? "a vector" : "a scalar") + ")");
            }
        }
        for (const Variable& s : states_) {
            if (s.size != 1) {
                throw Error(what + ": the state '" + s.name + "' must be a scalar");
            }
            const auto it = std::find_if(outputs_.begin(), outputs_.end(),
                                         [&](const Variable& o) { return o.name == s.rate; });
            if (it == outputs_.end() || it->size != 1) {
                throw Error(what + ": the rate of the state '" + s.name + "' ('" + s.rate +
                            "') must be one of its scalar outputs");
            }
            if (!s.default_value.is_null() && !s.default_value.is_number()) {
                throw Error(what + ": the state '" + s.name + "' starts at a number");
            }
        }
    }

    std::string type() const override { return type_; }
    ModelRole role() const override { return role_; }
    std::string description() const override {
        return description_ + " (plugin " + plugin_->name + ")";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return param_specs(params_);
    }
    std::vector<OptionSpec> options() const override { return option_specs(options_); }
    std::vector<OutputSpec> outputs() const override {
        std::vector<OutputSpec> out;
        for (const Variable& o : outputs_) {
            out.push_back({o.name, shape_of(o.size), o.unit, o.description});
        }
        return out;
    }
    std::vector<StateSpec> states(const json&, const std::string&) const override {
        std::vector<StateSpec> out;
        for (const Variable& s : states_) {
            out.push_back({s.name, s.rate,
                           s.default_value.is_number() ? s.default_value.get<double>() : 0.0,
                           s.unit, s.description});
        }
        return out;
    }
    const PluginInfo* plugin() const noexcept override { return plugin_.get(); }

    std::unique_ptr<Block> create(const ModelContext& c) const override {
        for (const Variable& p : params_) {
            if (p.default_value.is_null() && !c.is_set(p.name)) {
                throw ConfigError(c.where(), "the model needs its parameter '" + p.name + "'" +
                                                 (p.description.empty()
                                                      ? std::string()
                                                      : " (" + p.description + ")"));
            }
        }
        std::array<char, error_size> error{};
        void* made = create_(type_data_, c.name().c_str(), options_text(options_, c.options()).c_str(),
                             error.data(), error.size());
        if (made == nullptr) {
            error.back() = '\0';
            throw ConfigError(c.where(), "the plugin " + plugin_->name + " could not make the model" +
                                             (error[0] != '\0' ? ": " + std::string(error.data())
                                                               : std::string()));
        }
        Instance instance = make_instance(made, destroy_);
        std::vector<int> params, inputs, states, outputs;
        std::vector<VarRef> reads, writes;
        auto slots = [](const VarRef& r, std::vector<int>& to) {
            for (int k = 0; k < r.size; ++k) {
                to.push_back(r.offset + k);
            }
        };
        for (const Variable& p : params_) {
            const VarRef r = c.param(p.name);
            slots(r, params);
            reads.push_back(r);
        }
        for (const Variable& i : inputs_) {
            const VarRef r = c.var(i.name);
            if (r.size != i.size) {
                throw ConfigError(c.where(), "the input '" + i.name + "' has " +
                                                 std::to_string(r.size) + " values; the plugin " +
                                                 plugin_->name + " expects " +
                                                 std::to_string(i.size));
            }
            slots(r, inputs);
            reads.push_back(r);
        }
        for (const Variable& s : states_) {
            const VarRef r = c.var(c.name() + "." + s.name);
            slots(r, states);
            reads.push_back(r);
        }
        for (const Variable& o : outputs_) {
            const VarRef r = c.output(o.name);
            slots(r, outputs);
            writes.push_back(r);
        }
        const VarRef time = c.var("time");
        auto block = std::make_unique<PluginModelBlock>(
            "model '" + c.name() + "'", std::move(instance), evaluate_, time.offset,
            std::move(params), std::move(inputs), std::move(states), std::move(outputs));
        block->read(time);
        for (const VarRef& r : reads) {
            block->read(r);
        }
        for (const VarRef& r : writes) {
            block->write(r);
        }
        return block;
    }

private:
    std::shared_ptr<const PluginInfo> plugin_;
    std::string type_;
    std::string description_;
    ModelRole role_ = ModelRole::other;
    std::vector<Variable> params_, inputs_, outputs_, states_;
    std::vector<Option> options_;
    void* type_data_ = nullptr;
    void* (*create_)(void*, const char*, const char*, char*, std::size_t) = nullptr;
    PluginModelBlock::Evaluate evaluate_ = nullptr;
    void (*destroy_)(void*) = nullptr;
};

// ---------------------------------------------------------------------------------------------
// Controller types

int context_get(void* context, const char* name, double* values, std::size_t count) {
    try {
        const std::vector<double> v = static_cast<ActionContext*>(context)->get_values(name);
        if (v.size() != count || values == nullptr) {
            return 1;
        }
        std::copy(v.begin(), v.end(), values);
        return 0;
    } catch (const std::exception&) {
        return 1;
    }
}

int context_set(void* context, const char* name, const double* values, std::size_t count) {
    try {
        if (values == nullptr && count > 0) {
            return 1;
        }
        static_cast<ActionContext*>(context)->set_values(
            name, std::span<const double>(values, count));
        return 0;
    } catch (const std::exception&) {
        return 1;
    }
}

void context_log(void* context, const char* message) {
    static_cast<ActionContext*>(context)->log(text(message));
}

void context_stop(void* context, const char* reason) {
    static_cast<ActionContext*>(context)->stop(text(reason));
}

class PluginController final : public Controller {
public:
    using Run = int (*)(const void*, const flukt_plugin_controller_call*, double*, char*,
                        std::size_t);
    PluginController(std::string label, Instance instance, Run run_function)
        : label_(std::move(label)), instance_(std::move(instance)), run_(run_function) {}

    double run(ActionContext& c) const override {
        const flukt_plugin_controller_call call{&c,          c.time(),     c.phase().c_str(),
                                                &context_get, &context_set, &context_log,
                                                &context_stop};
        double next = std::numeric_limits<double>::quiet_NaN();
        std::array<char, error_size> error{};
        if (run_(instance_.get(), &call, &next, error.data(), error.size()) != 0) {
            error.back() = '\0';
            throw Error(label_ + " failed" +
                        (error[0] != '\0' ? ": " + std::string(error.data()) : std::string()));
        }
        return next;
    }

private:
    std::string label_;
    Instance instance_;
    Run run_;
};

class PluginControllerType final : public ControllerType {
public:
    PluginControllerType(const flukt_plugin_controller_type& t,
                         std::shared_ptr<const PluginInfo> plugin)
        : plugin_(std::move(plugin)) {
        type_ = text(t.type);
        const std::string what = "the controller type '" + type_ + "'";
        if (type_.empty()) {
            throw Error("a controller type has no name");
        }
        if (t.create == nullptr || t.run == nullptr) {
            throw Error(what + " has no create or run function");
        }
        description_ = text(t.description);
        params_ = copy_variables(t.parameters, t.parameter_count, what + ", parameter");
        memory_ = copy_variables(t.memory, t.memory_count, what + ", memory value");
        for (const Variable& m : memory_) {
            if (!m.default_value.is_null() && !m.default_value.is_number()) {
                throw Error(what + ": the memory value '" + m.name + "' starts at a number");
            }
        }
        options_ = copy_options(t.options, t.option_count, what);
        type_data_ = t.type_data;
        create_ = t.create;
        run_ = t.run;
        destroy_ = t.destroy;
    }

    std::string type() const override { return type_; }
    std::string description() const override {
        return description_ + " (plugin " + plugin_->name + ")";
    }
    std::vector<ParamSpec> parameters() const override { return param_specs(params_); }
    std::vector<OptionSpec> options() const override { return option_specs(options_); }
    std::vector<MemorySpec> memory() const override {
        std::vector<MemorySpec> out;
        for (const Variable& m : memory_) {
            out.push_back({m.name,
                           m.default_value.is_number() ? m.default_value.get<double>() : 0.0,
                           m.unit, m.description, shape_of(m.size)});
        }
        return out;
    }
    const PluginInfo* plugin() const noexcept override { return plugin_.get(); }

    std::unique_ptr<Controller> create(const ControllerSetup& s) const override {
        for (const Variable& p : params_) {
            if (p.default_value.is_null() && !s.is_set(p.name)) {
                throw ConfigError(s.where(), "the controller needs its parameter '" + p.name +
                                                 "'");
            }
        }
        std::array<char, error_size> error{};
        void* made = create_(type_data_, s.name().c_str(),
                             options_text(options_, s.options()).c_str(), error.data(),
                             error.size());
        if (made == nullptr) {
            error.back() = '\0';
            throw ConfigError(s.where(), "the plugin " + plugin_->name +
                                             " could not make the controller" +
                                             (error[0] != '\0' ? ": " + std::string(error.data())
                                                               : std::string()));
        }
        return std::make_unique<PluginController>("controller '" + s.name() + "'",
                                                  make_instance(made, destroy_), run_);
    }

private:
    std::shared_ptr<const PluginInfo> plugin_;
    std::string type_;
    std::string description_;
    std::vector<Variable> params_, memory_;
    std::vector<Option> options_;
    void* type_data_ = nullptr;
    void* (*create_)(void*, const char*, const char*, char*, std::size_t) = nullptr;
    PluginController::Run run_ = nullptr;
    void (*destroy_)(void*) = nullptr;
};

// ---------------------------------------------------------------------------------------------
// Loading

struct Loaded {
    std::shared_ptr<PluginInfo> info;
    std::string canonical;
    std::vector<std::shared_ptr<const ModelType>> models;
    std::vector<std::shared_ptr<const ControllerType>> controllers;
};

std::mutex& plugins_mutex() {
    static std::mutex m;
    return m;
}

std::vector<Loaded>& plugins() {
    static std::vector<Loaded> p;
    return p;
}

#if !defined(__EMSCRIPTEN__)
/// What the plugin's entry point adds, while it runs.
struct Host {
    std::shared_ptr<PluginInfo> info;
    std::vector<std::shared_ptr<const ModelType>> models;
    std::vector<std::shared_ptr<const ControllerType>> controllers;
    std::string failure;
};

void host_set_info(void* data, const char* name, const char* version, const char* description) {
    Host& h = *static_cast<Host*>(data);
    h.info->name = text(name);
    h.info->version = text(version);
    h.info->description = text(description);
}

int host_add_model_type(void* data, const flukt_plugin_model_type* type) {
    Host& h = *static_cast<Host*>(data);
    try {
        if (type == nullptr) {
            throw Error("a model type is missing");
        }
        h.models.push_back(std::make_shared<PluginModelType>(*type, h.info));
        h.info->model_types.push_back(h.models.back()->type());
        return 0;
    } catch (const std::exception& e) {
        if (h.failure.empty()) {
            h.failure = e.what();
        }
        return 1;
    }
}

int host_add_controller_type(void* data, const flukt_plugin_controller_type* type) {
    Host& h = *static_cast<Host*>(data);
    try {
        if (type == nullptr) {
            throw Error("a controller type is missing");
        }
        h.controllers.push_back(std::make_shared<PluginControllerType>(*type, h.info));
        h.info->controller_types.push_back(h.controllers.back()->type());
        return 0;
    } catch (const std::exception& e) {
        if (h.failure.empty()) {
            h.failure = e.what();
        }
        return 1;
    }
}

void host_fail(void* data, const char* message) {
    Host& h = *static_cast<Host*>(data);
    if (h.failure.empty()) {
        h.failure = text(message).empty() ? "it reported a failure" : text(message);
    }
}

fs::path to_path(const std::string& s) {
    return fs::path(std::u8string(s.begin(), s.end()));
}

std::string read_bytes(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    std::ostringstream s;
    s << in.rdbuf();
    return s.str();
}

#if defined(_WIN32)
using Library = HMODULE;

Library open_library(const fs::path& p, std::string& error) {
    // Without these, Windows may show a dialog (such as "Bad Image") for a file that is not a
    // library, and wait for someone to close it.
    DWORD previous = 0;
    const bool quiet =
        SetThreadErrorMode(SEM_FAILCRITICALERRORS | SEM_NOOPENFILEERRORBOX, &previous) != 0;
    Library h = LoadLibraryW(p.wstring().c_str());
    const DWORD code = GetLastError();
    if (quiet) {
        SetThreadErrorMode(previous, nullptr);
    }
    if (h == nullptr) {
        char buffer[512] = {};
        FormatMessageA(FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS, nullptr, code,
                       0, buffer, sizeof buffer, nullptr);
        error = buffer;
        while (!error.empty() && (error.back() == '\n' || error.back() == '\r' || error.back() == ' ')) {
            error.pop_back();
        }
    }
    return h;
}

void* find_symbol(Library h, const char* name) {
    return reinterpret_cast<void*>(GetProcAddress(h, name));
}

void close_library(Library h) {
    FreeLibrary(h);
}
#elif !defined(__EMSCRIPTEN__)
using Library = void*;

Library open_library(const fs::path& p, std::string& error) {
    Library h = dlopen(p.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (h == nullptr) {
        const char* e = dlerror();
        error = e == nullptr ? "" : e;
    }
    return h;
}

void* find_symbol(Library h, const char* name) {
    return dlsym(h, name);
}

void close_library(Library h) {
    dlclose(h);
}
#endif
#endif // !__EMSCRIPTEN__

} // namespace

const PluginInfo& load_plugin(const std::string& path) {
#if defined(__EMSCRIPTEN__)
    throw Error("plugins cannot be loaded in WebAssembly ('" + path + "')");
#else
    const fs::path p = to_path(path);
    std::error_code ec;
    if (!fs::is_regular_file(p, ec)) {
        throw Error("there is no plugin file '" + path + "'");
    }
    const fs::path canonical_path = fs::weakly_canonical(fs::absolute(p), ec);
    const std::u8string u = canonical_path.generic_u8string();
    const std::string canonical(u.begin(), u.end());
    std::lock_guard<std::mutex> lock(plugins_mutex());
    for (const Loaded& l : plugins()) {
        if (l.canonical == canonical) {
            return *l.info;
        }
    }
    std::string error;
    Library library = open_library(canonical_path, error);
    if (library == nullptr) {
        throw Error("cannot load the plugin '" + path + "': " + error);
    }
    using Version = int (*)();
    using Init = int (*)(const flukt_plugin_host*);
    const auto version = reinterpret_cast<Version>(find_symbol(library, "flukt_plugin_api_version"));
    const auto init = reinterpret_cast<Init>(find_symbol(library, "flukt_plugin_init"));
    if (version == nullptr || init == nullptr) {
        close_library(library);
        throw Error("'" + path + "' is not a Flukt plugin: it does not export flukt_plugin_init "
                                 "and flukt_plugin_api_version (FLUKT_PLUGIN_ENTRY in "
                                 "flukt_plugin.h declares them)");
    }
    const int needed = version();
    if (needed < 1 || needed > FLUKT_PLUGIN_API_VERSION) {
        close_library(library);
        throw Error("the plugin '" + path + "' was built for version " + std::to_string(needed) +
                    " of the plugin interface; this Flukt has version " +
                    std::to_string(FLUKT_PLUGIN_API_VERSION) + ". Build it again, or use a newer "
                                                               "Flukt");
    }
    Host h;
    h.info = std::make_shared<PluginInfo>();
    h.info->file = path;
    h.info->sha256 = sha256_hex(read_bytes(canonical_path));
    const flukt_plugin_host host{FLUKT_PLUGIN_API_VERSION, &h, &host_set_info, &host_add_model_type,
                                 &host_add_controller_type, &host_fail};
    int result = 0;
    try {
        result = init(&host);
    } catch (...) {
        result = 1;
        if (h.failure.empty()) {
            h.failure = "its entry point threw a C++ exception";
        }
    }
    auto fail = [&](const std::string& why) {
        h.models.clear();
        h.controllers.clear();
        close_library(library);
        throw Error("cannot load the plugin '" + path + "': " + why);
    };
    if (result != 0 || !h.failure.empty()) {
        fail(h.failure.empty() ? "its entry point returned " + std::to_string(result)
                               : h.failure);
    }
    if (h.info->name.empty()) {
        fail("it gave no name (set_info)");
    }
    // Its name and its types must be new.
    ModelRegistry check;
    register_builtin_types(check);
    for (const Loaded& l : plugins()) {
        if (l.info->name == h.info->name) {
            fail("a plugin named '" + h.info->name + "' is loaded already, from '" +
                 l.info->file + "'");
        }
        for (const auto& t : l.models) {
            check.add(t);
        }
        for (const auto& t : l.controllers) {
            check.add(t);
        }
    }
    for (const auto& t : h.models) {
        if (check.find(t->type()) != nullptr) {
            fail("it adds the model type '" + t->type() + "', which exists already");
        }
        check.add(t);
    }
    for (const auto& t : h.controllers) {
        if (check.find_controller(t->type()) != nullptr) {
            fail("it adds the controller type '" + t->type() + "', which exists already");
        }
        check.add(t);
    }
    // The library stays loaded for the rest of the process: the types' code is in it.
    plugins().push_back({h.info, canonical, std::move(h.models), std::move(h.controllers)});
    return *plugins().back().info;
#endif
}

std::vector<std::shared_ptr<const PluginInfo>> loaded_plugins() {
    std::lock_guard<std::mutex> lock(plugins_mutex());
    std::vector<std::shared_ptr<const PluginInfo>> out;
    for (const Loaded& l : plugins()) {
        out.push_back(l.info);
    }
    return out;
}

void check_plugins(const json& names, const ModelRegistry& registry, const std::string& where) {
    if (names.is_null()) {
        return;
    }
    if (!names.is_array()) {
        throw ConfigError(where, "expected a list of the names of the plugins needed");
    }
    for (std::size_t i = 0; i < names.size(); ++i) {
        const std::string name = get_string(names[i], index_path(where, i));
        const auto& loaded = registry.plugins();
        if (std::none_of(loaded.begin(), loaded.end(),
                         [&](const auto& p) { return p->name == name; })) {
            throw ConfigError(index_path(where, i),
                              "this needs the plugin '" + name +
                                  "', which is not loaded. Load it with --plugin <file> "
                                  "(flukt run and the other commands), flukt.load_plugin(path) in "
                                  "Python or flukt_load_plugin in C");
        }
    }
}

void register_plugin_types(ModelRegistry& registry) {
    std::lock_guard<std::mutex> lock(plugins_mutex());
    for (const Loaded& l : plugins()) {
        for (const auto& t : l.models) {
            registry.add(t);
        }
        for (const auto& t : l.controllers) {
            registry.add(t);
        }
        registry.add_plugin(l.info);
    }
}

} // namespace flukt
