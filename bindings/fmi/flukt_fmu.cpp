// The library inside Flukt's FMUs (FMI 2.0 and 3.0, co-simulation): it reads the configuration,
// its files and its plugins from the FMU's resources (src/io/fmu.cpp packs them), sets the model
// up once per FMU, and runs a simulation for each instance (docs/fmu.md).

#include <flukt/flukt.hpp>

#include "fmi2Functions.h"
#include "fmi3Functions.h"

#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

namespace {

namespace fs = std::filesystem;


struct Variable {
    std::string name;
    enum class Kind { time, input, parameter, output } kind = Kind::output;
};

/// What the FMU's resources hold, set up once and shared by its instances.
struct Bundle {
    std::shared_ptr<const flukt::Model> model;
    std::vector<Variable> variables; // by value reference
};

fs::path to_path(const std::string& s) {
    return fs::path(std::u8string(s.begin(), s.end()));
}

std::string read_file(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    if (!in) {
        const std::u8string u = p.generic_u8string();
        throw flukt::Error("cannot read the FMU's resource '" + std::string(u.begin(), u.end()) +
                           "'");
    }
    std::ostringstream s;
    s << in.rdbuf();
    return s.str();
}

/// The folder of the resources: FMI 2.0 gives a URI (file:///C:/..., file:/home/...), FMI 3.0 a
/// path.
std::string resource_folder(const char* location) {
    std::string s = location == nullptr ? std::string() : std::string(location);
    if (s.starts_with("file:")) {
        s = s.substr(5);
        if (s.starts_with("///")) {
            s = s.substr(2);
        } else if (s.starts_with("//")) {
            s = s.substr(1); // file://host/... is not used for local files
        }
        // Percent-encoded characters.
        std::string decoded;
        for (std::size_t i = 0; i < s.size(); ++i) {
            if (s[i] == '%' && i + 2 < s.size()) {
                decoded += static_cast<char>(std::stoi(s.substr(i + 1, 2), nullptr, 16));
                i += 2;
            } else {
                decoded += s[i];
            }
        }
        s = decoded;
#if defined(_WIN32)
        // "/C:/..." is "C:/...".
        if (s.size() > 2 && s[0] == '/' && s[2] == ':') {
            s = s.substr(1);
        }
#endif
    }
    return s;
}

std::shared_ptr<const Bundle> load_bundle(const std::string& folder) {
    static std::mutex mutex;
    static std::map<std::string, std::shared_ptr<const Bundle>> cache;
    std::lock_guard<std::mutex> lock(mutex);
    if (const auto it = cache.find(folder); it != cache.end()) {
        return it->second;
    }
    const fs::path root = to_path(folder);
    const flukt::json manifest =
        flukt::parse_json(read_file(root / "flukt_fmu.json"), "the FMU's flukt_fmu.json");
    for (const flukt::json& p : manifest.value("plugins", flukt::json::array())) {
        const std::u8string u = (root / to_path(p.get<std::string>())).u8string();
        (void)flukt::load_plugin(std::string(u.begin(), u.end()));
    }
    auto files = std::make_shared<flukt::MemoryFileProvider>();
    for (const flukt::json& f : manifest.value("files", flukt::json::array())) {
        files->add(f.at("name").get<std::string>(),
                   read_file(root / to_path(f.at("resource").get<std::string>())));
    }
    flukt::SetupOptions setup;
    setup.files = files;
    auto bundle = std::make_shared<Bundle>();
    bundle->model = flukt::build_model(manifest.at("configuration"), "", setup);
    bundle->variables.push_back({"time", Variable::Kind::time});
    for (const flukt::json& v : manifest.at("variables")) {
        const std::size_t vr = v.at("valueReference").get<std::size_t>();
        if (bundle->variables.size() <= vr) {
            bundle->variables.resize(vr + 1);
        }
        const std::string causality = v.at("causality").get<std::string>();
        bundle->variables[vr] = {v.at("name").get<std::string>(),
                                 causality == "input"       ? Variable::Kind::input
                                 : causality == "parameter" ? Variable::Kind::parameter
                                                            : Variable::Kind::output};
    }
    cache.emplace(folder, bundle);
    return bundle;
}

enum class Status { ok, warning, discard, error };

/// One instance of the FMU: a simulation of the shared model.
struct Instance {
    int version = 2;
    std::string name;
    std::shared_ptr<const Bundle> bundle;
    std::unique_ptr<flukt::Simulation> sim;
    std::vector<flukt::VarRef> refs; // by value reference, once the simulation exists
    std::vector<std::pair<std::string, double>> start_values;
    bool initialized = false; // after ExitInitializationMode
    bool terminated = false;  // the run ended
    bool early_return = false;
    double start_time = 0.0;
    double end_time = 0.0;    // when the run ended
    bool logging = false;
    // FMI 2.0's callbacks, FMI 3.0's logger.
    fmi2CallbackFunctions callbacks2{};
    fmi3InstanceEnvironment environment3 = nullptr;
    fmi3LogMessageCallback log3 = nullptr;

    void log(Status s, const char* category, const std::string& message) const {
        if (s == Status::ok && !logging) {
            return;
        }
        if (version == 2 && callbacks2.logger != nullptr) {
            const fmi2Status status = s == Status::ok        ? fmi2OK
                                      : s == Status::warning ? fmi2Warning
                                      : s == Status::discard ? fmi2Discard
                                                             : fmi2Error;
            callbacks2.logger(callbacks2.componentEnvironment, name.c_str(), status, category,
                              "%s", message.c_str());
        } else if (version == 3 && log3 != nullptr) {
            const fmi3Status status = s == Status::ok        ? fmi3OK
                                      : s == Status::warning ? fmi3Warning
                                      : s == Status::discard ? fmi3Discard
                                                             : fmi3Error;
            log3(environment3, status, category, message.c_str());
        }
    }

    /// The simulation, made from the start values set so far.
    flukt::Simulation& simulation() {
        if (!sim) {
            sim = std::make_unique<flukt::Simulation>(bundle->model, start_values);
            refs.clear();
            for (const Variable& v : bundle->variables) {
                refs.push_back(v.kind == Variable::Kind::time || v.name.empty()
                                   ? flukt::VarRef{}
                                   : sim->var(v.name));
            }
        }
        return *sim;
    }

    const Variable& variable(unsigned vr) const {
        if (vr >= bundle->variables.size() || bundle->variables[vr].name.empty()) {
            throw flukt::Error("there is no variable with the value reference " +
                               std::to_string(vr));
        }
        return bundle->variables[vr];
    }

    double get(unsigned vr) {
        const Variable& v = variable(vr);
        flukt::Simulation& s = simulation();
        if (v.kind == Variable::Kind::time) {
            return start_time + s.time();
        }
        return s.get(refs[vr]);
    }

    void set(unsigned vr, double value) {
        const Variable& v = variable(vr);
        if (v.kind == Variable::Kind::output || v.kind == Variable::Kind::time) {
            throw flukt::Error("'" + v.name + "' is an output; it cannot be set");
        }
        if (!initialized) {
            // Before the run: a start value, which the simulation starts from.
            bool found = false;
            for (auto& [n, x] : start_values) {
                if (n == v.name) {
                    x = value;
                    found = true;
                }
            }
            if (!found) {
                start_values.emplace_back(v.name, value);
            }
            sim.reset();
            return;
        }
        if (v.kind == Variable::Kind::parameter) {
            throw flukt::Error("'" + v.name + "' is a parameter, which is set before the run "
                               "starts");
        }
        simulation().set(v.name, value);
    }

    /// Advances to `target` (FMU time). Returns whether the run ended before it.
    bool step_to(double target) {
        flukt::Simulation& s = simulation();
        const flukt::RunStatus& status = s.advance_to(target - start_time);
        if (status.failed()) {
            throw flukt::Error("the run failed at " + std::to_string(start_time + s.time()) +
                               " s: " + status.message);
        }
        if (status.finished()) {
            terminated = true;
            end_time = start_time + s.time();
            log(Status::ok, "logEvents", "the run ended at " + std::to_string(end_time) + " s: " +
                                             status.message);
            return end_time < target;
        }
        return false;
    }
};

/// Runs `body`, turning exceptions into an error status and a logged message.
template <class Body>
Status guarded(Instance* in, const char* function, Body&& body) {
    if (in == nullptr) {
        return Status::error;
    }
    try {
        return body();
    } catch (const std::exception& e) {
        in->log(Status::error, "logStatusError", std::string(function) + ": " + e.what());
        return Status::error;
    }
}

fmi2Status to2(Status s) {
    switch (s) {
    case Status::ok:
        return fmi2OK;
    case Status::warning:
        return fmi2Warning;
    case Status::discard:
        return fmi2Discard;
    case Status::error:
        break;
    }
    return fmi2Error;
}

fmi3Status to3(Status s) {
    switch (s) {
    case Status::ok:
        return fmi3OK;
    case Status::warning:
        return fmi3Warning;
    case Status::discard:
        return fmi3Discard;
    case Status::error:
        break;
    }
    return fmi3Error;
}

Instance* make_instance(int version, const char* name, const char* resources) {
    auto in = std::make_unique<Instance>();
    in->version = version;
    in->name = name == nullptr ? "flukt" : name;
    in->bundle = load_bundle(resource_folder(resources));
    return in.release();
}

Status unsupported(void* instance, const char* function) {
    auto* in = static_cast<Instance*>(instance);
    if (in != nullptr) {
        in->log(Status::error, "logStatusError",
                std::string(function) + " is not supported by Flukt's FMUs");
    }
    return Status::error;
}

} // namespace

// =============================================================================================
// FMI 2.0

extern "C" {

const char* fmi2GetTypesPlatform(void) {
    return fmi2TypesPlatform;
}

const char* fmi2GetVersion(void) {
    return fmi2Version;
}

fmi2Status fmi2SetDebugLogging(fmi2Component c, fmi2Boolean loggingOn, size_t, const fmi2String[]) {
    auto* in = static_cast<Instance*>(c);
    if (in == nullptr) {
        return fmi2Error;
    }
    in->logging = loggingOn != fmi2False;
    return fmi2OK;
}

fmi2Component fmi2Instantiate(fmi2String instanceName, fmi2Type fmuType, fmi2String,
                              fmi2String fmuResourceLocation,
                              const fmi2CallbackFunctions* functions, fmi2Boolean,
                              fmi2Boolean loggingOn) {
    Instance probe;
    probe.version = 2;
    probe.name = instanceName == nullptr ? "flukt" : instanceName;
    if (functions != nullptr) {
        probe.callbacks2 = *functions;
    }
    if (fmuType != fmi2CoSimulation) {
        probe.log(Status::error, "logStatusError",
                  "Flukt's FMUs are for co-simulation, not model exchange");
        return nullptr;
    }
    try {
        Instance* in = make_instance(2, instanceName, fmuResourceLocation);
        in->callbacks2 = probe.callbacks2;
        in->logging = loggingOn != fmi2False;
        return in;
    } catch (const std::exception& e) {
        probe.log(Status::error, "logStatusError", e.what());
        return nullptr;
    }
}

void fmi2FreeInstance(fmi2Component c) {
    delete static_cast<Instance*>(c);
}

fmi2Status fmi2SetupExperiment(fmi2Component c, fmi2Boolean, fmi2Real, fmi2Real startTime,
                               fmi2Boolean, fmi2Real) {
    auto* in = static_cast<Instance*>(c);
    return to2(guarded(in, "fmi2SetupExperiment", [&] {
        in->start_time = startTime;
        return Status::ok;
    }));
}

fmi2Status fmi2EnterInitializationMode(fmi2Component c) {
    auto* in = static_cast<Instance*>(c);
    return to2(guarded(in, "fmi2EnterInitializationMode", [&] {
        (void)in->simulation();
        return Status::ok;
    }));
}

fmi2Status fmi2ExitInitializationMode(fmi2Component c) {
    auto* in = static_cast<Instance*>(c);
    return to2(guarded(in, "fmi2ExitInitializationMode", [&] {
        (void)in->simulation();
        in->initialized = true;
        return Status::ok;
    }));
}

fmi2Status fmi2Terminate(fmi2Component c) {
    return c == nullptr ? fmi2Error : fmi2OK;
}

fmi2Status fmi2Reset(fmi2Component c) {
    auto* in = static_cast<Instance*>(c);
    return to2(guarded(in, "fmi2Reset", [&] {
        in->sim.reset();
        in->start_values.clear();
        in->initialized = false;
        in->terminated = false;
        return Status::ok;
    }));
}

fmi2Status fmi2GetReal(fmi2Component c, const fmi2ValueReference vr[], size_t nvr,
                       fmi2Real value[]) {
    auto* in = static_cast<Instance*>(c);
    return to2(guarded(in, "fmi2GetReal", [&] {
        for (size_t i = 0; i < nvr; ++i) {
            value[i] = in->get(vr[i]);
        }
        return Status::ok;
    }));
}

fmi2Status fmi2SetReal(fmi2Component c, const fmi2ValueReference vr[], size_t nvr,
                       const fmi2Real value[]) {
    auto* in = static_cast<Instance*>(c);
    return to2(guarded(in, "fmi2SetReal", [&] {
        for (size_t i = 0; i < nvr; ++i) {
            in->set(vr[i], value[i]);
        }
        return Status::ok;
    }));
}

fmi2Status fmi2GetInteger(fmi2Component c, const fmi2ValueReference[], size_t nvr, fmi2Integer[]) {
    return nvr == 0 ? fmi2OK : to2(unsupported(c, "fmi2GetInteger"));
}
fmi2Status fmi2GetBoolean(fmi2Component c, const fmi2ValueReference[], size_t nvr, fmi2Boolean[]) {
    return nvr == 0 ? fmi2OK : to2(unsupported(c, "fmi2GetBoolean"));
}
fmi2Status fmi2GetString(fmi2Component c, const fmi2ValueReference[], size_t nvr, fmi2String[]) {
    return nvr == 0 ? fmi2OK : to2(unsupported(c, "fmi2GetString"));
}
fmi2Status fmi2SetInteger(fmi2Component c, const fmi2ValueReference[], size_t nvr,
                          const fmi2Integer[]) {
    return nvr == 0 ? fmi2OK : to2(unsupported(c, "fmi2SetInteger"));
}
fmi2Status fmi2SetBoolean(fmi2Component c, const fmi2ValueReference[], size_t nvr,
                          const fmi2Boolean[]) {
    return nvr == 0 ? fmi2OK : to2(unsupported(c, "fmi2SetBoolean"));
}
fmi2Status fmi2SetString(fmi2Component c, const fmi2ValueReference[], size_t nvr,
                         const fmi2String[]) {
    return nvr == 0 ? fmi2OK : to2(unsupported(c, "fmi2SetString"));
}
fmi2Status fmi2GetFMUstate(fmi2Component c, fmi2FMUstate*) {
    return to2(unsupported(c, "fmi2GetFMUstate"));
}
fmi2Status fmi2SetFMUstate(fmi2Component c, fmi2FMUstate) {
    return to2(unsupported(c, "fmi2SetFMUstate"));
}
fmi2Status fmi2FreeFMUstate(fmi2Component c, fmi2FMUstate*) {
    return to2(unsupported(c, "fmi2FreeFMUstate"));
}
fmi2Status fmi2SerializedFMUstateSize(fmi2Component c, fmi2FMUstate, size_t*) {
    return to2(unsupported(c, "fmi2SerializedFMUstateSize"));
}
fmi2Status fmi2SerializeFMUstate(fmi2Component c, fmi2FMUstate, fmi2Byte[], size_t) {
    return to2(unsupported(c, "fmi2SerializeFMUstate"));
}
fmi2Status fmi2DeSerializeFMUstate(fmi2Component c, const fmi2Byte[], size_t, fmi2FMUstate*) {
    return to2(unsupported(c, "fmi2DeSerializeFMUstate"));
}
fmi2Status fmi2GetDirectionalDerivative(fmi2Component c, const fmi2ValueReference[], size_t,
                                        const fmi2ValueReference[], size_t, const fmi2Real[],
                                        fmi2Real[]) {
    return to2(unsupported(c, "fmi2GetDirectionalDerivative"));
}
fmi2Status fmi2SetRealInputDerivatives(fmi2Component c, const fmi2ValueReference[], size_t nvr,
                                       const fmi2Integer[], const fmi2Real[]) {
    return nvr == 0 ? fmi2OK : to2(unsupported(c, "fmi2SetRealInputDerivatives"));
}
fmi2Status fmi2GetRealOutputDerivatives(fmi2Component c, const fmi2ValueReference[], size_t nvr,
                                        const fmi2Integer[], fmi2Real[]) {
    return nvr == 0 ? fmi2OK : to2(unsupported(c, "fmi2GetRealOutputDerivatives"));
}

fmi2Status fmi2DoStep(fmi2Component c, fmi2Real currentCommunicationPoint,
                      fmi2Real communicationStepSize, fmi2Boolean) {
    auto* in = static_cast<Instance*>(c);
    return to2(guarded(in, "fmi2DoStep", [&] {
        if (in->terminated) {
            return Status::discard;
        }
        const bool ended = in->step_to(currentCommunicationPoint + communicationStepSize);
        return ended ? Status::discard : Status::ok;
    }));
}

fmi2Status fmi2CancelStep(fmi2Component c) {
    return to2(unsupported(c, "fmi2CancelStep"));
}

fmi2Status fmi2GetStatus(fmi2Component c, const fmi2StatusKind, fmi2Status* value) {
    if (c == nullptr || value == nullptr) {
        return fmi2Error;
    }
    *value = fmi2OK;
    return fmi2OK;
}

fmi2Status fmi2GetRealStatus(fmi2Component c, const fmi2StatusKind s, fmi2Real* value) {
    auto* in = static_cast<Instance*>(c);
    if (in == nullptr || value == nullptr || s != fmi2LastSuccessfulTime) {
        return fmi2Error;
    }
    *value = in->terminated ? in->end_time : in->start_time + in->simulation().time();
    return fmi2OK;
}

fmi2Status fmi2GetIntegerStatus(fmi2Component c, const fmi2StatusKind, fmi2Integer*) {
    return to2(unsupported(c, "fmi2GetIntegerStatus"));
}

fmi2Status fmi2GetBooleanStatus(fmi2Component c, const fmi2StatusKind s, fmi2Boolean* value) {
    auto* in = static_cast<Instance*>(c);
    if (in == nullptr || value == nullptr || s != fmi2Terminated) {
        return fmi2Error;
    }
    *value = in->terminated ? fmi2True : fmi2False;
    return fmi2OK;
}

fmi2Status fmi2GetStringStatus(fmi2Component c, const fmi2StatusKind, fmi2String*) {
    return to2(unsupported(c, "fmi2GetStringStatus"));
}

// =============================================================================================
// FMI 3.0

const char* fmi3GetVersion(void) {
    return fmi3Version;
}

fmi3Status fmi3SetDebugLogging(fmi3Instance instance, fmi3Boolean loggingOn, size_t,
                               const fmi3String[]) {
    auto* in = static_cast<Instance*>(instance);
    if (in == nullptr) {
        return fmi3Error;
    }
    in->logging = loggingOn;
    return fmi3OK;
}

fmi3Instance fmi3InstantiateCoSimulation(
    fmi3String instanceName, fmi3String, fmi3String resourcePath, fmi3Boolean,
    fmi3Boolean loggingOn, fmi3Boolean, fmi3Boolean earlyReturnAllowed,
    const fmi3ValueReference[], size_t, fmi3InstanceEnvironment instanceEnvironment,
    fmi3LogMessageCallback logMessage, fmi3IntermediateUpdateCallback) {
    try {
        Instance* in = make_instance(3, instanceName, resourcePath);
        in->environment3 = instanceEnvironment;
        in->log3 = logMessage;
        in->logging = loggingOn;
        in->early_return = earlyReturnAllowed;
        return in;
    } catch (const std::exception& e) {
        if (logMessage != nullptr) {
            logMessage(instanceEnvironment, fmi3Error, "logStatusError", e.what());
        }
        return nullptr;
    }
}

fmi3Instance fmi3InstantiateModelExchange(fmi3String, fmi3String, fmi3String, fmi3Boolean,
                                          fmi3Boolean, fmi3InstanceEnvironment environment,
                                          fmi3LogMessageCallback logMessage) {
    if (logMessage != nullptr) {
        logMessage(environment, fmi3Error, "logStatusError",
                   "Flukt's FMUs are for co-simulation, not model exchange");
    }
    return nullptr;
}

fmi3Instance fmi3InstantiateScheduledExecution(fmi3String, fmi3String, fmi3String, fmi3Boolean,
                                               fmi3Boolean, fmi3InstanceEnvironment environment,
                                               fmi3LogMessageCallback logMessage,
                                               fmi3ClockUpdateCallback,
                                               fmi3LockPreemptionCallback,
                                               fmi3UnlockPreemptionCallback) {
    if (logMessage != nullptr) {
        logMessage(environment, fmi3Error, "logStatusError",
                   "Flukt's FMUs are for co-simulation, not scheduled execution");
    }
    return nullptr;
}

void fmi3FreeInstance(fmi3Instance instance) {
    delete static_cast<Instance*>(instance);
}

fmi3Status fmi3EnterInitializationMode(fmi3Instance instance, fmi3Boolean, fmi3Float64,
                                       fmi3Float64 startTime, fmi3Boolean, fmi3Float64) {
    auto* in = static_cast<Instance*>(instance);
    return to3(guarded(in, "fmi3EnterInitializationMode", [&] {
        in->start_time = startTime;
        (void)in->simulation();
        return Status::ok;
    }));
}

fmi3Status fmi3ExitInitializationMode(fmi3Instance instance) {
    auto* in = static_cast<Instance*>(instance);
    return to3(guarded(in, "fmi3ExitInitializationMode", [&] {
        (void)in->simulation();
        in->initialized = true;
        return Status::ok;
    }));
}

fmi3Status fmi3Terminate(fmi3Instance instance) {
    return instance == nullptr ? fmi3Error : fmi3OK;
}

fmi3Status fmi3Reset(fmi3Instance instance) {
    auto* in = static_cast<Instance*>(instance);
    return to3(guarded(in, "fmi3Reset", [&] {
        in->sim.reset();
        in->start_values.clear();
        in->initialized = false;
        in->terminated = false;
        return Status::ok;
    }));
}

fmi3Status fmi3GetFloat64(fmi3Instance instance, const fmi3ValueReference valueReferences[],
                          size_t nValueReferences, fmi3Float64 values[], size_t nValues) {
    auto* in = static_cast<Instance*>(instance);
    return to3(guarded(in, "fmi3GetFloat64", [&] {
        if (nValues < nValueReferences) {
            throw flukt::Error("fewer values than value references");
        }
        for (size_t i = 0; i < nValueReferences; ++i) {
            values[i] = in->get(valueReferences[i]);
        }
        return Status::ok;
    }));
}

fmi3Status fmi3SetFloat64(fmi3Instance instance, const fmi3ValueReference valueReferences[],
                          size_t nValueReferences, const fmi3Float64 values[], size_t nValues) {
    auto* in = static_cast<Instance*>(instance);
    return to3(guarded(in, "fmi3SetFloat64", [&] {
        if (nValues < nValueReferences) {
            throw flukt::Error("fewer values than value references");
        }
        for (size_t i = 0; i < nValueReferences; ++i) {
            in->set(valueReferences[i], values[i]);
        }
        return Status::ok;
    }));
}

fmi3Status fmi3EnterStepMode(fmi3Instance instance) {
    return instance == nullptr ? fmi3Error : fmi3OK;
}

fmi3Status fmi3DoStep(fmi3Instance instance, fmi3Float64 currentCommunicationPoint,
                      fmi3Float64 communicationStepSize, fmi3Boolean,
                      fmi3Boolean* eventHandlingNeeded, fmi3Boolean* terminateSimulation,
                      fmi3Boolean* earlyReturn, fmi3Float64* lastSuccessfulTime) {
    auto* in = static_cast<Instance*>(instance);
    return to3(guarded(in, "fmi3DoStep", [&] {
        const double target = currentCommunicationPoint + communicationStepSize;
        bool ended = in->terminated;
        if (!ended) {
            ended = in->step_to(target);
        }
        if (eventHandlingNeeded != nullptr) {
            *eventHandlingNeeded = fmi3False;
        }
        if (terminateSimulation != nullptr) {
            *terminateSimulation = in->terminated ? fmi3True : fmi3False;
        }
        // Returning early, at the end of the run, only where the importer allows it.
        const bool early = ended && in->early_return;
        if (earlyReturn != nullptr) {
            *earlyReturn = early ? fmi3True : fmi3False;
        }
        if (lastSuccessfulTime != nullptr) {
            *lastSuccessfulTime = early ? in->end_time : target;
        }
        return Status::ok;
    }));
}

#include "fmi3_unsupported.inc"

} // extern "C"
