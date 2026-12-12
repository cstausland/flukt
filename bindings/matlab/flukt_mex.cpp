// The compiled part of the MATLAB toolbox (docs/design/matlab_toolbox.md): one MEX file that
// the toolbox's MATLAB classes call, flukt_mex(command, ...).
//
// So far the trial of milestone 30: does a MEX file on Flukt's C++ library load and run in
// MATLAB, call MATLAB functions back, and run Flukt's worker threads?
//   flukt_mex("version")                          -> "0.4.0 (revision)"
//   flukt_mex("run", config, names)               -> the values of the variables at the end,
//                                                    and the run's status message
//   flukt_mex("callback", config, dispatcher, names)
//                                                 -> as "run", with the configuration's
//                                                    {"callback": name} definitions computed by
//                                                    the MATLAB function `dispatcher`, called as
//                                                    dispatcher(name, inputs)
//   flukt_mex("batch", config, variable, values, output, threads)
//                                                 -> each run's output, the runs starting from
//                                                    the values of a stored variable
//   flukt_mex("type", x)                          -> the MATLAB Data API's type of x, a number

#include "mex.hpp"
#include "mexAdapter.hpp"

#include <flukt/flukt.hpp>

#include <cstddef>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace md = matlab::data;
using matlab::mex::ArgumentList;

class MexFunction : public matlab::mex::Function {
public:
    void operator()(ArgumentList outputs, ArgumentList inputs) override {
        if (inputs.empty()) {
            fail("flukt:usage", "flukt_mex needs a command");
        }
        const std::string command = text(inputs[0], "the command");
        try {
            if (command == "version") {
                outputs[0] = char_array(std::string(flukt::version()) + " (" +
                                        std::string(flukt::git_revision()) + ")");
            } else if (command == "run") {
                need(inputs, 3, "flukt_mex(\"run\", config, names)");
                run(outputs, text(inputs[1], "the configuration"), texts(inputs[2]), {});
            } else if (command == "callback") {
                need(inputs, 4, "flukt_mex(\"callback\", config, dispatcher, names)");
                run(outputs, text(inputs[1], "the configuration"), texts(inputs[3]),
                    text(inputs[2], "the dispatcher"));
            } else if (command == "batch") {
                need(inputs, 6, "flukt_mex(\"batch\", config, variable, values, output, threads)");
                batch(outputs, inputs);
            } else if (command == "type") {
                need(inputs, 2, "flukt_mex(\"type\", x)");
                outputs[0] = factory_.createScalar(static_cast<double>(inputs[1].getType()));
            } else {
                fail("flukt:usage", "unknown command '" + command + "'");
            }
        } catch (const flukt::ConfigError& e) {
            fail("flukt:config", e.what());
        } catch (const flukt::Error& e) {
            fail("flukt:error", e.what());
        } catch (const matlab::engine::MATLABException&) {
            throw; // an error of MATLAB's own, raised already
        } catch (const std::exception& e) {
            fail("flukt:error", e.what());
        }
    }

private:
    md::ArrayFactory factory_;

    /// Raises a MATLAB error with an identifier; does not return.
    [[noreturn]] void fail(const std::string& id, const std::string& message) {
        getEngine()->feval(
            u"error", 0,
            std::vector<md::Array>{char_array(id), char_array("%s"), char_array(message)});
        throw std::logic_error(message); // not reached: error() throws
    }

    void need(ArgumentList& inputs, std::size_t n, const char* usage) {
        if (inputs.size() != n) {
            fail("flukt:usage", std::string("expected ") + usage);
        }
    }

    md::CharArray char_array(const std::string& s) {
        return factory_.createCharArray(matlab::engine::convertUTF8StringToUTF16String(s));
    }

    /// A char vector or a string scalar, in UTF-8.
    std::string text(const md::Array& a, const char* what) {
        if (a.getType() == md::ArrayType::CHAR) {
            const md::CharArray c(a);
            return matlab::engine::convertUTF16StringToUTF8String(c.toUTF16());
        }
        if (a.getType() == md::ArrayType::MATLAB_STRING && a.getNumberOfElements() == 1) {
            const md::StringArray s(a);
            const md::MATLABString m = s[0];
            if (m.has_value()) {
                return matlab::engine::convertUTF16StringToUTF8String(*m);
            }
        }
        fail("flukt:argument", std::string(what) + " must be text");
    }

    /// Text, a string array or a cell array of texts, as a list.
    std::vector<std::string> texts(const md::Array& a) {
        std::vector<std::string> out;
        if (a.getType() == md::ArrayType::CELL) {
            const md::CellArray c(a);
            for (const md::Array& item : c) {
                out.push_back(text(item, "each name"));
            }
        } else if (a.getType() == md::ArrayType::MATLAB_STRING) {
            const md::StringArray s(a);
            for (const md::MATLABString& m : s) {
                if (!m.has_value()) {
                    fail("flukt:argument", "a name is missing");
                }
                out.push_back(matlab::engine::convertUTF16StringToUTF8String(*m));
            }
        } else {
            out.push_back(text(a, "the names"));
        }
        return out;
    }

    std::vector<double> numbers(const md::Array& a, const char* what) {
        if (a.getType() != md::ArrayType::DOUBLE) {
            fail("flukt:argument", std::string(what) + " must be numbers (double)");
        }
        const md::TypedArray<double> t(a);
        return {t.begin(), t.end()};
    }

    md::TypedArray<double> column(const std::vector<double>& values) {
        return factory_.createArray<double>({values.size(), 1}, values.data(),
                                            values.data() + values.size());
    }

    /// Runs a configuration to its end; with a dispatcher, its {"callback": name} definitions
    /// are MATLAB's: dispatcher(name, inputs).
    void run(ArgumentList& outputs, const std::string& config,
             const std::vector<std::string>& names, const std::string& dispatcher) {
        flukt::SetupOptions options;
        if (!dispatcher.empty()) {
            auto callbacks = std::make_shared<flukt::Callbacks>();
            const std::shared_ptr<matlab::engine::MATLABEngine> engine = getEngine();
            const std::u16string function =
                matlab::engine::convertUTF8StringToUTF16String(dispatcher);
            for (const std::string& name : callback_names(config)) {
                callbacks->functions[name] = [this, engine, function,
                                              name](std::span<const double> in) {
                    const std::vector<double> values(in.begin(), in.end());
                    const md::Array result = engine->feval(
                        function, std::vector<md::Array>{char_array(name), column(values)});
                    return numbers(result, "a callback's result").at(0);
                };
            }
            options.callbacks = callbacks;
        }
        flukt::Simulation sim = flukt::Simulation::from_text(config, "", options);
        const flukt::RunStatus& status = sim.run();
        std::vector<double> values;
        for (const std::string& n : names) {
            values.push_back(sim.get(n));
        }
        outputs[0] = column(values);
        if (outputs.size() > 1) {
            outputs[1] = char_array(status.message);
        }
    }

    /// The names of a configuration's {"callback": name} definitions, under setup.variables.
    static std::vector<std::string> callback_names(const std::string& config) {
        std::vector<std::string> out;
        const flukt::json c = flukt::parse_json(config, "configuration");
        if (c.contains("setup") && c.at("setup").contains("variables")) {
            for (const auto& [key, value] : c.at("setup").at("variables").items()) {
                if (value.is_object() && value.contains("callback")) {
                    out.push_back(value.at("callback").get<std::string>());
                }
            }
        }
        return out;
    }

    /// Many runs on Flukt's worker threads.
    void batch(ArgumentList& outputs, ArgumentList& inputs) {
        const std::string config = text(inputs[1], "the configuration");
        const std::string variable = text(inputs[2], "the variable");
        const std::vector<double> values = numbers(inputs[3], "the values");
        const std::string output = text(inputs[4], "the output");
        const std::vector<double> threads = numbers(inputs[5], "the threads");
        flukt::Batch b(flukt::parse_json(config, "configuration"));
        std::vector<flukt::Variant> variants;
        for (const double v : values) {
            variants.push_back({.start_values = {{variable, v}}});
        }
        const std::vector<flukt::BatchResult> results =
            b.run(variants, {.outputs = {output}, .threads = static_cast<int>(threads.at(0))});
        std::vector<double> out;
        for (const flukt::BatchResult& r : results) {
            if (r.status.failed()) {
                fail("flukt:run", r.status.message);
            }
            out.push_back(r.outputs.at(0));
        }
        outputs[0] = column(out);
    }
};
