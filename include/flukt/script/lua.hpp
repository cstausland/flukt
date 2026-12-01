#pragma once

// Lua scripting: functions that define variables, and actions at events, at the start and end
// of phases and after each step. Each run has its own Lua state; the scripts are compiled once
// at setup and shared.

#include <flukt/core/variables.hpp>
#include <flukt/sim/action.hpp>

#include <memory>
#include <span>
#include <string>
#include <vector>

struct lua_State;

namespace flukt {

/// The Lua of a model: the scripts, the libraries to open, and the functions that definitions
/// and actions call. Built at setup, then shared read-only by every run.
class LuaSetup {
public:
    /// Libraries that are opened only on request: utf8, coroutine, io, os, package and debug.
    /// Base, math, string and table are always open.
    static const std::vector<std::string>& optional_libraries();

    /// Adds a script. `chunk_name` is how Lua names it in messages ("@file.lua" or "=name").
    void add_script(const std::string& name, const std::string& chunk_name, std::string source,
                    const std::string& where);
    /// Opens one of the optional libraries. Throws ConfigError for any other name.
    void add_library(const std::string& name, const std::string& where);
    /// A function: the name of a global function defined by the scripts (such as "cd" or
    /// "aero.cd"), or a function expression ("function(mach) return 0.3 end"). Returns its
    /// index; the same text gives the same index.
    int add_function(const std::string& text, const std::string& where);

    bool used() const noexcept { return !scripts_.empty() || !functions_.empty(); }
    std::size_t function_count() const noexcept { return functions_.size(); }
    /// How a function is named in messages.
    std::string describe(int index) const;

    /// Compiles the scripts and functions and runs them in a fresh state, as every run will.
    /// Throws ConfigError, located at the script or the function, for syntax errors, errors
    /// while the scripts load, and functions that do not exist. Also throws ConfigError if
    /// this build has no Lua.
    void prepare(const VariableTable& vars);

private:
    friend class LuaRuntime;
    struct Script {
        std::string name;
        std::string chunk_name;
        std::string source;
        std::string where;
        std::string bytecode; ///< Filled by prepare().
    };
    struct Function {
        std::string text;
        std::string where;
        bool named = false;
        std::string bytecode; ///< For a function expression; filled by prepare().
    };
    std::vector<Script> scripts_;
    std::vector<Function> functions_;
    std::vector<std::string> libraries_;
    std::string prelude_bytecode_; ///< The sandbox set-up, compiled by prepare().
    bool prepared_ = false;
};

/// The Lua state of one run.
class LuaRuntime {
public:
    /// A new state with the scripts run and the functions found. Throws flukt::Error if the
    /// scripts fail to load (which prepare() has already ruled out for the same setup).
    LuaRuntime(std::shared_ptr<const LuaSetup> setup, const VariableTable& vars);
    ~LuaRuntime();
    LuaRuntime(const LuaRuntime&) = delete;
    LuaRuntime& operator=(const LuaRuntime&) = delete;

    /// A new state for the same setup: the scripts run again, so Lua globals start afresh.
    std::unique_ptr<LuaRuntime> fresh() const;

    /// Calls function `index` with the values of `inputs` (all components, in order), for a
    /// definition, and returns its number (true and false give 1 and 0). On an error, returns
    /// NaN and keeps the first error message. Never throws.
    double evaluate(int index, std::span<const double> values,
                    const std::vector<VarRef>& inputs) noexcept;

    /// Calls function `index` as an action, with no arguments; the `flukt` functions act on
    /// `host`. Throws flukt::Error with Lua's message if it fails. For a controller, returns the
    /// number it returned (the time until it runs next), or NaN if it returned nothing; anything
    /// else is an error. For other actions the result is ignored and NaN is returned.
    double act(int index, ActionHost& host, bool controller = false);

    /// The first error in a definition, or empty.
    const std::string& error() const noexcept { return error_; }
    bool failed() const noexcept { return !error_.empty(); }
    /// Forgets an error in a definition: for evaluations away from the run's own point, such
    /// as the linearization's, whose errors must not end the run.
    void clear_error() noexcept { error_.clear(); }

    /// For the functions of the `flukt` table.
    struct Access;

private:
    struct Compile {};
    LuaRuntime(LuaSetup& setup, const VariableTable& vars, Compile);
    void open(const LuaSetup& setup, LuaSetup* compile_into);
    void close() noexcept;

    friend class LuaSetup;
    friend struct Access;
    enum class Mode { idle, loading, evaluating, acting };

    std::shared_ptr<const LuaSetup> setup_;
    const VariableTable* vars_ = nullptr;
    lua_State* L_ = nullptr;
    std::vector<int> refs_; ///< Registry references of the functions, by index.
    Mode mode_ = Mode::idle;
    ActionHost* host_ = nullptr;
    std::string error_;
};

/// A run's Lua state, or none. Copying starts a new state for the same setup, because a Lua
/// state cannot be copied: values kept in Lua globals do not carry over to a copy.
class LuaState {
public:
    LuaState() = default;
    LuaState(const LuaState& other)
        : runtime_(other.runtime_ ? other.runtime_->fresh() : nullptr) {}
    LuaState& operator=(const LuaState& other) {
        if (this != &other) {
            runtime_ = other.runtime_ ? other.runtime_->fresh() : nullptr;
        }
        return *this;
    }
    LuaState(LuaState&&) noexcept = default;
    LuaState& operator=(LuaState&&) noexcept = default;

    void reset(std::unique_ptr<LuaRuntime> runtime) noexcept { runtime_ = std::move(runtime); }
    LuaRuntime* get() const noexcept { return runtime_.get(); }
    LuaRuntime* operator->() const noexcept { return runtime_.get(); }
    explicit operator bool() const noexcept { return runtime_ != nullptr; }

private:
    std::unique_ptr<LuaRuntime> runtime_;
};

} // namespace flukt
