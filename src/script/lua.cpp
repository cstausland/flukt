#include <flukt/core/error.hpp>
#include <flukt/script/lua.hpp>
#include <flukt/version.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <exception>
#include <limits>

#ifdef FLUKT_WITH_LUA
// Lua is compiled as C++, so its headers are included without extern "C" (not lua.hpp).
#include "lauxlib.h"
#include "lua.h"
#include "lualib.h"
#endif

namespace flukt {

namespace {

/// "name" or "name.name...": the name of a global function, rather than a function expression.
bool is_dotted_name(const std::string& text) {
    bool start = true;
    for (char c : text) {
        const auto u = static_cast<unsigned char>(c);
        if (start) {
            if (!(std::isalpha(u) || c == '_')) {
                return false;
            }
            start = false;
        } else if (c == '.') {
            start = true;
        } else if (!(std::isalnum(u) || c == '_')) {
            return false;
        }
    }
    return !text.empty() && !start;
}

} // namespace

// ---------------------------------------------------------------------------------------------
// LuaSetup

const std::vector<std::string>& LuaSetup::optional_libraries() {
    static const std::vector<std::string> names{"utf8", "coroutine", "io",
                                                "os",   "package",   "debug"};
    return names;
}

void LuaSetup::add_script(const std::string& name, const std::string& chunk_name,
                          std::string source, const std::string& where) {
    scripts_.push_back(Script{name, chunk_name, std::move(source), where, {}});
    prepared_ = false;
}

void LuaSetup::add_library(const std::string& name, const std::string& where) {
    const auto& optional = optional_libraries();
    if (std::find(optional.begin(), optional.end(), name) == optional.end()) {
        static const std::vector<std::string> always{"base", "math", "string", "table"};
        if (std::find(always.begin(), always.end(), name) != always.end()) {
            throw ConfigError(where, "the library '" + name + "' is always open");
        }
        std::vector<std::string> all = optional;
        all.insert(all.end(), always.begin(), always.end());
        throw ConfigError(
            where,
            "there is no Lua library '" + name +
                "'; the ones that can be added are utf8, coroutine, io, os, package and debug." +
                did_you_mean(name, all));
    }
    if (std::find(libraries_.begin(), libraries_.end(), name) == libraries_.end()) {
        libraries_.push_back(name);
    }
    prepared_ = false;
}

int LuaSetup::add_function(const std::string& text, const std::string& where) {
    for (std::size_t i = 0; i < functions_.size(); ++i) {
        if (functions_[i].text == text) {
            return static_cast<int>(i);
        }
    }
    Function f;
    f.text = text;
    f.where = where;
    f.named = is_dotted_name(text);
    functions_.push_back(std::move(f));
    prepared_ = false;
    return static_cast<int>(functions_.size() - 1);
}

std::string LuaSetup::describe(int index) const {
    const Function& f = functions_.at(static_cast<std::size_t>(index));
    return f.named ? "Lua function '" + f.text + "' (" + f.where + ")"
                   : "the Lua function at " + f.where;
}

#ifndef FLUKT_WITH_LUA

// ---------------------------------------------------------------------------------------------
// Without Lua: configurations that use it are refused at setup.

void LuaSetup::prepare(const VariableTable&) {
    if (!used()) {
        return;
    }
    const std::string where = !scripts_.empty() ? scripts_.front().where : functions_.front().where;
    throw ConfigError(where,
                      "this build of Flukt has no Lua (it was built with FLUKT_WITH_LUA=OFF)");
}

LuaRuntime::LuaRuntime(std::shared_ptr<const LuaSetup> setup, const VariableTable& vars)
    : setup_(std::move(setup)), vars_(&vars) {
    throw Error("this build of Flukt has no Lua");
}
LuaRuntime::LuaRuntime(LuaSetup&, const VariableTable& vars, Compile) : vars_(&vars) {
    throw Error("this build of Flukt has no Lua");
}
LuaRuntime::~LuaRuntime() = default;
std::unique_ptr<LuaRuntime> LuaRuntime::fresh() const {
    return nullptr;
}
double LuaRuntime::evaluate(int, std::span<const double>, const std::vector<VarRef>&) noexcept {
    return std::numeric_limits<double>::quiet_NaN();
}
double LuaRuntime::act(int, ActionHost&, bool) {
    throw Error("this build of Flukt has no Lua");
}
void LuaRuntime::open(const LuaSetup&, LuaSetup*) {}
void LuaRuntime::close() noexcept {}

#else

// ---------------------------------------------------------------------------------------------
// The functions of the flukt table

namespace {

constexpr const char* handle_type = "flukt.variable";

int append_dump(lua_State*, const void* data, std::size_t size, void* out) {
    if (data != nullptr) { // the last call, with no data, marks the end
        static_cast<std::string*>(out)->append(static_cast<const char*>(data), size);
    }
    return 0;
}

/// Compiled code of the function on top of the stack, which stays there. Line information is
/// kept, so that error messages name the line.
std::string dump_top(lua_State* L) {
    std::string out;
    lua_dump(L, append_dump, &out, 0);
    return out;
}

std::string pop_message(lua_State* L) {
    std::string s;
    if (const char* m = lua_tostring(L, -1)) {
        s = m;
    } else {
        s = std::string("an error value of type ") + luaL_typename(L, -1);
    }
    lua_pop(L, 1);
    return s;
}

/// Pushes the value of a global name such as "aero.cd", or nil.
void push_path(lua_State* L, const std::string& path) {
    lua_pushglobaltable(L);
    std::size_t start = 0;
    while (start <= path.size()) {
        const std::size_t dot = path.find('.', start);
        const std::string segment =
            path.substr(start, dot == std::string::npos ? std::string::npos : dot - start);
        if (!lua_istable(L, -1)) {
            lua_pop(L, 1);
            lua_pushnil(L);
            return;
        }
        lua_getfield(L, -1, segment.c_str());
        lua_remove(L, -2);
        if (dot == std::string::npos) {
            return;
        }
        start = dot + 1;
    }
}

} // namespace

struct LuaRuntime::Access {
    static LuaRuntime& self(lua_State* L) {
        return *static_cast<LuaRuntime*>(lua_touserdata(L, lua_upvalueindex(1)));
    }

    static std::string name_of(const LuaRuntime& rt, const VarRef& r) {
        return r.size == 1 ? rt.vars_->name_of_slot(r.offset) : (*rt.vars_)[r.variable].name;
    }

    /// A variable given as a handle or a name. Raises a Lua error for anything else.
    static VarRef variable_arg(lua_State* L, LuaRuntime& rt, int arg) {
        if (lua_type(L, arg) == LUA_TSTRING) {
            const std::string name = lua_tostring(L, arg);
            const auto r = rt.vars_->try_resolve(name);
            if (!r) {
                const std::string message =
                    "unknown variable '" + name + "'." + did_you_mean(name, rt.vars_->names());
                luaL_error(L, "%s", message.c_str());
            }
            return *r;
        }
        const auto* h = static_cast<const VarRef*>(luaL_testudata(L, arg, handle_type));
        if (h == nullptr) {
            luaL_typeerror(L, arg, "variable handle or name");
        }
        return *h;
    }

    static void require_action(lua_State* L, const LuaRuntime& rt, const char* function) {
        if (rt.mode_ == Mode::acting && rt.host_ != nullptr) {
            return;
        }
        const char* why = rt.mode_ == Mode::evaluating
                              ? "in a definition, which receives its values as arguments (list "
                                "them under \"inputs\")"
                              : "while the scripts load";
        luaL_error(L,
                   "flukt.%s is not available %s; it works in actions (events, the start and end "
                   "of phases, after each step)",
                   function, why);
    }

    static int variable(lua_State* L) {
        LuaRuntime& rt = self(L);
        const std::string name = luaL_checkstring(L, 1);
        const auto r = rt.vars_->try_resolve(name);
        if (!r) {
            const std::string message =
                "unknown variable '" + name + "'." + did_you_mean(name, rt.vars_->names());
            luaL_error(L, "%s", message.c_str());
        }
        auto* h = static_cast<VarRef*>(lua_newuserdatauv(L, sizeof(VarRef), 0));
        *h = *r;
        luaL_setmetatable(L, handle_type);
        return 1;
    }

    static int get(lua_State* L) {
        LuaRuntime& rt = self(L);
        require_action(L, rt, "get");
        const VarRef r = variable_arg(L, rt, 1);
        std::span<const double> v;
        std::string problem;
        bool ok = false;
        try {
            v = rt.host_->action_read(r);
            ok = true;
        } catch (const std::exception& e) {
            problem = e.what();
        }
        if (!ok) {
            luaL_error(L, "%s", problem.c_str());
        }
        luaL_checkstack(L, r.size, "too many values");
        for (int k = 0; k < r.size; ++k) {
            lua_pushnumber(L, v[static_cast<std::size_t>(k)]);
        }
        return r.size;
    }

    static int set(lua_State* L) {
        LuaRuntime& rt = self(L);
        require_action(L, rt, "set");
        const VarRef r = variable_arg(L, rt, 1);
        const int n = lua_gettop(L) - 1;
        if (n != r.size || r.size > 9) {
            const std::string message = "'" + name_of(rt, r) + "' takes " + std::to_string(r.size) +
                                        (r.size == 1 ? " value" : " values") + ", not " +
                                        std::to_string(n);
            luaL_error(L, "%s", message.c_str());
        }
        double values[9];
        for (int k = 0; k < n; ++k) {
            values[k] = luaL_checknumber(L, 2 + k);
        }
        std::string problem;
        try {
            rt.host_->action_write(r, std::span<const double>(values, static_cast<std::size_t>(n)));
        } catch (const std::exception& e) {
            problem = e.what();
        }
        if (!problem.empty()) {
            luaL_error(L, "%s", problem.c_str());
        }
        return 0;
    }

    static int time(lua_State* L) {
        LuaRuntime& rt = self(L);
        require_action(L, rt, "time");
        lua_pushnumber(L, rt.host_->action_time());
        return 1;
    }

    static int phase(lua_State* L) {
        LuaRuntime& rt = self(L);
        require_action(L, rt, "phase");
        lua_pushstring(L, rt.host_->action_phase().c_str());
        return 1;
    }

    static int log(lua_State* L) {
        LuaRuntime& rt = self(L);
        require_action(L, rt, "log");
        std::size_t length = 0;
        const char* text = luaL_tolstring(L, 1, &length);
        std::string problem;
        try {
            rt.host_->action_log(std::string(text, length));
        } catch (const std::exception& e) {
            problem = e.what();
        }
        if (!problem.empty()) {
            luaL_error(L, "%s", problem.c_str());
        }
        return 0;
    }

    static int stop(lua_State* L) {
        LuaRuntime& rt = self(L);
        require_action(L, rt, "stop");
        const std::string reason = luaL_optstring(L, 1, "stopped by a Lua action");
        rt.host_->action_stop(reason);
        return 0;
    }

    static int handle_name(lua_State* L) {
        const LuaRuntime& rt = self(L);
        const auto* h = static_cast<const VarRef*>(luaL_checkudata(L, 1, handle_type));
        const std::string text = "variable '" + name_of(rt, *h) + "'";
        lua_pushstring(L, text.c_str());
        return 1;
    }
};

// ---------------------------------------------------------------------------------------------
// LuaSetup and LuaRuntime

void LuaSetup::prepare(const VariableTable& vars) {
    if (!used()) {
        prepared_ = true;
        return;
    }
    // Compiling fills in the bytecode; the temporary state is closed again.
    LuaRuntime compiled(*this, vars, LuaRuntime::Compile{});
    prepared_ = true;
}

LuaRuntime::LuaRuntime(std::shared_ptr<const LuaSetup> setup, const VariableTable& vars)
    : setup_(std::move(setup)), vars_(&vars) {
    if (!setup_ || !setup_->prepared_) {
        throw Error("internal error: the Lua setup was not prepared");
    }
    try {
        open(*setup_, nullptr);
    } catch (...) {
        close();
        throw;
    }
}

LuaRuntime::LuaRuntime(LuaSetup& setup, const VariableTable& vars, Compile) : vars_(&vars) {
    try {
        open(setup, &setup);
    } catch (...) {
        close();
        throw;
    }
}

LuaRuntime::~LuaRuntime() {
    close();
}

void LuaRuntime::close() noexcept {
    if (L_ != nullptr) {
        lua_close(L_);
        L_ = nullptr;
    }
}

std::unique_ptr<LuaRuntime> LuaRuntime::fresh() const {
    return std::make_unique<LuaRuntime>(setup_, *vars_);
}

void LuaRuntime::open(const LuaSetup& setup, LuaSetup* compile) {
    // A fixed seed for string hashing, so that every run behaves the same.
    L_ = lua_newstate(luaL_alloc, nullptr, 0);
    if (L_ == nullptr) {
        throw Error("cannot create a Lua state: out of memory");
    }
    lua_State* L = L_;
    // Each library costs time when a run starts, so only these four are always open.
    int libraries = LUA_GLIBK | LUA_MATHLIBK | LUA_STRLIBK | LUA_TABLIBK;
    bool io = false, debug = false;
    for (const std::string& name : setup.libraries_) {
        if (name == "io") {
            libraries |= LUA_IOLIBK;
            io = true;
        } else if (name == "os") {
            libraries |= LUA_OSLIBK;
        } else if (name == "package") {
            libraries |= LUA_LOADLIBK;
        } else if (name == "utf8") {
            libraries |= LUA_UTF8LIBK;
        } else if (name == "coroutine") {
            libraries |= LUA_COLIBK;
        } else if (name == "debug") {
            libraries |= LUA_DBLIBK;
            debug = true;
        }
    }
    luaL_openselectedlibs(L, libraries, 0);

    // The sandbox: no file access unless io is open, no binary chunks unless debug is open.
    // The random numbers start from the same seed in every run, so that runs repeat exactly.
    std::string prelude = "math.randomseed(0)\n";
    if (!io) {
        prelude += "dofile = nil\nloadfile = nil\n";
    }
    if (!debug) {
        prelude += "do\n"
                   "  local load_any = load\n"
                   "  load = function(chunk, name, mode, env)\n"
                   "    if mode ~= nil and mode ~= 't' then error('only text chunks can be "
                   "loaded', 2) end\n"
                   "    return load_any(chunk, name, 't', env)\n"
                   "  end\n"
                   "end\n";
    }
    // Compiled once at setup, like the scripts.
    int loaded = LUA_OK;
    if (compile != nullptr) {
        loaded = luaL_loadbufferx(L, prelude.data(), prelude.size(), "=flukt", "t");
        if (loaded == LUA_OK) {
            compile->prelude_bytecode_ = dump_top(L);
        }
    } else {
        loaded = luaL_loadbufferx(L, setup.prelude_bytecode_.data(), setup.prelude_bytecode_.size(),
                                  "=flukt", "b");
    }
    if (loaded != LUA_OK || lua_pcall(L, 0, 0, 0) != LUA_OK) {
        throw Error("internal error while preparing Lua: " + pop_message(L));
    }

    // The flukt table. Every function knows this runtime through its upvalue.
    static const luaL_Reg functions[] = {{"variable", Access::variable}, {"get", Access::get},
                                         {"set", Access::set},           {"time", Access::time},
                                         {"phase", Access::phase},       {"log", Access::log},
                                         {"stop", Access::stop},         {nullptr, nullptr}};
    lua_newtable(L);
    lua_pushlightuserdata(L, this);
    luaL_setfuncs(L, functions, 1);
    lua_pushstring(L, std::string(version()).c_str());
    lua_setfield(L, -2, "version");
    lua_setglobal(L, "flukt");
    luaL_newmetatable(L, handle_type);
    lua_pushlightuserdata(L, this);
    lua_pushcclosure(L, Access::handle_name, 1);
    lua_setfield(L, -2, "__tostring");
    lua_pop(L, 1);

    // The scripts, in order.
    mode_ = Mode::loading;
    for (std::size_t i = 0; i < setup.scripts_.size(); ++i) {
        const LuaSetup::Script& s = setup.scripts_[i];
        if (compile != nullptr) {
            if (luaL_loadbufferx(L, s.source.data(), s.source.size(), s.chunk_name.c_str(), "t") !=
                LUA_OK) {
                throw ConfigError(s.where, pop_message(L));
            }
            compile->scripts_[i].bytecode = dump_top(L);
        } else if (luaL_loadbufferx(L, s.bytecode.data(), s.bytecode.size(), s.chunk_name.c_str(),
                                    "b") != LUA_OK) {
            throw Error("cannot load the compiled Lua script '" + s.name + "': " + pop_message(L));
        }
        if (lua_pcall(L, 0, 0, 0) != LUA_OK) {
            const std::string message = "the Lua script failed while loading: " + pop_message(L);
            if (compile != nullptr) {
                throw ConfigError(s.where, message);
            }
            throw Error(s.where + ": " + message);
        }
    }

    // The functions that definitions and actions call.
    refs_.assign(setup.functions_.size(), LUA_NOREF);
    for (std::size_t i = 0; i < setup.functions_.size(); ++i) {
        const LuaSetup::Function& f = setup.functions_[i];
        auto problem = [&](const std::string& message) -> void {
            if (compile != nullptr) {
                throw ConfigError(f.where, message);
            }
            throw Error(f.where + ": " + message);
        };
        if (f.named) {
            push_path(L, f.text);
            if (!lua_isfunction(L, -1)) {
                const std::string type = luaL_typename(L, -1);
                lua_pop(L, 1);
                if (type == "nil") {
                    problem("the Lua scripts define no function '" + f.text + "'" +
                            (setup.scripts_.empty()
                                 ? std::string("; give the scripts under run.lua.scripts")
                                 : std::string()));
                }
                problem("'" + f.text + "' is a " + type + " in Lua, not a function");
            }
        } else {
            // Messages name the place through describe(); Lua's own part says "inline:<line>:".
            const std::string chunk = "=inline";
            if (compile != nullptr) {
                const std::string code = "return " + f.text;
                if (luaL_loadbufferx(L, code.data(), code.size(), chunk.c_str(), "t") != LUA_OK) {
                    problem(pop_message(L));
                }
                compile->functions_[i].bytecode = dump_top(L);
            } else if (luaL_loadbufferx(L, f.bytecode.data(), f.bytecode.size(), chunk.c_str(),
                                        "b") != LUA_OK) {
                problem(pop_message(L));
            }
            if (lua_pcall(L, 0, 1, 0) != LUA_OK) {
                problem(pop_message(L));
            }
            if (!lua_isfunction(L, -1)) {
                lua_pop(L, 1);
                problem("expected the name of a Lua function, or a function such as "
                        "\"function(x) return 2 * x end\"");
            }
        }
        refs_[i] = luaL_ref(L, LUA_REGISTRYINDEX);
    }
    mode_ = Mode::idle;
}

double LuaRuntime::evaluate(int index, std::span<const double> values,
                            const std::vector<VarRef>& inputs) noexcept {
    lua_State* L = L_;
    int n = 0;
    for (const VarRef& r : inputs) {
        n += r.size;
    }
    if (!lua_checkstack(L, n + 1)) {
        if (error_.empty()) {
            error_ = setup_->describe(index) + " has too many inputs";
        }
        return std::numeric_limits<double>::quiet_NaN();
    }
    lua_rawgeti(L, LUA_REGISTRYINDEX, refs_[static_cast<std::size_t>(index)]);
    for (const VarRef& r : inputs) {
        for (int k = 0; k < r.size; ++k) {
            lua_pushnumber(L, values[r.offset + k]);
        }
    }
    const Mode saved = mode_;
    mode_ = Mode::evaluating;
    const int status = lua_pcall(L, n, 1, 0);
    mode_ = saved;
    if (status != LUA_OK) {
        std::string message = pop_message(L);
        if (error_.empty()) {
            error_ = setup_->describe(index) + " failed: " + message;
        }
        return std::numeric_limits<double>::quiet_NaN();
    }
    double out = std::numeric_limits<double>::quiet_NaN();
    switch (lua_type(L, -1)) {
    case LUA_TNUMBER:
        out = lua_tonumber(L, -1);
        break;
    case LUA_TBOOLEAN:
        out = lua_toboolean(L, -1) ? 1.0 : 0.0;
        break;
    default:
        if (error_.empty()) {
            error_ = setup_->describe(index) + " returned " +
                     (lua_isnil(L, -1) ? std::string("nothing")
                                       : std::string("a ") + luaL_typename(L, -1)) +
                     " instead of a number";
        }
        break;
    }
    lua_pop(L, 1);
    return out;
}

double LuaRuntime::act(int index, ActionHost& host, bool controller) {
    lua_State* L = L_;
    lua_rawgeti(L, LUA_REGISTRYINDEX, refs_[static_cast<std::size_t>(index)]);
    ActionHost* saved_host = host_;
    const Mode saved_mode = mode_;
    host_ = &host;
    mode_ = Mode::acting;
    const int status = lua_pcall(L, 0, 1, 0);
    host_ = saved_host;
    mode_ = saved_mode;
    if (status != LUA_OK) {
        throw Error(setup_->describe(index) + " failed: " + pop_message(L));
    }
    double out = std::numeric_limits<double>::quiet_NaN();
    if (controller && !lua_isnil(L, -1)) {
        if (lua_type(L, -1) != LUA_TNUMBER) {
            const std::string type = luaL_typename(L, -1);
            lua_pop(L, 1);
            throw Error(setup_->describe(index) + " returned a " + type +
                        "; a controller returns the time until it runs next, or nothing");
        }
        out = lua_tonumber(L, -1);
    }
    lua_pop(L, 1);
    return out;
}

#endif

} // namespace flukt
