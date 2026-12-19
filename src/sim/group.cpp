#include <flukt/sim/group.hpp>

#include <flukt/core/error.hpp>
#include <flukt/core/units_json.hpp>
#include <flukt/io/files.hpp>
#include <flukt/io/output.hpp>
#include <flukt/io/sha256.hpp>
#include <flukt/frames/earth.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/math/random.hpp>
#include <flukt/math/roots.hpp>
#include <flukt/math/vec3.hpp>
#include <flukt/sim/config.hpp>
#include <flukt/sim/frames.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <exception>
#include <limits>
#include <map>
#include <atomic>
#include <set>

// Builds without threads (WebAssembly without pthreads) step members and runs one at a time.
#if !defined(__EMSCRIPTEN__) || defined(__EMSCRIPTEN_PTHREADS__)
#define FLUKT_HAVE_THREADS 1
#include <thread>
#endif

namespace flukt {

namespace {

constexpr double infinity = std::numeric_limits<double>::infinity();

/// A name of a member, pair, recorder, event or controller: a letter or underscore, then
/// letters, digits and underscores.
bool valid_identifier(std::string_view s) {
    if (s.empty() || !(std::isalpha(static_cast<unsigned char>(s[0])) || s[0] == '_')) {
        return false;
    }
    return std::all_of(s.begin(), s.end(), [](char c) {
        return std::isalnum(static_cast<unsigned char>(c)) || c == '_';
    });
}

void require_identifier(const std::string& name, const std::string& where, const char* what) {
    if (!valid_identifier(name)) {
        throw ConfigError(where, "'" + name + "' cannot be the name of a " + what +
                                     ": names start with a letter or underscore and contain only "
                                     "letters, digits and underscores");
    }
    if (name == "time") {
        throw ConfigError(where, "'time' is the group's time and cannot name a " +
                                     std::string(what));
    }
}

// The outputs of a pair of the relative geometry, in the order of their values.
struct PairOutput {
    const char* name;
    Shape shape;
    const char* unit;
    const char* description;
};
constexpr std::array<PairOutput, 11> pair_outputs{{
    {"position", Shape::vec3, "m", "Position of the target relative to the observer"},
    {"velocity", Shape::vec3, "m/s",
     "Velocity of the target relative to the observer, as seen in the frame (its derivative "
     "there)"},
    {"range", Shape::scalar, "m", "Distance from the observer to the target"},
    {"range_rate", Shape::scalar, "m/s", "Rate of the range: positive while it grows"},
    {"closing_speed", Shape::scalar, "m/s", "Minus the range rate: positive while they close"},
    {"direction", Shape::vec3, "", "Unit vector from the observer to the target"},
    {"azimuth", Shape::scalar, "rad", "Azimuth of the line of sight, atan2(y, x)"},
    {"elevation", Shape::scalar, "rad",
     "Elevation of the line of sight above the frame's xy plane: towards -z in frames whose z "
     "points down (lvlh, body), towards +z in the others"},
    {"azimuth_rate", Shape::scalar, "rad/s", "Rate of the azimuth"},
    {"elevation_rate", Shape::scalar, "rad/s", "Rate of the elevation"},
    {"line_of_sight_rate", Shape::scalar, "rad/s",
     "How fast the line of sight turns: |position x velocity| / range^2"},
}};

const char* frame_text(int frame) {
    switch (frame) {
    case 0:
        return "the observer's inertial frame";
    case 1:
        return "the central body's fixed frame";
    case 2:
        return "the observer's local orbit frame (LVLH)";
    default:
        return "the observer's body axes";
    }
}

/// Whether two numbers that should come from the same data are equal (NaN equals NaN).
bool same(double a, double b) {
    return a == b || (std::isnan(a) && std::isnan(b));
}

/// Two times a rounding apart are the same moment.
bool close(double a, double b) {
    return std::abs(a - b) <= 1e-12 * std::max(1.0, std::abs(b));
}

/// The member a group variable name starts with, or the whole name.
std::string first_part(std::string_view name) {
    return std::string(name.substr(0, name.find('.')));
}

} // namespace

class Group::MemberInputs final : public ExternalInputs {
public:
    MemberInputs(Group* group, std::size_t member) : group_(group), member_(member) {}
    void input(int index, double t, std::span<double> out) const noexcept override {
        try {
            group_->continuous_input(member_, index, t, out);
        } catch (...) {
            std::fill(out.begin(), out.end(), std::numeric_limits<double>::quiet_NaN());
        }
    }

private:
    Group* group_;
    std::size_t member_;
};

// ---------------------------------------------------------------------------------------------
// Copying

Group::Group(const Group& other) : GroupState(other), ActionHost() {
    rebind();
}

Group::Group(Group&& other) : GroupState(std::move(other)), ActionHost() {
    rebind();
}

Group& Group::operator=(const Group& other) {
    if (this != &other) {
        GroupState::operator=(other);
        rebind();
    }
    return *this;
}

Group& Group::operator=(Group&& other) {
    if (this != &other) {
        GroupState::operator=(std::move(other));
        rebind();
    }
    return *this;
}

void Group::rebind() {
    // Each copy reads its own members.
    for (std::size_t i = 0; i < members_.size(); ++i) {
        Member& m = members_[i];
        if (m.inputs) {
            m.inputs = std::make_shared<MemberInputs>(this, i);
            m.sim.set_external_inputs(m.inputs.get());
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Setup

Group Group::from_file(const std::string& path, const SetupOptions& options) {
    std::string text;
    try {
        text = options.files ? options.files->read(path, "") : DiskFileProvider().read(path, "");
    } catch (const Error& e) {
        throw ConfigError("", e.what());
    }
    // The SHA-256 of the group file's content as parsed, the same however it was given.
    const json config = parse_json(text, path);
    Group g;
    g.provenance_["group_sha256"] = sha256_hex(config.dump());
    g.build(config, parent_folder(path), options);
    return g;
}

Group Group::from_text(std::string_view text, const std::string& base_dir,
                       const SetupOptions& options) {
    const json config = parse_json(text, "the group");
    Group g;
    g.provenance_["group_sha256"] = sha256_hex(config.dump());
    g.build(config, base_dir, options);
    return g;
}

Group Group::from_config(const json& config, const std::string& base_dir,
                         const SetupOptions& options) {
    Group g;
    g.provenance_["group_sha256"] = sha256_hex(config.dump());
    g.build(config, base_dir, options);
    return g;
}

void Group::build(const json& config, const std::string& base_dir, const SetupOptions& options) {
    if (!config.is_object()) {
        throw ConfigError("", "a group file is an object with \"kind\": \"group\" and "
                              "\"members\"; found " +
                                  describe_type(config));
    }
    check_keys(config,
               {"$schema", "format_version", "kind", "description", "members", "exchange", "links",
                "relative", "events", "controllers", "stop", "record", "threads", "monte_carlo",
                "sites", "sensors", "seed", "extensions"},
               "");
    if (!config.contains("format_version") || config.at("format_version") != 1) {
        throw ConfigError("format_version", "a group file needs \"format_version\": 1");
    }
    if (config.value("kind", json()) != "group") {
        throw ConfigError("kind", "a group file has \"kind\": \"group\"");
    }
    if (config.contains("description") && !config.at("description").is_string()) {
        throw ConfigError("description", "expected text");
    }
    if (config.contains("extensions")) {
        check_extensions(config.at("extensions"), "extensions");
    }
    if (config.contains("threads")) {
        const json& t = config.at("threads");
        if (!t.is_number_integer() || t.get<int>() < 1) {
            throw ConfigError("threads", "expected a whole number of threads, 1 or more");
        }
        threads_ = t.get<int>();
    }
    if (config.contains("seed")) {
        const double s = get_number(config.at("seed"), "seed");
        if (!(s >= 0.0 && s <= rng::max_seed && s == std::floor(s))) {
            throw ConfigError("seed", "expected a whole number from 0 to 2^53 - 1");
        }
        seed_ = s;
    }
    config_ = config;

    // The members' configurations.
    if (!config.contains("members") || !config.at("members").is_object() ||
        config.at("members").empty()) {
        throw ConfigError("members", "a group needs \"members\": an object of named members, "
                                     "each {\"configuration\": \"file.jsonc\"}");
    }
    const FileProvider& files = options.files ? *options.files
                                              : static_cast<const FileProvider&>(DiskFileProvider());
    struct Given {
        json config;
        json joins;
        std::string dir;
        std::vector<std::string> inputs;  ///< Its variables that continuous links give.
        std::set<std::string> sources;    ///< The members those links read.
    };
    std::map<std::string, Given> given;
    for (const auto& item : config.at("members").items()) {
        const std::string& name = item.key();
        const std::string mw = "members." + name;
        require_identifier(name, mw, "member");
        const json& m = item.value();
        if (!m.is_object()) {
            throw ConfigError(mw, "expected an object with \"configuration\"");
        }
        check_keys(m, {"configuration", "changes", "joins"}, mw);
        if (!m.contains("configuration")) {
            throw ConfigError(mw, "a member needs \"configuration\": the file of its "
                                  "configuration, or the configuration itself");
        }
        const json& c = m.at("configuration");
        Given g;
        g.dir = base_dir;
        if (c.is_string()) {
            const std::string path = c.get<std::string>();
            std::string text;
            try {
                text = files.read(path, base_dir);
            } catch (const Error& e) {
                throw ConfigError(mw + ".configuration", e.what());
            }
            g.config = parse_json(text, path);
            g.dir = parent_folder(resolve_path(path, base_dir));
        } else if (c.is_object()) {
            g.config = c;
        } else {
            throw ConfigError(mw + ".configuration",
                              "expected the name of a configuration file, or a configuration");
        }
        if (m.contains("changes")) {
            if (!m.at("changes").is_object()) {
                throw ConfigError(mw + ".changes",
                                  "expected changes to the configuration, as an object");
            }
            g.config = merge_settings(g.config, m.at("changes"));
        }
        if (m.contains("joins")) {
            g.joins = m.at("joins");
        }
        given.emplace(name, std::move(g));
    }

    // The pairs' members, by name, for the links that read them.
    std::map<std::string, std::pair<std::string, std::string>> pair_members;
    if (config.contains("relative") && config.at("relative").is_object()) {
        for (const auto& item : config.at("relative").items()) {
            const json& p = item.value();
            if (p.is_object() && p.contains("from") && p.contains("to") &&
                p.at("from").is_string() && p.at("to").is_string()) {
                pair_members[item.key()] = {p.at("from").get<std::string>(),
                                            p.at("to").get<std::string>()};
            }
        }
    }

    // The continuous links, which decide what each member reads from others as it integrates.
    const json links = config.value("links", json::object());
    if (!links.is_object()) {
        throw ConfigError("links", "expected an object: {\"member.variable\": {\"from\": "
                                   "\"other.variable\"}}");
    }
    for (const auto& item : links.items()) {
        const json& l = item.value();
        if (!l.is_object() || !l.contains("coupling") || l.at("coupling") != "continuous") {
            continue;
        }
        const std::string lw = join_path("links", item.key());
        const std::string target = first_part(item.key());
        auto receiver = given.find(target);
        if (receiver == given.end()) {
            continue; // reported below
        }
        if (!l.contains("from") || !l.at("from").is_string()) {
            throw ConfigError(lw, "needs \"from\": the group variable whose value is passed on");
        }
        const std::string from = l.at("from").get<std::string>();
        const std::string source = first_part(from);
        std::set<std::string> sources;
        if (given.count(source) != 0) {
            sources.insert(source);
        } else if (auto p = pair_members.find(source); p != pair_members.end()) {
            sources.insert(p->second.first);
            sources.insert(p->second.second);
        } else if (config.contains("sensors") && config.at("sensors").is_object() &&
                   config.at("sensors").contains(source)) {
            throw ConfigError(lw + ".from", "a sensor's outputs change as it measures; link them "
                                            "as \"hold\", delivered as it measures");
        } else if (from != "time") {
            throw ConfigError(lw + ".from", "there is no member or pair named '" + source + "'");
        }
        if (sources.count(target) != 0) {
            throw ConfigError(lw, "a continuous link cannot read the member it goes to, which is "
                                  "being integrated as it reads; make it \"hold\"");
        }
        receiver->second.inputs.push_back(item.key().substr(target.size() + 1));
        receiver->second.sources.insert(sources.begin(), sources.end());
    }

    // The order of the members: by name, but each after the members it reads continuously.
    std::vector<std::string> order;
    std::map<std::string, int> stage;
    std::set<std::string> placed;
    while (placed.size() < given.size()) {
        bool progress = false;
        for (const auto& [name, g] : given) {
            if (placed.count(name) != 0) {
                continue;
            }
            const bool ready = std::all_of(g.sources.begin(), g.sources.end(),
                                           [&](const std::string& s) { return placed.count(s) != 0; });
            if (!ready) {
                continue;
            }
            int s = 0;
            for (const std::string& source : g.sources) {
                s = std::max(s, stage.at(source) + 1);
            }
            stage[name] = s;
            order.push_back(name);
            placed.insert(name);
            progress = true;
            break; // keep the name order among those ready
        }
        if (!progress) {
            std::string circle;
            for (const auto& [name, g] : given) {
                if (placed.count(name) == 0) {
                    circle += (circle.empty() ? "" : ", ") + name;
                }
            }
            throw ConfigError("links", "continuous links go round in a circle between " + circle +
                                           ": make one of them \"hold\"");
        }
    }

    // The members' models.
    std::vector<std::shared_ptr<const Model>> models;
    for (const std::string& name : order) {
        const Given& g = given.at(name);
        SetupOptions member_options = options;
        member_options.external_inputs = g.inputs;
        try {
            models.push_back(build_model(g.config, g.dir, member_options));
        } catch (const ConfigError& e) {
            throw ConfigError("members." + name, e.what());
        }
    }
    std::vector<bool> joins_later;
    for (const std::string& name : order) {
        joins_later.push_back(!given.at(name).joins.is_null());
    }
    if (std::all_of(joins_later.begin(), joins_later.end(), [](bool b) { return b; })) {
        throw ConfigError("members", "every member joins later; at least one must start with "
                                     "the group");
    }
    check_world(order, models, joins_later);
    options_ = options;
    for (std::size_t i = 0; i < order.size(); ++i) {
        if (!joins_later[i]) {
            epoch_ = models[i]->frames.epoch;
            break;
        }
    }

    // The group's variables: its time, the members' variables, the pairs' outputs.
    vars_.add("time", Shape::scalar, Origin::stored, "s",
              "Group time: seconds since the group's start");
    std::vector<int> bases;
    for (std::size_t i = 0; i < order.size(); ++i) {
        bases.push_back(add_member_variables(order[i], *models[i]));
    }
    auto index_of = [&](const std::string& name) -> std::optional<std::size_t> {
        const auto it = std::find(order.begin(), order.end(), name);
        if (it == order.end()) {
            return std::nullopt;
        }
        return static_cast<std::size_t>(it - order.begin());
    };
    if (config.contains("relative")) {
        const json& rel = config.at("relative");
        if (!rel.is_object()) {
            throw ConfigError("relative", "expected an object of named pairs, each {\"from\": "
                                          "member, \"to\": member, \"frame\": ...}");
        }
        for (const auto& item : rel.items()) {
            const std::string pw = "relative." + item.key();
            require_identifier(item.key(), pw, "pair");
            if (given.count(item.key()) != 0) {
                throw ConfigError(pw, "'" + item.key() + "' names a member already");
            }
            const json& p = item.value();
            if (!p.is_object()) {
                throw ConfigError(pw, "expected {\"from\": member, \"to\": member, \"frame\": ...}");
            }
            check_keys(p, {"from", "to", "frame"}, pw);
            Pair pair;
            pair.name = item.key();
            auto member_index = [&](const char* key) {
                if (!p.contains(key)) {
                    throw ConfigError(pw, std::string("needs \"") + key + "\", a member");
                }
                const std::string n = get_string(p.at(key), pw + "." + key);
                if (const auto i = index_of(n)) {
                    return *i;
                }
                throw ConfigError(pw + "." + key,
                                  "there is no member named '" + n + "'." + did_you_mean(n, order));
            };
            pair.from = member_index("from");
            pair.to = member_index("to");
            if (pair.from == pair.to) {
                throw ConfigError(pw, "a pair is two different members");
            }
            const std::string frame = p.contains("frame") ? get_string(p.at("frame"), pw + ".frame")
                                                          : std::string("inertial");
            if (frame == "inertial") {
                pair.frame = PairFrame::inertial;
            } else if (frame == "fixed") {
                pair.frame = PairFrame::fixed;
            } else if (frame == "lvlh") {
                pair.frame = PairFrame::lvlh;
                if (models[pair.from]->frames.flat()) {
                    throw ConfigError(pw + ".frame",
                                      "a flat Earth has no orbits, so no local orbit frame");
                }
            } else if (frame == "body") {
                pair.frame = PairFrame::body;
            } else {
                throw ConfigError(pw + ".frame",
                                  "expected \"inertial\", \"fixed\", \"lvlh\" or \"body\"");
            }
            add_pair_variables(pair, order);
            pairs_.push_back(std::move(pair));
        }
    }
    parse_sensors(config, order, models);
    values_.assign(static_cast<std::size_t>(vars_.value_count()), 0.0);
    for (const Site& s : sites_) {
        s.position.store(std::span<double>(values_).subspan(static_cast<std::size_t>(s.base)));
    }
    probe_ = values_;

    // Exchanges.
    if (!config.contains("exchange") || !config.at("exchange").is_object() ||
        !config.at("exchange").contains("every")) {
        throw ConfigError("exchange", "a group needs \"exchange\": {\"every\": seconds}, how often "
                                      "its members are stepped to a common time and told about "
                                      "each other");
    }
    check_keys(config.at("exchange"), {"every"}, "exchange");
    exchange_ = number_in(config.at("exchange").at("every"), "s", "exchange.every");
    if (!(exchange_ > 0.0) || !std::isfinite(exchange_)) {
        throw ConfigError("exchange.every", "expected a positive time");
    }

    // Links.
    std::vector<std::vector<std::size_t>> input_links(order.size());
    for (const auto& item : links.items()) {
        const std::string lw = join_path("links", item.key());
        const json& l = item.value();
        json from_name;
        bool continuous = false;
        if (l.is_string()) {
            from_name = l;
        } else if (l.is_object()) {
            check_keys(l, {"from", "coupling", "latency", "dropouts", "message"}, lw);
            if (!l.contains("from")) {
                throw ConfigError(lw, "needs \"from\": the group variable whose value is passed "
                                      "on");
            }
            from_name = l.at("from");
            if (l.contains("coupling")) {
                const std::string coupling = get_string(l.at("coupling"), lw + ".coupling");
                if (coupling != "hold" && coupling != "continuous") {
                    throw ConfigError(lw + ".coupling",
                                      "expected \"hold\" (passed on at each exchange and held "
                                      "until the next) or \"continuous\" (at every moment)");
                }
                continuous = coupling == "continuous";
            }
        } else {
            throw ConfigError(lw, "expected {\"from\": \"member.variable\"}");
        }
        Link link;
        link.name = item.key();
        link.continuous = continuous;
        if (l.is_object() && (l.contains("latency") || l.contains("dropouts") || l.contains("message"))) {
            if (continuous) {
                throw ConfigError(lw, "a continuous link has no latency, dropouts or message; "
                                      "they are for values sent at moments");
            }
            if (l.contains("message")) {
                link.message = get_string(l.at("message"), lw + ".message");
                require_identifier(link.message, lw + ".message", "message");
            }
            if (l.contains("latency")) {
                link.latency = number_in(l.at("latency"), "s", lw + ".latency");
                if (!(link.latency >= 0.0) || !std::isfinite(link.latency)) {
                    throw ConfigError(lw + ".latency", "expected a time, 0 or more");
                }
            }
            if (l.contains("dropouts")) {
                link.dropouts = number_in(l.at("dropouts"), "", lw + ".dropouts");
                if (!(link.dropouts >= 0.0 && link.dropouts <= 1.0)) {
                    throw ConfigError(lw + ".dropouts",
                                      "expected the fraction of values that never arrive, 0 to 1");
                }
            }
        }
        const std::size_t dot = link.name.find('.');
        const std::string target_member = link.name.substr(0, dot);
        const std::optional<std::size_t> receiver = index_of(target_member);
        if (!receiver || dot == std::string::npos) {
            throw ConfigError(lw, "a link goes to a member's stored variable, named "
                                  "\"member.variable\"; '" +
                                      target_member + "' is not a member." +
                                      did_you_mean(target_member, order));
        }
        link.member = *receiver;
        link.variable = link.name.substr(dot + 1);
        const Model& to_model = *models[link.member];
        const std::optional<VarRef> to = to_model.vars.try_resolve(link.variable);
        if (!to) {
            throw ConfigError(lw, "member '" + target_member + "' has no variable '" +
                                      link.variable + "'." +
                                      did_you_mean(link.variable, to_model.vars.names()));
        }
        const VariableInfo& to_info = to_model.vars[to->variable];
        if (continuous) {
            if (to->component >= 0) {
                throw ConfigError(lw, "a continuous link gives a whole variable, not one "
                                      "component");
            }
        } else if (to_info.origin != Origin::stored || to->offset == to_model.time_slot ||
                   to->offset == to_model.phase_time_slot) {
            throw ConfigError(lw, "a link assigns a stored variable ({\"initial\": ...}) of the "
                                  "member; '" +
                                      link.variable + "' is " +
                                      std::string(to_string(to_info.origin)));
        }
        const std::string fw = l.is_object() ? lw + ".from" : lw;
        const std::string from_text = get_string(from_name, fw);
        const std::optional<VarRef> from = vars_.try_resolve(from_text);
        if (!from) {
            throw ConfigError(fw, "there is no group variable '" + from_text +
                                      "': a member's variable with the member's name in front, "
                                      "or an output of a pair or a sensor." +
                                      did_you_mean(from_text, vars_.names()));
        }
        if (from->size != to->size) {
            throw ConfigError(fw, "'" + from_text + "' has " + std::to_string(from->size) +
                                      " values and '" + link.name + "' " +
                                      std::to_string(to->size));
        }
        // A vector in the integration frame means something else in a member that integrates
        // in another frame.
        if (const auto source = index_of(first_part(from_text))) {
            const std::string& d = vars_[from->variable].description;
            const bool in_integration_frame = d.find("integration frame") != std::string::npos;
            const bool source_inertial = models[*source]->frames.frame != IntegrationFrame::fixed;
            const bool receiver_inertial =
                models[link.member]->frames.frame != IntegrationFrame::fixed;
            if (in_integration_frame && source_inertial != receiver_inertial) {
                throw ConfigError(fw, "'" + from_text + "' is in the integration frame of '" +
                                          order[*source] + "', which is not the integration "
                                                           "frame of '" +
                                          target_member + "'; link a variable in a named frame "
                                                          "(inertial.position, a pair's outputs)");
            }
            link.sources.push_back(*source);
        } else if (from_text != "time") {
            for (const Pair& p : pairs_) {
                if (p.name == first_part(from_text)) {
                    link.sources = {p.from, p.to};
                }
            }
            for (std::size_t s = 0; s < sensors_.size(); ++s) {
                if (sensors_[s].name == first_part(from_text)) {
                    if (continuous) {
                        throw ConfigError(fw, "a sensor's outputs change as it measures; link "
                                              "them as \"hold\", delivered as it measures");
                    }
                    link.sensor = static_cast<int>(s);
                }
            }
        }
        link.from = *from;
        // The links of a message are sent at the same moments and travel alike.
        for (const Link& other : links_) {
            if (link.message.empty() || other.message != link.message) {
                continue;
            }
            if (other.sensor != link.sensor || other.latency != link.latency ||
                other.dropouts != link.dropouts) {
                throw ConfigError(lw, "the links of the message '" + link.message +
                                          "' must come from the same sensor (or all be sent "
                                          "at exchanges) with the same latency and dropouts; '" +
                                          other.name + "' differs");
            }
        }
        if (continuous) {
            input_links[link.member].push_back(links_.size());
        }
        links_.push_back(std::move(link));
    }

    // The stop condition.
    if (config.contains("stop")) {
        stop_ = Condition::compile(get_string(config.at("stop"), "stop"), vars_, "stop");
        const auto& threshold = stop_->rising_threshold();
        if (threshold && threshold->variable == vars_.find("time")) {
            stop_time_ = threshold->value;
            has_stop_time_ = true;
        } else {
            checkpoints_ = true;
        }
    }
    parse_events(config, order, models);
    parse_controllers(config, options);

    // Recorders.
    bool grid_between_exchanges = false;
    if (config.contains("record")) {
        const json& rec = config.at("record");
        if (!rec.is_object()) {
            throw ConfigError("record", "expected an object of named recorders");
        }
        for (const auto& item : rec.items()) {
            const std::string rw = "record." + item.key();
            require_identifier(item.key(), rw, "recorder");
            const json& r = item.value();
            if (!r.is_object()) {
                throw ConfigError(rw, "expected an object with \"variables\"");
            }
            check_keys(r, {"variables", "every", "file", "units"}, rw);
            if (!r.contains("variables") || !r.at("variables").is_array() ||
                r.at("variables").empty()) {
                throw ConfigError(rw, "a recorder needs \"variables\": a list of group variables");
            }
            GroupRecorder g;
            g.name = item.key();
            g.recording.name = g.name;
            std::vector<std::string> listed;
            const json& list = r.at("variables");
            for (std::size_t i = 0; i < list.size(); ++i) {
                const std::string vw = index_path(rw + ".variables", i);
                const std::string name = get_string(list[i], vw);
                const VarRef ref = vars_.resolve(name, vw);
                const VariableInfo& info = vars_[ref.variable];
                const auto& comps = VariableTable::component_names(info.shape);
                for (int k = 0; k < ref.size; ++k) {
                    g.slots.push_back(ref.offset + k);
                    g.recording.columns.push_back(
                        ref.size == 1 ? vars_.name_of(ref)
                                      : name + "." + comps[static_cast<std::size_t>(k)]);
                    g.recording.units.push_back(info.unit);
                    listed.push_back(name);
                }
            }
            g.conversions.assign(g.slots.size(), Conversion{});
            if (r.contains("units")) {
                const json& units = r.at("units");
                const std::string uw = rw + ".units";
                if (!units.is_object()) {
                    throw ConfigError(uw, "expected the units to record variables in, such as "
                                          "{\"approach.range\": \"km\"}");
                }
                for (const auto& u : units.items()) {
                    const std::string kw = join_path(uw, u.key());
                    const std::string unit = get_string(u.value(), kw);
                    bool found = false;
                    for (std::size_t c = 0; c < g.slots.size(); ++c) {
                        if (listed[c] != u.key() && g.recording.columns[c] != u.key()) {
                            continue;
                        }
                        try {
                            g.conversions[c] = conversion(g.recording.units[c], unit);
                        } catch (const Error& e) {
                            throw ConfigError(kw, std::string(e.what()) + " ('" +
                                                      g.recording.columns[c] + "' is in '" +
                                                      g.recording.units[c] + "')");
                        }
                        g.recording.units[c] = unit;
                        found = true;
                    }
                    if (!found) {
                        throw ConfigError(kw, "the recorder does not record '" + u.key() + "'");
                    }
                }
            }
            g.recording.data.assign(g.slots.size(), {});
            if (r.contains("every")) {
                g.every = number_in(r.at("every"), "s", rw + ".every");
                if (!(g.every > 0.0) || !std::isfinite(g.every)) {
                    throw ConfigError(rw + ".every", "expected a positive time");
                }
                const double n = g.every / exchange_;
                if (std::abs(n - std::round(n)) > 1e-9 * std::max(1.0, n) || n < 1.0 - 1e-9) {
                    grid_between_exchanges = true;
                }
            }
            if (r.contains("file")) {
                g.file = get_string(r.at("file"), rw + ".file");
                if (!format_of_extension(g.file)) {
                    throw ConfigError(rw + ".file", "the file's name must end in .json, .csv, "
                                                    ".parquet or .mat, which name the format to "
                                                    "write");
                }
            }
            recorders_.push_back(std::move(g));
        }
    }

    // The members, each after those it reads continuously, which its first evaluation asks.
    const bool keep_all = checkpoints_ || !events_.empty() || grid_between_exchanges ||
                          std::any_of(joins_later.begin(), joins_later.end(), [](bool b) { return b; });
    std::vector<bool> is_source(order.size(), false);
    for (const Link& l : links_) {
        if (l.continuous) {
            for (std::size_t s : l.sources) {
                is_source[s] = true;
            }
        }
    }
    input_links_ = input_links;
    members_.reserve(order.size());
    for (std::size_t i = 0; i < order.size(); ++i) {
        std::shared_ptr<ExternalInputs> inputs;
        if (!input_links[i].empty()) {
            inputs = std::make_shared<MemberInputs>(this, i);
        }
        Member member(order[i], Simulation(models[i], inputs.get()));
        member.base = bases[i];
        member.stage = stage.at(order[i]);
        member.inputs = inputs;
        member.keep_steps = keep_all || is_source[i];
        member.inertial = models[i]->frames.frame != IntegrationFrame::fixed;
        const VariableTable& v = models[i]->vars;
        auto offset = [&v](const char* n) {
            const std::optional<VarRef> r = v.try_resolve(n);
            return r ? r->offset : -1;
        };
        member.r_inertial = offset("inertial.position");
        member.v_inertial = offset("inertial.velocity");
        member.c_inertial_fixed = offset("frame.c_inertial_fixed");
        member.r_fixed = offset("geo.position_fixed");
        member.v_fixed = offset("geo.velocity_fixed");
        member.omega = offset("frame.angular_velocity");
        member.omega_rate = offset("frame.angular_acceleration");
        member.c_int_fixed = offset("frame.c_int_fixed");
        member.acceleration = offset("motion.acceleration");
        member.c_int_body = offset("body.c_int_body");
        member.body_rate = offset("state.angular_velocity");
        if (!models[i]->frames.flat()) {
            member.latitude = offset("geo.latitude");
            member.longitude = offset("geo.longitude");
        }
        member.config = given.at(order[i]).config;
        member.dir = given.at(order[i]).dir;
        member.external_inputs = given.at(order[i]).inputs;
        stages_ = std::max(stages_, member.stage + 1);
        members_.push_back(std::move(member));
    }
    // How the members that join later join.
    for (std::size_t i = 0; i < order.size(); ++i) {
        const json& j = given.at(order[i]).joins;
        if (j.is_null()) {
            continue;
        }
        const std::string jw = "members." + order[i] + ".joins";
        if (!j.is_object()) {
            throw ConfigError(jw, "expected {\"from\": member, \"release\": name} or "
                                  "{\"when\": condition, \"set\": {...}}");
        }
        if (j.contains("values")) {
            throw ConfigError(jw + ".values", "this is \"set\" since Flukt 0.4.0, as in events");
        }
        check_keys(j, {"from", "release", "when", "set"}, jw);
        Member::Join join;
        if (j.contains("release") || j.contains("from")) {
            if (!j.contains("release") || !j.contains("from") || j.contains("when")) {
                throw ConfigError(jw, "a member joins from another's release, {\"from\": "
                                      "member, \"release\": name}, or when a condition holds, "
                                      "{\"when\": condition}");
            }
            join.release = true;
            join.name = get_string(j.at("release"), jw + ".release");
            const std::string from = get_string(j.at("from"), jw + ".from");
            const auto source = index_of(from);
            if (!source || *source == i) {
                throw ConfigError(jw + ".from", "expected another member, the one that releases "
                                                "this one");
            }
            join.source = *source;
        } else if (j.contains("when")) {
            join.when = Condition::compile(get_string(j.at("when"), jw + ".when"), vars_,
                                           jw + ".when");
        } else {
            throw ConfigError(jw, "expected \"release\" and \"from\", or \"when\"");
        }
        if (j.contains("set")) {
            const json& values = j.at("set");
            if (!values.is_object()) {
                throw ConfigError(jw + ".set", "expected {\"stored variable\": expression in "
                                               "group variables}");
            }
            for (const auto& item : values.items()) {
                const std::string vw = join_path(jw + ".set", item.key());
                try {
                    (void)models[i]->start_slot(item.key());
                } catch (const Error& e) {
                    throw ConfigError(vw, e.what());
                }
                json text = item.value();
                if (text.is_number()) {
                    text = std::to_string(text.get<double>());
                }
                join.values.emplace_back(item.key(),
                                         Expression::compile(get_string(text, vw), vars_, vw));
            }
        }
        members_[i].join = std::move(join);
    }

    // Provenance.
    json provenance_members = json::object();
    for (const Member& m : members_) {
        provenance_members[m.name] = m.sim.provenance();
    }
    provenance_["members"] = provenance_members;
    if (members_.front().sim.provenance().contains("software")) {
        provenance_["software"] = members_.front().sim.provenance().at("software");
    }
    start();
}

void Group::parse_events(const json& config, const std::vector<std::string>& order,
                         const std::vector<std::shared_ptr<const Model>>& models) {
    if (!config.contains("events")) {
        return;
    }
    const json& events = config.at("events");
    if (!events.is_object()) {
        throw ConfigError("events", "expected an object of named events, each {\"when\": "
                                    "condition}");
    }
    for (const auto& item : events.items()) {
        const std::string ew = "events." + item.key();
        require_identifier(item.key(), ew, "event");
        const json& e = item.value();
        if (!e.is_object()) {
            throw ConfigError(ew, "expected {\"when\": condition}");
        }
        check_keys(e, {"when", "stop", "set", "message"}, ew);
        if (!e.contains("when")) {
            throw ConfigError(ew, "an event needs \"when\": a condition in group variables, such "
                                  "as \"approach.range < 200\"");
        }
        GroupEvent ev;
        ev.name = item.key();
        ev.when = Condition::compile(get_string(e.at("when"), ew + ".when"), vars_, ew + ".when");
        if (e.contains("stop")) {
            if (!e.at("stop").is_boolean()) {
                throw ConfigError(ew + ".stop", "expected true or false");
            }
            ev.stops = e.at("stop").get<bool>();
        }
        if (e.contains("message")) {
            ev.message = get_string(e.at("message"), ew + ".message");
        }
        if (e.contains("set")) {
            const json& set = e.at("set");
            if (!set.is_object()) {
                throw ConfigError(ew + ".set", "expected {\"member.variable\": value}");
            }
            for (const auto& s : set.items()) {
                const std::string sw = join_path(ew + ".set", s.key());
                const std::string member = first_part(s.key());
                const auto it = std::find(order.begin(), order.end(), member);
                if (it == order.end() || member.size() == s.key().size()) {
                    throw ConfigError(sw, "an event sets a member's stored variable, named "
                                          "\"member.variable\"");
                }
                const auto index = static_cast<std::size_t>(it - order.begin());
                const std::string variable = s.key().substr(member.size() + 1);
                const Model& model = *models[index];
                const std::optional<VarRef> ref = model.vars.try_resolve(variable);
                if (!ref || model.vars[ref->variable].origin != Origin::stored ||
                    ref->offset == model.time_slot || ref->offset == model.phase_time_slot) {
                    throw ConfigError(sw, "member '" + member + "' has no stored variable '" +
                                              variable + "' to set");
                }
                const json value = without_unit(s.value(), model.vars[ref->variable].unit, sw);
                GroupEvent::Set assignment{index, variable, {}};
                if (value.is_number()) {
                    assignment.values.push_back(value.get<double>());
                } else if (value.is_array()) {
                    for (const json& x : value) {
                        assignment.values.push_back(get_number(x, sw));
                    }
                }
                if (static_cast<int>(assignment.values.size()) != ref->size) {
                    throw ConfigError(sw, "expected " + std::to_string(ref->size) + " number" +
                                              (ref->size == 1 ? "" : "s"));
                }
                ev.set.push_back(std::move(assignment));
            }
        }
        if (ev.stops || !ev.set.empty()) {
            checkpoints_ = true;
        }
        events_.push_back(std::move(ev));
    }
}

void Group::parse_controllers(const json& config, const SetupOptions& options) {
    if (!config.contains("controllers")) {
        return;
    }
    const json& cs = config.at("controllers");
    if (!cs.is_object()) {
        throw ConfigError("controllers", "expected an object of named controllers, each "
                                         "{\"callback\": name, \"rate\": runs per second}");
    }
    for (const auto& item : cs.items()) {
        const std::string cw = "controllers." + item.key();
        require_identifier(item.key(), cw, "controller");
        const json& c = item.value();
        if (!c.is_object() || !c.contains("callback")) {
            throw ConfigError(cw, "a group's controller is a function of the host program: "
                                  "{\"callback\": name, \"rate\": runs per second}");
        }
        check_keys(c, {"callback", "rate", "period"}, cw);
        GroupController g;
        g.name = item.key();
        const std::string name = get_string(c.at("callback"), cw + ".callback");
        const auto found = options.callbacks ? options.callbacks->controllers.find(name)
                                             : decltype(options.callbacks->controllers.end()){};
        if (!options.callbacks || found == options.callbacks->controllers.end()) {
            throw ConfigError(cw + ".callback", "no callback controller named '" + name +
                                                    "' was given to the group");
        }
        g.function = found->second;
        if (c.contains("rate") == c.contains("period")) {
            throw ConfigError(cw, "give \"rate\" (runs per second) or \"period\" (seconds "
                                  "between runs)");
        }
        g.period = c.contains("period") ? number_in(c.at("period"), "s", cw + ".period")
                                        : 1.0 / number_in(c.at("rate"), "1/s", cw + ".rate");
        if (!(g.period > 0.0) || !std::isfinite(g.period)) {
            throw ConfigError(cw, "expected a positive rate or period");
        }
        controllers_.push_back(std::move(g));
    }
}

void Group::check_world(const std::vector<std::string>& order,
                        const std::vector<std::shared_ptr<const Model>>& models,
                        const std::vector<bool>& joins_later) const {
    const FrameSetup& a = models.front()->frames;
    for (std::size_t i = 1; i < models.size(); ++i) {
        const FrameSetup& b = models[i]->frames;
        const std::string mw = "members." + order[i];
        auto differs = [&](const std::string& what) {
            throw ConfigError(mw, "member '" + order[i] + "' differs from member '" + order[0] +
                                      "' in " + what +
                                      "; the members of a group fly in the same world");
        };
        if (a.flat() != b.flat() || a.body.name != b.body.name || !same(a.body.mu, b.body.mu) ||
            !same(a.body.ellipsoid.a, b.body.ellipsoid.a) ||
            !same(a.body.ellipsoid.f, b.body.ellipsoid.f) ||
            !same(a.body.rotation_rate, b.body.rotation_rate) || !same(a.body.j2, b.body.j2)) {
            differs("the central body (run.central_body)");
        }
        if (a.epoch.has_value() != b.epoch.has_value() ||
            (a.epoch && !joins_later[i] && b.epoch->tai.seconds_since(a.epoch->tai) != 0.0)) {
            differs("its epoch (run.epoch): members start together at the same moment");
        }
        if (a.orientation_mode() != b.orientation_mode() ||
            (a.orientation == nullptr) != (b.orientation == nullptr)) {
            differs("the orientation of the central body (run.earth_orientation)");
        }
        if (a.orientation && b.orientation) {
            for (double t : {0.0, 3600.0, 86400.0}) {
                const BodyOrientation::Values va = a.orientation->data_at(t);
                const BodyOrientation::Values vb = b.orientation->data_at(t);
                if (!same(va.ut1_minus_tai, vb.ut1_minus_tai) || !same(va.x, vb.x) ||
                    !same(va.y, vb.y) || !same(va.dx, vb.dx) || !same(va.dy, vb.dy)) {
                    differs("its Earth orientation data (run.earth_orientation)");
                }
            }
        }
        if ((a.ephemeris == nullptr) != (b.ephemeris == nullptr) ||
            (a.ephemeris && a.ephemeris->description() != b.ephemeris->description())) {
            differs("its ephemerides (run.ephemerides)");
        }
        const json ta = models.front()->resolved.at("run").value("terrain", json());
        const json tb = models[i]->resolved.at("run").value("terrain", json());
        if (ta != tb) {
            differs("its terrain (run.terrain)");
        }
    }
}

int Group::add_member_variables(const std::string& name, const Model& model) {
    const int base = vars_.value_count();
    const VariableTable& v = model.vars;
    for (int i = 0; i < v.count(); ++i) {
        const VariableInfo& info = v[i];
        const int index =
            vars_.add(name + "." + info.name, info.shape, info.origin, info.unit, info.description);
        if (vars_[index].offset != base + info.offset) {
            throw Error("internal error: the group's copy of member '" + name +
                        "' does not keep its order; please report this");
        }
    }
    return base;
}

void Group::add_pair_variables(Pair& p, const std::vector<std::string>& order) {
    p.base = vars_.value_count();
    const std::string in = std::string(", in ") + frame_text(static_cast<int>(p.frame)) +
                           " ('" + order[p.from] + "' observes '" + order[p.to] + "')";
    for (const PairOutput& o : pair_outputs) {
        const std::string_view n = o.name;
        vars_.add(p.name + "." + o.name, o.shape, Origin::computed, o.unit,
                  std::string(o.description) +
                      (o.shape == Shape::vec3 || n.starts_with("azimuth") ||
                               n.starts_with("elevation")
                           ? in
                           : std::string()));
    }
}

void Group::start() {
    time_ = 0.0;
    exchanges_ = 0;
    status_ = RunStatus{};
    for (Member& m : members_) {
        m.sim.keep_steps(m.keep_steps);
        m.joined = !m.join.has_value();
        m.offset = 0.0;
    }
    make_keys();
    refresh();
    log("start");
    check_members();
    if (!status_.running()) {
        return;
    }
    for (GroupRecorder& r : recorders_) {
        record_row(r, values_, 0.0);
    }
    act_at(true, true);
}

// ---------------------------------------------------------------------------------------------
// Running

const RunStatus& Group::run() {
    if (!stop_) {
        const bool stopping_event = std::any_of(events_.begin(), events_.end(),
                                                [](const GroupEvent& e) { return e.stops; });
        for (const Member& m : members_) {
            if (!m.sim.model().can_end && !m.ended && !stopping_event) {
                throw Error("this group never ends by itself: add \"stop\" to the group, or let "
                            "every member's run end (member '" +
                            m.name + "' never ends); or use advance_to");
            }
        }
    }
    return advance_to(infinity);
}

const RunStatus& Group::advance_to(double target) {
    while (status_.running() && time_ < target) {
        const double next_exchange = static_cast<double>(exchanges_ + 1) * exchange_;
        double t = std::min(target, next_exchange);
        for (const GroupController& c : controllers_) {
            if (c.next > time_ && c.next < t) {
                t = c.next;
            }
        }
        t = std::min(t, next_event_time());
        if (has_stop_time_ && stop_time_ > time_ && stop_time_ < t) {
            t = stop_time_;
        }
        // A time a rounding away from the next exchange is that exchange.
        if (close(t, next_exchange)) {
            t = next_exchange;
        }
        interval(t);
        if (!status_.running()) {
            break;
        }
        const bool exchange = time_ == next_exchange;
        if (exchange) {
            ++exchanges_;
        }
        act_at(exchange);
    }
    return status_;
}

void Group::step_members(double t) {
    for (int stage = 0; stage < stages_; ++stage) {
        std::vector<Member*> due;
        for (Member& m : members_) {
            if (m.stage == stage && !m.ended && m.joined) {
                due.push_back(&m);
            }
        }
        // Members that read no other continuously may step on threads of their own: they share
        // nothing while they step.
#ifdef FLUKT_HAVE_THREADS
        if (stage == 0 && threads_ > 1 && due.size() > 1) {
            const std::size_t n = std::min<std::size_t>(static_cast<std::size_t>(threads_), due.size());
            std::vector<std::thread> threads;
            std::vector<std::exception_ptr> errors(n);
            for (std::size_t k = 0; k < n; ++k) {
                threads.emplace_back([&, k] {
                    try {
                        for (std::size_t i = k; i < due.size(); i += n) {
                            due[i]->sim.advance_to(t - due[i]->offset);
                        }
                    } catch (...) {
                        errors[k] = std::current_exception();
                    }
                });
            }
            for (std::thread& th : threads) {
                th.join();
            }
            for (const std::exception_ptr& e : errors) {
                if (e) {
                    std::rethrow_exception(e);
                }
            }
            continue;
        }
#endif
        for (Member* m : due) {
            m->sim.advance_to(t - m->offset);
        }
    }
}

void Group::interval(double t1) {
    const double t0 = time_;
    std::vector<Simulation::Checkpoint> checkpoints;
    if (checkpoints_) {
        for (Member& m : members_) {
            checkpoints.push_back(m.ended || !m.joined ? Simulation::Checkpoint{}
                                                       : m.sim.checkpoint());
        }
    }
    for (Member& m : members_) {
        m.sim.forget_kept_steps();
    }
    step_members(t1);
    time_ = t1;
    refresh();
    // Members whose runs ended are told after the events: an event before the end may take
    // the members back.

    // Events and the stop condition that became true in the interval, at their times.
    struct Found {
        double time;
        int event; // -1: the stop condition
    };
    std::vector<Found> found;
    const double tolerance = 1e-12 * std::max(1.0, std::abs(t1));
    auto locate = [&](const Condition& c, double g0) {
        const double g1 = c.value(values_);
        if (c.holds(g0) || !c.holds(g1)) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        auto g = [&](double t) {
            values_at(t, probe_);
            return c.value(probe_);
        };
        if (c.is_comparison()) {
            return locate_crossing(g, t0, g0, t1, g1, c.strict(), tolerance);
        }
        return locate_switch([&](double t) { return c.holds(g(t)); }, t0, t1, tolerance);
    };
    for (std::size_t i = 0; i < events_.size(); ++i) {
        const double t = locate(events_[i].when, events_[i].g);
        if (!std::isnan(t)) {
            found.push_back({t, static_cast<int>(i)});
        }
    }
    if (stop_ && !has_stop_time_) {
        const double t = locate(*stop_, stop_g_);
        if (!std::isnan(t)) {
            found.push_back({t, -1});
        }
    }
    std::sort(found.begin(), found.end(),
              [](const Found& a, const Found& b) { return a.time < b.time; });
    // The first that acts: it stops the group or sets values, at its own time.
    std::optional<Found> acting;
    for (const Found& f : found) {
        if (f.event < 0 || events_[static_cast<std::size_t>(f.event)].stops ||
            !events_[static_cast<std::size_t>(f.event)].set.empty()) {
            acting = f;
            break;
        }
    }
    double t_end = t1;
    if (acting && acting->time < t1) {
        // Back to the start of the interval, and on to the moment it acts.
        t_end = acting->time;
        for (std::size_t i = 0; i < members_.size(); ++i) {
            if (checkpoints[i].copy) {
                members_[i].sim.return_to(checkpoints[i]);
                members_[i].ended = !members_[i].sim.status().running();
            }
        }
        step_members(t_end);
        time_ = t_end;
        refresh();
    }
    check_members();
    if (!status_.running()) {
        return;
    }
    join_members(t0, t_end);
    if (!status_.running()) {
        return;
    }
    record_grid(t0, t_end);
    for (const Found& f : found) {
        if (f.time > t_end) {
            break;
        }
        if (f.event < 0) {
            finish("stop: \"" + stop_->text() + "\"");
            return;
        }
        const GroupEvent& e = events_[static_cast<std::size_t>(f.event)];
        if (acting && f.time == acting->time && f.event == acting->event) {
            // It acts now: time_ is its time.
            if (e.stops) {
                finish(e.message.empty() ? "event '" + e.name + "': \"" + e.when.text() + "\""
                                         : e.message);
                return;
            }
            log(e.message.empty() ? "event '" + e.name + "': \"" + e.when.text() + "\""
                                  : e.message);
            for (const GroupEvent::Set& s : e.set) {
                Member& m = members_[s.member];
                if (!m.ended && m.sim.status().running()) {
                    m.sim.set_values(s.variable, s.values);
                }
            }
            refresh();
            check_members();
            break;
        }
        // An event that only tells: logged at its own time, with the values then.
        const double now = time_;
        if (!snapshot_.empty()) {
            values_at(f.time, probe_);
        }
        time_ = f.time;
        log(e.message.empty() ? "event '" + e.name + "': \"" + e.when.text() + "\"" : e.message,
            snapshot_.empty() ? std::span<const double>(values_) : std::span<const double>(probe_));
        time_ = now;
    }
}

void Group::act_at(bool exchange, bool starting) {
    // The conditions before this moment acts: what it does (a sensor that loses its target, a
    // value a link delivers) may make some of them true at this moment.
    std::vector<double> before;
    if (!starting) {
        for (const GroupEvent& e : events_) {
            before.push_back(e.when.value(values_));
        }
        for (const Member& m : members_) {
            if (!m.joined && m.join && m.join->when) {
                before.push_back(m.join->when->value(values_));
            }
        }
    }
    if (exchange) {
        for (GroupRecorder& r : recorders_) {
            if (r.every == 0.0) {
                record_row(r, values_, time_);
            }
        }
    }
    if (stop_ && has_stop_time_ && stop_->is_true(values_)) {
        finish("stop: \"" + stop_->text() + "\"");
        return;
    }
    // The group's controllers that are due, in name order.
    bool acted = false;
    for (GroupController& c : controllers_) {
        if (c.next > time_ && !close(c.next, time_)) {
            continue;
        }
        double delay = std::numeric_limits<double>::quiet_NaN();
        try {
            ActionContext context(*this);
            delay = c.function(context);
        } catch (const std::exception& e) {
            fail("the group's controller '" + c.name + "' failed: " + e.what());
            return;
        }
        if (std::isnan(delay)) {
            delay = c.period;
        }
        if (!(delay > 0.0) || !std::isfinite(delay)) {
            fail("the group's controller '" + c.name + "' asked to run again after " +
                 std::to_string(delay) + " s; that time must be positive and finite");
            return;
        }
        c.next = time_ + delay;
        acted = true;
        if (stop_asked_) {
            break;
        }
    }
    if (acted) {
        refresh();
        check_members();
        if (!status_.running()) {
            return;
        }
    }
    if (stop_asked_) {
        finish(stop_reason_.empty() ? std::string("stopped by a controller") : stop_reason_);
        return;
    }
    // The sensors that are due measure, and what they measured is sent on.
    bool measured = false;
    for (std::size_t s = 0; s < sensors_.size(); ++s) {
        Sensor& sensor = sensors_[s];
        if (sensor.next > time_ && !close(sensor.next, time_)) {
            continue;
        }
        measure(sensor);
        ++sensor.count;
        sensor.next = static_cast<double>(sensor.count) * sensor.period;
        measured = true;
        for (std::size_t l = 0; l < links_.size(); ++l) {
            if (links_[l].sensor == static_cast<int>(s)) {
                send(l, source_of(links_[l], values_), static_cast<std::uint64_t>(sensor.count - 1));
            }
        }
    }
    if (measured) {
        refresh();
        check_members();
        if (!status_.running()) {
            return;
        }
    }
    if (std::all_of(members_.begin(), members_.end(),
                    [](const Member& m) { return m.ended || !m.joined; })) {
        // When the last of them ended.
        double last = 0.0;
        for (const Member& m : members_) {
            if (m.joined) {
                last = std::max(last, m.sim.time() + m.offset);
            }
        }
        time_ = std::min(time_, last);
        values_[0] = time_;
        finish("every member's run has ended");
        return;
    }
    if (exchange) {
        apply_links();
    }
    deliver_due();
    refresh();
    check_members();
    if (!status_.running()) {
        return;
    }
    take_conditions();
    if (!status_.running() || starting) {
        return;
    }
    // The events that this moment made true, in name order, as in an interval: those that only
    // tell are logged; the first that acts stops the group or sets its values.
    std::size_t k = 0;
    bool set = false;
    for (const GroupEvent& e : events_) {
        const double g0 = before[k++];
        if (set || e.when.holds(g0) || !e.when.holds(e.g)) {
            continue;
        }
        const std::string message =
            e.message.empty() ? "event '" + e.name + "': \"" + e.when.text() + "\"" : e.message;
        if (e.stops) {
            finish(message);
            return;
        }
        log(message);
        if (!e.set.empty()) {
            set = true;
            for (const GroupEvent::Set& s : e.set) {
                Member& m = members_[s.member];
                if (!m.ended && m.sim.status().running()) {
                    m.sim.set_values(s.variable, s.values);
                }
            }
        }
    }
    // Members that join when a condition this moment made true.
    for (std::size_t i = 0; i < members_.size(); ++i) {
        Member& m = members_[i];
        if (m.joined || !m.join || !m.join->when) {
            continue;
        }
        const double g0 = before[k++];
        if (!m.join->when->holds(g0) && m.join->when->holds(m.join->g)) {
            join(i, time_, nullptr);
            if (!status_.running()) {
                return;
            }
        }
    }
    if (set) {
        refresh();
        check_members();
        if (status_.running()) {
            take_conditions();
        }
    }
}

void Group::take_conditions() {
    for (GroupEvent& e : events_) {
        e.g = e.when.value(values_);
    }
    for (Member& m : members_) {
        if (!m.joined && m.join && m.join->when) {
            m.join->g = m.join->when->value(values_);
        }
    }
    if (stop_) {
        stop_g_ = stop_->value(values_);
        if (!has_stop_time_ && stop_->holds(stop_g_)) {
            finish("stop: \"" + stop_->text() + "\"");
        }
    }
}

void Group::refresh() {
    values_[0] = time_;
    for (const Member& m : members_) {
        const std::span<const double> v = m.sim.values();
        if (m.joined) {
            std::copy(v.begin(), v.end(), values_.begin() + m.base);
        } else {
            std::fill_n(values_.begin() + m.base, v.size(), std::numeric_limits<double>::quiet_NaN());
        }
    }
    for (const Pair& p : pairs_) {
        compute_pair(p, values_);
    }
    fill_sensors(values_, time_);
}

void Group::values_at(double t, std::span<double> out, const std::vector<std::size_t>& which) {
    out[0] = t;
    auto one = [&](std::size_t i) {
        Member& m = members_[i];
        const auto size = static_cast<std::size_t>(m.sim.model().vars.value_count());
        const std::span<double> slice = out.subspan(static_cast<std::size_t>(m.base), size);
        if (!m.joined || t < m.offset) {
            std::fill(slice.begin(), slice.end(), std::numeric_limits<double>::quiet_NaN());
        } else {
            m.sim.values_at(t - m.offset, slice);
        }
    };
    if (which.empty()) {
        for (std::size_t i = 0; i < members_.size(); ++i) {
            one(i);
        }
    } else {
        for (std::size_t i : which) {
            one(i);
        }
    }
    for (const Pair& p : pairs_) {
        const bool needed =
            which.empty() || (std::find(which.begin(), which.end(), p.from) != which.end() &&
                              std::find(which.begin(), which.end(), p.to) != which.end());
        if (needed) {
            compute_pair(p, out);
        }
    }
    fill_sensors(out, t);
}

void Group::continuous_input(std::size_t member, int index, double t, std::span<double> out) {
    const Link& l = links_[input_links_[member][static_cast<std::size_t>(index)]];
    // The reader's time, in the group's. A reader that is being set up (it is not in members_
    // yet) is at the group's start.
    const double group_time = t + (member < members_.size() ? members_[member].offset : 0.0);
    if (l.sources.empty()) {
        out[0] = group_time;
        return;
    }
    values_at(group_time, probe_, l.sources);
    const auto begin = probe_.begin() + l.from.offset;
    std::copy(begin, begin + l.from.size, out.begin());
}

void Group::compute_pair(const Pair& p, std::span<double> values) const {
    const Member& o = members_[p.from];
    const Member& t = members_[p.to];
    const std::span<const double> all(values);
    auto vec = [&](const Member& m, int offset) {
        return offset < 0 ? Vec3{} : Vec3::load(all.subspan(static_cast<std::size_t>(m.base + offset)));
    };
    auto mat = [&](const Member& m, int offset) {
        return offset < 0 ? Mat3::identity()
                          : Mat3::load(all.subspan(static_cast<std::size_t>(m.base + offset)));
    };
    const Mat3 c_if = mat(o, o.c_inertial_fixed);
    const Mat3 c_intf = mat(o, o.c_int_fixed);
    // The body's rotation, in fixed components.
    const Vec3 w_f = transpose_times(c_intf, vec(o, o.omega));
    // The relative position and velocity in a frame that every member shares, and in the
    // observer's inertial and fixed frames. With an epoch, the central body's fixed frame is the
    // same for every member, whenever it joined. Without one, each member's body starts turning
    // at its own time zero, and the inertial frame is the one they share.
    Vec3 dr_f, dv_f, dr_i, dv_i;
    if (epoch_) {
        dr_f = vec(t, t.r_fixed) - vec(o, o.r_fixed);
        dv_f = vec(t, t.v_fixed) - vec(o, o.v_fixed);
        dr_i = c_if * dr_f;
        dv_i = c_if * (dv_f + cross(w_f, dr_f));
    } else {
        dr_i = vec(t, t.r_inertial) - vec(o, o.r_inertial);
        dv_i = vec(t, t.v_inertial) - vec(o, o.v_inertial);
        dr_f = transpose_times(c_if, dr_i);
        dv_f = transpose_times(c_if, dv_i) - cross(w_f, dr_f);
    }
    Vec3 r, v;
    double up = 1.0; // +1 where the frame's z points up, -1 where it points down
    switch (p.frame) {
    case PairFrame::fixed:
        r = dr_f;
        v = dv_f;
        break;
    case PairFrame::inertial:
        r = dr_i;
        v = dv_i;
        break;
    case PairFrame::lvlh: {
        const Vec3 ro = vec(o, o.r_inertial);
        const Vec3 vo = vec(o, o.v_inertial);
        const Vec3 h = cross(ro, vo);
        const double hn = norm(h);
        const double rn = norm(ro);
        const Vec3 z = ro * (-1.0 / rn);
        const Vec3 y = h * (-1.0 / hn);
        const Mat3 c = Mat3::from_columns(cross(y, z), y, z);
        // The observer's inertial acceleration, which turns the orbit's plane.
        Vec3 a = vec(o, o.acceleration);
        if (o.inertial) {
            a = c_if * transpose_times(c_intf, a);
        } else {
            const Vec3 rf = vec(o, o.r_fixed);
            const Vec3 vf = vec(o, o.v_fixed);
            const Vec3 wdot = transpose_times(c_intf, vec(o, o.omega_rate));
            a = c_if * (a + cross(w_f, vf) * 2.0 + cross(w_f, cross(w_f, rf)) + cross(wdot, rf));
        }
        // The local orbit frame turns about the orbit's normal at h / r^2, and about the radius
        // as the acceleration out of the plane turns the plane.
        const Vec3 normal = h / hn;
        const Vec3 radial = ro / rn;
        const Vec3 w_lvlh = normal * (hn / (rn * rn)) + radial * (rn * dot(a, normal) / hn);
        r = transpose_times(c, dr_i);
        v = transpose_times(c, dv_i - cross(w_lvlh, dr_i));
        up = -1.0;
        break;
    }
    case PairFrame::body: {
        const Mat3 c_ib = c_if * transpose(c_intf) * mat(o, o.c_int_body);
        const Vec3 w_body = c_ib * vec(o, o.body_rate);
        r = transpose_times(c_ib, dr_i);
        v = transpose_times(c_ib, dv_i - cross(w_body, dr_i));
        up = -1.0;
        break;
    }
    }
    const double range = norm(r);
    const double range_rate = range > 0.0 ? dot(r, v) / range : 0.0;
    const double rho2 = r.x * r.x + r.y * r.y;
    const double rho = std::sqrt(rho2);
    const double u = up * r.z;
    const double u_rate = up * v.z;
    const double rho_rate = rho > 0.0 ? (r.x * v.x + r.y * v.y) / rho : 0.0;
    double* out = values.data() + p.base;
    r.store(out);
    v.store(out + 3);
    out[6] = range;
    out[7] = range_rate;
    out[8] = -range_rate;
    (range > 0.0 ? r / range : Vec3{}).store(out + 9);
    out[12] = rho > 0.0 ? std::atan2(r.y, r.x) : 0.0;
    out[13] = range > 0.0 ? std::atan2(u, rho) : 0.0;
    out[14] = rho > 0.0 ? (r.x * v.y - r.y * v.x) / rho2 : 0.0;
    out[15] = range > 0.0 ? (u_rate * rho - u * rho_rate) / (range * range) : 0.0;
    out[16] = range > 0.0 ? norm(cross(r, v)) / (range * range) : 0.0;
}

void Group::apply_links(std::optional<std::size_t> only) {
    for (std::size_t i = 0; i < links_.size(); ++i) {
        const Link& l = links_[i];
        Member& m = members_[l.member];
        if (l.continuous || l.sensor >= 0 || m.ended || !m.joined || !m.sim.status().running() ||
            (only && l.member != *only)) {
            continue;
        }
        const bool sources_there = std::all_of(l.sources.begin(), l.sources.end(),
                                               [&](std::size_t s) { return members_[s].joined; });
        if (!sources_there) {
            continue;
        }
        send(i, source_of(l, values_), static_cast<std::uint64_t>(exchanges_));
    }
}

std::span<const double> Group::source_of(const Link& l, std::span<const double> values) {
    return values.subspan(static_cast<std::size_t>(l.from.offset), static_cast<std::size_t>(l.from.size));
}

void Group::make_keys() {
    const std::uint64_t seed = rng::seed_of(seed_);
    for (Sensor& s : sensors_) {
        s.key = rng::stream(seed, "sensor." + s.name);
    }
    for (Link& l : links_) {
        l.key = rng::stream(seed, l.message.empty() ? "link." + l.name : "message." + l.message);
    }
}

void Group::send(std::size_t index, std::span<const double> values, std::uint64_t moment) {
    const Link& l = links_[index];
    if (l.dropouts > 0.0 && rng::uniform(l.key, moment) < l.dropouts) {
        return;
    }
    if (l.latency > 0.0) {
        pending_.push_back(Delivery{index, time_ + l.latency, {values.begin(), values.end()}});
        return;
    }
    Member& m = members_[l.member];
    if (m.joined && !m.ended && m.sim.status().running()) {
        m.sim.set_values(l.variable, values);
    }
}

void Group::deliver_due() {
    // In the order they were sent.
    for (auto it = pending_.begin(); it != pending_.end();) {
        if (it->time > time_ && !close(it->time, time_)) {
            ++it;
            continue;
        }
        const Link& l = links_[it->link];
        Member& m = members_[l.member];
        if (m.joined && !m.ended && m.sim.status().running()) {
            m.sim.set_values(l.variable, it->values);
        }
        it = pending_.erase(it);
    }
}

double Group::next_event_time() const {
    double t = infinity;
    for (const Sensor& s : sensors_) {
        if (s.next > time_) {
            t = std::min(t, s.next);
        }
    }
    for (const Delivery& d : pending_) {
        if (d.time > time_) {
            t = std::min(t, d.time);
        }
    }
    return t;
}

void Group::join_members(double t0, double t_end) {
    for (std::size_t i = 0; i < members_.size(); ++i) {
        Member& m = members_[i];
        if (m.joined || !m.join) {
            continue;
        }
        Member::Join& j = *m.join;
        if (j.release) {
            const Member& source = members_[j.source];
            if (!source.joined) {
                continue;
            }
            const json& records = source.sim.releases();
            for (; j.seen < records.size(); ++j.seen) {
                const json& record = records[j.seen];
                if (record.at("name") != j.name) {
                    continue;
                }
                const double t = record.at("time").get<double>() + source.offset;
                ++j.seen;
                join(i, std::min(t, t_end), &record);
                break;
            }
        } else {
            const Condition& c = *j.when;
            const double g1 = c.value(values_);
            if (c.holds(j.g) || !c.holds(g1)) {
                continue;
            }
            auto g = [&](double t) {
                values_at(t, probe_);
                return c.value(probe_);
            };
            const double tolerance = 1e-12 * std::max(1.0, std::abs(t_end));
            const double t = c.is_comparison()
                                 ? locate_crossing(g, t0, j.g, t_end, g1, c.strict(), tolerance)
                                 : locate_switch([&](double s) { return c.holds(g(s)); }, t0,
                                                 t_end, tolerance);
            join(i, t, nullptr);
        }
        if (!status_.running()) {
            return;
        }
    }
}

void Group::join(std::size_t index, double t, const json* release) {
    Member& m = members_[index];
    // The group's values as it joins: for its start values and the values it is told.
    if (t < time_) {
        values_at(t, probe_);
    } else {
        probe_ = values_;
    }
    json config = m.config;
    if (release) {
        config["setup"]["initial_state"] = release->at("initial_state");
        if (release->contains("epoch")) {
            config["run"]["epoch"] = release->at("epoch");
        }
    } else if (epoch_) {
        config["run"]["epoch"] = epoch_->scales ? format_date(epoch_->tt.plus_seconds(t), TimeScale::tt, 9)
                                                : format_date(epoch_->utc.plus_seconds(t), TimeScale::utc, 9);
    }
    std::vector<std::pair<std::string, double>> start;
    for (const auto& [name, value] : m.join->values) {
        start.emplace_back(name, value.evaluate(probe_));
    }
    start.insert(start.end(), m.start.begin(), m.start.end());
    m.joined_config = config;
    try {
        SetupOptions o = options_;
        o.external_inputs = m.external_inputs;
        const std::shared_ptr<const Model> model = build_model(config, m.dir, o);
        if (model->vars.value_count() != m.sim.model().vars.value_count()) {
            throw Error("its variables are not those it was set up with");
        }
        m.sim = Simulation(model, start, m.inputs.get());
    } catch (const std::exception& e) {
        fail("member '" + m.name + "' could not join at " + std::to_string(t) + " s: " + e.what());
        return;
    }
    m.sim.keep_steps(m.keep_steps);
    m.offset = t;
    m.joined = true;
    m.ended = false;
    {
        const double now = time_;
        time_ = t;
        log("member '" + m.name + "' joined" +
            (release ? " from the release '" + m.join->name + "' of '" + members_[m.join->source].name + "'"
                     : std::string()));
        time_ = now;
    }
    // What it is told as it joins, then on to the end of the interval.
    for (const Link& l : links_) {
        if (l.continuous || l.member != index ||
            !std::all_of(l.sources.begin(), l.sources.end(),
                         [&](std::size_t s) { return members_[s].joined && s != index; })) {
            continue;
        }
        m.sim.set_values(l.variable, source_of(l, probe_));
    }
    m.sim.advance_to(time_ - t);
    refresh();
    check_members();
}

void Group::record_grid(double t0, double t1) {
    for (GroupRecorder& r : recorders_) {
        if (r.every == 0.0) {
            continue;
        }
        while (true) {
            const double next = static_cast<double>(r.count + 1) * r.every;
            if (next > t1 && !close(next, t1)) {
                break;
            }
            ++r.count;
            if (next <= t0 && !close(next, t1)) {
                continue;
            }
            if (close(next, t1)) {
                record_row(r, values_, t1);
            } else {
                values_at(next, probe_);
                record_row(r, probe_, next);
            }
        }
    }
}

void Group::record_row(GroupRecorder& r, std::span<const double> values, double t) {
    if (r.last_time == t && r.recording.rows() > 0) {
        return;
    }
    for (std::size_t c = 0; c < r.slots.size(); ++c) {
        const double v = values[static_cast<std::size_t>(r.slots[c])];
        r.recording.data[c].push_back(r.conversions[c].identity() ? v : r.conversions[c](v));
    }
    r.last_time = t;
}

void Group::check_members() {
    for (Member& m : members_) {
        if (m.ended || !m.joined || m.sim.status().running()) {
            continue;
        }
        m.ended = true;
        if (m.sim.status().failed()) {
            fail("member '" + m.name + "' failed: " + m.sim.status().message);
            return;
        }
        // Logged at the moment it ended, in the group's time.
        const double now = time_;
        time_ = m.sim.time() + m.offset;
        log("member '" + m.name + "' ended: " + m.sim.status().message);
        time_ = now;
    }
}

void Group::finish(const std::string& message) {
    status_ = RunStatus{RunStatus::Code::finished, message};
    log("end: " + message);
    for (GroupRecorder& r : recorders_) {
        record_row(r, values_, time_);
    }
}

void Group::fail(const std::string& message) {
    status_ = RunStatus{RunStatus::Code::failed, message};
    log("failed: " + message);
    for (GroupRecorder& r : recorders_) {
        record_row(r, values_, time_);
    }
}

void Group::log(const std::string& text) {
    log(text, values_);
}

void Group::log(const std::string& text, std::span<const double> values) {
    LogEntry e{time_, "group", text, {}};
    for (const VarRef& r : snapshot_) {
        for (int k = 0; k < r.size; ++k) {
            e.values.push_back(values[static_cast<std::size_t>(r.offset + k)]);
        }
    }
    log_.push_back(std::move(e));
}

void Group::set_snapshot_variables(const std::vector<std::string>& names) {
    std::vector<VarRef> refs;
    for (const std::string& n : names) {
        refs.push_back(resolve(n));
    }
    snapshot_ = std::move(refs);
    snapshot_names_ = names;
}

std::vector<std::string> Group::snapshot_columns() const {
    return column_names(snapshot_names_);
}

std::vector<std::string> Group::column_names(const std::vector<std::string>& names) const {
    std::vector<std::string> out;
    for (const std::string& n : names) {
        const VarRef r = resolve(n);
        const auto& comps = VariableTable::component_names(vars_[r.variable].shape);
        for (int k = 0; k < r.size; ++k) {
            out.push_back(r.size == 1 ? vars_.name_of(r)
                                      : n + "." + comps[static_cast<std::size_t>(k)]);
        }
    }
    return out;
}

std::vector<std::string> Group::column_units(const std::vector<std::string>& names) const {
    std::vector<std::string> out;
    for (const std::string& n : names) {
        const VarRef r = resolve(n);
        for (int k = 0; k < r.size; ++k) {
            out.push_back(vars_[r.variable].unit);
        }
    }
    return out;
}

// ---------------------------------------------------------------------------------------------
// Studies, saving and restoring

void Group::reset_run() {
    log_.clear();
    stop_asked_ = false;
    stop_reason_.clear();
    for (GroupRecorder& r : recorders_) {
        r.count = 0;
        r.last_time = -1.0;
        for (std::vector<double>& column : r.recording.data) {
            column.clear();
        }
    }
    for (GroupController& c : controllers_) {
        c.next = 0.0;
    }
    for (Sensor& s : sensors_) {
        s.count = 0;
        s.next = 0.0;
        s.held.assign(s.held.size(), std::numeric_limits<double>::quiet_NaN());
        s.held[10] = 0.0;
    }
    pending_.clear();
    for (Member& m : members_) {
        m.ended = false;
        if (m.join) {
            m.join->seen = 0;
            m.join->g = 0.0;
        }
    }
}

Group Group::restart(const std::vector<std::pair<std::string, double>>& start) const {
    Group g(*this);
    for (Member& m : g.members_) {
        m.start.clear();
    }
    for (const auto& [name, value] : start) {
        if (name == "random.seed") {
            g.seed_ = value;
            // Each member its own seed: the run's, told apart by the member.
            for (std::size_t k = 0; k < g.members_.size(); ++k) {
                g.members_[k].start.emplace_back(
                    "random.seed", value + 1000003.0 * static_cast<double>(k));
            }
            continue;
        }
        const std::size_t dot = name.find('.');
        Member& m = const_cast<Member&>(g.member_named(dot == std::string::npos
                                                           ? std::string_view(name)
                                                           : std::string_view(name).substr(0, dot)));
        m.start.emplace_back(name.substr(dot + 1), value);
    }
    g.reset_run();
    for (Member& m : g.members_) {
        if (!m.join) {
            m.sim = Simulation(m.sim.shared_model(), m.start, m.inputs.get());
        }
    }
    g.start();
    return g;
}

void Group::check_study(const MonteCarloSpec& spec) const {
    for (const Dispersion& d : spec.dispersions) {
        const std::string w = "monte_carlo.dispersions." + d.variable;
        if (d.variable == "random.seed") {
            continue;
        }
        const std::size_t dot = d.variable.find('.');
        try {
            if (dot == std::string::npos) {
                throw Error("a group's study disperses members' stored variables, named "
                            "\"member.variable\"");
            }
            (void)member_named(std::string_view(d.variable).substr(0, dot))
                .sim.model()
                .start_slot(d.variable.substr(dot + 1));
        } catch (const Error& e) {
            throw ConfigError(w, e.what());
        }
    }
    for (const std::vector<std::string>* names : {&spec.options.outputs, &spec.options.event_outputs}) {
        for (const std::string& n : *names) {
            if (!vars_.try_resolve(n)) {
                throw ConfigError("monte_carlo", "there is no group variable '" + n + "'." +
                                                     did_you_mean(n, vars_.names()));
            }
        }
    }
}

std::vector<BatchResult> Group::study(const MonteCarloSpec& spec) const {
    check_study(spec);
    const std::vector<Variant> variants = monte_carlo_variants(spec);
    std::vector<BatchResult> results(variants.size());
    auto run_one = [&](std::size_t i) {
        BatchResult& r = results[i];
        try {
            Group g = restart(variants[i].start_values);
            g.set_snapshot_variables(spec.options.event_outputs);
            g.advance_to(spec.options.end_time);
            r.status = g.status();
            if (r.status.running()) {
                r.status = RunStatus{RunStatus::Code::finished, "reached the end time"};
            }
            r.end_time = g.time();
            for (const std::string& n : spec.options.outputs) {
                for (double v : g.get_values(n)) {
                    r.outputs.push_back(v);
                }
            }
            r.events = g.events();
            if (spec.options.keep_recordings) {
                for (const GroupRecorder& rec : g.recorders_) {
                    r.recordings.push_back(rec.recording);
                }
            }
        } catch (const std::exception& e) {
            r.status = RunStatus{RunStatus::Code::failed, e.what()};
        }
    };
#ifdef FLUKT_HAVE_THREADS
    const unsigned hardware = std::max(1u, std::thread::hardware_concurrency());
    const std::size_t threads = std::min<std::size_t>(
        spec.options.threads > 0 ? static_cast<std::size_t>(spec.options.threads) : hardware,
        std::max<std::size_t>(1, variants.size()));
#else
    const std::size_t threads = 1;
#endif
    if (threads <= 1) {
        for (std::size_t i = 0; i < variants.size(); ++i) {
            run_one(i);
        }
        return results;
    }
#ifdef FLUKT_HAVE_THREADS
    std::atomic<std::size_t> next{0};
    std::vector<std::thread> pool;
    for (std::size_t k = 0; k < threads; ++k) {
        pool.emplace_back([&] {
            for (std::size_t i = next++; i < variants.size(); i = next++) {
                run_one(i);
            }
        });
    }
    for (std::thread& t : pool) {
        t.join();
    }
#endif
    return results;
}

namespace {

/// Numbers in a snapshot: NaN, which JSON cannot hold, as null.
json number_json(double v) {
    return std::isnan(v) ? json() : json(v);
}

json numbers_json(const std::vector<double>& values) {
    json out = json::array();
    for (double v : values) {
        out.push_back(number_json(v));
    }
    return out;
}

double json_number(const json& j) {
    return j.is_null() ? std::numeric_limits<double>::quiet_NaN() : j.get<double>();
}

std::vector<double> json_numbers(const json& j) {
    std::vector<double> out;
    for (const json& v : j) {
        out.push_back(json_number(v));
    }
    return out;
}

} // namespace

json Group::save(bool recordings) const {
    json s = json::object();
    s["format_version"] = 1;
    s["kind"] = "group snapshot";
    s["group_sha256"] = provenance_.value("group_sha256", json());
    s["time"] = time_;
    s["exchanges"] = exchanges_;
    s["status"] = {{"code", status_.running() ? "running" : status_.finished() ? "finished" : "failed"},
                   {"message", status_.message}};
    json log = json::array();
    for (const LogEntry& e : log_) {
        log.push_back({{"time", e.time}, {"phase", e.phase}, {"text", e.text},
                       {"values", numbers_json(e.values)}});
    }
    s["log"] = log;
    s["stop_g"] = number_json(stop_g_);
    json events = json::array();
    for (const GroupEvent& e : events_) {
        events.push_back(number_json(e.g));
    }
    s["events"] = events;
    json controllers = json::array();
    for (const GroupController& c : controllers_) {
        controllers.push_back(c.next);
    }
    s["controllers"] = controllers;
    json recs = json::array();
    for (const GroupRecorder& r : recorders_) {
        json data;
        if (recordings) {
            data = json::array();
            for (const std::vector<double>& column : r.recording.data) {
                data.push_back(numbers_json(column));
            }
        }
        recs.push_back({{"count", r.count}, {"last_time", r.last_time}, {"data", data}});
    }
    s["recorders"] = recs;
    s["seed"] = seed_;
    json sensors = json::array();
    for (const Sensor& x : sensors_) {
        sensors.push_back({{"count", x.count}, {"next", x.next}, {"held", numbers_json(x.held)}});
    }
    s["sensors"] = sensors;
    json pending = json::array();
    for (const Delivery& d : pending_) {
        pending.push_back({{"link", d.link}, {"time", d.time}, {"values", numbers_json(d.values)}});
    }
    s["pending"] = pending;
    json members = json::object();
    for (const Member& m : members_) {
        json one = {{"joined", m.joined}, {"offset", m.offset}, {"ended", m.ended}};
        if (m.join) {
            one["join_g"] = number_json(m.join->g);
            one["seen"] = m.join->seen;
        }
        if (m.joined) {
            if (m.join) {
                one["config"] = m.joined_config;
            }
            one["run"] = m.sim.save(recordings);
        }
        members[m.name] = one;
    }
    s["members"] = members;
    return s;
}

Group Group::restore(const json& config, const std::string& base_dir, const json& snapshot,
                     const SetupOptions& options) {
    if (!snapshot.is_object() || snapshot.value("kind", json()) != "group snapshot") {
        throw Error("this is not a saved group (\"kind\": \"group snapshot\")");
    }
    Group g = from_config(config, base_dir, options);
    if (snapshot.value("group_sha256", json()) != g.provenance_.value("group_sha256", json())) {
        throw Error("the saved group was set up from another group file");
    }
    const json& members = snapshot.at("members");
    for (std::size_t i = 0; i < g.members_.size(); ++i) {
        Member& m = g.members_[i];
        const json& one = members.at(m.name);
        m.joined = one.at("joined").get<bool>();
        m.offset = one.at("offset").get<double>();
        m.ended = one.at("ended").get<bool>();
        if (m.join) {
            m.join->g = json_number(one.at("join_g"));
            m.join->seen = one.at("seen").get<std::size_t>();
        }
        if (!m.joined) {
            continue;
        }
        std::shared_ptr<const Model> model = m.sim.shared_model();
        if (m.join) {
            m.joined_config = one.at("config");
            SetupOptions o = g.options_;
            o.external_inputs = m.external_inputs;
            model = build_model(m.joined_config, m.dir, o);
        }
        m.sim = Simulation::restore(model, one.at("run"));
        m.sim.set_external_inputs(m.inputs.get());
        m.sim.keep_steps(m.keep_steps);
    }
    g.time_ = snapshot.at("time").get<double>();
    g.exchanges_ = snapshot.at("exchanges").get<long long>();
    g.seed_ = snapshot.at("seed").get<double>();
    for (std::size_t i = 0; i < g.sensors_.size(); ++i) {
        const json& x = snapshot.at("sensors").at(i);
        Sensor& sensor = g.sensors_[i];
        sensor.count = x.at("count").get<long long>();
        sensor.next = x.at("next").get<double>();
        sensor.held = json_numbers(x.at("held"));
    }
    g.make_keys();
    g.pending_.clear();
    for (const json& d : snapshot.at("pending")) {
        g.pending_.push_back(Delivery{d.at("link").get<std::size_t>(), d.at("time").get<double>(),
                                      json_numbers(d.at("values"))});
    }
    const std::string code = snapshot.at("status").at("code").get<std::string>();
    g.status_ = RunStatus{code == "running"    ? RunStatus::Code::running
                          : code == "finished" ? RunStatus::Code::finished
                                               : RunStatus::Code::failed,
                          snapshot.at("status").at("message").get<std::string>()};
    g.log_.clear();
    for (const json& e : snapshot.at("log")) {
        g.log_.push_back(LogEntry{e.at("time").get<double>(), e.at("phase").get<std::string>(),
                                  e.at("text").get<std::string>(), json_numbers(e.at("values"))});
    }
    g.stop_g_ = json_number(snapshot.at("stop_g"));
    for (std::size_t i = 0; i < g.events_.size(); ++i) {
        g.events_[i].g = json_number(snapshot.at("events").at(i));
    }
    for (std::size_t i = 0; i < g.controllers_.size(); ++i) {
        g.controllers_[i].next = snapshot.at("controllers").at(i).get<double>();
    }
    for (std::size_t i = 0; i < g.recorders_.size(); ++i) {
        const json& r = snapshot.at("recorders").at(i);
        GroupRecorder& rec = g.recorders_[i];
        rec.count = r.at("count").get<long long>();
        rec.last_time = r.at("last_time").get<double>();
        if (!r.at("data").is_null()) {
            rec.recording.data.clear();
            for (const json& column : r.at("data")) {
                rec.recording.data.push_back(json_numbers(column));
            }
        } else {
            for (std::vector<double>& column : rec.recording.data) {
                column.clear();
            }
        }
    }
    g.refresh();
    return g;
}

// ---------------------------------------------------------------------------------------------
// Sites and sensors

namespace {

// A sensor's outputs, in the order of their values.
struct SensorOutput {
    const char* name;
    Shape shape;
    const char* unit;
    const char* description;
};
constexpr std::array<SensorOutput, 15> sensor_outputs{{
    {"position", Shape::vec3, "m", "Measured position of the target relative to the sensor, in its frame"},
    {"position_fixed", Shape::vec3, "m", "Measured position of the target, central body's fixed frame"},
    {"range", Shape::scalar, "m", "Measured range"},
    {"azimuth", Shape::scalar, "rad", "Measured azimuth, atan2(y, x) in the sensor's frame"},
    {"elevation", Shape::scalar, "rad", "Measured elevation above the sensor frame's xy plane"},
    {"range_rate", Shape::scalar, "m/s", "Measured range rate (NaN where it is not measured)"},
    {"valid", Shape::scalar, "", "1 if the last measurement saw the target, 0 if not"},
    {"age", Shape::scalar, "s", "Time since the last measurement that saw the target"},
    {"measured_at", Shape::scalar, "s", "Group time of the last measurement that saw the target"},
    {"true_position", Shape::vec3, "m", "True position of the target relative to the sensor, at the last measurement"},
    {"true_range", Shape::scalar, "m", "True range at the last measurement"},
    {"true_azimuth", Shape::scalar, "rad", "True azimuth at the last measurement"},
    {"true_elevation", Shape::scalar, "rad", "True elevation at the last measurement"},
    {"true_range_rate", Shape::scalar, "m/s", "True range rate at the last measurement"},
    {"visible", Shape::scalar, "", "1 if the target was in view at the last measurement"},
}};
constexpr std::size_t sensor_values = 3 + 3 + 4 + 3 + 3 + 5;

/// A definition of a sensor's error: a number (with a unit), or an expression in group
/// variables, in `unit`.
Expression sensor_definition(const json& given, std::string_view unit, const VariableTable& vars,
                             const std::string& where) {
    if (given.is_string()) {
        return Expression::compile(given.get<std::string>(), vars, where);
    }
    return Expression::constant(number_in(given, unit, where));
}

/// Whether the central body (an ellipsoid of radii a, a, b) is between two points of the fixed
/// frame.
bool blocked(const Vec3& from, const Vec3& to, double a, double b) {
    const double s = a / b;
    const Vec3 p{from.x, from.y, from.z * s};
    const Vec3 d{to.x - from.x, to.y - from.y, (to.z - from.z) * s};
    const double qa = dot(d, d);
    const double qb = 2.0 * dot(p, d);
    const double qc = dot(p, p) - a * a;
    const double disc = qb * qb - 4.0 * qa * qc;
    if (!(qa > 0.0) || disc <= 0.0) {
        return false;
    }
    const double root = std::sqrt(disc);
    const double u1 = (-qb - root) / (2.0 * qa);
    const double u2 = (-qb + root) / (2.0 * qa);
    constexpr double margin = 1e-9;
    return std::max(u1, margin) < std::min(u2, 1.0 - margin);
}

} // namespace

void Group::parse_sensors(const json& config, const std::vector<std::string>& order,
                          const std::vector<std::shared_ptr<const Model>>& models) {
    auto taken = [&](const std::string& name) {
        return std::find(order.begin(), order.end(), name) != order.end() ||
               std::any_of(pairs_.begin(), pairs_.end(), [&](const Pair& p) { return p.name == name; }) ||
               std::any_of(sites_.begin(), sites_.end(), [&](const Site& s) { return s.name == name; });
    };
    const FrameSetup& world = models.front()->frames;
    if (config.contains("sites")) {
        const json& sites = config.at("sites");
        if (!sites.is_object()) {
            throw ConfigError("sites", "expected an object of named sites, each {\"latitude\", "
                                       "\"longitude\", \"altitude\"}");
        }
        for (const auto& item : sites.items()) {
            const std::string sw = "sites." + item.key();
            require_identifier(item.key(), sw, "site");
            if (taken(item.key())) {
                throw ConfigError(sw, "'" + item.key() + "' names a member or a pair already");
            }
            const json& s = item.value();
            if (!s.is_object()) {
                throw ConfigError(sw, "expected {\"latitude\", \"longitude\", \"altitude\"}");
            }
            check_keys(s, {"latitude", "longitude", "altitude", "north", "east"}, sw);
            Site site;
            site.name = item.key();
            if (world.flat() && (s.contains("latitude") || s.contains("longitude"))) {
                throw ConfigError(sw, "on a flat Earth a site is placed by \"north\", \"east\" "
                                      "and \"altitude\" from the origin");
            }
            if (!world.flat() && (s.contains("north") || s.contains("east"))) {
                throw ConfigError(sw, "on a round central body a site is placed by \"latitude\", "
                                      "\"longitude\" and \"altitude\"");
            }
            if (world.flat()) {
                site.position = {s.contains("north") ? number_in(s.at("north"), "m", sw + ".north") : 0.0,
                                 s.contains("east") ? number_in(s.at("east"), "m", sw + ".east") : 0.0,
                                 -(s.contains("altitude") ? number_in(s.at("altitude"), "m", sw + ".altitude") : 0.0)};
            } else {
                if (!s.contains("latitude") || !s.contains("longitude")) {
                    throw ConfigError(sw, "a site needs \"latitude\" and \"longitude\"");
                }
                site.latitude = number_in(s.at("latitude"), "rad", sw + ".latitude");
                site.longitude = number_in(s.at("longitude"), "rad", sw + ".longitude");
                site.altitude = s.contains("altitude") ? number_in(s.at("altitude"), "m", sw + ".altitude") : 0.0;
                site.position = geodetic_to_fixed(Geodetic{site.latitude, site.longitude, site.altitude},
                                                  world.body.ellipsoid);
                site.c_fixed_ned = c_fixed_ned(site.latitude, site.longitude);
            }
            site.base = vars_.value_count();
            vars_.add(site.name + ".position_fixed", Shape::vec3, Origin::computed, "m",
                      "Position of the site, central body's fixed frame");
            sites_.push_back(std::move(site));
        }
    }
    if (!config.contains("sensors")) {
        return;
    }
    const json& sensors = config.at("sensors");
    if (!sensors.is_object()) {
        throw ConfigError("sensors", "expected an object of named sensors");
    }
    std::vector<std::pair<const json*, std::string>> given;
    for (const auto& item : sensors.items()) {
        const std::string sw = "sensors." + item.key();
        require_identifier(item.key(), sw, "sensor");
        if (taken(item.key())) {
            throw ConfigError(sw, "'" + item.key() + "' names a member, pair or site already");
        }
        const json& s = item.value();
        if (!s.is_object()) {
            throw ConfigError(sw, "expected {\"type\": \"radar\", \"on\": ..., \"observes\": ...}");
        }
        check_keys(s,
                   {"type",
                    "on",
                    "observes",
                    "rate",
                    "period",
                    "frame",
                    "position",
                    "boresight",
                    "field_of_view",
                    "min_range",
                    "max_range",
                    "elevation_mask",
                    "range_noise",
                    "azimuth_noise",
                    "elevation_noise",
                    "range_rate_noise",
                    "range_bias",
                    "azimuth_bias",
                    "elevation_bias",
                    "range_rate_bias",
                    "range_resolution",
                    "angle_resolution",
                    "detection_probability"},
                   sw);
        if (s.value("type", json("radar")) != "radar") {
            throw ConfigError(sw + ".type", "expected \"radar\": a sensor of range and direction");
        }
        Sensor sensor;
        sensor.name = item.key();
        if (!s.contains("on") || !s.contains("observes")) {
            throw ConfigError(sw, "a sensor needs \"on\" (a site or a member) and \"observes\" "
                                  "(a member)");
        }
        const std::string on = get_string(s.at("on"), sw + ".on");
        const std::string observes = get_string(s.at("observes"), sw + ".observes");
        const auto member = [&](const std::string& n) -> std::optional<std::size_t> {
            const auto it = std::find(order.begin(), order.end(), n);
            if (it == order.end()) {
                return std::nullopt;
            }
            return static_cast<std::size_t>(it - order.begin());
        };
        if (const auto m = member(on)) {
            sensor.on_site = false;
            sensor.on = *m;
            sensor.frame = Sensor::Frame::body;
        } else {
            const auto site = std::find_if(sites_.begin(), sites_.end(),
                                           [&](const Site& x) { return x.name == on; });
            if (site == sites_.end()) {
                throw ConfigError(sw + ".on", "'" + on + "' is neither a site nor a member");
            }
            sensor.on = static_cast<std::size_t>(site - sites_.begin());
        }
        const auto target = member(observes);
        if (!target || (!sensor.on_site && *target == sensor.on)) {
            throw ConfigError(sw + ".observes", "expected another member, the one it observes");
        }
        sensor.target = *target;
        if (s.contains("rate") == s.contains("period")) {
            throw ConfigError(sw, "give \"rate\" (measurements per second) or \"period\"");
        }
        sensor.period = s.contains("period") ? number_in(s.at("period"), "s", sw + ".period")
                                             : 1.0 / number_in(s.at("rate"), "1/s", sw + ".rate");
        if (!(sensor.period > 0.0) || !std::isfinite(sensor.period)) {
            throw ConfigError(sw, "expected a positive rate or period");
        }
        if (s.contains("frame")) {
            const std::string f = get_string(s.at("frame"), sw + ".frame");
            using F = Sensor::Frame;
            const std::map<std::string, F> frames{{"local", F::local}, {"fixed", F::fixed},
                                                  {"inertial", F::inertial}, {"body", F::body},
                                                  {"lvlh", F::lvlh}};
            const auto it = frames.find(f);
            if (it == frames.end() || (sensor.on_site && it->second != F::local && it->second != F::fixed)) {
                throw ConfigError(sw + ".frame", sensor.on_site
                                                     ? "a site's sensor measures in \"local\" "
                                                       "(north-east-down) or \"fixed\" axes"
                                                     : "expected \"body\", \"local\", \"lvlh\", "
                                                       "\"inertial\" or \"fixed\"");
            }
            sensor.frame = it->second;
            if (sensor.frame == F::lvlh && world.flat()) {
                throw ConfigError(sw + ".frame", "a flat Earth has no orbits, so no local orbit frame");
            }
        }
        if (s.contains("position")) {
            if (sensor.on_site) {
                throw ConfigError(sw + ".position", "a site's sensor is at the site");
            }
            const json v = without_unit(s.at("position"), "m", sw + ".position");
            if (!v.is_array() || v.size() != 3) {
                throw ConfigError(sw + ".position", "expected where it is on the member: three "
                                                    "numbers, body frame");
            }
            sensor.offset = {get_number(v[0], sw), get_number(v[1], sw), get_number(v[2], sw)};
        }
        if (s.contains("boresight")) {
            const json& v = s.at("boresight");
            if (!v.is_array() || v.size() != 3) {
                throw ConfigError(sw + ".boresight", "expected a direction: three numbers");
            }
            sensor.boresight = {get_number(v[0], sw), get_number(v[1], sw), get_number(v[2], sw)};
            if (!(norm(sensor.boresight) > 0.0)) {
                throw ConfigError(sw + ".boresight", "a direction cannot be zero");
            }
            sensor.boresight = sensor.boresight / norm(sensor.boresight);
        }
        if (s.contains("field_of_view")) {
            sensor.field_of_view = number_in(s.at("field_of_view"), "rad", sw + ".field_of_view");
        }
        if (s.contains("min_range")) {
            sensor.min_range = number_in(s.at("min_range"), "m", sw + ".min_range");
        }
        if (s.contains("max_range")) {
            sensor.max_range = number_in(s.at("max_range"), "m", sw + ".max_range");
        }
        if (s.contains("elevation_mask")) {
            sensor.has_mask = true;
            sensor.elevation_mask = number_in(s.at("elevation_mask"), "rad", sw + ".elevation_mask");
        }
        const char* biases[] = {"range_bias", "azimuth_bias", "elevation_bias", "range_rate_bias"};
        const char* units[] = {"m", "rad", "rad", "m/s"};
        for (std::size_t k = 0; k < 4; ++k) {
            if (s.contains(biases[k])) {
                sensor.bias[k] = number_in(s.at(biases[k]), units[k], sw + "." + biases[k]);
            }
        }
        if (s.contains("range_resolution")) {
            sensor.range_resolution = number_in(s.at("range_resolution"), "m", sw + ".range_resolution");
        }
        if (s.contains("angle_resolution")) {
            sensor.angle_resolution = number_in(s.at("angle_resolution"), "rad", sw + ".angle_resolution");
        }
        sensor.base = vars_.value_count();
        const std::string frame_name[] = {"local north-east-down", "fixed", "inertial", "body", "local orbit (LVLH)"};
        for (const SensorOutput& o : sensor_outputs) {
            vars_.add(sensor.name + "." + o.name, o.shape, Origin::computed, o.unit,
                      std::string(o.description) + " (sensor '" + sensor.name + "' on '" + on +
                          "' observing '" + observes + "', " +
                          frame_name[static_cast<int>(sensor.frame)] + " axes)");
        }
        sensor.held.assign(sensor_values, std::numeric_limits<double>::quiet_NaN());
        sensor.held[10] = 0.0; // not valid
        sensors_.push_back(std::move(sensor));
        given.emplace_back(&s, sw);
    }
    // The errors may depend on any sensor's outputs, so they are read once all are known.
    for (std::size_t i = 0; i < sensors_.size(); ++i) {
        const json& s = *given[i].first;
        const std::string& sw = given[i].second;
        const char* sds[] = {"range_noise", "azimuth_noise", "elevation_noise", "range_rate_noise"};
        const char* units[] = {"m", "rad", "rad", "m/s"};
        for (std::size_t k = 0; k < 4; ++k) {
            if (s.contains(sds[k])) {
                sensors_[i].sd[k] = sensor_definition(s.at(sds[k]), units[k], vars_, sw + "." + sds[k]);
            }
        }
        if (s.contains("detection_probability")) {
            sensors_[i].detection = sensor_definition(s.at("detection_probability"), "", vars_,
                                                      sw + ".detection_probability");
        }
    }
}

void Group::measure(Sensor& s) {
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    double* out = values_.data() + s.base;
    const Member& t = members_[s.target];
    const bool on_member = !s.on_site;
    if (!t.joined || (on_member && !members_[s.on].joined)) {
        s.held[10] = 0.0;
        s.held[20] = 0.0;
        std::copy(s.held.begin(), s.held.end(), out);
        return;
    }
    const std::span<const double> all(values_);
    auto vec = [&](const Member& m, int offset) {
        return offset < 0 ? Vec3{} : Vec3::load(all.subspan(static_cast<std::size_t>(m.base + offset)));
    };
    auto mat = [&](const Member& m, int offset) {
        return offset < 0 ? Mat3::identity()
                          : Mat3::load(all.subspan(static_cast<std::size_t>(m.base + offset)));
    };
    // Where the sensor is, how it moves (fixed frame), and its axes in the fixed frame.
    Vec3 r_s, v_s;
    Mat3 axes = Mat3::identity();
    if (s.on_site) {
        const Site& site = sites_[s.on];
        r_s = site.position;
        if (s.frame == Sensor::Frame::local) {
            axes = site.c_fixed_ned;
        }
    } else {
        const Member& m = members_[s.on];
        const Mat3 c_intf = mat(m, m.c_int_fixed);
        const Mat3 c_fixed_body = transpose(c_intf) * mat(m, m.c_int_body);
        // The body's rotation relative to the central body, body frame.
        const Vec3 w_body = vec(m, m.body_rate) - transpose_times(mat(m, m.c_int_body), vec(m, m.omega));
        r_s = vec(m, m.r_fixed) + c_fixed_body * s.offset;
        v_s = vec(m, m.v_fixed) + c_fixed_body * cross(w_body, s.offset);
        switch (s.frame) {
        case Sensor::Frame::body:
            axes = c_fixed_body;
            break;
        case Sensor::Frame::local:
            axes = m.latitude < 0 ? Mat3::identity()
                                  : c_fixed_ned(values_[static_cast<std::size_t>(m.base + m.latitude)],
                                                values_[static_cast<std::size_t>(m.base + m.longitude)]);
            break;
        case Sensor::Frame::inertial:
            axes = transpose(mat(m, m.c_inertial_fixed));
            break;
        case Sensor::Frame::lvlh: {
            const Vec3 ro = vec(m, m.r_inertial);
            const Vec3 vo = vec(m, m.v_inertial);
            const Vec3 h = cross(ro, vo);
            const Vec3 z = ro * (-1.0 / norm(ro));
            const Vec3 y = h * (-1.0 / norm(h));
            axes = transpose(mat(m, m.c_inertial_fixed)) * Mat3::from_columns(cross(y, z), y, z);
            break;
        }
        case Sensor::Frame::fixed:
            break;
        }
    }
    const Vec3 r_t = vec(t, t.r_fixed);
    const Vec3 dr = r_t - r_s;
    const Vec3 dv = vec(t, t.v_fixed) - v_s;
    const Vec3 p = transpose_times(axes, dr);
    const double up = (s.frame == Sensor::Frame::fixed || s.frame == Sensor::Frame::inertial) ? 1.0 : -1.0;
    const double range = norm(dr);
    const double rho = std::hypot(p.x, p.y);
    const double azimuth = std::atan2(p.y, p.x);
    const double elevation = std::atan2(up * p.z, rho);
    const double range_rate = range > 0.0 ? dot(dr, dv) / range : 0.0;
    // The truth, which the errors may depend on.
    p.store(out + 13);
    out[16] = range;
    out[17] = azimuth;
    out[18] = elevation;
    out[19] = range_rate;
    // Whether it sees the target.
    bool visible = range > 0.0 && range >= s.min_range && (s.max_range <= 0.0 || range <= s.max_range);
    if (s.has_mask && elevation < s.elevation_mask) {
        visible = false;
    }
    if (s.field_of_view >= 0.0 && range > 0.0 &&
        std::acos(std::clamp(dot(p, s.boresight) / range, -1.0, 1.0)) > s.field_of_view) {
        visible = false;
    }
    const FrameSetup& world = t.sim.model().frames;
    if (visible && !world.flat() &&
        blocked(r_s, r_t, world.body.ellipsoid.a, world.body.ellipsoid.b())) {
        visible = false;
    }
    out[20] = visible ? 1.0 : 0.0;
    const auto k = static_cast<std::uint64_t>(s.count);
    bool detected = visible;
    if (detected && s.detection) {
        detected = rng::uniform(rng::substream(s.key, 4), k) < s.detection->evaluate(values_);
    }
    if (detected) {
        auto noisy = [&](std::size_t q, double truth, double resolution) {
            double x = truth + s.bias[q];
            if (s.sd[q]) {
                x += s.sd[q]->evaluate(values_) * rng::normal(rng::substream(s.key, q), k);
            }
            if (resolution > 0.0) {
                x = resolution * std::round(x / resolution);
            }
            return x;
        };
        const double rm = noisy(0, range, s.range_resolution);
        const double am = noisy(1, azimuth, s.angle_resolution);
        const double em = noisy(2, elevation, s.angle_resolution);
        const double rrm = s.sd[3] ? noisy(3, range_rate, 0.0) : nan;
        const Vec3 pm{rm * std::cos(em) * std::cos(am), rm * std::cos(em) * std::sin(am),
                      up * rm * std::sin(em)};
        pm.store(out);
        (r_s + axes * pm).store(out + 3);
        out[6] = rm;
        out[7] = am;
        out[8] = em;
        out[9] = rrm;
        out[10] = 1.0;
        out[12] = time_;
    } else {
        // What it measured last holds.
        std::copy(s.held.begin(), s.held.begin() + 10, out);
        out[10] = 0.0;
        out[12] = s.held[12];
    }
    out[11] = std::isnan(out[12]) ? nan : time_ - out[12];
    s.held.assign(out, out + sensor_values);
}

void Group::fill_sensors(std::span<double> values, double t) const {
    for (const Sensor& s : sensors_) {
        double* out = values.data() + s.base;
        std::copy(s.held.begin(), s.held.end(), out);
        out[11] = std::isnan(s.held[12]) ? std::numeric_limits<double>::quiet_NaN() : t - s.held[12];
    }
}

// ---------------------------------------------------------------------------------------------
// Controllers

std::optional<std::size_t> Group::member_of(const VarRef& ref) const {
    for (std::size_t i = 0; i < members_.size(); ++i) {
        const Member& m = members_[i];
        const int size = m.sim.model().vars.value_count();
        if (ref.offset >= m.base && ref.offset < m.base + size) {
            return i;
        }
    }
    return std::nullopt;
}

std::span<const double> Group::action_read(const VarRef& ref) {
    return std::span<const double>(values_).subspan(static_cast<std::size_t>(ref.offset),
                                                    static_cast<std::size_t>(ref.size));
}

void Group::action_write(const VarRef& ref, std::span<const double> values) {
    const std::optional<std::size_t> i = member_of(ref);
    if (!i) {
        throw Error("a group's controller assigns members' stored variables, not '" +
                    vars_.name_of(ref) + "'");
    }
    Member& m = members_[*i];
    if (m.ended || !m.sim.status().running()) {
        return;
    }
    const std::string name = vars_.name_of(ref);
    m.sim.set_values(std::string_view(name).substr(m.name.size() + 1), values);
}

// ---------------------------------------------------------------------------------------------
// Access

std::vector<std::string> Group::member_names() const {
    std::vector<std::string> out;
    for (const Member& m : members_) {
        out.push_back(m.name);
    }
    return out;
}

const Group::Member& Group::member_named(std::string_view name) const {
    for (const Member& m : members_) {
        if (m.name == name) {
            return m;
        }
    }
    throw Error("there is no member named '" + std::string(name) + "'." +
                did_you_mean(name, member_names()));
}

Simulation& Group::member(std::string_view name) {
    return const_cast<Member&>(member_named(name)).sim;
}

const Simulation& Group::member(std::string_view name) const {
    return member_named(name).sim;
}

VarRef Group::resolve(std::string_view name) const {
    const std::optional<VarRef> r = vars_.try_resolve(name);
    if (!r) {
        throw Error("there is no group variable '" + std::string(name) + "'." +
                    did_you_mean(name, vars_.names()));
    }
    return *r;
}

double Group::get(std::string_view name) const {
    const VarRef r = resolve(name);
    if (r.size != 1) {
        throw Error("'" + std::string(name) + "' has " + std::to_string(r.size) +
                    " values; use get_values");
    }
    return values_[static_cast<std::size_t>(r.offset)];
}

std::vector<double> Group::get_values(std::string_view name) const {
    const VarRef r = resolve(name);
    const auto begin = values_.begin() + r.offset;
    return {begin, begin + r.size};
}

void Group::set(std::string_view name, double value) {
    set_values(name, std::span<const double>(&value, 1));
}

void Group::set_values(std::string_view name, std::span<const double> values) {
    const std::size_t dot = name.find('.');
    if (dot == std::string_view::npos) {
        throw Error("a group assigns members' stored variables, named \"member.variable\"");
    }
    Member& m = const_cast<Member&>(member_named(name.substr(0, dot)));
    m.sim.set_values(name.substr(dot + 1), values);
    refresh();
    check_members();
}

std::vector<std::string> Group::recorder_names() const {
    std::vector<std::string> out;
    for (const GroupRecorder& r : recorders_) {
        out.push_back(r.name);
    }
    return out;
}

const Recording& Group::results(std::string_view recorder) const {
    for (const GroupRecorder& r : recorders_) {
        if (r.name == recorder) {
            return r.recording;
        }
    }
    throw Error("there is no group recorder named '" + std::string(recorder) + "'." +
                did_you_mean(recorder, recorder_names()));
}

std::string Group::recorder_file(std::string_view recorder) const {
    for (const GroupRecorder& r : recorders_) {
        if (r.name == recorder) {
            return r.file;
        }
    }
    throw Error("there is no group recorder named '" + std::string(recorder) + "'." +
                did_you_mean(recorder, recorder_names()));
}

ResultTable Group::recording_table(std::string_view recorder) const {
    const Recording& r = results(recorder);
    ResultTable t;
    t.name = r.name;
    t.notes = {"group recorder: " + r.name};
    t.provenance = provenance_;
    for (std::size_t c = 0; c < r.columns.size(); ++c) {
        ResultColumn column;
        column.name = r.columns[c];
        column.unit = c < r.units.size() ? r.units[c] : std::string();
        column.numbers = r.data[c];
        t.columns.push_back(std::move(column));
    }
    return t;
}

std::string Group::recording(std::string_view recorder, FileFormat format) const {
    return encode(recording_table(recorder), format);
}

void Group::write_recording(std::string_view recorder, const std::string& path) const {
    write_binary_file(path, recording(recorder, format_of(path)));
}

json Group::resolved_config() const {
    json out = config_;
    out["provenance"] = provenance_;
    return out;
}

} // namespace flukt
