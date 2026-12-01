#pragma once

// The reference documentation and the JSON schema of configuration files, generated from the
// code itself: the built-in variables, and the parameters, options and outputs that each model
// and controller type declares. The command-line program writes them (flukt reference, flukt
// schema) into docs/reference.md, schema/flukt.schema.json and
// schema/flukt-vehicle.schema.json.

#include <flukt/core/variables.hpp>
#include <flukt/io/json.hpp>
#include <flukt/models/registry.hpp>

#include <string>
#include <string_view>

namespace flukt {

/// The built-in variables, as a list of {name, shape, origin, unit, description}, in the order
/// of their names.
json variable_reference();

/// All variables of a model (built-in, of its models and controllers, and its own), described
/// as variable_reference() describes the built-in ones, in the order of their names.
json variable_list(const VariableTable& vars);

/// The model and controller types of a registry, with their roles, descriptions, parameters,
/// options, outputs and states, and the integration methods.
json type_reference(const ModelRegistry& registry);

/// The reference as Markdown.
std::string reference_markdown(const ModelRegistry& registry);

/// What the reference says about one name, as `flukt reference <name>` looks it up:
/// {"query", "match", "model_types", "controller_types", "variables"}, the lists holding entries
/// as type_reference() and variable_reference() describe them. "match" says what was found:
/// - "model_type" or "controller_type": a type of that name; also for an output or parameter
///   written with a model type's name, such as "thrust.force";
/// - "variable": a built-in variable, or a component of one ("geo.velocity_ned.z");
/// - "variables": a group of built-in variables, such as "aero" (with its "title");
/// - "units" (with "units": [{"symbol", "name", "in_si_units", "prefixes"}]) or "methods";
/// - "search": the types and variables whose names or descriptions contain the text, in any
///   case;
/// - "none": nothing, with a "suggestion" if a name is close.
json reference_lookup(const ModelRegistry& registry, std::string_view query);

/// The same as Markdown: a type or variable in full, a group's table, or for a search the
/// types found with the first sentence of their descriptions and the variables found. Empty if
/// nothing matches.
std::string reference_lookup_markdown(const ModelRegistry& registry, std::string_view query);

/// A JSON Schema (draft 2020-12) of configuration files, with every model type of the registry.
/// Editors use it to complete and check configurations; Flukt's own checks remain the
/// authority.
json configuration_schema(const ModelRegistry& registry);

/// A JSON Schema (draft 2020-12) of vehicle files, with the model types of the registry that
/// describe a vehicle (not the world).
json vehicle_schema(const ModelRegistry& registry);

/// A JSON Schema (draft 2020-12) of group files (groups.md).
json group_schema();

} // namespace flukt
