#pragma once

// What a run did, for people and programs that read its outcome without reading the recordings:
// how and when it ended, its events, each recorded column's first, last, smallest and largest
// values, and warnings about what is allowed but probably not meant. `flukt run` prints it, and
// with --json writes it as JSON; in Python it is Simulation.summary() and Group.summary().

#include <flukt/core/error.hpp>
#include <flukt/io/json.hpp>

#include <string>
#include <vector>

namespace flukt {

class Group;
class Simulation;
class VariableTable;
struct Recording;
struct ResultTable;

/// A warning as JSON: {"code", "where", "message"}.
json to_json(const Warning& warning);
/// Warnings as a JSON list.
json to_json(const std::vector<Warning>& warnings);

/// The warnings of a run as far as it has gone: those of its setup (Model::warnings), and, once
/// it has ended, those its course shows:
/// - "ended_at_start": the run ended at the moment it began, by a stop condition or a phase's
///   "until" that already held.
/// - "unchanged_values": recorded values that should change in a flight never did, although
///   the flight went on: integrated values, and values the simulation computes unless they stay
///   at zero (a force that never acts, such as a tail skid's on a good landing). Values the
///   configuration defines or assigns, such as a trimmed control, are not counted.
/// - "nothing_recorded": the configuration has no recorder, so nothing of the flight is kept.
/// - "outside_envelope": the flight left the envelope of its vehicle file, where the vehicle's
///   data may not hold.
std::vector<Warning> run_warnings(const Simulation& sim);

/// The rows of a recording, and for each column its first, last, smallest and largest value,
/// the times of the smallest and largest (from the recording's "time" column, if it has one),
/// and how many values are not numbers: {"rows", "names" (the columns in recorded order),
/// "columns": {name: {"unit", "first", "last", "min", "max", "min_time", "max_time",
/// "nan_count"}}}. The smallest and largest leave out values that are not numbers; values that
/// cannot be given are null.
json recording_summary(const Recording& recording);

/// The summary of a run: {"status": "running" | "finished" | "failed", "message" (why it ended),
/// "start_time", "time" (now, the end of a run that has ended), "phase", "events": [{"time",
/// "phase", "text"}], "statistics": {"steps", "rejected_steps", "evaluations"}, "end_values":
/// {name: {"value", "unit"}} (geo.altitude, geo.speed and vehicle.mass, where the model has
/// them), "recorders": {name: recording_summary}, "warnings": [...]}.
json run_summary(const Simulation& sim);

/// The summary of a group's run: {"status", "message", "time", "events", "members": {name:
/// run_summary}, "recorders": {name: recording_summary}, "warnings"}. The warnings are the
/// group's and its members', each member's named in its "where"; a member's "nothing_recorded"
/// is left out when the group records.
json group_summary(const Group& group);

/// What `flukt run` prints after a run, from its summary (run_summary) and the files written:
/// the event log, the integrator's statistics, the end and each recorded column's range, the
/// files and the warnings. The MATLAB toolbox's flukt.run prints the same.
std::string run_report(const json& summary, const std::vector<std::string>& files);

/// The same for a group's run, from its summary (group_summary): the group's events, each
/// member's statistics (in the group's order), the group's recordings, each member's end and
/// recordings, the files and the warnings.
std::string group_report(const Group& group, const json& summary,
                         const std::vector<std::string>& files);

/// Warnings as a JSON list (to_json) in text, one line each: "Warning (code): where: message".
std::string warnings_report(const json& warnings);

/// Statistics of each number column of a table, such as the table of a Monte Carlo study:
/// {name: {"unit", "count" (of numbers), "mean", "sd" (the sample standard deviation), "min",
/// "p5", "p50", "p95", "max"}}. Percentiles interpolate linearly between the sorted values.
/// Values that are not numbers are left out; a column without numbers has nulls. The runs'
/// seeds (random.seed), which name random numbers rather than measure anything, are left out.
json table_summary(const ResultTable& table);

} // namespace flukt
