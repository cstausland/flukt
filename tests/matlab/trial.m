function trial(mexFolder)
%TRIAL The trial of the MATLAB toolbox (docs/design/matlab_toolbox.md): does the MEX file
%   load and run, call MATLAB functions back, and run Flukt's worker threads?
%   Run as: matlab -batch "addpath('tests/matlab'); trial('<build>/matlab')", or with no
%   folder to use the MEX file of an installed toolbox.
if nargin > 0
    addpath(mexFolder);
end
fprintf("MATLAB %s on %s\n", version, computer);
fprintf("Flukt %s, from %s\n", flukt_mex("version"), which("flukt_mex"));

% A ball thrown up over a flat Earth: its apogee, from an event, against the formula.
config = jsonencode(struct( ...
    "format_version", 1, ...
    "run", struct("central_body", "flat_earth"), ...
    "setup", struct( ...
        "initial_state", struct("velocity", struct("ned", [0 0 -20])), ...
        "variables", struct("top", struct("initial", 0)), ...
        "models", struct("gravity", struct("type", "constant")), ...
        "events", struct("apogee", struct("when", "state.velocity.z >= 0", ...
                                          "set", struct("top", "geo.altitude"))), ...
        "stop", "geo.altitude < 0")));
[values, message] = flukt_mex("run", config, ["top", "time"]);
g = 9.80665;
assert(abs(values(1) - 20^2 / (2 * g)) < 1e-9, "apogee %.12g", values(1));
fprintf("run: apogee %.6f m, landed at %.6f s (%s)\n", values(1), values(2), message);

% A MATLAB function as a callback: a drag-free ball whose gravity a MATLAB function gives.
withCallback = jsondecode(config);
withCallback.setup.variables.g_matlab = struct("callback", "gravity", "inputs", {{"time"}});
withCallback.setup.models.gravity = struct("type", "constant", "g", "g_matlab");
values = flukt_mex("callback", jsonencode(withCallback), "trial_dispatch", "top");
assert(abs(values(1) - 20^2 / (2 * 5)) < 1e-6, "apogee with g = 5: %.12g", values(1));
fprintf("callback: apogee %.6f m with g from MATLAB (%d calls)\n", values(1), trial_dispatch());

% Flukt's worker threads: many runs from different speeds, on four threads.
speeds = (10:10:200)';
batchConfig = jsondecode(config);
batchConfig.setup.variables.speed = struct("initial", 20);
batchConfig.setup.initial_state.velocity.ned = {0, 0, "-speed"};
tops = flukt_mex("batch", jsonencode(batchConfig), "speed", speeds, "top", 4);
assert(max(abs(tops - speeds.^2 / (2 * g))) < 1e-8, "batch");
fprintf("batch: %d runs on 4 threads\n", numel(tops));

% What a function handle is to the MATLAB Data API (matlab::data::ArrayType): 27 is
% HANDLE_OBJECT_REF, which C++ cannot call, so callbacks go through a MATLAB function by name.
fprintf("a function handle arrives as ArrayType %d\n", flukt_mex("type", @sin));

% Errors come back as MATLAB errors with identifiers.
try
    flukt_mex("run", '{"format_version": 1, "setup": {"stopp": 1}}', "time");
    error("trial:noError", "a wrong configuration was accepted");
catch e
    assert(e.identifier == "flukt:config", "identifier %s", e.identifier);
    fprintf("error: %s: %s\n", e.identifier, e.message);
end
fprintf("The trial passed.\n");
end
