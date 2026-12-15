function summary = run(file, options)
%RUN Runs a configuration or group file as `flukt run` does, inside MATLAB: writes its
%   recorders' files and the resolved configuration (<name>.resolved.json) into a folder
%   (Out=, default the current folder), and returns what the run did: a struct with ok, kind
%   ("configuration" or "group"), the run's summary (as flukt.Simulation/summary) and files.
%   Without an output, it shows what `flukt run` shows instead: the event log, the
%   integrator's statistics, the end, each recorded column's range, the files and warnings.
%
%   flukt.run("rocket.jsonc", Out="results")
%   s = flukt.run("rocket.jsonc", All=true, Format="mat");
%
%   Out        the folder for the files
%   All        also write recorders without a "file", as <recorder>.json or in Format
%   Format     json, csv, parquet or mat
%   Callbacks  the MATLAB functions that the configuration names with "callback", as for
%              flukt.Simulation.fromFile
%
%   A run that fails writes its files and then raises an error (flukt:simulation).
%
%   See also flukt.Simulation, flukt.Group.
arguments
    file {mustBeTextScalar}
    options.Out {mustBeTextScalar} = "."
    options.All (1,1) logical = false
    options.Format {mustBeTextScalar} = "json"
    options.Callbacks = struct()
end
file = string(file);
out = string(options.Out);
if out == ""
    out = ".";
end
format = string(options.Format);
if format == ""
    format = "json";
end
[~, name] = fileparts(file);

config = flukt.readJsonc(file);
if isstruct(config) && isscalar(config) && isfield(config, "kind") && ...
        (ischar(config.kind) || isstring(config.kind)) && string(config.kind) == "group"
    kind = "group";
    flight = flukt.Group.fromFile(file, Callbacks=options.Callbacks);
    prefix = "group";
else
    kind = "configuration";
    flight = flukt.Simulation.fromFile(file, Callbacks=options.Callbacks);
    prefix = "sim";
end

% A run that fails still writes its files, as flukt run does; the error comes after.
failure = [];
try
    flight.run();
catch problem
    if problem.identifier ~= "flukt:simulation"
        rethrow(problem);
    end
    failure = problem;
end
files = flukt_mex(prefix + "_write_outputs", flight.Id, char(out), options.All, ...
                  char(format), char(name + ".resolved.json"));
files = reshape(string(files), [], 1);

if nargout == 0
    fprintf("%s", flukt_mex(prefix + "_report", flight.Id, files));
else
    summary = struct("ok", isempty(failure), "kind", kind);
    details = flight.summary();
    for field = string(fieldnames(details))'
        summary.(field) = details.(field);
    end
    summary.files = files;
end
if ~isempty(failure)
    rethrow(failure);
end
end
