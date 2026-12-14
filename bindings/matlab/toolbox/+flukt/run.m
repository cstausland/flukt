function summary = run(file, options)
%RUN Runs a configuration or group file with the flukt program, as `flukt run` does: writes
%   its recorders' files and the resolved configuration into a folder (Out=, default the
%   current folder), and returns what the run did (a struct, as flukt.Simulation/summary).
%   Without an output, it shows the program's report instead.
%
%   flukt.run("rocket.jsonc", Out="results")
%   s = flukt.run("rocket.jsonc", All=true, Format="mat");
%
%   Out     the folder for the files
%   All     also write recorders without a "file", as <recorder>.json or in Format
%   Format  json, csv, parquet or mat
%
%   See also flukt.Simulation, flukt.program.
arguments
    file {mustBeTextScalar}
    options.Out {mustBeTextScalar} = ""
    options.All (1,1) logical = false
    options.Format {mustBeTextScalar} = ""
end
args = ["run", string(file)];
if options.Out ~= ""
    args = [args, "--out", string(options.Out)];
end
if options.All
    args = [args, "--all"];
end
if options.Format ~= ""
    args = [args, "--format", string(options.Format)];
end
if nargout == 0
    flukt.program(args{:});
    return
end
[status, output] = runProgram([args, "--json"], false);
try
    answer = jsondecode(output);
catch
    % The program stopped without its report (it was killed, for example).
    error("flukt:program", "flukt run ended with status %d and wrote no report: %s", status, ...
          strtrim(output));
end
if isfield(answer, "error")
    % The identifiers of the toolbox's other errors: flukt:config for a configuration or file
    % that is wrong, flukt:usage for a wrong call, flukt:error for anything else.
    switch string(answer.error.kind)
        case {"configuration", "not_found"}
            id = "flukt:config";
        case "usage"
            id = "flukt:usage";
        otherwise
            id = "flukt:error";
    end
    error(id, "%s", answer.error.message);
end
if isfield(answer, "ok") && ~answer.ok
    error("flukt:simulation", "%s", answer.message);
end
if status ~= 0
    error("flukt:program", "flukt run ended with status %d", status);
end
summary = answer;
end
