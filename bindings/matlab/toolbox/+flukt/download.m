function result = download(names, options)
%DOWNLOAD Fetches data files that Flukt does not ship, such as JPL's ephemerides, as
%   `flukt download` does: into the data folder FLUKT_DATA, else the current folder, or into
%   To. Each file is checked before it is put in place, and the paths written are returned.
%   flukt.download() lists the files it knows, or returns them as a table with an output.
%
%   flukt.download("de440s")
%   flukt.download(["eop", "space_weather"], To="data")
%
%   Configurations name the files by file name, such as "run": {"ephemerides": "de440s.bsp"};
%   a file that is not next to the configuration is looked for in the data folder FLUKT_DATA
%   (setenv("FLUKT_DATA", folder)).
arguments
    names string = strings(0, 1)
    options.To {mustBeTextScalar} = ""
end
known = struct2table(jsondecode(flukt_mex("data_files")), "AsArray", true);
for column = string(known.Properties.VariableNames)
    known.(column) = string(known.(column));
end

if isempty(names)
    if nargout > 0
        result = known;
        return
    end
    fprintf("Data files that flukt.download fetches:\n");
    for k = 1:height(known)
        fprintf("  %-14s %s\n                 %s\n", known.name(k), known.description(k), ...
                known.url(k));
    end
    fprintf("Configurations name them by file name, such as ""run"": {""ephemerides"": " + ...
            """de440s.bsp""}, or ""space_weather"": ""SW-All.csv"" in an nrlmsise00 " + ...
            "atmosphere. A file that is not next to the configuration is looked for in the " + ...
            "data folder that the environment variable FLUKT_DATA names. Fetching a file " + ...
            "again replaces it.\n");
    return
end

% Every name first, so that a wrong one fetches nothing.
wanted = zeros(numel(names), 1);
for i = 1:numel(names)
    k = find(known.name == names(i) | known.file == names(i), 1);
    if isempty(k)
        error("flukt:usage", "Unknown data file '%s'; flukt.download() lists them.", names(i));
    end
    wanted(i) = k;
end

folder = string(options.To);
if folder == ""
    folder = string(getenv("FLUKT_DATA"));
end
if folder == ""
    folder = ".";
end
if ~isfolder(folder)
    mkdir(folder);
end
web = weboptions("Timeout", 60);
written = strings(numel(wanted), 1);
for i = 1:numel(wanted)
    k = wanted(i);
    target = fullfile(folder, known.file(k));
    part = target + ".part";
    fprintf("fetching %s from %s\n", known.file(k), known.url(k));
    try
        websave(part, known.url(k), web);
    catch problem
        removeFile(part);
        error("flukt:error", "Could not fetch %s: %s", known.url(k), problem.message);
    end
    % Checked before it is put in place: a page of an error, or a file cut short, is not kept.
    try
        flukt_mex("check_data_file", char(known.name(k)), char(part));
    catch problem
        removeFile(part);
        error("flukt:error", "The file fetched from %s cannot be read: %s", known.url(k), ...
              problem.message);
    end
    [ok, message] = movefile(part, target, "f");
    if ~ok
        removeFile(part);
        error("flukt:error", "cannot write %s: %s", target, message);
    end
    fprintf("wrote %s\n", target);
    written(i) = target;
end
if getenv("FLUKT_DATA") == ""
    fprintf("To use the files from any configuration, set the environment variable " + ...
            "FLUKT_DATA to this folder: setenv(""FLUKT_DATA"", ""%s"").\n", ...
            absolute(folder));
end
if nargout > 0
    result = written;
end
end

function removeFile(file)
if isfile(file)
    delete(file);
end
end

function path = absolute(folder)
% The folder as a full path.
[ok, attributes] = fileattrib(folder);
if ok
    path = string(attributes.Name);
else
    path = string(folder);
end
end
