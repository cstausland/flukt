function outputFile = package_toolbox(toolboxFolder, output)
%PACKAGE_TOOLBOX Packs Flukt's MATLAB toolbox into a .mltbx file, for MATLAB's Add-On Manager
%   and File Exchange. toolboxFolder holds the toolbox as the builds make it
%   (bindings/matlab/CMakeLists.txt), merged from the platforms: +flukt with a MEX file and a
%   bin/<arch> folder (the FMU library) for each, examples, LICENSE and licenses. The toolbox
%   declares the platforms whose MEX files are there, and takes its version from the MEX file
%   of this one.
%   output is the file to write, or a folder to write flukt-<version>.mltbx into (default: the
%   current folder); the file written is returned. Packing needs MATLAB R2023a or later
%   (ToolboxOptions); the toolbox runs on R2022b and later.
%
%   matlab -batch "addpath('bindings/matlab'); package_toolbox('toolbox', 'dist')"
arguments
    toolboxFolder {mustBeTextScalar}
    output {mustBeTextScalar} = "."
end
toolboxFolder = string(toolboxFolder);
fprintf("MATLAB %s on %s\n", version, computer);

% The platforms: MATLAB's name for each, and its MEX file and FMU library.
platforms = struct("field", {"Win64", "Glnxa64", "Mac"}, ...
                   "mex", {"flukt_mex.mexw64", "flukt_mex.mexa64", "flukt_mex.mexmaca64"}, ...
                   "fmu", {"bin/win64/flukt_fmu.dll", "bin/glnxa64/flukt_fmu.so", ...
                           "bin/maca64/flukt_fmu.dylib"});
private = fullfile(toolboxFolder, "+flukt", "private");
present = false(size(platforms));
for k = 1:numel(platforms)
    present(k) = isfile(fullfile(private, platforms(k).mex));
    fprintf("%-8s MEX file %-20s %s, FMU library %s\n", platforms(k).field, platforms(k).mex, ...
            yesNo(present(k)), yesNo(isfile(fullfile(private, platforms(k).fmu))));
end
assert(any(present), "flukt:package", "no MEX files in %s", private);

% The version, from this platform's MEX file.
addpath(toolboxFolder);
cleanup = onCleanup(@() rmpath(toolboxFolder));
[toolboxVersion, revision] = flukt.version();
fprintf("Flukt %s (%s)\n", toolboxVersion, revision);
outputFile = string(output);
if ~endsWith(outputFile, ".mltbx")
    if ~isfolder(outputFile)
        mkdir(outputFile);
    end
    outputFile = fullfile(outputFile, "flukt-" + toolboxVersion + ".mltbx");
end

% The toolbox's identifier, the same for every version: MATLAB knows a new version of it as
% an update.
opts = matlab.addons.toolbox.ToolboxOptions(toolboxFolder, "21a1d624-05e9-4d8c-ac18-77afcc2504f8");
opts.ToolboxName = "Flukt";
opts.ToolboxVersion = toolboxVersion;
opts.Summary = "Simulation of flying rigid bodies: rockets, aircraft and orbits, set up in JSON";
opts.Description = "Flukt simulates a single rigid body in flight: aircraft, missiles, " + ...
    "rockets inside and outside the atmosphere, and satellites. The forces, models, " + ...
    "integrator, frames, flight phases, guidance and outputs are chosen in a JSON " + ...
    "configuration file. The toolbox runs Flukt's C++ library in MATLAB: simulations step " + ...
    "by step, results as tables with units, batch runs and Monte Carlo studies on all " + ...
    "cores, linear models, sensitivities, groups of simulations, and FMUs for Simulink. " + ...
    "MIT licence; source, documentation and examples at https://github.com/cstausland/flukt.";
opts.AuthorName = "cstausland";
opts.ToolboxMatlabPath = toolboxFolder;
opts.MinimumMatlabRelease = "R2022b";
opts.OutputFile = outputFile;
% The toolbox's image, which File Exchange and the Add-On Explorer show in a square: the mark.
image = fullfile(fileparts(mfilename("fullpath")), "..", "..", "brand", "mark", "png", ...
                 "flukt-mark-color-1024.png");
if isfile(image)
    opts.ToolboxImageFile = image;
end

% The platforms with a MEX file; MATLAB Online is Linux. Intel Macs (Maci64 in older
% releases) are left out: the macOS MEX file is for Apple silicon.
supported = opts.SupportedPlatforms;
for name = string(fieldnames(supported))'
    switch name
        case "Win64"
            supported.(name) = present(1);
        case {"Glnxa64", "MatlabOnline"}
            supported.(name) = present(2);
        case {"Mac", "Maca64"}
            supported.(name) = present(3);
        otherwise
            supported.(name) = false;
    end
end
opts.SupportedPlatforms = supported;
disp(opts.SupportedPlatforms);

matlab.addons.toolbox.packageToolbox(opts);
info = dir(outputFile);
fprintf("Packed %s: Flukt %s, %d files, %.1f MB\n", outputFile, toolboxVersion, ...
        numel(opts.ToolboxFiles), info.bytes / 1e6);
end

function text = yesNo(value)
if value
    text = "yes";
else
    text = "no";
end
end
