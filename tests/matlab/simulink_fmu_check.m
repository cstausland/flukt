function simulink_fmu_check(fmuFolder)
%SIMULINK_FMU_CHECK Flies the FMUs in fmuFolder in Simulink's FMU block. Each is the F-16 in
%   trimmed level flight (examples/f16.jsonc), made by `flukt fmu` or flukt.exportFmu with the
%   input f16_control.altCmd and the output geo.altitude: the altitude must hold for 10 s, as in
%   tests/python/test_fmu.py. Reports every FMU, then fails if one did. Without a folder, the
%   toolbox on MATLAB's path makes them, for FMI 2 and 3.
%   Run as: matlab -batch "addpath('tests/matlab'); simulink_fmu_check('fmus')"
fprintf("MATLAB %s on %s\n", version, computer);
if nargin == 0
    fmuFolder = tempname;
    mkdir(fmuFolder);
    info = flukt.info();
    fprintf("Flukt %s from %s\n", info.Version, info.Folder);
    for v = [2, 3]
        flukt.exportFmu(flukt.example("f16.jsonc"), fullfile(fmuFolder, "f16_fmi" + v + ".fmu"), ...
                        FmiVersion=v, Inputs="f16_control.altCmd", Outputs="geo.altitude");
    end
end
% The block is in Simulink Extras, and takes the name of an FMU on MATLAB's path.
load_system("simulink_extras");
library = "simulink_extras/FMU Import/FMU";
addpath(fmuFolder);

files = dir(fullfile(fmuFolder, "*.fmu"));
assert(~isempty(files), "no FMUs in %s", fmuFolder);
failed = strings(0);
for k = 1:numel(files)
    try
        altitude = fly(files(k).name, library);
        fprintf("%s: altitude %.3f m to %.3f m over %d steps\n", files(k).name, ...
                altitude(1), altitude(end), numel(altitude));
        % 10013 ft at the start, held within a metre (the autopilot is off; altCmd only arrives).
        assert(abs(altitude(1) - 10013 * 0.3048) < 1, "starts at %.3f m", altitude(1));
        assert(max(altitude) - min(altitude) < 1, "the altitude does not hold");
    catch e
        fprintf("%s FAILED: %s\n", files(k).name, e.message);
        failed(end + 1) = files(k).name; %#ok<AGROW>
    end
end
assert(isempty(failed), "failed: %s", strjoin(failed, ", "));
fprintf("Simulink flew every FMU.\n");
end

function altitude = fly(file, fmuBlock)
% A model of three blocks: a constant into the FMU's input, its output to the model's output.
% file is the name of an FMU on MATLAB's path.
[~, name] = fileparts(file);
model = "check_" + matlab.lang.makeValidName(name);
new_system(model);
cleanup = onCleanup(@() close_system(model, 0));
set_param(model, "Solver", "FixedStepDiscrete", "FixedStep", "0.5", "StopTime", "10");
add_block(fmuBlock, model + "/f16");
set_param(model + "/f16", "FMUName", file);
ports = get_param(model + "/f16", "Ports");
fprintf("%s: %d input(s), %d output(s)\n", name, ports(1), ports(2));
add_block("simulink/Sources/Constant", model + "/altCmd", "Value", "10013");
add_block("simulink/Sinks/Out1", model + "/altitude");
add_line(model, "altCmd/1", "f16/1");
add_line(model, "f16/1", "altitude/1");
out = sim(model, "SaveOutput", "on", "SaveFormat", "Dataset", "ReturnWorkspaceOutputs", "on");
values = out.yout{1}.Values;
if isstruct(values)   % a bus, if Simulink reads the dots in the names as a structure
    disp(values);
    leaf = values;
    while isstruct(leaf)
        fields = fieldnames(leaf);
        leaf = leaf.(fields{1});
    end
    values = leaf;
end
altitude = squeeze(values.Data);
end
