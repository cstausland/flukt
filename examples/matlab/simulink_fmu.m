function altitude = simulink_fmu(options)
%SIMULINK_FMU Flukt in Simulink: NASA's F-16 as an FMU in Simulink's FMU block, its autopilot
%   told by a Step block to climb 100 ft after 5 s, as in NASA's check case 13.1.
%
%   flukt.exportFmu packs a configuration, every file it reads and Flukt into an FMU (docs/fmu.md),
%   which Simulink's FMU block (Simulink Extras, FMU Import) runs; this function builds a model
%   around it and runs it. It needs Simulink.
%
%   simulink_fmu                  % builds the model, opens it, runs it and plots the climb
%   simulink_fmu(FmiVersion=3)    % the same with FMI 3.0 (not in R2022b: its Simulink runs
%                                 % FMUs of FMI 1.0 and 2.0 only)
%   simulink_fmu(Show=false)      % without opening the model or plotting
arguments
    options.FmiVersion (1,1) double {mustBeMember(options.FmiVersion, [2, 3])} = 2
    options.Show (1,1) logical = true
end
if options.FmiVersion == 3 && isMATLABReleaseOlderThan("R2023a")
    error("flukt:usage", "Simulink in MATLAB R%s runs FMUs of FMI 1.0 and 2.0 only; " + ...
          "use FmiVersion=2.", version("-release"));
end
% The F-16 of f16.jsonc with the autopilot of its simple control system engaged from the start,
% holding the equivalent airspeed and the heading of 45 degrees, and the altitude it is given:
% the FMU's input f16_control.altCmd, in feet.
folder = tempname;
mkdir(folder);
configuration = fullfile(folder, "f16_autopilot.json");
holdPhase = struct("name", "hold", "at_start", containers.Map( ...
    {'f16_control.apOn', 'f16_control.keasCmd'}, ...
    {1, 'aero.equivalent_airspeed * 3600 / 1852'}));
config = struct("format_version", 1, ...
                "include", {{char(flukt.example("f16.jsonc"))}}, ...
                "vehicle", struct("parameters", containers.Map({'f16_control.baseChiCmd'}, {45})), ...
                "phases", {{holdPhase}});
writelines(jsonencode(config), configuration);
fmu = fullfile(folder, "f16.fmu");
flukt.exportFmu(configuration, fmu, FmiVersion=options.FmiVersion, ...
                Inputs="f16_control.altCmd", ...
                Outputs=["geo.altitude", "aero.equivalent_airspeed", "body.pitch"]);

% The model: a Step block into the FMU's input, its first output to the model's output. The
% FMU block takes the name of an FMU on MATLAB's path.
addpath(folder);
load_system("simulink_extras");
model = "flukt_f16_climb";
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
set_param(model, "Solver", "FixedStepDiscrete", "FixedStep", "0.1", "StopTime", "40");
add_block("simulink_extras/FMU Import/FMU", model + "/F-16", "Position", [200, 80, 340, 160]);
set_param(model + "/F-16", "FMUName", "f16.fmu");
add_block("simulink/Sources/Step", model + "/Altitude command (ft)", ...
          "Time", "5", "Before", "10013", "After", "10113", "Position", [40, 100, 80, 140]);
add_block("simulink/Sinks/Out1", model + "/altitude", "Position", [420, 90, 450, 110]);
add_line(model, "Altitude command (ft)/1", "F-16/1");
add_line(model, "F-16/1", "altitude/1");
for k = 2:3
    add_block("simulink/Sinks/Terminator", model + "/end" + k, "Position", [420, 70 + 40 * k, 440, 90 + 40 * k]);
    add_line(model, "F-16/" + k, "end" + k + "/1");
end
if options.Show
    open_system(model);
end

out = sim(model, "SaveOutput", "on", "SaveFormat", "Dataset", "ReturnWorkspaceOutputs", "on");
values = out.yout{1}.Values;
while isstruct(values)   % a bus, if Simulink reads the dots in the names as a structure
    fields = fieldnames(values);
    values = values.(fields{1});
end
altitude = timeseries(squeeze(values.Data) / 0.3048, values.Time, "Name", "altitude (ft)");
fprintf("Simulink flew the F-16 for %.0f s: %.1f ft at the start, %.1f ft at the end " + ...
        "(command 10113 ft).\n", altitude.Time(end), altitude.Data(1), altitude.Data(end));
if options.Show
    figure;
    plot(altitude.Time, altitude.Data, [0, 5, 5, altitude.Time(end)], [10013, 10013, 10113, 10113], "--");
    xlabel("Time (s)"); ylabel("Altitude (ft)"); legend("F-16 in Simulink", "command");
    grid on
else
    close_system(model, 0);
end
end
