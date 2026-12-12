function report = exportFmu(configuration, output, options)
%EXPORTFMU Packs a configuration, every file it reads and Flukt into a Functional Mock-up Unit
%   for co-simulation (FMI 2.0 or 3.0; docs/fmu.md), for Simulink's FMU block (Simulink
%   Extras, FMU Import) and the other tools that import FMUs.
%
%   flukt.exportFmu("f16.jsonc", "f16.fmu", FmiVersion=3, Inputs="f16_control.altCmd", ...
%                   Outputs=["geo.altitude", "aero.airspeed"])
%
%   Inputs      stored variables set between steps
%   Parameters  stored variables set before the run
%   Outputs     any variables (vectors become their components; default: those of the first
%               recorder)
%   FmiVersion  2 (the default) or 3
%   ModelName, Step, StopTime   the FMU's name, default step and stop time
%   Binary      Flukt's FMU library (default: the one that comes with the toolbox)
%
%   Returns what was written: file, model_identifier, platform, variables, files and bytes.
%   The FMU runs on the platform it was made on.
arguments
    configuration {mustBeTextScalar}
    output {mustBeTextScalar} = ""
    options.FmiVersion (1,1) double {mustBeMember(options.FmiVersion, [2, 3])} = 2
    options.Inputs string = strings(0, 1)
    options.Parameters string = strings(0, 1)
    options.Outputs string = strings(0, 1)
    options.ModelName {mustBeTextScalar} = ""
    options.Step (1,1) double = NaN
    options.StopTime (1,1) double = NaN
    options.Binary {mustBeTextScalar} = ""
end
binary = string(options.Binary);
if binary == ""
    binary = binaryFile("fmu");
end
report = jsondecode(flukt_mex("export_fmu", char(configuration), char(output), ...
                              options.FmiVersion, options.Inputs, options.Parameters, ...
                              options.Outputs, char(binary), char(options.ModelName), ...
                              options.Step, options.StopTime));
end
