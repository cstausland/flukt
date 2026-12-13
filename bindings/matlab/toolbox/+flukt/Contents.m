% Flukt: a simulation framework for flying rigid bodies, from MATLAB.
%
%   sim = flukt.Simulation.fromFile(flukt.example("six_dof_rocket.jsonc"));
%   sim.run();
%   r = sim.results("trajectory");      % a table, units in r.Properties.VariableUnits
%   plot(r.("launch.downrange"), r.("geo.altitude"))
%
% Simulations
%   Simulation     - One simulation run of a configuration
%   Model          - A configuration set up once: simulations, batch runs, Monte Carlo studies
%   Group          - Several simulations flown together
%   LinearModel    - A linear model of the motion at one moment (ss with the Control System Toolbox)
%   ControllerContext - What a MATLAB function serving as a controller is given
%
% MATLAB functions as callbacks: a configuration names them, {"callback": "guidance"}, as
% definitions of variables or as controllers, and the constructors take them as
% Callbacks=struct("guidance", @guidance).
%
% Files
%   readVehicle    - Reads a vehicle file: its parameters, inputs, outputs and profiles
%   checkVehicle   - Checks a vehicle file and runs its check cases
%   readJsonc      - Reads a JSON file with comments, such as a configuration
%   parseJsonc     - Parses JSON text with comments
%   exportFmu      - Packs a configuration into an FMU, for Simulink's FMU block
%
% The program
%   run            - Runs a configuration or group file, writing its files (flukt run)
%   program        - Runs the flukt program with any command: guide, docs, check, ...
%   download       - Fetches data files that Flukt does not ship, such as JPL's ephemerides
%
% More
%   example        - The path of an example that comes with the toolbox
%   convert        - A value in one unit expressed in another
%   unitSymbols    - The symbols that units are written with
%   magneticField  - The Earth's magnetic field from IGRF-14 or WMM2025
%   loadPlugin     - Loads a plugin with more model and controller types
%   plugins        - The plugins loaded
%   version        - Flukt's version
%   info           - What this toolbox is: version, Lua, ERFA, its folder and program
%
% Errors have identifiers: flukt:config (a configuration or file is wrong), flukt:simulation
% (a run failed), flukt:error (anything else from Flukt), flukt:usage (a call is wrong).
% The guide is flukt.program("guide"); the documentation, flukt.program("docs").
