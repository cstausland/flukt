classdef Simulation < handle
    %SIMULATION One simulation run of a configuration.
    %
    %   sim = flukt.Simulation.fromFile("examples/six_dof_rocket.jsonc");
    %   sim.run();
    %   r = sim.results("trajectory");      % a table, units in r.Properties.VariableUnits
    %   plot(r.("launch.downrange"), r.("geo.altitude"))
    %
    %   sim.advanceTo(10); sim.get("geo.altitude"); sim.set("chute_open", 1);
    %   lin = sim.linearize(Inputs="elevator", Outputs="aero.alpha");   % ss(lin) with the
    %                                                                   % Control System Toolbox
    %
    %   A run that fails raises an error with the identifier flukt:simulation; a configuration
    %   that is wrong, flukt:config. Many runs of one configuration are faster through
    %   flukt.Model.
    %
    %   See also flukt.Model, flukt.Group, flukt.LinearModel.

    properties (Transient, SetAccess = private, Hidden)
        Id (1,1) double = 0
    end

    properties (Dependent, SetAccess = private)
        Time              % The simulation time (s)
        Phase             % The current phase
        Status            % "running", "finished" or "failed"
        Message           % Why the run finished or failed
        Running           % Whether the run can go on
        Provenance        % What the results are traced to: software, configuration and data files
        Releases          % The bodies released so far by the phases' "releases"
        HasSensitivities  % Whether the run carries sensitivities
    end

    methods (Static)
        function sim = fromFile(path, options)
            %FROMFILE Sets up a simulation from a configuration file.
            %   Callbacks= gives the MATLAB functions that the configuration names with
            %   "callback": a struct (or a containers.Map) of names and function handles.
            arguments
                path {mustBeTextScalar}
                options.Callbacks = struct()
            end
            [key, names] = callbackTable("add", options.Callbacks);
            sim = flukt.Simulation(flukt_mex("sim_from_file", char(path), key, names));
        end

        function sim = fromText(text, baseFolder, options)
            %FROMTEXT Sets up a simulation from configuration text (JSON, with comments
            %   allowed). Relative file names in it refer to baseFolder.
            %   Callbacks= gives the MATLAB functions that the configuration names with
            %   "callback": a struct (or a containers.Map) of names and function handles.
            arguments
                text {mustBeTextScalar}
                baseFolder {mustBeTextScalar} = ""
                options.Callbacks = struct()
            end
            [key, names] = callbackTable("add", options.Callbacks);
            sim = flukt.Simulation(flukt_mex("sim_from_text", char(text), char(baseFolder), ...
                                             key, names));
        end

        function sim = fromStruct(config, baseFolder, options)
            %FROMSTRUCT Sets up a simulation from a configuration given as a struct (or a
            %   containers.Map, for keys such as "geo.altitude"), encoded with jsonencode.
            %   Callbacks= gives the MATLAB functions that the configuration names with
            %   "callback": a struct (or a containers.Map) of names and function handles.
            arguments
                config
                baseFolder {mustBeTextScalar} = ""
                options.Callbacks = struct()
            end
            sim = flukt.Simulation.fromText(encode(config), baseFolder, ...
                                            Callbacks=options.Callbacks);
        end

        function sim = restore(model, snapshot, options)
            %RESTORE A simulation that continues a saved run exactly, from the text that
            %   save returned or from a file (Path=). The model must come from the same
            %   configuration and data files; its callbacks serve the simulation.
            arguments
                model (1,1) flukt.Model
                snapshot {mustBeTextScalar} = ""
                options.Path {mustBeTextScalar} = ""
            end
            text = char(snapshot);
            if options.Path ~= ""
                text = flukt_mex("read_text", char(options.Path));
            elseif isempty(text)
                error("flukt:usage", "restore: give the snapshot, or its file as Path");
            end
            sim = flukt.Simulation(flukt_mex("sim_restore", model.Id, text));
        end
    end

    methods (Access = {?flukt.Simulation, ?flukt.Model, ?flukt.Group})
        function obj = Simulation(id)
            obj.Id = id;
        end
    end

    methods
        function delete(obj)
            if obj.Id > 0
                flukt_mex("delete", obj.Id);
            end
        end

        % ---- Running ----------------------------------------------------------------------

        function run(obj)
            %RUN Runs until a stop condition or the end of the last phase.
            flukt_mex("sim_run", obj.Id);
        end

        function advanceTo(obj, t)
            %ADVANCETO Runs until time t (s), landing on it exactly, unless the run ends first.
            flukt_mex("sim_advance_to", obj.Id, double(t));
        end

        function advanceBy(obj, dt)
            %ADVANCEBY Runs for dt seconds more.
            flukt_mex("sim_advance_by", obj.Id, double(dt));
        end

        function step(obj)
            %STEP Takes one accepted integrator step.
            flukt_mex("sim_step", obj.Id);
        end

        function initialize(obj)
            %INITIALIZE Returns to the initial state, discarding recordings and the event log.
            flukt_mex("sim_initialize", obj.Id);
        end

        function restart(obj, t, phase)
            %RESTART Continues from time t in a phase (the current one by default) with the
            %   current stored values, for example after setState. The phase's at_start
            %   assignments apply.
            arguments
                obj
                t (1,1) double
                phase {mustBeTextScalar} = ""
            end
            flukt_mex("sim_restart", obj.Id, t, char(phase));
        end

        % ---- Variables --------------------------------------------------------------------

        function value = get(obj, name)
            %GET The value of a variable: a number, a 3 x 1 vector or a 3 x 3 matrix.
            arguments
                obj
                name {mustBeTextScalar}
            end
            value = flukt_mex("sim_get", obj.Id, char(name));
        end

        function set(obj, name, value)
            %SET Assigns a stored variable between steps: a number, or a vector. It holds
            %   until something assigns it again.
            arguments
                obj
                name {mustBeTextScalar}
                value double
            end
            flukt_mex("sim_set", obj.Id, char(name), value(:));
        end

        function names = variables(obj)
            %VARIABLES The names of all variables.
            names = flukt_mex("sim_variables", obj.Id);
        end

        % ---- Results ----------------------------------------------------------------------

        function names = recorderNames(obj)
            %RECORDERNAMES The names of the recorders.
            names = flukt_mex("sim_recorder_names", obj.Id);
        end

        function t = results(obj, recorder)
            %RESULTS The rows a recorder has recorded so far, as a table: a variable per
            %   column, named as in Flukt (t.("geo.altitude")), with units in
            %   t.Properties.VariableUnits. Without a name, the only recorder's.
            arguments
                obj
                recorder {mustBeTextScalar} = ""
            end
            t = recordingTable(flukt_mex("sim_results", obj.Id, char(onlyRecorder(obj, recorder))));
        end

        function content = recording(obj, recorder, format)
            %RECORDING A recording in a file format: "json" (the default) or "csv" as text,
            %   "parquet" or "mat" as bytes (uint8); with the units, the software and the
            %   provenance.
            arguments
                obj
                recorder {mustBeTextScalar}
                format {mustBeTextScalar} = "json"
            end
            content = flukt_mex("sim_recording", obj.Id, char(recorder), char(format));
        end

        function writeRecording(obj, recorder, path)
            %WRITERECORDING Writes a recording into a file, in the format its extension
            %   names: .json, .csv, .parquet or .mat.
            arguments
                obj
                recorder {mustBeTextScalar}
                path {mustBeTextScalar}
            end
            flukt_mex("sim_write_recording", obj.Id, char(recorder), char(path));
        end

        function files = writeOutputs(obj, folder, options)
            %WRITEOUTPUTS Writes the recorders' files and the resolved configuration into a
            %   folder, as flukt run --out does. With All=true, recorders without a file are
            %   written too, as <recorder>.json or in the Format named.
            arguments
                obj
                folder {mustBeTextScalar}
                options.All (1,1) logical = false
                options.Format {mustBeTextScalar} = "json"
            end
            files = flukt_mex("sim_write_outputs", obj.Id, char(folder), options.All, ...
                              char(options.Format));
        end

        function t = events(obj)
            %EVENTS The event log as a table: Time, Phase, Text, and the snapshot variables
            %   (see setSnapshotVariables) at each entry.
            t = eventsTable(flukt_mex("sim_events", obj.Id));
        end

        function setSnapshotVariables(obj, names)
            %SETSNAPSHOTVARIABLES Variables whose values are stored with each later entry of
            %   the event log. Call initialize afterwards to have them in the first entries
            %   too.
            arguments
                obj
                names string
            end
            flukt_mex("sim_set_snapshot_variables", obj.Id, names);
        end

        function s = summary(obj)
            %SUMMARY What the run did, as flukt run prints it: status, message, times, phase,
            %   events, statistics, end values, each recorder column's range, and warnings.
            s = decode(flukt_mex("sim_summary", obj.Id));
        end

        function w = warnings(obj)
            %WARNINGS What is allowed but probably not meant, in the configuration and, once
            %   the run has ended, in its course: a struct array with code, where and message.
            w = decode(flukt_mex("sim_warnings", obj.Id));
        end

        function s = statistics(obj)
            %STATISTICS The integrator's statistics: steps, rejected steps and evaluations.
            s = flukt_mex("sim_statistics", obj.Id);
        end

        function [config, text] = resolvedConfig(obj, phase)
            %RESOLVEDCONFIG The configuration with all inheritance resolved, or one phase's:
            %   as a struct, and as JSON text (which keeps names such as "geo.altitude").
            arguments
                obj
                phase {mustBeTextScalar} = ""
            end
            text = flukt_mex("sim_resolved_config", obj.Id, char(phase));
            config = decode(text);
        end

        % ---- The state ---------------------------------------------------------------------

        function names = stateNames(obj)
            %STATENAMES The names of the integrated state's components, in the order of state
            %   and derivative.
            names = flukt_mex("sim_state_names", obj.Id);
        end

        function y = state(obj)
            %STATE The integrated state now.
            y = flukt_mex("sim_state", obj.Id);
        end

        function setState(obj, y)
            %SETSTATE Replaces the integrated state now.
            flukt_mex("sim_set_state", obj.Id, double(y(:)));
        end

        function dy = derivative(obj, t, y)
            %DERIVATIVE The time derivative of the state: now, or at time t and state y in the
            %   current phase, without changing the simulation.
            arguments
                obj
                t (1,1) double = NaN
                y double = []
            end
            dy = flukt_mex("sim_derivative", obj.Id, t, y(:));
        end

        % ---- Analysis ----------------------------------------------------------------------

        function lin = linearize(obj, options)
            %LINEARIZE A linear model of the motion now: dx/dt = A x + B u, y = C x + D u for
            %   small changes, as a flukt.LinearModel. The run is not changed.
            %
            %   Inputs   stored variables
            %   Outputs  any variables
            %   States   empty for the states integrated in this phase (the attitude as
            %            state.rotation.x, .y, .z), some of them, or as many variables as
            %            there are such states, for the model in those coordinates
            %   Steps    perturbation sizes by name: a struct, containers.Map or dictionary
            arguments
                obj
                options.Inputs string = strings(0, 1)
                options.Outputs string = strings(0, 1)
                options.States string = strings(0, 1)
                options.Steps = struct()
            end
            [names, sizes] = namedValues(options.Steps, "Steps");
            lin = flukt.LinearModel(flukt_mex("sim_linearize", obj.Id, options.Inputs, ...
                                              options.Outputs, options.States, names, sizes));
        end

        function startSensitivities(obj, parameters)
            %STARTSENSITIVITIES Starts carrying the sensitivities along the run from now: the
            %   state transition matrix (the identity now) and the sensitivities to the
            %   stored variables named in parameters (zero now).
            arguments
                obj
                parameters string = strings(0, 1)
            end
            flukt_mex("sim_start_sensitivities", obj.Id, parameters);
        end

        function s = sensitivities(obj)
            %SENSITIVITIES The sensitivities from their start to now: StateTransition (states
            %   x states), ParameterSensitivity (states x parameters), the names of the States
            %   and Parameters, StartTime, Time and Notes.
            r = flukt_mex("sim_sensitivities", obj.Id);
            s = struct("StateTransition", r.state_transition, ...
                       "ParameterSensitivity", r.parameter_sensitivity, ...
                       "States", r.states, "Parameters", r.parameters, ...
                       "StartTime", r.start_time, "Time", r.time, "Notes", r.notes);
        end

        function stopSensitivities(obj)
            %STOPSENSITIVITIES Stops carrying the sensitivities.
            flukt_mex("sim_stop_sensitivities", obj.Id);
        end

        % ---- Saving and copying ------------------------------------------------------------

        function text = save(obj, options)
            %SAVE Saves everything the run holds: returns it as JSON text, or writes it to a
            %   file (Path=). flukt.Simulation.restore continues it exactly. Recordings=false
            %   leaves out the rows recorded so far. Lua globals are not saved.
            arguments
                obj
                options.Path {mustBeTextScalar} = ""
                options.Recordings (1,1) logical = true
            end
            text = flukt_mex("sim_save", obj.Id, options.Recordings);
            if options.Path ~= ""
                writelines(string(text), options.Path, "Encoding", "UTF-8");
                if nargout == 0
                    clear text
                end
            end
        end

        function copy = clone(obj)
            %CLONE An independent copy that can continue on its own.
            copy = flukt.Simulation(flukt_mex("sim_clone", obj.Id));
        end

        % ---- Properties --------------------------------------------------------------------

        function value = get.Time(obj)
            value = flukt_mex("sim_time", obj.Id);
        end

        function value = get.Phase(obj)
            value = string(flukt_mex("sim_phase", obj.Id));
        end

        function value = get.Status(obj)
            value = string(flukt_mex("sim_status", obj.Id));
        end

        function value = get.Message(obj)
            [~, message] = flukt_mex("sim_status", obj.Id);
            value = string(message);
        end

        function value = get.Running(obj)
            value = flukt_mex("sim_status", obj.Id) == "running";
        end

        function value = get.Provenance(obj)
            value = decode(flukt_mex("sim_provenance", obj.Id));
        end

        function value = get.Releases(obj)
            value = decode(flukt_mex("sim_releases", obj.Id));
        end

        function value = get.HasSensitivities(obj)
            value = flukt_mex("sim_has_sensitivities", obj.Id);
        end
    end
end

function name = onlyRecorder(sim, name)
% The recorder named, or the only one when none is named.
if name ~= ""
    return
end
names = sim.recorderNames();
if numel(names) ~= 1
    error("flukt:usage", "name the recorder: the configuration has %d (%s)", numel(names), ...
          strjoin(names, ", "));
end
name = names(1);
end
