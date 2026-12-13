classdef Model < handle
    %MODEL A configuration set up once, shared by any number of simulations and batch runs.
    %
    %   model = flukt.Model.fromFile("examples/six_dof_rocket.jsonc");
    %   sim = model.simulation(struct("launch_elevation", 1.3));   % stored variables of this run
    %   batch = model.runBatch(StartValues=table([1.3; 1.4; 1.5], ...
    %                          VariableNames="launch_elevation"), Outputs="geo.altitude");
    %   study = model.monteCarlo(Runs=1000, Seed=7);    % the "monte_carlo" section
    %
    %   Setting a configuration up reads its files and builds its models once; each simulation
    %   of it then starts in a moment. Batch runs and studies use all processor cores, or one
    %   if the model was given MATLAB callbacks, since MATLAB runs on one thread.
    %
    %   See also flukt.Simulation, flukt.Group.

    properties (Transient, SetAccess = private, Hidden)
        Id (1,1) double = 0
    end

    properties (Dependent, SetAccess = private)
        Provenance  % What results are traced to: the software, the SHA-256 of the configuration and of each data file read
        Phases      % The names of the phases, in order
    end

    methods (Static)
        function model = fromFile(path, options)
            %FROMFILE Sets up a model from a configuration file.
            %   Callbacks= gives the MATLAB functions that the configuration names with
            %   "callback": a struct (or a containers.Map) of names and function handles.
            %   They serve its simulations, batch runs and studies.
            arguments
                path {mustBeTextScalar}
                options.Callbacks = struct()
            end
            [key, names] = callbackTable("add", options.Callbacks);
            model = flukt.Model(flukt_mex("model_from_file", char(path), key, names));
        end

        function model = fromText(text, baseFolder, options)
            %FROMTEXT Sets up a model from configuration text (JSON, with comments allowed).
            %   Relative file names in it refer to baseFolder (default: the current folder).
            %   Callbacks= gives the MATLAB functions that the configuration names with
            %   "callback": a struct (or a containers.Map) of names and function handles.
            arguments
                text {mustBeTextScalar}
                baseFolder {mustBeTextScalar} = ""
                options.Callbacks = struct()
            end
            [key, names] = callbackTable("add", options.Callbacks);
            model = flukt.Model(flukt_mex("model_from_text", char(text), char(baseFolder), ...
                                          key, names));
        end

        function model = fromStruct(config, baseFolder, options)
            %FROMSTRUCT Sets up a model from a configuration given as a struct (or a
            %   containers.Map, for keys such as "geo.altitude"), encoded with jsonencode.
            %   Callbacks= gives the MATLAB functions that the configuration names with
            %   "callback": a struct (or a containers.Map) of names and function handles.
            arguments
                config
                baseFolder {mustBeTextScalar} = ""
                options.Callbacks = struct()
            end
            model = flukt.Model.fromText(encode(config), baseFolder, Callbacks=options.Callbacks);
        end
    end

    methods (Access = private)
        function obj = Model(id)
            obj.Id = id;
        end
    end

    methods
        function delete(obj)
            if obj.Id > 0
                flukt_mex("delete", obj.Id);
            end
        end

        function sim = simulation(obj, startValues)
            %SIMULATION A new simulation of the model, with stored variables starting from
            %   other values if given: a struct, a containers.Map or a dictionary of names and
            %   numbers, such as struct("launch_elevation", 1.3).
            arguments
                obj
                startValues = struct()
            end
            [names, numbers] = namedValues(startValues);
            sim = flukt.Simulation(flukt_mex("model_simulation", obj.Id, names, numbers));
        end

        function names = variables(obj)
            %VARIABLES The names of all variables.
            names = flukt_mex("model_variables", obj.Id);
        end

        function columns = outputColumns(obj, names)
            %OUTPUTCOLUMNS The column names of variables: one per component.
            arguments
                obj
                names string
            end
            columns = flukt_mex("model_output_columns", obj.Id, names);
        end

        function result = runBatch(obj, options)
            %RUNBATCH Runs many variants of the model on all processor cores.
            %
            %   result = model.runBatch(StartValues=t, Outputs=["geo.altitude", "time"])
            %
            %   StartValues     a table: a column per stored variable, a row per run, with
            %                   the values the variable starts from (the fast path)
            %   Overlays        a cell array of configuration parts (structs, containers.Maps
            %                   or JSON text), one per run, merged over the configuration by
            %                   the rules of inheritance; each sets the model up again
            %   Outputs         variables recorded at the end of each run
            %   EventOutputs    variables recorded with each entry of the event log
            %   EndTime         run until this time if the configuration does not end itself
            %   Threads         0 (the default) uses all; the results do not depend on it.
            %                   A model given MATLAB callbacks uses one
            %   KeepRecordings  keep each run's recordings (default false)
            %
            %   The result is a struct with Outputs (a table, a row per run), EndTime,
            %   Status, Message, Events and, with KeepRecordings, Recordings.
            arguments
                obj
                options.StartValues table = table()
                options.Overlays cell = {}
                options.Outputs string = strings(0, 1)
                options.EventOutputs string = strings(0, 1)
                options.EndTime (1,1) double = NaN
                options.Threads (1,1) double {mustBeInteger, mustBeNonnegative} = 0
                options.KeepRecordings (1,1) logical = false
            end
            names = string(options.StartValues.Properties.VariableNames);
            values = double(table2array(options.StartValues));
            if isempty(names)
                values = zeros(0, 0);
            end
            overlays = "";
            if ~isempty(options.Overlays)
                parts = cellfun(@(o) encode(o, "an overlay"), options.Overlays, ...
                                "UniformOutput", false);
                overlays = "[" + strjoin(string(parts), ",") + "]";
            end
            r = flukt_mex("model_run_batch", obj.Id, names, values, char(overlays), ...
                          options.Outputs, options.EventOutputs, options.EndTime, ...
                          options.Threads, options.KeepRecordings);
            result = studyResult(r);
        end

        function result = monteCarlo(obj, options)
            %MONTECARLO Runs the Monte Carlo study of the configuration's "monte_carlo" section.
            %
            %   study = model.monteCarlo(Runs=1000, Seed=7)
            %
            %   Spec     a section merged over the configuration's (or used instead when it
            %            has none): a struct, a containers.Map or JSON text
            %   Runs, Seed, Threads   override the section
            %
            %   The result is that of runBatch, with Samples (a table of the values drawn, a
            %   row per run) and Seed. Run i depends only on the seed and i.
            arguments
                obj
                options.Spec = ""
                options.Runs (1,1) double = NaN
                options.Seed (1,1) double = NaN
                options.Threads (1,1) double = NaN
            end
            spec = "";
            if ~(isstring(options.Spec) && options.Spec == "")
                spec = encode(options.Spec, "Spec");
            end
            [r, samples, seed] = flukt_mex("model_monte_carlo", obj.Id, char(spec), ...
                                           options.Runs, options.Seed, options.Threads);
            result = studyResult(r, samples, seed);
        end

        function value = get.Provenance(obj)
            value = decode(flukt_mex("model_provenance", obj.Id));
        end

        function value = get.Phases(obj)
            value = flukt_mex("model_phases", obj.Id);
        end
    end
end
