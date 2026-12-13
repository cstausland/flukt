classdef Group < handle
    %GROUP Several simulations, its members, flown together: stepped to common times, told
    %   about each other through links, compared by their relative geometry, and recorded
    %   together (docs/groups.md).
    %
    %   group = flukt.Group.fromFile("examples/rendezvous/rendezvous.jsonc");
    %   group.run();
    %   r = group.results("approach");          % a table, with units
    %   chaser = group.member("chaser");        % a member's simulation, to read
    %
    %   See also flukt.Simulation, flukt.Model.

    properties (Transient, SetAccess = private, Hidden)
        Id (1,1) double = 0
    end

    properties (Dependent, SetAccess = private)
        Time        % The group's time (s)
        Status      % "running", "finished" or "failed"
        Message     % Why the group finished or failed
        Running     % Whether the group can go on
        Members     % The members' names
        Provenance  % The group file's SHA-256 and each member's provenance
    end

    methods (Static)
        function group = fromFile(path, options)
            %FROMFILE Sets up a group from a group file, with its members.
            %   Callbacks= gives the MATLAB functions that the group file and the members'
            %   configurations name with "callback": a struct (or a containers.Map) of names
            %   and function handles. A group with them steps its members on one thread.
            arguments
                path {mustBeTextScalar}
                options.Callbacks = struct()
            end
            [key, names] = callbackTable("add", options.Callbacks);
            group = flukt.Group(flukt_mex("group_from_file", char(path), key, names));
        end

        function group = fromText(text, baseFolder, options)
            %FROMTEXT Sets up a group from the text of a group file. Relative file names in it
            %   refer to baseFolder. Callbacks= as for fromFile.
            arguments
                text {mustBeTextScalar}
                baseFolder {mustBeTextScalar} = ""
                options.Callbacks = struct()
            end
            [key, names] = callbackTable("add", options.Callbacks);
            group = flukt.Group(flukt_mex("group_from_text", char(text), char(baseFolder), ...
                                          key, names));
        end

        function group = fromStruct(config, baseFolder, options)
            %FROMSTRUCT Sets up a group from a struct (or a containers.Map), encoded with
            %   jsonencode. A member's "configuration" may be a struct too. Callbacks= as for
            %   fromFile.
            arguments
                config
                baseFolder {mustBeTextScalar} = ""
                options.Callbacks = struct()
            end
            group = flukt.Group.fromText(encode(config), baseFolder, Callbacks=options.Callbacks);
        end

        function group = restore(groupFile, snapshot, options)
            %RESTORE A group that continues a saved one bit for bit: groupFile is the same
            %   group file (a path), or its text with BaseFolder; snapshot is what save
            %   returned, or its file as Path. Callbacks= as for fromFile.
            arguments
                groupFile {mustBeTextScalar}
                snapshot {mustBeTextScalar} = ""
                options.BaseFolder {mustBeTextScalar} = ""
                options.Path {mustBeTextScalar} = ""
                options.Callbacks = struct()
            end
            text = char(groupFile);
            folder = char(options.BaseFolder);
            if isfile(text)
                if isempty(folder)
                    folder = fileparts(text);
                end
                text = flukt_mex("read_text", text);
            end
            saved = char(snapshot);
            if options.Path ~= ""
                saved = flukt_mex("read_text", char(options.Path));
            elseif isempty(saved)
                error("flukt:usage", "restore: give the snapshot, or its file as Path");
            end
            [key, names] = callbackTable("add", options.Callbacks);
            group = flukt.Group(flukt_mex("group_restore", text, folder, saved, key, names));
        end
    end

    methods (Access = private)
        function obj = Group(id)
            obj.Id = id;
        end
    end

    methods
        function delete(obj)
            if obj.Id > 0
                flukt_mex("delete", obj.Id);
            end
        end

        function run(obj)
            %RUN Runs until the group's stop condition, or until every member's run has ended.
            flukt_mex("group_run", obj.Id);
        end

        function advanceTo(obj, t)
            %ADVANCETO Runs until group time t (s), landing every member on it.
            flukt_mex("group_advance_to", obj.Id, double(t));
        end

        function sim = member(obj, name)
            %MEMBER A member's simulation, to read: run and set through the group.
            arguments
                obj
                name {mustBeTextScalar}
            end
            sim = flukt.Simulation(flukt_mex("group_member", obj.Id, char(name)));
        end

        function value = get(obj, name)
            %GET The value of a group variable ("time", "member.variable", "pair.output"): a
            %   number, a 3 x 1 vector or a 3 x 3 matrix.
            arguments
                obj
                name {mustBeTextScalar}
            end
            value = flukt_mex("group_get", obj.Id, char(name));
        end

        function set(obj, name, value)
            %SET Assigns a member's stored variable, named "member.variable", between steps.
            arguments
                obj
                name {mustBeTextScalar}
                value double
            end
            flukt_mex("group_set", obj.Id, char(name), value(:));
        end

        function names = variables(obj)
            %VARIABLES The names of all group variables.
            names = flukt_mex("group_variables", obj.Id);
        end

        function names = recorderNames(obj)
            %RECORDERNAMES The names of the group's recorders.
            names = flukt_mex("group_recorder_names", obj.Id);
        end

        function t = results(obj, recorder)
            %RESULTS The rows a group recorder has recorded, as a table with units.
            arguments
                obj
                recorder {mustBeTextScalar}
            end
            t = recordingTable(flukt_mex("group_results", obj.Id, char(recorder)));
        end

        function content = recording(obj, recorder, format)
            %RECORDING A group recording in a file format, as flukt.Simulation/recording.
            arguments
                obj
                recorder {mustBeTextScalar}
                format {mustBeTextScalar} = "json"
            end
            content = flukt_mex("group_recording", obj.Id, char(recorder), char(format));
        end

        function writeRecording(obj, recorder, path)
            %WRITERECORDING Writes a group recording into a file, in the format its
            %   extension names.
            arguments
                obj
                recorder {mustBeTextScalar}
                path {mustBeTextScalar}
            end
            flukt_mex("group_write_recording", obj.Id, char(recorder), char(path));
        end

        function files = writeOutputs(obj, folder, options)
            %WRITEOUTPUTS Writes the group's recorder files and its resolved group file into a
            %   folder, and each member's outputs into a folder of its own inside it.
            arguments
                obj
                folder {mustBeTextScalar}
                options.All (1,1) logical = false
                options.Format {mustBeTextScalar} = "json"
            end
            files = flukt_mex("group_write_outputs", obj.Id, char(folder), options.All, ...
                              char(options.Format));
        end

        function t = events(obj)
            %EVENTS The group's event log as a table: Time, Phase ("group") and Text.
            t = eventsTable(flukt_mex("group_events", obj.Id));
        end

        function setSnapshotVariables(obj, names)
            %SETSNAPSHOTVARIABLES Group variables whose values are stored with each later
            %   entry of the group's log.
            arguments
                obj
                names string
            end
            flukt_mex("group_set_snapshot_variables", obj.Id, names);
        end

        function s = summary(obj)
            %SUMMARY What the group's run did, as flukt run prints it: status, message, time,
            %   events, each member's summary, recorders and warnings.
            s = decode(flukt_mex("group_summary", obj.Id));
        end

        function [config, text] = resolvedConfig(obj)
            %RESOLVEDCONFIG The group file as Flukt understood it, with the provenance: as a
            %   struct, and as JSON text.
            text = flukt_mex("group_resolved_config", obj.Id);
            config = decode(text);
        end

        function text = save(obj, options)
            %SAVE Everything the group holds, as JSON text, for flukt.Group.restore; or
            %   written to a file (Path=). Recordings=false leaves out the rows recorded so far.
            arguments
                obj
                options.Path {mustBeTextScalar} = ""
                options.Recordings (1,1) logical = true
            end
            text = flukt_mex("group_save", obj.Id, options.Recordings);
            if options.Path ~= ""
                writelines(string(text), options.Path, "Encoding", "UTF-8");
                if nargout == 0
                    clear text
                end
            end
        end

        function result = monteCarlo(obj, options)
            %MONTECARLO Runs the Monte Carlo study of the group file's "monte_carlo" section
            %   (or Spec, merged over it): each run a fresh copy of the group, its members'
            %   stored variables ("member.variable") starting from the values drawn. Runs,
            %   Seed and Threads override the section. The result is a struct as that of
            %   flukt.Model/monteCarlo.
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
            [r, samples, seed] = flukt_mex("group_monte_carlo", obj.Id, char(spec), ...
                                           options.Runs, options.Seed, options.Threads);
            result = studyResult(r, samples, seed);
        end

        function copy = clone(obj)
            %CLONE An independent copy of the group and its members.
            copy = flukt.Group(flukt_mex("group_clone", obj.Id));
        end

        function value = get.Time(obj)
            value = flukt_mex("group_time", obj.Id);
        end

        function value = get.Status(obj)
            value = string(flukt_mex("group_status", obj.Id));
        end

        function value = get.Message(obj)
            [~, message] = flukt_mex("group_status", obj.Id);
            value = string(message);
        end

        function value = get.Running(obj)
            value = flukt_mex("group_status", obj.Id) == "running";
        end

        function value = get.Members(obj)
            value = flukt_mex("group_members", obj.Id);
        end

        function value = get.Provenance(obj)
            value = decode(flukt_mex("group_provenance", obj.Id));
        end
    end
end
