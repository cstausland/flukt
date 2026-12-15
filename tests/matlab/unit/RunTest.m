classdef RunTest < FluktTestCase
    %RUNTEST What the toolbox does as the flukt program does, inside MATLAB: flukt.run writes
    %   what flukt run writes and shows what it shows, flukt.download knows the data files, and
    %   FMUs are made from MATLAB.

    methods (Test)
        function writesWhatTheSimulationComputes(test)
            % The files of a run, and the numbers in them those of a simulation, bit for bit.
            file = test.example("six_dof_rocket.jsonc");
            out = fullfile(test.Folder, "out");
            summary = flukt.run(file, Out=out, All=true);
            test.verifyTrue(summary.ok);
            test.verifyEqual(summary.kind, "configuration");
            test.verifyEqual(string(summary.status), "finished");
            test.verifyTrue(all(isfile(summary.files)));
            test.verifyTrue(any(endsWith(summary.files, "six_dof_rocket.resolved.json")));
            sim = flukt.Simulation.fromFile(file);
            sim.run();
            test.verifyEqual(summary.time, sim.Time);
            written = fileread(fullfile(out, "six_dof_rocket.json"));
            test.verifyEqual(strtrim(written), strtrim(sim.recording("trajectory")));
            data = jsondecode(written);
            r = sim.results("trajectory");
            columns = struct2cell(data.data);
            test.verifyEqual(numel(columns), width(r));
            for k = 1:numel(columns)
                test.verifyEqual(columns{k}, r{:, k}, "column " + r.Properties.VariableNames{k});
            end
        end

        function runsAGroupFile(test)
            % A group's files, and each member's in a folder of its own.
            out = fullfile(test.Folder, "out");
            summary = flukt.run(test.example("rendezvous/rendezvous.jsonc"), Out=out);
            test.verifyTrue(summary.ok);
            test.verifyEqual(summary.kind, "group");
            test.verifyTrue(all(isfile(summary.files)));
            test.verifyTrue(isfile(fullfile(out, "rendezvous.resolved.json")));
            for name = string(fieldnames(summary.members))'
                test.verifyTrue(isfile(fullfile(out, name, name + ".resolved.json")), name);
            end
        end

        function showsWhatFluktRunShows(test)
            % Without an output: the event log, the statistics, the end, the files.
            file = test.example("flat_earth_rocket.jsonc"); %#ok<NASGU> used in evalc
            out = test.Folder; %#ok<NASGU>
            text = evalc("flukt.run(file, Out=out)");
            test.verifySubstring(text, " steps (");
            test.verifySubstring(text, "At the end, ");
            test.verifySubstring(text, "wrote ");
            test.verifyFalse(contains(text, "ans ="));
            group = evalc("flukt.run(test.example(""rendezvous/rendezvous.jsonc""), Out=out)");
            test.verifySubstring(group, "Member ");
        end

        function reportsErrors(test)
            bad = fullfile(test.Folder, "bad.jsonc");
            writelines('{"format_version": 1, "setup": {"stopp": 1}}', bad);
            test.verifyError(@() runWithOutput(bad, Out=test.Folder), "flukt:config");
            test.verifyError(@() quietly(@() flukt.run(bad, Out=test.Folder)), "flukt:config");
            test.verifyError(@() runWithOutput(fullfile(test.Folder, "none.jsonc")), ...
                             "flukt:config");
        end

        function writesTheFilesOfARunThatFails(test)
            % As flukt run does: the files first, then the error.
            config = test.plant();
            config.setup.variables.x.rate = "sqrt(-1 - time)";
            file = fullfile(test.Folder, "failing.jsonc");
            writelines(jsonencode(config), file);
            out = fullfile(test.Folder, "out");
            test.verifyError(@() runWithOutput(file, Out=out), "flukt:simulation");
            test.verifyTrue(isfile(fullfile(out, "failing.resolved.json")));
            test.verifyError(@() quietly(@() flukt.run(file, Out=out)), "flukt:simulation");
        end

        function givesTheRunCallbacks(test)
            % x' = r, where r = u - x comes from a MATLAB function.
            config = test.plant();
            config.setup.variables.r = struct("callback", "rate", "inputs", ["u", "x"]);
            config.setup.variables.x.rate = "r";
            file = fullfile(test.Folder, "callback.jsonc");
            writelines(jsonencode(config), file);
            summary = flukt.run(file, Out=test.Folder, Callbacks=struct("rate", @(u, x) u - x));
            test.verifyTrue(summary.ok);
            test.verifyEqual(summary.time, 10, "AbsTol", 1e-9);
        end

        function knowsTheDataFiles(test)
            files = flukt.download();
            test.verifyClass(files, "table");
            test.verifyEqual(files.file(files.name == "de440s"), "de440s.bsp");
            test.verifySubstring(evalc("flukt.download()"), "de440s.bsp");
            % A name it does not know fetches nothing.
            test.verifyError(@() flukt.download(["eop", "no_such_file"], To=test.Folder), ...
                             "flukt:usage");
            test.verifyEmpty(dir(fullfile(test.Folder, "finals2000A.all*")));
        end

        function exportsAnFmu(test)
            info = flukt.info();
            test.assumeNotEqual(info.FmuLibrary, "", "the toolbox has no FMU library here");
            for version = [2, 3]
                fmu = fullfile(test.Folder, sprintf("f16_fmi%d.fmu", version));
                report = flukt.exportFmu(test.example("f16.jsonc"), fmu, FmiVersion=version, ...
                                         Inputs="f16_control.altCmd", Outputs="geo.altitude");
                test.verifyTrue(isfile(fmu));
                test.verifyEqual(string(report.file), string(fmu));
                % An FMU is a zip file with its description and Flukt's library inside.
                names = string(unzip(fmu, fullfile(test.Folder, "fmi" + version)));
                test.verifyTrue(any(endsWith(names, "modelDescription.xml")));
                test.verifyTrue(any(contains(names, "binaries")));
            end
        end
    end
end

function summary = runWithOutput(varargin)
% flukt.run asked for its output, as verifyError does not.
summary = flukt.run(varargin{:});
end

function quietly(f) %#ok<INUSD> used in evalc
% Calls f, keeping what it writes out of the tests' report.
evalc("f()");
end
