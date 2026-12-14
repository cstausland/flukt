classdef ProgramTest < FluktTestCase
    %PROGRAMTEST The flukt program and the FMU library that come with the toolbox: the program
    %   writes what the MEX file computes, bit for bit, and the FMUs are made from MATLAB.

    methods (TestClassSetup)
        function needTheProgram(test)
            info = flukt.info();
            test.assumeNotEqual(info.Program, "", "the toolbox has no flukt program here");
        end
    end

    methods (Test)
        function runsTheProgram(test)
            [status, output] = flukt.program("version");
            test.verifyEqual(status, 0);
            test.verifySubstring(output, flukt.version());
            [status, ~] = flukt.program("no-such-command");
            test.verifyNotEqual(status, 0);
            % Without outputs it shows what the program writes (captured here), and fails.
            test.verifyError(@() quietly(@() flukt.program("no-such-command")), "flukt:program");
        end

        function runsItsPackedCopyWhenTheProgramIsEmpty(test)
            % MATLAB Online emptied the Linux program when it installed the toolbox (0.5.0); a
            % packed toolbox (package_toolbox.m) carries it compressed too, and runs that.
            program = replaceProgram(test, "");
            emptied = dir(program);
            test.assertEqual(emptied.bytes, 0);
            verifyRunsThePackedCopy(test, program);
        end

        function runsItsPackedCopyWhenTheProgramIsKilled(test)
            % MATLAB Online killed the Linux program it had installed, for some minutes after
            % the install (0.5.1).
            program = replaceProgram(test, "#!/bin/sh" + newline + "kill -9 $$" + newline);
            verifyRunsThePackedCopy(test, program);
        end

        function reportsAProgramThatStopsWithoutItsReport(test)
            % A program that ends without writing its report: flukt:program, with the status.
            if ispc
                program = fullfile(test.Folder, "stops.bat");
                writelines("@exit /b 3", program);
            else
                program = fullfile(test.Folder, "stops");
                writelines(["#!/bin/sh", "exit 3"], program);
                fileattrib(program, "+x", "u");
            end
            previous = getenv("FLUKT_PROGRAM");
            test.addTeardown(@() setenv("FLUKT_PROGRAM", previous));
            setenv("FLUKT_PROGRAM", program);
            test.verifyError(@() runWithOutput(test.example("flat_earth_rocket.jsonc"), ...
                                               Out=test.Folder), "flukt:program");
        end

        function writesWhatTheMexFileComputes(test)
            % The same configuration through the program and through the MEX file: the same
            % file, byte for byte, and the same numbers, bit for bit.
            file = test.example("six_dof_rocket.jsonc");
            out = fullfile(test.Folder, "out");
            summary = flukt.run(file, Out=out, All=true);
            test.verifyTrue(summary.ok);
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

        function reportsErrorsAsTheMexFileDoes(test)
            bad = fullfile(test.Folder, "bad.jsonc");
            writelines('{"format_version": 1, "setup": {"stopp": 1}}', bad);
            % With an output, the errors of the MEX file; without, flukt:program after the
            % program's own report.
            test.verifyError(@() runWithOutput(bad, Out=test.Folder), "flukt:config");
            test.verifyError(@() runWithOutput(fullfile(test.Folder, "none.jsonc")), "flukt:config");
            test.verifyError(@() quietly(@() flukt.run(bad, Out=test.Folder)), "flukt:program");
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

function quietly(f)
% Calls f, keeping what it writes out of the tests' report.
evalc("f()");
end

function program = replaceProgram(test, content)
% Replaces the installed Linux program of a packed toolbox with content, as MATLAB Online
% leaves it, until the test ends.
test.assumeTrue(isunix && ~ismac, "only the Linux program has a packed copy");
info = flukt.info();
program = fullfile(info.Folder, "+flukt", "private", "bin", "glnxa64", "flukt");
test.assumeTrue(isfile(program + ".gz"), "not a packed toolbox");
saved = fullfile(test.Folder, "flukt");
copyfile(program, saved);
% Newer releases install add-ons read-only.
[~, attributes] = fileattrib(program);
test.addTeardown(@() restoreProgram(test, saved, program, attributes.UserWrite));
fileattrib(program, "+w", "u");
file = fopen(program, "w");
fwrite(file, char(content));
fclose(file);
end

function verifyRunsThePackedCopy(test, program)
[status, output] = flukt.program("version");
test.verifyEqual(status, 0);
test.verifySubstring(output, flukt.version());
info = flukt.info();
test.verifyNotEqual(info.Program, string(program));
test.verifyTrue(startsWith(info.Program, tempdir));
summary = flukt.run(test.example("flat_earth_rocket.jsonc"), Out=fullfile(test.Folder, "out"));
test.verifyTrue(summary.ok);
end

function restoreProgram(test, saved, program, writable)
% Puts the toolbox's program back, as it was installed, and sees that it is run again.
copyfile(saved, program, "f");
fileattrib(program, "+x", "u");
if ~writable
    fileattrib(program, "-w", "u");
end
test.verifyEqual(flukt.info().Program, string(program));
end
