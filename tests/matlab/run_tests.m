function results = run_tests(toolboxFolder)
%RUN_TESTS Runs the tests of Flukt's MATLAB toolbox (tests/matlab/unit), and fails if one
%   fails. With a folder, the toolbox there (such as the build's, build/matlab/matlab/toolbox);
%   without, the one installed.
%
%   matlab -batch "addpath('tests/matlab'); run_tests('build/matlab/matlab/toolbox')"
arguments
    toolboxFolder {mustBeTextScalar} = ""
end
if toolboxFolder ~= ""
    addpath(toolboxFolder);
end
info = flukt.info();
fprintf("MATLAB %s on %s\nFlukt %s (%s) from %s\n", version, computer, info.Version, ...
        info.Revision, info.Folder);
fprintf("Program: %s\nFMU library: %s\n", info.Program, info.FmuLibrary);

unit = fullfile(fileparts(mfilename("fullpath")), "unit");
addpath(unit);
cleanup = onCleanup(@() rmpath(unit));
suite = matlab.unittest.TestSuite.fromFolder(unit);
runner = matlab.unittest.TestRunner.withTextOutput();
results = runner.run(suite);
disp(table(results));

skipped = results([results.Incomplete] & ~[results.Failed]);
for k = 1:numel(skipped)
    fprintf("Not run: %s\n", skipped(k).Name);
end
failed = results([results.Failed]);
if ~isempty(failed)
    error("flukt:tests", "%d of %d tests failed: %s", numel(failed), numel(results), ...
          strjoin(string({failed.Name}), ", "));
end
fprintf("%d tests passed, %d not run.\n", sum([results.Passed]), numel(skipped));
if nargout == 0
    clear results
end
end
