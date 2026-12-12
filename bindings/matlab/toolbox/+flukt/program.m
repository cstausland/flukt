function [status, output] = program(varargin)
%PROGRAM Runs the flukt program that comes with the toolbox, with these arguments, in the
%   current folder: flukt.program("check", "rocket.jsonc"), flukt.program("guide"),
%   flukt.program("examples"). Without outputs it shows what the program writes, and raises
%   an error if it fails; with them it returns its exit status and output.
%
%   The program's commands are those of `flukt` on the command line (flukt.program("help")):
%   guide, docs, examples, run, check, resolve, monte-carlo, fmu, linearize, reference,
%   schema, download and version. FLUKT_PROGRAM names another program.
%
%   See also flukt.run, flukt.download.
args = string(varargin);
if nargout == 0
    s = runProgram(args, true);
    if s ~= 0
        error("flukt:program", "flukt %s ended with status %d", strjoin(args, " "), s);
    end
    return
end
[status, output] = runProgram(args, false);
output = string(output);
end
