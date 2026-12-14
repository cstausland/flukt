function [status, output] = runProgram(args, echo)
%RUNPROGRAM Runs the flukt program with arguments (a string array), in MATLAB's current folder.
%   With echo, its output is shown as it comes.
arguments
    args string
    echo (1,1) logical = false
end
command = quote(binaryFile("program"));
for a = args(:)'
    command = command + " " + quote(a);
end
if isunix && ~ismac
    % MATLAB's own libraries, older than the system's, are not for the program.
    command = "env -u LD_LIBRARY_PATH " + command;
end
if echo
    [status, output] = system(command, "-echo");
else
    [status, output] = system(command);
end
if status == 137
    % Killed (SIGKILL), which the program never does itself. MATLAB Online does it to programs
    % that do not come with it, once they do more than start (docs/design/matlab_toolbox.md).
    error("flukt:program", "the flukt program was stopped from outside (status 137). " + ...
          "MATLAB Online stops programs that do not come with it, so flukt.run, " + ...
          "flukt.program and flukt.download do not work there; flukt.Simulation, " + ...
          "flukt.Model and flukt.Group run inside MATLAB (docs/matlab.md).");
end
end

function q = quote(s)
if ispc
    q = """" + replace(s, """", "\""") + """";
else
    q = "'" + replace(s, "'", "'\''") + "'";
end
end
