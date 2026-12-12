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
end

function q = quote(s)
if ispc
    q = """" + replace(s, """", "\""") + """";
else
    q = "'" + replace(s, "'", "'\''") + "'";
end
end
