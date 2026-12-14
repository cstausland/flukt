function file = binaryFile(name)
%BINARYFILE The file of the flukt program ("program") or of the FMU library ("fmu") that comes
%   with the toolbox, for this platform. The environment variables FLUKT_PROGRAM and
%   FLUKT_FMU_BINARY name others.
arguments
    name (1,1) string {mustBeMember(name, ["program", "fmu"])}
end
if name == "program"
    variable = "FLUKT_PROGRAM";
    base = "flukt";
    extensions = struct("win64", ".exe", "glnxa64", "", "maca64", "");
else
    variable = "FLUKT_FMU_BINARY";
    base = "flukt_fmu";
    extensions = struct("win64", ".dll", "glnxa64", ".so", "maca64", ".dylib");
end
file = string(getenv(variable));
if file ~= ""
    return
end
arch = computer("arch");
if ~isfield(extensions, arch)
    error("flukt:usage", "the toolbox has no flukt program for this platform (%s)", arch);
end
file = string(fullfile(fileparts(mfilename("fullpath")), "bin", arch, base + extensions.(arch)));
if ~isfile(file)
    error("flukt:usage", "%s is not in this toolbox (%s); set %s to the file", ...
          base + extensions.(arch), file, variable);
end
if name == "program" && ~ispc
    file = runnableProgram(file);
end
end

function file = runnableProgram(file)
% MATLAB Online cannot run the Linux program it installed with the toolbox: with 0.5.0 it was
% empty, and with 0.5.1 the system killed it for some minutes after the install. A packed
% toolbox (package_toolbox.m) carries the program compressed too, as <program>.gz: where it
% does, the installed program is tried once (again when the file changes), and where it does
% not run, the packed one is unpacked into a temporary folder of this session and run instead.
persistent installed chosen unpacked
info = dir(file);
key = file + ":" + info.bytes + ":" + info.date;
if ~isempty(installed) && installed == key && isfile(chosen)
    file = chosen;
    return
end
packed = file + ".gz";
if info.bytes > 0
    makeExecutable(file);
    if ~isfile(packed) || runs(file)
        installed = key;
        chosen = file;
        return
    end
elseif ~isfile(packed)
    error("flukt:usage", "%s is empty, and the toolbox has no packed copy of it (%s)", ...
          file, packed);
end
if isempty(unpacked) || ~isfile(unpacked)
    folder = tempname;
    mkdir(folder);
    try
        unpacked = string(gunzip(packed, folder));
    catch problem
        error("flukt:usage", "%s does not run, and its packed copy %s cannot be unpacked: %s", ...
              file, packed, problem.message);
    end
    makeExecutable(unpacked);
end
installed = key;
chosen = unpacked;
file = unpacked;
end

function ok = runs(file)
% Whether the program runs here and says its version.
[status, output] = system("env -u LD_LIBRARY_PATH '" + replace(file, "'", "'\''") + "' version");
ok = status == 0 && strtrim(output) ~= "";
end

function makeExecutable(file)
% A toolbox file does not keep the permission to run the program on Linux and macOS.
[~, attributes] = fileattrib(file);
if ~attributes.UserExecute
    [ok, message] = fileattrib(file, "+x", "u");
    if ~ok
        error("flukt:usage", "cannot make %s executable: %s", file, message);
    end
end
end
