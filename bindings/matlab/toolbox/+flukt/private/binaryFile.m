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
    file = unpackedIfEmpty(file);
    % A toolbox file does not keep the permission to run the program on Linux and macOS.
    [~, attributes] = fileattrib(file);
    if ~attributes.UserExecute
        [ok, message] = fileattrib(file, "+x", "u");
        if ~ok
            error("flukt:usage", "cannot make %s executable: %s", file, message);
        end
    end
end
end

function file = unpackedIfEmpty(file)
% MATLAB Online empties the Linux program when it installs the toolbox. The toolbox carries
% it compressed too (package_toolbox.m), as <program>.gz, which is then unpacked into a
% temporary folder of this session, once.
persistent unpacked
info = dir(file);
if info.bytes > 0
    return
end
if ~isempty(unpacked) && isfile(unpacked)
    file = unpacked;
    return
end
packed = file + ".gz";
if ~isfile(packed)
    error("flukt:usage", "%s is empty, and the toolbox has no packed copy of it (%s)", ...
          file, packed);
end
folder = tempname;
mkdir(folder);
unpacked = string(gunzip(packed, folder));
file = unpacked;
end
