function file = fmuLibrary()
%FMULIBRARY The FMU library that comes with the toolbox, for this platform, which
%   flukt.exportFmu packs into FMUs. The environment variable FLUKT_FMU_BINARY names another.
file = string(getenv("FLUKT_FMU_BINARY"));
if file ~= ""
    return
end
extensions = struct("win64", ".dll", "glnxa64", ".so", "maca64", ".dylib");
arch = computer("arch");
if ~isfield(extensions, arch)
    error("flukt:usage", "the toolbox has no FMU library for this platform (%s)", arch);
end
file = string(fullfile(fileparts(mfilename("fullpath")), "bin", arch, ...
                       "flukt_fmu" + extensions.(arch)));
if ~isfile(file)
    error("flukt:usage", "%s is not in this toolbox; set FLUKT_FMU_BINARY to the file", file);
end
end
