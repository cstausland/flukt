function s = info()
%INFO What this Flukt toolbox is: Version, Revision, whether it has Lua (HasLua) and the
%   Earth orientation and time scales of ERFA (HasErfa), its Folder, and the flukt program
%   and FMU library that come with it ("" when they do not).
%
%   See also flukt.version.
r = jsondecode(flukt_mex("info"));
s = struct("Version", string(r.version), "Revision", string(r.revision), ...
           "HasLua", r.has_lua, "HasErfa", r.has_erfa, ...
           "Folder", string(fileparts(fileparts(mfilename("fullpath")))), ...
           "Program", optionalFile("program"), "FmuLibrary", optionalFile("fmu"));
end

function file = optionalFile(name)
try
    file = binaryFile(name);
catch
    file = "";
end
end
