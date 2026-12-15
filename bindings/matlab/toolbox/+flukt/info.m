function s = info()
%INFO What this Flukt toolbox is: Version, Revision, whether it has Lua (HasLua) and the
%   Earth orientation and time scales of ERFA (HasErfa), its Folder, and the FMU library that
%   comes with it, for flukt.exportFmu ("" when it does not).
%
%   See also flukt.version.
r = jsondecode(flukt_mex("info"));
s = struct("Version", string(r.version), "Revision", string(r.revision), ...
           "HasLua", r.has_lua, "HasErfa", r.has_erfa, ...
           "Folder", string(fileparts(fileparts(mfilename("fullpath")))), ...
           "FmuLibrary", optionalLibrary());
end

function file = optionalLibrary()
try
    file = fmuLibrary();
catch
    file = "";
end
end
