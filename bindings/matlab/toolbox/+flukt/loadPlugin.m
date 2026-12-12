function p = loadPlugin(path)
%LOADPLUGIN Loads a plugin (a shared library with model and controller types; docs/plugins.md)
%   for the rest of the MATLAB session: every model set up from then on can use its types.
%   Returns what it is: name, version, description, file, sha256, model_types and
%   controller_types. Loading the same file again returns it as loaded.
%
%   See also flukt.plugins.
arguments
    path {mustBeTextScalar}
end
p = jsondecode(flukt_mex("load_plugin", char(path)));
end
