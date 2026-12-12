function path = example(name)
%EXAMPLE The path of an example that comes with the toolbox, such as
%   flukt.example("six_dof_rocket.jsonc"), or of the folder of the examples.
%   copyfile(flukt.example(), "flukt_examples") copies them all.
arguments
    name {mustBeTextScalar} = ""
end
folder = fullfile(fileparts(fileparts(mfilename("fullpath"))), "examples");
path = string(fullfile(folder, name));
if ~isfile(path) && ~isfolder(path)
    error("flukt:usage", "there is no example '%s'; the examples are in %s", name, folder);
end
end
