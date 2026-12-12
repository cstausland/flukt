function v = readVehicle(path)
%READVEHICLE Reads a vehicle file and checks it as far as it can be checked without a
%   scenario (docs/vehicles.md). Returns what a tool needs to offer the vehicle: its
%   description (name, version, description, authors, license, sources, fidelity, keywords),
%   its parameters with their values, inputs, outputs, modes, profiles with the names of their
%   phases, default_profile, extensions, and the file's sha256.
%
%   See also flukt.checkVehicle.
arguments
    path {mustBeTextScalar}
end
v = jsondecode(flukt_mex("read_vehicle", char(path)));
end
