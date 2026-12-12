function report = checkVehicle(path, options)
%CHECKVEHICLE Checks a vehicle file and sets up each of its check cases; with Run=true, also
%   runs them and compares them with their reference results within their tolerances.
%   Returns a struct: vehicle (what flukt.readVehicle returns), checks (name, ran, passed,
%   message, rows, largest_differences) and passed.
%
%   See also flukt.readVehicle.
arguments
    path {mustBeTextScalar}
    options.Run (1,1) logical = false
end
report = jsondecode(flukt_mex("check_vehicle", char(path), options.Run));
end
