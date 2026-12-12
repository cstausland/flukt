function out = convert(value, fromUnit, toUnit)
%CONVERT A value (a number or an array) in one unit expressed in another, as Flukt reads
%   units (docs/units.md): flukt.convert(35000, "ft", "m"). Raises an error if a unit is
%   unknown or the two measure different things.
%
%   See also flukt.unitSymbols.
arguments
    value double
    fromUnit {mustBeTextScalar}
    toUnit {mustBeTextScalar}
end
out = flukt_mex("convert", value, char(fromUnit), char(toUnit));
end
