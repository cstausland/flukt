function b = magneticField(model, year, latitude, longitude, altitude)
%MAGNETICFIELD The Earth's main magnetic field from IGRF-14 ("igrf") or WMM2025 ("wmm"): the
%   north, east and down components in tesla (3 x 1), at a decimal year, a geodetic latitude
%   and longitude (rad) and a height above the WGS-84 ellipsoid (m).
arguments
    model {mustBeTextScalar}
    year (1,1) double
    latitude (1,1) double
    longitude (1,1) double
    altitude (1,1) double
end
b = flukt_mex("magnetic_field", char(model), year, latitude, longitude, altitude);
end
