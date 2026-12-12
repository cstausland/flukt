function value = decode(text)
%DECODE JSON text from Flukt as MATLAB values (jsondecode): objects become structs, whose field
%   names jsondecode makes valid MATLAB names ("geo.altitude" becomes geo_altitude).
value = jsondecode(text);
end
