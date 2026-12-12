function s = unitSymbols()
%UNITSYMBOLS The symbols that units are written with: a struct array with symbol, name, and
%   whether SI prefixes apply (prefixes).
%
%   See also flukt.convert.
s = jsondecode(flukt_mex("unit_symbols"));
end
