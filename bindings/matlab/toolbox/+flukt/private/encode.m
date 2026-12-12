function text = encode(config, what)
%ENCODE A configuration (or part of one) as JSON text: text as it is, or a struct or a
%   containers.Map encoded with jsonencode. A containers.Map can have keys that a struct cannot,
%   such as "geo.altitude".
arguments
    config
    what (1,1) string = "the configuration"
end
if ischar(config) || (isstring(config) && isscalar(config))
    text = char(config);
elseif isstruct(config) || isa(config, "containers.Map") || iscell(config)
    text = jsonencode(config);
else
    error("flukt:usage", "%s must be JSON text, a struct or a containers.Map", what);
end
end
