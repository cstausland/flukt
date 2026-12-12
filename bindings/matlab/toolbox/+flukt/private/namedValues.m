function [names, numbers] = namedValues(x, what)
%NAMEDVALUES Names and one number each, from a struct, a containers.Map, a dictionary, or a
%   one-row table. Variable names with dots ("chute.deploy_time") need one of the last three.
arguments
    x
    what (1,1) string = "start values"
end
names = strings(0, 1);
numbers = zeros(0, 1);
if isempty(x)
    return
end
if isstruct(x) && isscalar(x)
    names = string(fieldnames(x));
    numbers = cellfun(@(f) double(x.(f)), cellstr(names));
elseif isa(x, "containers.Map")
    names = string(keys(x));
    numbers = cellfun(@double, values(x));
elseif isa(x, "dictionary")
    names = string(keys(x));
    numbers = double(values(x));
elseif istable(x) && height(x) == 1
    names = string(x.Properties.VariableNames);
    numbers = double(table2array(x));
else
    error("flukt:usage", "%s must be a struct, a containers.Map, a dictionary or a one-row " + ...
          "table of variable names and numbers", what);
end
names = names(:);
numbers = numbers(:);
end
