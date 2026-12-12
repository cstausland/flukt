function value = trial_dispatch(name, inputs)
%TRIAL_DISPATCH The MATLAB side of the trial's callbacks: flukt_mex calls it by name with the
%   callback's name and its inputs. Without arguments, how many calls there were.
persistent calls
if isempty(calls)
    calls = 0;
end
if nargin == 0
    value = calls;
    return
end
calls = calls + 1;
switch name
    case "gravity"
        value = 5 + 0 * inputs(1);
    otherwise
        error("trial:unknown", "no callback %s", name);
end
end
