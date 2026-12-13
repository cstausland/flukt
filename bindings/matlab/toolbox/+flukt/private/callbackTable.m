function [out, names] = callbackTable(command, key, index, value, time, phase)
%CALLBACKTABLE The MATLAB functions given to Flukt as callbacks, kept by number for as long as
%   a simulation uses them. C++ cannot call a MATLAB function handle, so flukt_mex calls this
%   function by name, on MATLAB's thread:
%
%   [key, names] = callbackTable("add", callbacks)    a struct or containers.Map of names and
%                                                     function handles; key 0 if there are none
%   out = callbackTable("function", key, index, inputs)
%                                                     a definition: f(inputs(1), inputs(2), ...)
%   out = callbackTable("controller", key, index, id, time, phase)
%                                                     a controller: f(flukt.ControllerContext)
%   callbackTable("remove", keys)                     no simulation uses these any more
%   n = callbackTable("count")                        how many sets are kept
%
%   index is the callback's place among the names that "add" returned. flukt_mex checks what
%   a callback returns; an error in it fails the run with its message.
persistent sets
switch command
    case "function"
        f = callback(sets, key, index);
        args = num2cell(value);
        out = f(args{:});
        if isnumeric(out) || islogical(out)
            out = double(out);
        end
    case "controller"
        f = callback(sets, key, index);
        out = callForResult(f, flukt.ControllerContext(value, time, phase));
        if isnumeric(out) || islogical(out)
            out = double(out);
        end
    case "add"
        [names, handles] = functionsOf(key);
        if isempty(names)
            out = 0;
            return
        end
        sets{end + 1} = handles;
        out = numel(sets);
        mlock;   % kept while simulations use them, also through "clear functions"
    case "remove"
        for k = reshape(key, 1, [])
            if k <= numel(sets)
                sets{k} = [];
            end
        end
        if all(cellfun(@isempty, sets))
            sets = {};
            munlock;
        end
    case "count"
        out = nnz(~cellfun(@isempty, sets));
    otherwise
        error("flukt:usage", "callbackTable has no command '%s'", command);
end
end

function f = callback(sets, key, index)
if key > numel(sets) || isempty(sets{key})
    error("flukt:callback", "the MATLAB callbacks of this simulation are gone; set it up again");
end
handles = sets{key};
f = handles{index};
end

function value = callForResult(f, varargin)
% Calls f, taking its first output if it returns one: a controller may return nothing.
f(varargin{:});
if exist("ans", "var")
    value = ans; %#ok<NOANS>
else
    value = [];
end
end

function [names, handles] = functionsOf(callbacks)
% The names, and the function handles in a cell array, of a struct or a containers.Map.
names = strings(0, 1);
handles = {};
if isempty(callbacks)
    return
end
if isstruct(callbacks) && isscalar(callbacks)
    names = string(fieldnames(callbacks));
    handles = struct2cell(callbacks);
elseif isa(callbacks, "containers.Map")
    names = string(keys(callbacks)).';
    handles = values(callbacks).';
else
    error("flukt:usage", "Callbacks must be a struct, or a containers.Map, of names and " + ...
          "function handles, such as struct(""guidance"", @guidance)");
end
for k = 1:numel(names)
    if ~isa(handles{k}, "function_handle")
        error("flukt:usage", "callback '%s' must be a function handle, such as @%s", ...
              names(k), matlab.lang.makeValidName(names(k)));
    end
end
end
