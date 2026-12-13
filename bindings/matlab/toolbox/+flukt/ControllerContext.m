classdef ControllerContext
    %CONTROLLERCONTEXT What a MATLAB function serving as a controller is given: the simulation
    %   at the moment the controller runs. It is valid only during that call.
    %
    %   function dt = guidance(c)                  % in guidance.m
    %       error = c.get("target_altitude") - c.get("geo.altitude");
    %       c.set("climb_command", 0.1 * error);
    %   end
    %
    %   sim = flukt.Simulation.fromFile("flight.jsonc", Callbacks=struct("guidance", @guidance));
    %
    %   The configuration names the function as a controller, {"callback": "guidance",
    %   "rate": 10}. It may return the time until it runs next (s); returning nothing keeps
    %   its rate. What it sets takes effect when it returns, as one jump, as with any
    %   controller.
    %
    %   See also flukt.Simulation, flukt.Model, flukt.Group.

    properties (SetAccess = private, Hidden)
        Id (1,1) double = 0
    end

    properties (SetAccess = private)
        Time = 0    % The simulation time (s)
        Phase = ""  % The current phase
    end

    methods (Hidden)
        function obj = ControllerContext(id, time, phase)
            if nargin > 0
                obj.Id = id;
                obj.Time = time;
                obj.Phase = string(phase);
            end
        end
    end

    methods
        function value = get(obj, name)
            %GET The value of a variable: a number, a 3 x 1 vector or a 3 x 3 matrix.
            value = flukt_mex("context_get", obj.Id, char(name));
        end

        function set(obj, name, value)
            %SET Assigns a stored variable: a number, or all of its values.
            flukt_mex("context_set", obj.Id, char(name), double(value(:)));
        end

        function log(obj, text)
            %LOG Writes a line to the event log.
            flukt_mex("context_log", obj.Id, char(text));
        end

        function stop(obj, reason)
            %STOP Ends the run, as finished, once the controller returns.
            flukt_mex("context_stop", obj.Id, char(reason));
        end
    end
end
