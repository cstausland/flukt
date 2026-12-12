classdef LinearModel
    %LINEARMODEL A linear model of the motion at one moment, from flukt.Simulation.linearize:
    %   dx/dt = A x + B u, y = C x + D u for small changes from that moment.
    %
    %   lin = sim.linearize(Inputs="elevator", Outputs=["aero.alpha", "body.pitch"]);
    %   lin.Eigenvalues, lin.Modes      % the modes: frequency, damping, time constant
    %   sys = ss(lin);                  % an ss object with the names (Control System Toolbox)
    %
    %   See also flukt.Simulation/linearize.

    properties (SetAccess = private)
        A            % States x states
        B            % States x inputs
        C            % Outputs x states
        D            % Outputs x inputs
        Errors       % The estimated errors of A, B, C and D (a struct)
        States       % The states' names
        Inputs       % The inputs' names
        Outputs      % The outputs' names
        Eigenvalues  % The eigenvalues of A
        Modes        % What the eigenvalues mean, slowest first: a table of Kind, Eigenvalue,
                     % NaturalFrequency, DampingRatio, Period, TimeConstant, TimeToDouble
        Time         % The time of the moment (s)
        Phase        % The phase at that moment
    end

    methods
        function obj = LinearModel(r)
            %LINEARMODEL Made by flukt.Simulation.linearize.
            if nargin == 0
                return
            end
            obj.A = r.A;
            obj.B = r.B;
            obj.C = r.C;
            obj.D = r.D;
            obj.Errors = r.errors;
            obj.States = r.states;
            obj.Inputs = r.inputs;
            obj.Outputs = r.outputs;
            obj.Eigenvalues = r.eigenvalues;
            obj.Modes = modesTable(jsondecode(r.modes));
            obj.Time = r.time;
            obj.Phase = string(r.phase);
        end

        function sys = ss(obj)
            %SS The linear model as a state-space object of the Control System Toolbox, with
            %   the names of the states, inputs and outputs.
            if isempty(ver("control"))
                error("flukt:usage", "ss needs the Control System Toolbox; the matrices are " + ...
                      "in A, B, C and D");
            end
            sys = ss(obj.A, obj.B, obj.C, obj.D, "StateName", cellstr(obj.States), ...
                     "InputName", cellstr(obj.Inputs), "OutputName", cellstr(obj.Outputs));
        end
    end
end

function t = modesTable(modes)
% The modes as a table, a row per eigenvalue with a positive or zero imaginary part, slowest
% first: Kind ("oscillation", "decay", "growth" or "neutral"), Eigenvalue (complex), and
% NaturalFrequency (rad/s), DampingRatio and Period (s) of an oscillation, TimeConstant (s) of a
% decay and TimeToDouble (s) of a growth, NaN where they do not apply.
if isstruct(modes)
    modes = num2cell(modes);
end
n = numel(modes);
kind = strings(n, 1);
eigenvalue = complex(zeros(n, 1));
fields = ["natural_frequency", "damping_ratio", "period", "time_constant", "time_to_double"];
numbers = nan(n, numel(fields));
for k = 1:n
    m = modes{k};
    kind(k) = string(m.kind);
    eigenvalue(k) = complex(m.eigenvalue(1), m.eigenvalue(2));
    for j = 1:numel(fields)
        if isfield(m, fields(j))
            numbers(k, j) = m.(fields(j));
        end
    end
end
t = table(kind, eigenvalue, numbers(:, 1), numbers(:, 2), numbers(:, 3), numbers(:, 4), ...
          numbers(:, 5), 'VariableNames', {'Kind', 'Eigenvalue', 'NaturalFrequency', ...
          'DampingRatio', 'Period', 'TimeConstant', 'TimeToDouble'});
t.Properties.VariableUnits = {'', '1/s', 'rad/s', '', 's', 's', 's'};
end
