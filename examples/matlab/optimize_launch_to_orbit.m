function best = optimize_launch_to_orbit(options)
%OPTIMIZE_LAUNCH_TO_ORBIT Optimises the pitch program of the made-up launcher in
%   launch_to_orbit.jsonc.
%
%   The launcher must reach an orbit whose lowest point is 200 km up, and its second stage cuts
%   off as soon as it does. The optimiser looks for the pitch program that leaves the most
%   propellant at cutoff: the propellant that could instead lift more payload.
%
%   Flukt only simulates; the optimisation is in MATLAB. Each candidate program is a run that
%   starts from other values of the stored pitch nodes, so the model is set up once, and a
%   whole population of candidates runs on all cores as one batch: a short differential
%   evolution, then fminsearch from its best program.
%
%   optimize_launch_to_orbit                    % a few thousand flights
%   optimize_launch_to_orbit(Plot=true)         % also plots the nominal and optimised flights
%   optimize_launch_to_orbit(Generations=60)    % a longer search
%
%   What optimize_launch_to_orbit.py does with SciPy, with Flukt's MATLAB toolbox.
arguments
    options.Generations (1,1) double {mustBeInteger, mustBeNonnegative} = 30
    options.Polish (1,1) double {mustBeInteger, mustBeNonnegative} = 600   % fminsearch's flights
    options.Seed (1,1) double = 1
    options.Plot (1,1) logical = false
end
% The stored variables that the optimiser chooses: the pitch program's nodes, in degrees.
nodes = ["pitch_20", "pitch_50", "pitch_90", "pitch_140", "pitch_220", "pitch_320", "pitch_420"];
bounds = [-20, 90];

model = flukt.Model.fromFile(flukt.example("launch_to_orbit.jsonc"));
sim = model.simulation();
nominal = arrayfun(@(name) sim.get(name), nodes);
describe(model, nodes, "nominal", nominal);

flights = 0;
    function c = counted(programs)
        c = cost(model, nodes, programs);
        flights = flights + numel(c);
    end
tic;
[best, bestCost] = evolve(@counted, nominal, bounds, options.Generations, options.Seed);
if options.Polish > 0
    [polished, polishedCost] = fminsearch(@(x) counted(x), best, ...
        optimset("MaxFunEvals", options.Polish, "TolX", 1e-3, "TolFun", 1e-4, "Display", "off"));
    if polishedCost <= bestCost
        best = polished;
    end
end
fprintf("\n%d flights in %.1f s\n\n", flights, toc);
describe(model, nodes, "optimised", best);

if options.Plot
    layout = tiledlayout(figure, 2, 1);
    above = nexttile(layout); hold(above, "on"); grid(above, "on");
    below = nexttile(layout); hold(below, "on"); grid(below, "on");
    for program = {nominal, best}
        s = model.simulation(array2table(program{1}, "VariableNames", nodes));
        s.run();
        r = s.results("trajectory");
        plot(above, r.time, r.("geo.altitude") / 1e3);
        plot(below, r.time, rad2deg(r.pitch_program));
    end
    ylabel(above, "Altitude (km)"); legend(above, "nominal", "optimised");
    ylabel(below, "Pitch above the horizon (deg)"); xlabel(below, "Time (s)");
end
end

function out = evaluate(model, nodes, programs)
% Flies each pitch program (a row of degrees each) as one batch, and returns the outputs.
batch = model.runBatch(StartValues=array2table(programs, "VariableNames", nodes), ...
                       Outputs=["vehicle.mass", "orbit.periapsis_altitude", ...
                                "orbit.apoapsis_altitude", "time"]);
out = batch.Outputs;
out.Status = batch.Status;
end

function c = cost(model, nodes, programs)
% Minus the remaining propellant in kg if the orbit is reached; otherwise how far below 200 km
% the periapsis stays, in km. Both are zero at the boundary, so the cost is continuous, and
% every program that reaches the orbit is better than every one that does not.
targetPeriapsis = 200e3;   % m, as in the configuration's cutoff condition
emptyMass = 400;           % kg: the second stage without propellant, and the payload
out = evaluate(model, nodes, programs);
remaining = out.("vehicle.mass") - emptyMass;
shortfall = (targetPeriapsis - out.("orbit.periapsis_altitude")) / 1e3;
reached = shortfall <= 1e-3;   % within a metre: the cutoff is located to that precision
c = shortfall;
c(reached) = -remaining(reached);
c(out.Status ~= "finished" | ~isfinite(c)) = 1e4;
end

function [best, bestCost] = evolve(f, start, bounds, generations, seed)
% Differential evolution (rand/1/bin): each generation's candidates are scored in one call of
% f, a row each.
stream = RandStream("twister", "Seed", seed);
d = numel(start);
n = 12 * d;
population = bounds(1) + (bounds(2) - bounds(1)) * rand(stream, n, d);
population(1, :) = start;
costs = f(population);
for generation = 1:generations
    trial = population;
    for i = 1:n
        others = randperm(stream, n - 1, 3);
        others(others >= i) = others(others >= i) + 1;
        mutant = population(others(1), :) + ...
                 0.7 * (population(others(2), :) - population(others(3), :));
        cross = rand(stream, 1, d) < 0.9;
        cross(randi(stream, d)) = true;
        trial(i, cross) = min(max(mutant(cross), bounds(1)), bounds(2));
    end
    trialCosts = f(trial);
    better = trialCosts <= costs;
    population(better, :) = trial(better, :);
    costs(better) = trialCosts(better);
end
[bestCost, k] = min(costs);
best = population(k, :);
end

function describe(model, nodes, label, program)
out = evaluate(model, nodes, program);
fprintf("%-10s cutoff %6.1f s, propellant left %6.1f kg, orbit %6.1f x %7.1f km\n", label, ...
        out.time, out.("vehicle.mass") - 400, out.("orbit.periapsis_altitude") / 1e3, ...
        out.("orbit.apoapsis_altitude") / 1e3);
fprintf("%-10s pitch nodes (deg): %s\n", "", strjoin(compose("%5.1f", program), ", "));
end
