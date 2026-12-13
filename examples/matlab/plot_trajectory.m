function plot_trajectory(file)
%PLOT_TRAJECTORY Runs the example rocket over a flat Earth and plots its flight.
%
%   plot_trajectory                  % in a figure
%   plot_trajectory("flight.png")    % saved to a file instead
%
%   What plot_trajectory.py does, with Flukt's MATLAB toolbox. To run the MATLAB examples:
%   addpath(flukt.example("matlab")).
arguments
    file {mustBeTextScalar} = ""
end
sim = flukt.Simulation.fromFile(flukt.example("flat_earth_rocket.jsonc"));
sim.run();
r = sim.results("trajectory");   % a table: a column per variable, with its unit

t = r.time;
downrange = hypot(r.("state.position.x"), r.("state.position.y"));
altitude = r.("geo.altitude");
drag = vecnorm([r.("drag.force.x"), r.("drag.force.y"), r.("drag.force.z")], 2, 2);

figure_ = figure("Visible", file == "", "Position", [100, 100, 1000, 700]);
layout = tiledlayout(figure_, 2, 2, "TileSpacing", "compact");
title(layout, sprintf("Example rocket over a flat Earth: apogee %.0f m, flight %.1f s", ...
                      max(altitude), sim.Time));

nexttile(layout);
plot(downrange / 1000, altitude / 1000);
xlabel("Downrange (km)"); ylabel("Altitude (km)"); title("Trajectory"); grid on

nexttile(layout);
plot(t, r.("geo.speed"), t, 100 * r.("aero.mach"));
xlabel("Time (s)"); title("Speed"); legend("speed (m/s)", "Mach x 100"); grid on

nexttile(layout);
plot(t, r.("thrust.magnitude"), t, drag);
xlim([0, 10]); xlabel("Time (s)"); ylabel("Force (N)"); title("Forces");
legend("thrust", "drag"); grid on

nexttile(layout);
plot(t, r.("vehicle.mass"));
xlim([0, 10]); xlabel("Time (s)"); ylabel("Mass (kg)"); title("Mass"); grid on

if file ~= ""
    exportgraphics(figure_, file, "Resolution", 110);
    close(figure_);
    fprintf("saved %s\n", file);
end
end
