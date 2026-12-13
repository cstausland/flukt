function [times, distances] = camera_drone(options)
%CAMERA_DRONE A camera drone films the parachute descent of the rocket in lua_recovery.jsonc.
%
%   Two simulations run side by side: the rocket, and the drone of camera_drone.jsonc. This
%   function steps both to the same times and, in between, tells the drone where the rocket is.
%   The drone's own controller (lua/drone.lua) keeps it 20 m east of the rocket.
%
%   This is how bodies that interact are simulated by hand: each is its own simulation, and the
%   host program passes values between them. A group does the same from a file
%   (camera_drone_group.jsonc, flukt.Group).
%
%   camera_drone              % prints how closely the drone kept station
%   camera_drone(Plot=true)   % also plots it
%
%   What camera_drone.py does, with Flukt's MATLAB toolbox.
arguments
    options.Plot (1,1) logical = false
    options.Exchange (1,1) double = 0.1   % s between the exchanges of values
end
offset = [0; 20; 0];   % the station point: 20 m east of the rocket

% The rocket flies until its main parachute opens.
rocket = flukt.Simulation.fromFile(flukt.example("lua_recovery.jsonc"));
while rocket.Phase ~= "main"
    rocket.step();
end
start = rocket.Time;

% The drone starts 15 m beyond its station point and 10 m higher, moving with the rocket.
begin = rocket.get("state.position") + offset + [0; 15; -10];
velocity = rocket.get("state.velocity");
model = flukt.Model.fromFile(flukt.example("camera_drone.jsonc"));
drone = model.simulation(struct("start_north", begin(1), "start_east", begin(2), ...
                                "start_down", begin(3), "start_velocity_north", velocity(1), ...
                                "start_velocity_east", velocity(2), ...
                                "start_velocity_down", velocity(3)));

% Then both fly together until the rocket lands.
times = zeros(0, 1);
distances = zeros(0, 1);
t = 0;
while rocket.Running
    % What the drone is told holds until the next exchange.
    drone.set("target_position", rocket.get("state.position"));
    drone.set("target_velocity", rocket.get("state.velocity"));
    t = t + options.Exchange;
    rocket.advanceTo(start + t);
    drone.advanceTo(rocket.Time - start);
    station = rocket.get("state.position") + offset;
    times(end + 1, 1) = drone.Time; %#ok<AGROW>
    distances(end + 1, 1) = norm(drone.get("state.position") - station); %#ok<AGROW>
end

settled = times >= 5;
fprintf("The rocket landed %.1f s after its main parachute opened.\n", times(end));
fprintf("The drone started %.1f m from its station point, and after the first 5 s stayed " + ...
        "within %.2f m of it (on average %.2f m).\n", distances(1), max(distances(settled)), ...
        mean(distances(settled)));

if options.Plot
    track = drone.results("track");
    figure;
    tiledlayout(2, 1);
    nexttile;
    plot(track.time, -track.("state.position.z"));
    ylabel("Altitude (m)"); legend("drone"); grid on
    nexttile;
    plot(times, distances);
    ylabel("Distance from the station point (m)");
    xlabel("Time since the main parachute opened (s)"); grid on
end
end
