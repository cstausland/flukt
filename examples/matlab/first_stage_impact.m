function stage = first_stage_impact()
%FIRST_STAGE_IMPACT Where does the launcher's spent first stage come down?
%
%   Flukt flies one body at a time. launch_to_orbit.jsonc flies the launcher into orbit; its
%   vehicle file releases the empty first stage at separation, and the run records the stage's
%   state at that moment. This function then flies the stage in a run of its own, from that
%   state, with the stage's own vehicle file (vehicles/example_first_stage), to the ground.
%   A group does both in one run (stages/stages.jsonc, flukt.Group).
%
%   first_stage_impact
%
%   What first_stage_impact.py does, with Flukt's MATLAB toolbox.
launcher = flukt.Simulation.fromFile(flukt.example("launch_to_orbit.jsonc"));
launcher.run();
release = launcher.Releases(1);

% A configuration that flies the released body from the state its release recorded, through
% the same world as the launcher: the same central body, gravity and atmosphere.
record = struct("variables", {{"time", "geo.altitude", "geo.latitude", "geo.longitude", ...
                               "geo.speed"}}, "every", 5);
config = struct( ...
    "format_version", 1, ...
    "description", sprintf("%s, released at %.1f s", release.name, release.time), ...
    "vehicle", struct("file", release.vehicle, "profile", release.profile, ...
                      "parameters", release.parameters), ...
    "run", struct("central_body", "earth", "integration_frame", "earth_inertial", ...
                  "epoch", release.epoch), ...
    "setup", struct("initial_state", release.initial_state, ...
                    "models", struct("gravity", struct("type", "j2"), ...
                                     "atmosphere", struct("type", "us1976")), ...
                    "record", struct("fall", record), ...
                    "stop", "geo.altitude < 0"));
% The vehicle file is named relative to the folder of launch_to_orbit.jsonc.
stage = flukt.Simulation.fromStruct(config, fileparts(flukt.example("launch_to_orbit.jsonc")));
stage.run();

latitude = rad2deg(stage.get("geo.latitude"));
longitude = rad2deg(stage.get("geo.longitude"));
where = sprintf("%.3f %s, %.3f %s", abs(latitude), northSouth(latitude), abs(longitude), ...
                eastWest(longitude));
% The release record carries the launcher's launch point and azimuth, so the stage's launch.*
% distances are measured from the pad, along the launcher's track.
fprintf("The launcher reached its orbit at %.1f s.\n", launcher.Time);
fprintf("The first stage separated at %.1f s, %.1f km up.\n", release.time, ...
        release.initial_state.position.geodetic.altitude / 1000);
fprintf("It came down %.1f s later at %s, %.0f km from the pad (%.0f km downrange, " + ...
        "%.1f km crossrange), at %.0f m/s.\n", stage.Time, where, ...
        stage.get("launch.ground_range") / 1000, stage.get("launch.downrange") / 1000, ...
        stage.get("launch.crossrange") / 1000, stage.get("geo.speed"));
end

function text = northSouth(latitude)
text = "N";
if latitude < 0
    text = "S";
end
end

function text = eastWest(longitude)
text = "E";
if longitude < 0
    text = "W";
end
end
