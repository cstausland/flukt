function sim = pitch_autopilot(options)
%PITCH_AUTOPILOT The pitch autopilot of controlled_rocket.jsonc, written in MATLAB.
%
%   controlled_rocket.jsonc steers a small rocket along a pitch program with a PID controller,
%   100 times a second. Here a MATLAB function takes its place: Flukt calls it, as a callback,
%   100 times a second during the controlled phase, and it reads the simulation and sets the
%   fin command through the context it is given. It also schedules its gains with the dynamic
%   pressure, which the configuration's PID cannot do with constant gains: the fins' effect
%   grows with the dynamic pressure, so the gains that are safe at burnout, where it is
%   highest, are low for the rest of the flight. It follows the program more closely.
%
%   pitch_autopilot               % flies both and prints how closely each followed the program
%   pitch_autopilot(Plot=true)    % also plots the pitch and the fins
%
%   docs/matlab.md tells more about MATLAB functions as callbacks.
arguments
    options.Plot (1,1) logical = false
end
% controlled_rocket.jsonc, with its phases given again: in the controlled phase, the controller
% "autopilot" is the MATLAB function given to the simulation under that name.
example = flukt.example("controlled_rocket.jsonc");
phases = {struct("name", "rail", "motion", "rail", "until", "launch.slant_range >= 5"), ...
          struct("name", "controlled", "motion", "6dof", ...
                 "controllers", struct("autopilot", struct("callback", "autopilot", ...
                                                           "rate", 100)), ...
                 "until", "time >= 12"), ...
          struct("name", "coast", "at_start", struct("fin_command", 0), ...
                 "controllers", struct("autopilot", struct("active", false)))};
config = struct("format_version", 1, "include", {{"controlled_rocket.jsonc"}}, ...
                "phases", {phases});
sim = flukt.Simulation.fromStruct(config, fileparts(example), ...
                                  Callbacks=struct("autopilot", scheduledAutopilot()));
sim.run();

pid = flukt.Simulation.fromFile(example);
pid.run();
fprintf("Pitch error from 0.5 s to 12 s (RMS, largest):\n");
report("PID of the configuration", pid);
report("MATLAB, gains scheduled", sim);

if options.Plot
    layout = tiledlayout(figure, 2, 1);
    above = nexttile(layout); hold(above, "on"); grid(above, "on");
    below = nexttile(layout); hold(below, "on"); grid(below, "on");
    for s = {pid, sim}
        r = s{1}.results("trajectory");
        plot(above, r.time, rad2deg(r.("body.pitch") - r.pitch_program));
        plot(below, r.time, rad2deg(r.("fins.position")));
    end
    ylabel(above, "Pitch error (deg)"); legend(above, "PID", "MATLAB"); xlim(above, [0, 12]);
    ylabel(below, "Fins (deg)"); xlabel(below, "Time (s)"); xlim(below, [0, 12]);
end
end

function controller = scheduledAutopilot()
% The PID controller of the configuration (kp 1, ki 3/s, kd 0.1 s; the derivative on the
% measured pitch, no winding up at the fins' limits), with its gains times qMax / q, between 1
% and 3: the gains of the configuration at the highest dynamic pressure, at burnout, and up to
% three times them where the fins have less effect. The function it returns keeps the integral
% and the last measurement between calls, in this function's variables.
gains = [1.0, 3.0, 0.1];
qMax = 32e3;   % Pa: the highest dynamic pressure of the flight
limit = 0.25;  % rad: the fins' largest deflection
integral = 0;
lastPitch = NaN;
lastTime = NaN;
controller = @autopilot;

    function autopilot(c)
        pitch = c.get("body.pitch");
        deviation = c.get("pitch_program") - pitch;
        k = gains * min(3, max(1, qMax / max(c.get("aero.dynamic_pressure"), 1)));
        dt = 0;
        if ~isnan(lastTime)
            dt = c.Time - lastTime;
        end
        step = k(2) * deviation * dt;
        next = integral + step;
        rate = 0;
        if dt > 0
            rate = (pitch - lastPitch) / dt;
        end
        command = k(1) * deviation + next - k(3) * rate;
        if (command > limit && step > 0) || (command < -limit && step < 0)
            next = integral;   % no winding up while the fins are at a limit
        end
        c.set("fin_command", min(max(command, -limit), limit));
        integral = next;
        lastPitch = pitch;
        lastTime = c.Time;
    end
end

function report(label, sim)
r = sim.results("trajectory");
during = r.time > 0.5 & r.time < 12;
deviation = rad2deg(r.("body.pitch")(during) - r.pitch_program(during));
fprintf("  %-26s %.3f deg, %.3f deg; apogee %.0f m\n", label, rms(deviation), ...
        max(abs(deviation)), max(r.("geo.altitude")));
end
