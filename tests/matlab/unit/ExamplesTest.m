classdef ExamplesTest < FluktTestCase
    %EXAMPLESTEST The MATLAB examples (examples/matlab) run and find what they say; the one
    %   with Simulink runs in CI's Simulink jobs.

    methods (TestClassSetup)
        function addExamples(test)
            folder = test.example("matlab");
            addpath(folder);
            test.addTeardown(@() rmpath(folder));
        end
    end

    methods (Test)
        function plotTrajectory(test)
            file = fullfile(test.Folder, "flight.png");
            evalc("plot_trajectory(file)");
            test.verifyTrue(isfile(file));
        end

        function cameraDrone(test)
            [~, times, distances] = evalc("camera_drone()");
            test.verifyGreaterThan(times(end), 20);
            test.verifyLessThan(max(distances(times >= 5)), 2.5);
        end

        function firstStageImpact(test)
            [~, stage] = evalc("first_stage_impact()");
            test.verifyEqual(stage.Status, "finished");
            test.verifyEqual(stage.get("launch.ground_range"), 859e3, "RelTol", 0.01);
        end

        function pitchAutopilot(test)
            [~, sim] = evalc("pitch_autopilot()");
            pid = flukt.Simulation.fromFile(test.example("controlled_rocket.jsonc"));
            pid.run();
            test.verifyLessThan(pitchError(sim), 0.8 * pitchError(pid));
        end

        function optimizeLaunchToOrbit(test)
            [~, best] = evalc("optimize_launch_to_orbit(Generations=1, Polish=10)");
            test.verifySize(best, [1, 7]);
        end
    end
end

function e = pitchError(sim)
% The RMS of the pitch error during the controlled flight (rad).
r = sim.results("trajectory");
during = r.time > 0.5 & r.time < 12;
e = rms(r.("body.pitch")(during) - r.pitch_program(during));
end
