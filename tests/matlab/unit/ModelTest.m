classdef ModelTest < FluktTestCase
    %MODELTEST flukt.Model: simulations from other start values, batch runs and Monte Carlo
    %   studies, which must agree bit for bit with single runs and with any number of threads.

    properties
        Model  % The Monte Carlo example, whose dispersed quantities are stored variables
    end

    methods (TestMethodSetup)
        function makeModel(test)
            test.Model = flukt.Model.fromFile(test.example("monte_carlo_rocket.jsonc"));
        end
    end

    methods (Test)
        function describesItself(test)
            test.verifyNotEmpty(test.Model.Phases);
            test.verifyTrue(ismember("launch_elevation", test.Model.variables()));
            test.verifyEqual(test.Model.outputColumns("state.position"), ...
                             ["state.position.x"; "state.position.y"; "state.position.z"]);
            test.verifyEqual(strlength(string(test.Model.Provenance.configuration_sha256)), 64);
        end

        function startsSimulationsFromOtherValues(test)
            a = test.Model.simulation(struct("launch_elevation", 1.3));
            test.verifyEqual(a.get("launch_elevation"), 1.3);
            b = test.Model.simulation(containers.Map("launch_elevation", 1.35));
            test.verifyEqual(b.get("launch_elevation"), 1.35);
            c = test.Model.simulation(table(1.4, 2, 'VariableNames', {'launch_elevation', 'wind_speed'}));
            test.verifyEqual([c.get("launch_elevation"), c.get("wind_speed")], [1.4, 2]);
            test.verifyError(@() test.Model.simulation(struct("geo_altitude", 1)), "flukt:error");
        end

        function runsABatchAsSingleRunsDo(test)
            start = table([1.3; 1.4; 1.5], [0; 3; 6], ...
                          'VariableNames', {'launch_elevation', 'wind_speed'});
            outputs = ["geo.latitude", "geo.longitude", "state.position"];
            batch = test.Model.runBatch(StartValues=start, Outputs=outputs, ...
                                        EventOutputs="geo.altitude");
            test.verifyEqual(height(batch.Outputs), 3);
            test.verifyEqual(string(batch.Outputs.Properties.VariableNames), ...
                             ["geo.latitude", "geo.longitude", "state.position.x", ...
                              "state.position.y", "state.position.z"]);
            test.verifyEqual(batch.Status, repmat("finished", 3, 1));
            for k = 1:3
                sim = test.Model.simulation(start(k, :));
                sim.run();
                test.verifyEqual(batch.EndTime(k), sim.Time);
                test.verifyEqual(batch.Outputs{k, :}, ...
                                 [sim.get("geo.latitude"), sim.get("geo.longitude"), ...
                                  sim.get("state.position")']);
                test.verifyEqual(batch.Events{k}.Time, sim.events().Time);
                test.verifyTrue(ismember("geo.altitude", batch.Events{k}.Properties.VariableNames));
            end
            % The results do not depend on the number of threads.
            one = test.Model.runBatch(StartValues=start, Outputs=outputs, Threads=1);
            test.verifyEqual(one.Outputs, batch.Outputs);
        end

        function keepsEachRunsRecordings(test)
            config = test.plant();
            config.setup.record = struct("states", struct("variables", {{"time", "x", "z"}}, ...
                                                          "every", 0.5));
            model = flukt.Model.fromStruct(config);
            start = table([0.2; 0.8], 'VariableNames', {'u'});
            batch = model.runBatch(StartValues=start, KeepRecordings=true);
            for k = 1:2
                sim = model.simulation(start(k, :));
                sim.run();
                test.verifyEqual(batch.Recordings{k}.states, sim.results("states"));
            end
        end

        function runsABatchOfOverlays(test)
            overlays = {struct("setup", struct("stop", "time >= 5")), ...
                        '{"setup": {"stop": "time >= 7"}}'};
            batch = test.Model.runBatch(Overlays=overlays, Outputs="time");
            test.verifyEqual(batch.EndTime, [5; 7], "AbsTol", 1e-9);
            test.verifyEqual(batch.Outputs.time, batch.EndTime);
            test.verifyFalse(isfield(batch, "Recordings"));
        end

        function runsUntilAnEndTime(test)
            batch = test.Model.runBatch(StartValues=table(1.45, 'VariableNames', {'launch_elevation'}), ...
                                        EndTime=3, Outputs="time");
            test.verifyEqual(batch.EndTime, 3);
        end

        function runsAMonteCarloStudy(test)
            study = test.Model.monteCarlo(Runs=20, Seed=7);
            test.verifyEqual(study.Seed, 7);
            test.verifyEqual(height(study.Samples), 20);
            test.verifyEqual(height(study.Outputs), 20);
            test.verifyTrue(ismember("launch_elevation", study.Samples.Properties.VariableNames));
            test.verifyTrue(all(study.Status == "finished"));
            % The same seed gives the same study, with any number of threads; run i depends
            % only on the seed and i.
            again = test.Model.monteCarlo(Runs=20, Seed=7, Threads=1);
            test.verifyEqual(again.Samples, study.Samples);
            test.verifyEqual(again.Outputs, study.Outputs);
            longer = test.Model.monteCarlo(Runs=25, Seed=7);
            test.verifyEqual(longer.Outputs(1:20, :), study.Outputs);
            % A sample is a start value of a single run.
            sim = test.Model.simulation(study.Samples(4, :));
            sim.run();
            test.verifyEqual(sim.Time, study.EndTime(4));
            % Another section.
            spec = struct("runs", 5, "dispersions", ...
                          struct("wind_speed", struct("uniform", struct("min", 0, "max", 1))));
            other = test.Model.monteCarlo(Spec=spec, Seed=1);
            test.verifyEqual(height(other.Outputs), 5);
        end
    end
end
