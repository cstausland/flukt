classdef SimulationTest < FluktTestCase
    %SIMULATIONTEST flukt.Simulation: running, variables, results, the event log, the state,
    %   linearizing, sensitivities, saving and restoring, and its errors.

    methods (Test)
        function runsToItsStopCondition(test)
            sim = flukt.Simulation.fromFile(test.example("six_dof_rocket.jsonc"));
            test.verifyEqual(sim.Status, "running");
            test.verifyTrue(sim.Running);
            sim.run();
            test.verifyEqual(sim.Status, "finished");
            test.verifyFalse(sim.Running);
            test.verifySubstring(sim.Message, "geo.altitude < 0");
            test.verifyGreaterThan(sim.Time, 40);
            test.verifyLessThan(sim.get("geo.altitude"), 1e-6);
            test.verifyEqual(sim.Phase, "flight");
        end

        function advancesStepByStep(test)
            sim = flukt.Simulation.fromStruct(test.plant());
            sim.advanceTo(2.5);
            test.verifyEqual(sim.Time, 2.5);
            sim.advanceBy(0.5);
            test.verifyEqual(sim.Time, 3, "AbsTol", 1e-12);
            before = sim.Time;
            sim.step();
            test.verifyGreaterThan(sim.Time, before);
            sim.initialize();
            test.verifyEqual(sim.Time, 0);
            test.verifyEqual(sim.get("x"), 0);
        end

        function textStructAndFileAgree(test)
            config = test.plant();
            a = flukt.Simulation.fromStruct(config);
            b = flukt.Simulation.fromText(jsonencode(config));
            file = fullfile(test.Folder, "plant.jsonc");
            writelines(jsonencode(config), file);
            c = flukt.Simulation.fromFile(file);
            for sim = {a, b, c}
                sim{1}.run();
            end
            test.verifyEqual(b.state(), a.state());
            test.verifyEqual(c.state(), a.state());
        end

        function getsAndSetsVariables(test)
            sim = flukt.Simulation.fromStruct(test.plant());
            test.verifyEqual(sim.get("u"), 0.5);
            sim.set("u", 1);
            sim.advanceTo(5);
            % x' = 1 - x from x(0) = 0.
            test.verifyEqual(sim.get("x"), 1 - exp(-5), "RelTol", 1e-9);
            test.verifyTrue(all(ismember(["u", "x", "z", "y", "time"], sim.variables())));

            rocket = flukt.Simulation.fromFile(test.example("six_dof_rocket.jsonc"));
            test.verifySize(rocket.get("state.position"), [3, 1]);
            c = rocket.get("frame.c_inertial_fixed");
            test.verifySize(c, [3, 3]);
            test.verifyEqual(c * c', eye(3), "AbsTol", 1e-12);
        end

        function resultsAreATableWithUnits(test)
            sim = flukt.Simulation.fromFile(test.example("six_dof_rocket.jsonc"));
            sim.run();
            test.verifyEqual(sim.recorderNames(), "trajectory");
            r = sim.results("trajectory");
            test.verifyClass(r, "table");
            test.verifyEqual(r.Properties.Description, 'trajectory');
            names = string(r.Properties.VariableNames);
            test.verifyEqual(names(1:3), ["time", "geo.altitude", "geo.speed"]);
            units = string(r.Properties.VariableUnits);
            test.verifyEqual(units(1:3), ["s", "m", "m/s"]);
            test.verifyEqual(r.time(end), sim.Time);
            % Without a name, the only recorder's.
            test.verifyEqual(sim.results(), r);
        end

        function resultsAreInTheRecordersUnits(test)
            % The F-16's recorder records the altitude in feet.
            sim = flukt.Simulation.fromFile(test.example("f16.jsonc"));
            sim.advanceTo(2);
            r = sim.results("flight");
            test.verifyEqual(r.Properties.VariableUnits{"geo.altitude" == string(r.Properties.VariableNames)}, 'ft');
            test.verifyEqual(r.("geo.altitude")(1), 10013, "AbsTol", 1e-6);
            test.verifyEqual(sim.get("geo.altitude"), r.("geo.altitude")(end) * 0.3048, ...
                             "RelTol", 1e-12);
        end

        function writesRecordingsInEveryFormat(test)
            sim = flukt.Simulation.fromFile(test.example("six_dof_rocket.jsonc"));
            sim.run();
            json = sim.recording("trajectory");
            test.verifyClass(json, "char");
            decoded = jsondecode(json);
            test.verifyEqual(decoded.name, 'trajectory');
            test.verifyClass(sim.recording("trajectory", "csv"), "char");
            test.verifyClass(sim.recording("trajectory", "parquet"), "uint8");
            file = fullfile(test.Folder, "trajectory.mat");
            sim.writeRecording("trajectory", file);
            test.verifyTrue(isfile(file));
            files = sim.writeOutputs(fullfile(test.Folder, "out"), All=true, Format="csv");
            test.verifyNotEmpty(files);
            test.verifyTrue(all(arrayfun(@isfile, string(files))));
        end

        function keepsAnEventLog(test)
            sim = flukt.Simulation.fromFile(test.example("six_dof_rocket.jsonc"));
            sim.setSnapshotVariables(["geo.altitude", "state.position"]);
            sim.initialize();
            sim.run();
            e = sim.events();
            test.verifyClass(e, "table");
            test.verifyEqual(string(e.Properties.VariableNames(1:3)), ["Time", "Phase", "Text"]);
            test.verifyTrue(ismember("geo.altitude", e.Properties.VariableNames));
            test.verifyTrue(ismember("state.position.x", e.Properties.VariableNames));
            test.verifyEqual(e.Time(end), sim.Time);
            test.verifyEqual(e.("geo.altitude")(end), sim.get("geo.altitude"));
        end

        function reportsWhatTheRunDid(test)
            sim = flukt.Simulation.fromFile(test.example("six_dof_rocket.jsonc"));
            sim.run();
            s = sim.summary();
            test.verifyEqual(s.status, 'finished');
            test.verifyEqual(s.time, sim.Time);
            statistics = sim.statistics();
            test.verifyGreaterThan(statistics.steps, 0);
            test.verifyEmpty(sim.warnings());
            [config, text] = sim.resolvedConfig();
            test.verifyTrue(isstruct(config));
            test.verifySubstring(text, '"format_version"');
            p = sim.Provenance;
            test.verifyEqual(strlength(string(p.configuration_sha256)), 64);
            test.verifyEmpty(sim.Releases);
        end

        function exposesTheState(test)
            sim = flukt.Simulation.fromStruct(test.plant());
            sim.advanceTo(1);
            names = sim.stateNames();
            y = sim.state();
            test.verifySize(y, [numel(names), 1]);
            ix = find(names == "x");
            iz = find(names == "z");
            dy = sim.derivative();
            test.verifyEqual(dy(ix), 0.5 - y(ix), "AbsTol", 1e-12);
            test.verifyEqual(dy(iz), 2 * y(ix) - 3 * y(iz), "AbsTol", 1e-12);
            % At another state, without changing the run.
            other = y;
            other(ix) = 2;
            dyOther = sim.derivative(1, other);
            test.verifyEqual(dyOther(ix), 0.5 - 2, "AbsTol", 1e-12);
            test.verifyEqual(sim.state(), y);
            % Replacing the state, and continuing from it.
            sim.setState(other);
            test.verifyEqual(sim.get("x"), 2);
            sim.restart(1);
            sim.advanceTo(2);
            test.verifyEqual(sim.get("x"), 0.5 + 1.5 * exp(-1), "RelTol", 1e-9);
        end

        function linearizesAPlant(test)
            sim = flukt.Simulation.fromStruct(test.plant());
            sim.advanceTo(1);
            lin = sim.linearize(Inputs="u", Outputs="y");
            test.verifyClass(lin, "flukt.LinearModel");
            test.verifyEqual(lin.States, ["x"; "z"]);
            test.verifyEqual(lin.Inputs, "u");
            test.verifyEqual(lin.A, [-1, 0; 2, -3], "AbsTol", 1e-10);
            test.verifyEqual(lin.B, [1; 0], "AbsTol", 1e-10);
            test.verifyEqual(lin.C, [1, 2 * sim.get("z")], "AbsTol", 1e-9);
            test.verifyEqual(lin.D, 0, "AbsTol", 1e-12);
            test.verifyLessThan(max(lin.Errors.A, [], "all"), 1e-9);
            test.verifyEqual(sort(real(lin.Eigenvalues)), [-3; -1], "AbsTol", 1e-9);
            test.verifyEqual(lin.Modes.Kind, ["decay"; "decay"]);
            test.verifyEqual(lin.Modes.TimeConstant(1), 1, "RelTol", 1e-9);
            test.verifyTrue(all(isnan(lin.Modes.DampingRatio)));
            test.verifyEqual(lin.Time, 1);
            % A subset of the states keeps the others fixed; the run is unchanged.
            onlyX = sim.linearize(States="x");
            test.verifyEqual(onlyX.A, -1, "AbsTol", 1e-10);
            test.verifyEqual(sim.Time, 1);
        end

        function linearizesTheF16(test)
            sim = flukt.Simulation.fromFile(test.example("f16.jsonc"));
            lin = sim.linearize(Inputs=["f16_control.longStkTrim", "f16_control.throttleTrim"], ...
                                Outputs=["aero.alpha", "aero.airspeed"]);
            test.verifySize(lin.A, [12, 12]);
            test.verifySize(lin.B, [12, 2]);
            test.verifySize(lin.C, [2, 12]);
            test.verifySize(lin.D, [2, 2]);
            % The short period and the Dutch roll (tests/python/test_analysis.py).
            m = lin.Modes(lin.Modes.Kind == "oscillation", :);
            test.verifyTrue(any(m.NaturalFrequency > 2.3 & m.NaturalFrequency < 2.7 & ...
                                m.DampingRatio > 0.40 & m.DampingRatio < 0.50));
            test.verifyTrue(any(m.NaturalFrequency > 3.1 & m.NaturalFrequency < 3.5 & ...
                                m.DampingRatio > 0.08 & m.DampingRatio < 0.16));
            ours = sort(lin.Eigenvalues);
            theirs = sort(eig(lin.A));
            test.verifyEqual(ours, theirs, "AbsTol", 1e-9 * norm(lin.A, 1));
            test.verifyEqual(sim.Time, 0);
        end

        function linearizeReportsItsProblems(test)
            sim = flukt.Simulation.fromStruct(test.plant());
            test.verifyError(@() sim.linearize(Inputs="y"), "flukt:error");
            test.verifyError(@() sim.linearize(States="y"), "flukt:error");
            test.verifyError(@() sim.linearize(Steps=struct("w", 0.1)), "flukt:error");
            sim.run();
            test.verifyError(@() sim.linearize(), "flukt:error");
        end

        function carriesSensitivities(test)
            % x' = u - x from x(1): dx/dx1 = e^-(t-1), dx/du = 1 - e^-(t-1).
            sim = flukt.Simulation.fromStruct(test.plant());
            test.verifyFalse(sim.HasSensitivities);
            sim.advanceTo(1);
            sim.startSensitivities("u");
            test.verifyTrue(sim.HasSensitivities);
            sim.advanceTo(3);
            s = sim.sensitivities();
            ix = find(s.States == "x");
            iz = find(s.States == "z");
            test.verifyEqual(s.Parameters, "u");
            test.verifyEqual([s.StartTime, s.Time], [1, 3]);
            e = exp(-2);
            test.verifyEqual(s.StateTransition(ix, ix), e, "RelTol", 1e-9);
            test.verifyEqual(s.StateTransition(ix, iz), 0, "AbsTol", 1e-12);
            test.verifyEqual(s.ParameterSensitivity(ix, 1), 1 - e, "RelTol", 1e-9);
            test.verifyEqual(s.StateTransition(iz, ix), e - exp(-6), "RelTol", 1e-8);
            test.verifyEqual(s.StateTransition(iz, iz), exp(-6), "RelTol", 1e-8);
            test.verifyEmpty(s.Notes);
            sim.stopSensitivities();
            test.verifyFalse(sim.HasSensitivities);
            test.verifyError(@() sim.sensitivities(), "flukt:error");
        end

        function savesAndRestoresBitForBit(test)
            model = flukt.Model.fromFile(test.example("six_dof_rocket.jsonc"));
            sim = model.simulation();
            sim.advanceTo(10);
            text = sim.save();
            file = fullfile(test.Folder, "saved.json");
            sim.save(Path=file);
            fromText = flukt.Simulation.restore(model, text);
            fromFile = flukt.Simulation.restore(model, Path=file);
            copy = sim.clone();
            test.verifyEqual(fromText.Time, 10);
            runs = {sim, fromText, fromFile, copy};
            for k = 1:numel(runs)
                runs{k}.run();
            end
            for k = 2:numel(runs)
                test.verifyEqual(runs{k}.Time, sim.Time);
                test.verifyEqual(runs{k}.results(), sim.results());
                test.verifyEqual(runs{k}.events(), sim.events());
            end
            % Another configuration cannot continue it.
            other = flukt.Model.fromFile(test.example("flat_earth_rocket.jsonc"));
            test.verifyError(@() flukt.Simulation.restore(other, text), "flukt:error");
        end

        function errorsHaveIdentifiers(test)
            test.verifyError(@() flukt.Simulation.fromText( ...
                '{"format_version": 1, "setup": {"stopp": 1}}'), "flukt:config");
            test.verifyError(@() flukt.Simulation.fromFile(fullfile(test.Folder, "none.jsonc")), ...
                             "flukt:config");
            sim = flukt.Simulation.fromStruct(test.plant());
            test.verifyError(@() sim.get("no_such_variable"), "flukt:error");
            test.verifyError(@() sim.results("no_such_recorder"), "flukt:error");
            % A run that fails: a rate that is not a number.
            config = test.plant();
            config.setup.variables.x.rate = "sqrt(-1 - time)";
            failing = flukt.Simulation.fromStruct(config);
            test.verifyError(@() failing.run(), "flukt:simulation");
            test.verifyEqual(failing.Status, "failed");
            % The constructor is not for users.
            test.verifyError(@() flukt.Simulation(1), "MATLAB:class:MethodRestricted");
        end
    end
end
