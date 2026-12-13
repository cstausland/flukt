classdef CallbacksTest < FluktTestCase
    %CALLBACKSTEST MATLAB functions as definitions of variables and as controllers.

    methods (Static)
        function config = ratePlant()
            % The plant with x' = r, where r = u - x comes from the callback "rate".
            config = FluktTestCase.plant();
            config.setup.variables.r = struct("callback", "rate", "inputs", {{"u", "x"}});
            config.setup.variables.x.rate = "r";
        end

        function config = controlledPlant(rate)
            % The plant with the controller "ctl", run `rate` times a second.
            config = FluktTestCase.plant();
            config.setup.variables.n = struct("initial", 0);
            config.setup.controllers = struct("ctl", struct("callback", "ctl", "rate", rate));
        end
    end

    methods (Test)
        function aFunctionDefinesAVariable(test)
            % u - x computed in MATLAB gives what the expression gives, bit for bit.
            sim = flukt.Simulation.fromStruct(test.ratePlant(), ...
                                              Callbacks=struct("rate", @(u, x) u - x));
            sim.run();
            reference = flukt.Simulation.fromStruct(test.plant());
            reference.run();
            test.verifyEqual(sim.get("x"), reference.get("x"));
            test.verifyEqual(sim.get("z"), reference.get("z"));
            % A containers.Map serves too, for names that are not MATLAB names.
            map = flukt.Simulation.fromStruct(test.ratePlant(), Callbacks= ...
                                              containers.Map({'rate'}, {@(u, x) u - x}));
            map.run();
            test.verifyEqual(map.get("x"), reference.get("x"));
        end

        function aFunctionControlsTheRun(test)
            sim = flukt.Simulation.fromStruct(test.controlledPlant(2), ...
                                              Callbacks=struct("ctl", @schedule));
            sim.run();
            % It sets u, writes to the log at 3 s, runs every 0.5 s and stops the run at 6 s.
            test.verifyEqual(sim.Time, 6);
            test.verifyEqual(sim.Message, "enough");
            test.verifyEqual(sim.get("u"), 0.6);
            test.verifyEqual(sim.get("n"), 13);
            events = sim.events();
            test.verifyTrue(any(events.Text == "at 3 s in phase main"));
        end

        function aControllerMayReturnNothing(test)
            % Without a time to its next run, it keeps its rate: at 0, 0.25, ..., 9.75 s, and
            % the run stops at 10 s.
            sim = flukt.Simulation.fromStruct(test.controlledPlant(4), ...
                                              Callbacks=struct("ctl", @count));
            sim.run();
            test.verifyEqual(sim.get("n"), 40);
        end

        function errorsInCallbacksFailTheRun(test)
            sim = flukt.Simulation.fromStruct(test.ratePlant(), Callbacks=struct("rate", @failing));
            test.verifyError(@() sim.run(), "flukt:simulation");
            test.verifyEqual(sim.Status, "failed");
            test.verifySubstring(sim.Message, "callback 'rate' raised an error: boom at x = 0.1");
            text = flukt.Simulation.fromStruct(test.ratePlant(), ...
                                               Callbacks=struct("rate", @(u, x) "text"));
            test.verifyError(@() text.run(), "flukt:simulation");
            test.verifySubstring(text.Message, "callback 'rate' must return one real number");
            backwards = flukt.Simulation.fromStruct(test.controlledPlant(1), ...
                                                    Callbacks=struct("ctl", @(c) -1));
            test.verifyError(@() backwards.run(), "flukt:simulation");
        end

        function callbacksAreChecked(test)
            test.verifyError(@() flukt.Simulation.fromStruct(test.ratePlant(), ...
                                                             Callbacks=struct("rate", 5)), ...
                             "flukt:usage");
            test.verifyError(@() flukt.Simulation.fromStruct(test.ratePlant(), ...
                                                             Callbacks={@sin}), "flukt:usage");
            test.verifyError(@() flukt.Simulation.fromStruct(test.ratePlant()), "flukt:config");
            test.verifyError(@() flukt.Model.fromStruct(test.ratePlant(), ...
                                                        Callbacks=struct("other", @sin)), ...
                             "flukt:config");
        end

        function aContextLivesOnlyDuringItsCall(test)
            box = containers.Map();
            sim = flukt.Simulation.fromStruct(test.controlledPlant(1), ...
                                              Callbacks=struct("ctl", @(c) keep(box, c)));
            sim.advanceTo(0.5);
            context = box("context");
            test.verifyClass(context, "flukt.ControllerContext");
            test.verifyEqual(context.Time, 0);
            test.verifyError(@() context.get("x"), "flukt:usage");
        end

        function aCallbackCannotUseItsOwnSimulation(test)
            box = containers.Map();
            sim = flukt.Simulation.fromStruct(test.controlledPlant(1), ...
                                              Callbacks=struct("ctl", @(c) useOwn(box, c)));
            box("simulation") = sim;
            cleanup = onCleanup(@() remove(box, "simulation"));   % or each keeps the other
            test.verifyError(@() sim.run(), "flukt:simulation");
            test.verifySubstring(sim.Message, "a controller reads and assigns variables " + ...
                                 "through the context it is given");
        end

        function aCallbackMayRunAnotherSimulation(test)
            % A controller that predicts with a simulation of its own: u becomes x(1) of the
            % plant, 0.5 (1 - e^-1).
            sim = flukt.Simulation.fromStruct(test.controlledPlant(5), ...
                                              Callbacks=struct("ctl", @predict));
            sim.run();
            test.verifyEqual(sim.Status, "finished");
            test.verifyEqual(sim.get("u"), 0.5 * (1 - exp(-1)), "RelTol", 1e-9);
        end

        function batchesAndStudiesRunOnMatlabsThread(test)
            model = flukt.Model.fromStruct(test.ratePlant(), ...
                                           Callbacks=struct("rate", @(u, x) u - x));
            u = [0.5; 1; 2];
            batch = model.runBatch(StartValues=table(u, 'VariableNames', {'u'}), ...
                                   Outputs="x", Threads=4);
            test.verifyEqual(batch.Outputs.x, u * (1 - exp(-10)), "RelTol", 1e-8);
            for k = 1:3
                sim = model.simulation(struct("u", u(k)));
                sim.run();
                test.verifyEqual(batch.Outputs.x(k), sim.get("x"));
            end
            spec = '{"runs": 5, "dispersions": {"u": {"uniform": {"min": 0, "max": 1}}}, "outputs": ["x"]}';
            study = model.monteCarlo(Spec=spec, Seed=4);
            test.verifyEqual(study.Outputs.x, study.Samples.u * (1 - exp(-10)), "RelTol", 1e-8);
        end

        function groupsStepTheirMembersOnOneThread(test)
            config = struct("format_version", 1, "kind", "group", ...
                            "members", struct("a", struct("configuration", test.ratePlant()), ...
                                              "b", struct("configuration", test.plant())), ...
                            "exchange", struct("every", 1), "stop", "time >= 2");
            group = flukt.Group.fromStruct(config, Callbacks=struct("rate", @(u, x) u - x));
            group.run();
            test.verifyEqual(group.get("a.x"), group.get("b.x"));
            spec = '{"runs": 4, "dispersions": {"a.u": {"uniform": {"min": 0, "max": 1}}}, "outputs": ["a.x"]}';
            study = group.monteCarlo(Spec=spec, Seed=3);
            test.verifyEqual(study.Outputs.("a.x"), study.Samples.("a.u") * (1 - exp(-2)), ...
                             "RelTol", 1e-8);
            % On threads of their own, MATLAB cannot be called: the run says so.
            config.threads = 2;
            threaded = flukt.Group.fromStruct(config, Callbacks=struct("rate", @(u, x) u - x));
            test.verifyError(@() threaded.run(), "flukt:simulation");
            test.verifySubstring(threaded.Message, "must step its members on one thread");
        end

        function savedRunsContinueWithTheirCallbacks(test)
            model = flukt.Model.fromStruct(test.ratePlant(), ...
                                           Callbacks=struct("rate", @(u, x) u - x));
            sim = model.simulation();
            sim.advanceTo(3);
            saved = sim.save();
            copy = sim.clone();
            sim.run();
            restored = flukt.Simulation.restore(model, saved);
            restored.run();
            test.verifyEqual(restored.get("x"), sim.get("x"));
            copy.run();
            test.verifyEqual(copy.get("x"), sim.get("x"));
        end

        function nothingIsKeptLongerThanNeeded(test)
            % The toolbox keeps the functions while a simulation uses them, and no longer.
            before = callbackSets();
            model = flukt.Model.fromStruct(test.ratePlant(), ...
                                           Callbacks=struct("rate", @(u, x) u - x));
            sim = model.simulation();
            test.verifyEqual(callbackSets(), before + 1);
            clear model
            test.verifyEqual(callbackSets(), before + 1);   % the simulation still uses them
            sim.run();
            clear sim
            test.verifyEqual(callbackSets(), before);
            failed = @() flukt.Simulation.fromText("{""format_version"": 1, ""wrong"": 1}", ...
                                                   Callbacks=struct("rate", @sin));
            test.verifyError(failed, "flukt:config");
            test.verifyEqual(callbackSets(), before);
        end
    end
end

function dt = schedule(c)
c.set("u", c.Time / 10);
c.set("n", c.get("n") + 1);
if c.Time == 3
    c.log("at 3 s in phase " + c.Phase);
end
if c.Time >= 6
    c.stop("enough");
end
dt = 0.5;
end

function count(c)
c.set("n", c.get("n") + 1);
end

function r = failing(u, x)
r = u - x;
if x > 0.1
    error("test:boom", "boom at x = %.1f", x);
end
end

function keep(box, c)
box("context") = c;
end

function useOwn(box, c)
if c.Time > 0.5
    sim = box("simulation");
    sim.get("x");
end
end

function predict(c)
config = FluktTestCase.plant();
config.setup.stop = "time >= 1";
sim = flukt.Simulation.fromStruct(config);
sim.run();
c.set("u", sim.get("x"));
end

function n = callbackSets()
% How many sets of callbacks the toolbox keeps (callbackTable, private to the toolbox).
folder = fileparts(which("flukt.Simulation"));
here = cd(fullfile(folder, "private"));
back = onCleanup(@() cd(here));
n = callbackTable("count");
end
