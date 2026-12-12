classdef FunctionsTest < FluktTestCase
    %FUNCTIONSTEST The toolbox's functions: its version, units, the magnetic field, JSON with
    %   comments, vehicle files and the examples.

    methods (Test)
        function knowsItsVersion(test)
            [v, revision] = flukt.version();
            test.verifyMatches(v, "^\d+\.\d+\.\d+");
            test.verifyNotEmpty(revision);
            info = flukt.info();
            test.verifyEqual(info.Version, v);
            test.verifyEqual(info.Revision, revision);
            test.verifyClass(info.HasLua, "logical");
            test.verifyTrue(isfolder(info.Folder));
        end

        function convertsUnits(test)
            test.verifyEqual(flukt.convert([1, 2], "ft", "m"), [0.3048, 0.6096]);
            test.verifyEqual(flukt.convert(180, "deg", "rad"), pi, "RelTol", 1e-15);
            test.verifyError(@() flukt.convert(1, "ft", "s"), "flukt:error");
            symbols = flukt.unitSymbols();
            test.verifyTrue(isstruct(symbols));
            test.verifyGreaterThan(numel(symbols), 20);
        end

        function computesTheMagneticField(test)
            % Near Oslo, in tesla, north-east-down: northwards and mostly down.
            b = flukt.magneticField("igrf", 2026, deg2rad(59.9), deg2rad(10.7), 0);
            test.verifySize(b, [3, 1]);
            test.verifyGreaterThan(norm(b), 45e-6);
            test.verifyLessThan(norm(b), 55e-6);
            test.verifyGreaterThan(b(1), 0);
            test.verifyGreaterThan(b(3), b(1));
            wmm = flukt.magneticField("wmm", 2026, deg2rad(59.9), deg2rad(10.7), 0);
            test.verifyEqual(wmm, b, "RelTol", 0.01);
            test.verifyError(@() flukt.magneticField("emm", 2026, 0, 0, 0), "flukt:error");
        end

        function readsJsonWithComments(test)
            [value, text] = flukt.parseJsonc(sprintf('{\n  // a comment\n  "a": 1, "b": [1, 2]\n}'));
            test.verifyEqual(value.a, 1);
            test.verifyEqual(value.b, [1; 2]);
            test.verifyEqual(jsondecode(text), value);
            test.verifyError(@() flukt.parseJsonc('{"a": }'), "flukt:config");
            config = flukt.readJsonc(test.example("six_dof_rocket.jsonc"));
            test.verifyEqual(config.format_version, 1);
        end

        function readsAndChecksVehicles(test)
            file = test.example("vehicles/example_rocket/vehicle.jsonc");
            vehicle = flukt.readVehicle(file);
            test.verifyEqual(vehicle.name, 'Example rocket');
            report = flukt.checkVehicle(file);
            test.verifyTrue(report.passed);
            withRun = flukt.checkVehicle(file, Run=true);
            test.verifyTrue(withRun.passed);
        end

        function findsTheExamples(test)
            test.verifyTrue(isfolder(flukt.example()));
            test.verifyTrue(isfile(flukt.example("f16.jsonc")));
            test.verifyError(@() flukt.example("nothing.jsonc"), "flukt:usage");
        end

        function listsPlugins(test)
            test.verifyTrue(isempty(flukt.plugins()) || isstruct(flukt.plugins()));
            test.verifyError(@() flukt.loadPlugin(fullfile(test.Folder, "none.dll")), "flukt:error");
        end
    end
end
