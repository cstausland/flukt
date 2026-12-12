classdef (Abstract) FluktTestCase < matlab.unittest.TestCase
    %FLUKTTESTCASE What the tests of Flukt's MATLAB toolbox share: the examples that come with
    %   the toolbox, a small configuration whose answers are known, and a folder of their own.

    properties
        Folder  % A temporary folder for the test's files, removed afterwards
    end

    methods (TestMethodSetup)
        function makeFolder(test)
            fixture = test.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            test.Folder = string(fixture.Folder);
        end
    end

    methods (Static)
        function path = example(name)
            % An example that comes with the toolbox.
            path = flukt.example(name);
        end

        function config = plant()
            % Two first-order states driven by a stored input: x' = u - x, z' = 2 x - 3 z, and
            % y = x + z^2 (tests/python/test_analysis.py).
            variables = struct("u", struct("initial", 0.5), ...
                               "x", struct("initial", 0, "rate", "u - x"), ...
                               "z", struct("initial", 1, "rate", "2 * x - 3 * z"), ...
                               "y", "x + z * z");
            setup = struct("motion", "held", "vehicle", struct("mass", 1), ...
                           "variables", variables, ...
                           "integrator", struct("method", "dop853", "rtol", 1e-12, ...
                                                "atol", 1e-12), ...
                           "stop", "time >= 10");
            config = struct("format_version", 1, "run", struct("central_body", "flat_earth"), ...
                            "setup", setup);
        end
    end
end
