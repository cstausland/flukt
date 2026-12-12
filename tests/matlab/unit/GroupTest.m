classdef GroupTest < FluktTestCase
    %GROUPTEST flukt.Group: running a group, its members (read-only), its results, saving and
    %   restoring it, and its Monte Carlo studies.

    methods (Test)
        function runsItsMembersTogether(test)
            group = flukt.Group.fromFile(test.example("rendezvous/rendezvous.jsonc"));
            test.verifyEqual(group.Members, ["chaser"; "station"]);
            test.verifyEqual(group.Status, "running");
            group.advanceTo(600);
            test.verifyEqual(group.Time, 600);
            test.verifyEqual(group.member("chaser").Time, 600);
            group.run();
            test.verifyEqual(group.Status, "finished");
            test.verifyFalse(group.Running);
            test.verifyEqual(group.Time, 3600, "AbsTol", 1e-9);
            test.verifyEqual(group.get("chaser.geo.altitude"), ...
                             group.member("chaser").get("geo.altitude"));
            test.verifySize(group.get("approach.position"), [3, 1]);
            test.verifyTrue(ismember("approach.range", group.variables()));
        end

        function recordsTogether(test)
            group = flukt.Group.fromFile(test.example("rendezvous/rendezvous.jsonc"));
            group.run();
            test.verifyEqual(group.recorderNames(), "approach");
            r = group.results("approach");
            test.verifyClass(r, "table");
            test.verifyEqual(r.Properties.VariableUnits{"approach.range" == string(r.Properties.VariableNames)}, 'm');
            test.verifyEqual(r.time(end), group.Time, "AbsTol", 1e-9);
            test.verifyClass(group.recording("approach", "csv"), "char");
            files = group.writeOutputs(fullfile(test.Folder, "out"));
            test.verifyTrue(all(arrayfun(@isfile, string(files))));
            e = group.events();
            test.verifyEqual(string(e.Properties.VariableNames(1:3)), ["Time", "Phase", "Text"]);
            s = group.summary();
            test.verifyEqual(s.status, 'finished');
            [config, text] = group.resolvedConfig();
            test.verifyTrue(isstruct(config));
            test.verifySubstring(text, '"members"');
            test.verifyTrue(isfield(group.Provenance, "members"));
        end

        function membersAreReadOnly(test)
            group = flukt.Group.fromFile(test.example("rendezvous/rendezvous.jsonc"));
            chaser = group.member("chaser");
            test.verifyGreaterThan(chaser.get("geo.altitude"), 0);
            test.verifyError(@() chaser.run(), "flukt:usage");
            test.verifyError(@() chaser.set("thrust", [0; 0; 0]), "flukt:usage");
            test.verifyError(@() group.member("nobody"), "flukt:error");
            % The member's simulation lives as long as the MATLAB object, even if the group
            % goes first.
            clear group
            test.verifyGreaterThan(chaser.Time, -1);
        end

        function savesAndRestoresBitForBit(test)
            file = test.example("rendezvous/rendezvous.jsonc");
            group = flukt.Group.fromFile(file);
            group.advanceTo(600);
            text = group.save();
            saved = fullfile(test.Folder, "group.json");
            group.save(Path=saved);
            fromText = flukt.Group.restore(file, text);
            fromFile = flukt.Group.restore(fileread(file), Path=saved, ...
                                           BaseFolder=fileparts(file));
            copy = group.clone();
            groups = {group, fromText, fromFile, copy};
            for k = 1:numel(groups)
                groups{k}.run();
            end
            for k = 2:numel(groups)
                test.verifyEqual(groups{k}.results("approach"), group.results("approach"));
            end
        end

        function runsAMonteCarloStudy(test)
            % Two copies of the plant; a's input u drawn, and a.x at the end known from it.
            group = flukt.Group.fromStruct(struct( ...
                "format_version", 1, "kind", "group", ...
                "members", struct("a", struct("configuration", test.plant()), ...
                                  "b", struct("configuration", test.plant())), ...
                "exchange", struct("every", 1), "stop", "time >= 2"));
            spec = ['{"runs": 6, "dispersions": {"a.u": {"uniform": {"min": 0, "max": 1}}},' ...
                    ' "outputs": ["a.x", "b.x"]}'];
            study = group.monteCarlo(Spec=spec, Seed=3);
            test.verifyEqual(height(study.Samples), 6);
            u = study.Samples.("a.u");
            test.verifyEqual(study.Outputs.("a.x"), u * (1 - exp(-2)), "RelTol", 1e-8);
            test.verifyEqual(study.Outputs.("b.x"), repmat(0.5 * (1 - exp(-2)), 6, 1), ...
                             "RelTol", 1e-8);
            again = group.monteCarlo(Spec=spec, Seed=3, Threads=1);
            test.verifyEqual(again.Outputs, study.Outputs);
        end

        function errorsHaveIdentifiers(test)
            test.verifyError(@() flukt.Group.fromText('{"format_version": 1, "kind": "group"}'), ...
                             "flukt:config");
            test.verifyError(@() flukt.Group.restore(test.example("rendezvous/rendezvous.jsonc")), ...
                             "flukt:usage");
        end
    end
end
