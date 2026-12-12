function out = studyResult(r, samples, seed)
%STUDYRESULT The results of many runs from the MEX file as a struct:
%   Outputs     a table, a row per run, a column per output (vectors by component)
%   EndTime     the time each run ended
%   Status      "finished" or "failed", per run
%   Message     why each run ended
%   Events      per run, its event log as a table
%   Recordings  per run, a struct of its recordings as tables (when they are kept)
%   Samples     a table of the values drawn, a row per run (Monte Carlo studies)
%   Seed        the study's seed (Monte Carlo studies)
out = struct();
out.Outputs = array2table(r.outputs, "VariableNames", cellstr(r.columns));
out.EndTime = r.end_time;
out.Status = r.status;
out.Message = r.message;
out.Events = cellfun(@eventsTable, r.events, "UniformOutput", false);
if ~isempty(r.recordings)
    out.Recordings = cellfun(@recordingsStruct, r.recordings, "UniformOutput", false);
end
if nargin > 1
    out.Samples = array2table(samples.values, "VariableNames", cellstr(samples.columns));
    out.Seed = seed;
end
end

function s = recordingsStruct(recordings)
s = struct();
for k = 1:numel(recordings)
    s.(matlab.lang.makeValidName(recordings{k}.name)) = recordingTable(recordings{k});
end
end
