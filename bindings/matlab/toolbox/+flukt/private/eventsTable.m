function t = eventsTable(e)
%EVENTSTABLE An event log from the MEX file as a table: Time, Phase and Text, then the snapshot
%   variables at each entry (see setSnapshotVariables), one column each.
t = table(e.time, e.phase, e.text, 'VariableNames', {'Time', 'Phase', 'Text'});
t.Properties.VariableUnits = {'s', '', ''};
if ~isempty(e.columns)
    t = [t, array2table(e.values, "VariableNames", cellstr(e.columns))];
end
end
