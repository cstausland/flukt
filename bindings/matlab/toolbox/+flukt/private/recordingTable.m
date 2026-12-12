function t = recordingTable(r)
%RECORDINGTABLE A recording from the MEX file as a table: a variable per column, named as in
%   Flukt (t.("geo.altitude")), with its unit in t.Properties.VariableUnits.
t = array2table(r.data, "VariableNames", cellstr(r.columns));
t.Properties.VariableUnits = cellstr(r.units);
t.Properties.Description = r.name;
end
