function p = plugins()
%PLUGINS The plugins loaded, in the order they were loaded (see flukt.loadPlugin).
p = jsondecode(flukt_mex("plugins"));
end
