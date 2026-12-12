function [v, revision] = version()
%VERSION Flukt's version, such as "0.5.0", and the Git revision it was built from.
%
%   See also flukt.info.
[v, revision] = flukt_mex("version");
v = string(v);
revision = string(revision);
end
