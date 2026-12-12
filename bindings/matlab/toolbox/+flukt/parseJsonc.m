function [value, text] = parseJsonc(jsonc)
%PARSEJSONC Parses JSON text that may contain // and /* */ comments, as Flukt reads its files:
%   as MATLAB values (jsondecode), and as JSON text without the comments.
%
%   See also flukt.readJsonc.
arguments
    jsonc {mustBeTextScalar}
end
text = flukt_mex("parse_jsonc", char(jsonc), 'the text');
value = jsondecode(text);
end
