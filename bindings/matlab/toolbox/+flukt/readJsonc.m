function [value, text] = readJsonc(path)
%READJSONC Reads a JSON file that may contain // and /* */ comments, such as a configuration:
%   as MATLAB values (jsondecode), and as JSON text without the comments.
%
%   See also flukt.parseJsonc.
arguments
    path {mustBeTextScalar}
end
text = flukt_mex("parse_jsonc", flukt_mex("read_text", char(path)), char(path));
value = jsondecode(text);
end
