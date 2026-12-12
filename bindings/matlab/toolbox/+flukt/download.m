function download(names, options)
%DOWNLOAD Fetches data files that Flukt does not ship, such as JPL's ephemerides, with the
%   flukt program (it needs curl): into the data folder FLUKT_DATA, else the current folder, or
%   into To. flukt.download() lists them.
%
%   flukt.download("de440s")
arguments
    names string = strings(0, 1)
    options.To {mustBeTextScalar} = ""
end
args = ["download", names(:)'];
if options.To ~= ""
    args = [args, "--to", string(options.To)];
end
flukt.program(args{:});
end
