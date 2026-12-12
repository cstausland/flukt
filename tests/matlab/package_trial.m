function package_trial(toolboxFolder, outputFile)
%PACKAGE_TRIAL Packs the trial's MEX files (one per platform, in toolboxFolder) into a toolbox,
%   as the release will (docs/design/matlab_toolbox.md). Needs R2023a or later (ToolboxOptions).
%   Run as: matlab -batch "addpath('tests/matlab'); package_trial('toolbox', 'flukt-trial.mltbx')"
fprintf("MATLAB %s on %s\n", version, computer);
disp(struct2table(dir(toolboxFolder)));

% A fixed identifier, for the trial only; the toolbox will have its own.
opts = matlab.addons.toolbox.ToolboxOptions(toolboxFolder, "6d280339-9757-456d-84cb-1558930233e0");
opts.ToolboxName = "Flukt (trial)";
opts.ToolboxVersion = "0.4.0";
opts.Summary = "The trial of Flukt's MATLAB toolbox";
opts.Description = "A MEX file of Flukt for each platform, to try packaging and installing.";
opts.AuthorName = "Flukt";
opts.MinimumMatlabRelease = "R2022b";
opts.OutputFile = outputFile;

% The platforms this MATLAB knows, and which the toolbox declares.
disp(opts.SupportedPlatforms);
platforms = opts.SupportedPlatforms;
for name = string(fieldnames(platforms))'
    switch name
        case {"Win64", "Glnxa64", "MatlabOnline"}
            platforms.(name) = true;
        case {"Mac", "Maca64"}   % "Mac" in R2026b; the MEX file is for Apple silicon
            platforms.(name) = true;
        otherwise                % Intel Macs (Maci64), which MATLAB no longer supports
            platforms.(name) = false;
    end
end
opts.SupportedPlatforms = platforms;
disp(opts.SupportedPlatforms);

matlab.addons.toolbox.packageToolbox(opts);
info = dir(outputFile);
fprintf("Packed %s (%d bytes)\n", outputFile, info.bytes);
end
