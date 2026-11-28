function summary = REII_AntiSway_Batch_Tests
% Run beside EngDes26_AntiSway_Test.m. This runs SIMULATIONS, not crane tests.
%   summary = REII_AntiSway_Batch_Tests;
% Save the two .m files in the same MATLAB folder before running this one.
% Limits and plant values are examples. Every row has its own assumptions.

assert(exist('EngDes26_AntiSway_Test','file')==2, ...
    'Put EngDes26_AntiSway_Test.m in this folder or add its folder to the path.');
names = {'Matched example';'Length minus 20 percent';'Length plus 20 percent'; ...
    'Different damping';'Existing 3-degree sway';'Short move';'Reverse move'};
cases = {struct(),struct('actualLengthM',0.8),struct('actualLengthM',1.2), ...
    struct('actualDampingRatio',0.04),struct('initialAngleDeg',3), ...
    struct('distanceM',0.1),struct('distanceM',-2)};
normal = zeros(numel(cases),1); shaped = normal; duration = normal;
positionError = normal; pass = false(numel(cases),1);
for n = 1:numel(cases)
    cfg = cases{n}; cfg.showFigures = false; cfg.animate = false;
    cfg.runLengthSweep = false; cfg.saveOutputs = false;
    r = EngDes26_AntiSway_Test(cfg);
    normal(n) = r.metrics.ResidualPeak_deg(1);
    shaped(n) = r.metrics.ResidualPeak_deg(2);
    duration(n) = r.metrics.CommandDuration_s(2)-r.metrics.CommandDuration_s(1);
    positionError(n) = abs(r.zvd.positionM(end)-r.config.distanceM);
    pass(n) = positionError(n)<1e-8 && all(isfinite([normal(n),shaped(n),duration(n)]));
    if any(n==[1 6 7])
        pass(n) = pass(n) && shaped(n)<1e-6; % Matched linear-model consistency
    end
    if n==5
        pass(n) = pass(n) && shaped(n)>1e-3; % Existing sway should not disappear magically
    end
end
summary = table(names,normal,shaped,duration,positionError,pass, ...
    'VariableNames',{'Scenario','UnshapedResidual_deg','ZVDResidual_deg', ...
    'AddedCommandTime_s','FinalPositionError_m','NumericalConsistencyPass'});
disp(summary);
assert(all(pass),'A numerical consistency check failed.');
out = fullfile(fileparts(mfilename('fullpath')),'AntiSway_Batch_Results.csv');
writetable(summary,out);
fprintf('Saved: %s\n',out);
fprintf('NumericalConsistencyPass does NOT mean the physical crane passed.\n');
figure('Color','w','Name','Anti-sway simulation batch','Position',[70 70 1150 650]);
bar([normal shaped]); grid on;
set(gca,'XTick',1:numel(names),'XTickLabel',names,'XTickLabelRotation',22,'FontSize',10);
ylabel('Residual peak sway angle (deg)');
legend({'Unshaped','ZVD shaped'},'Location','best');
title('Simulation sensitivity tests - example settings, not measured crane results');
end
