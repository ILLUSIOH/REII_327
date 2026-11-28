function results = EngDes26_AntiSway_Test(overrides)
% ENGDES26_ANTISWAY_TEST  Editable, laptop-only crane anti-sway experiment.
%
% RUN: Save this entire file as EngDes26_AntiSway_Test.m, open it in MATLAB,
%      and click Run. Alternatively type:
%          results = EngDes26_AntiSway_Test;
%
% EDIT: Change the example values in Section 1, save, then run the WHOLE file.
%       No Simulink, Control System Toolbox, Arduino or ESP32 is required.
%       Optional overrides let you repeat tests without editing this file:
%          results = EngDes26_AntiSway_Test(struct('actualLengthM',1.2));
%
% WHAT IS COMPARED:
%   Unshaped: an ordinary acceleration/cruise/deceleration trolley movement.
%   ZVD: three weighted, delayed copies of that same movement reference.
%   Both travel the SAME distance under the SAME speed/acceleration limits.
%
% MODEL / SCOPE:
%   theta'' + 2*zeta*wn*theta' + wn^2*theta = -a_trolley/L
%   wn = sqrt(g/L). theta is measured from the downward vertical [rad].
%   Straight horizontal travel; fixed effective hanging length; small angles;
%   point payload; ideal tracking of the specified trolley movement.
%   Mass cancels from this ideal angle equation. This is NOT a motor model.
%   Curves, hoisting during travel, motor lag, obstacles and disturbances are
%   outside this first model. The animation does not add those dynamics.
%   The code DOES NOT communicate with hardware or generate motor PWM.
%
% STATUS: ALL DEFAULT VALUES ARE EXAMPLES, NOT MEASURED CRANE PARAMETERS.
%         These results are simulations, not evidence of crane performance.
%
% ZVD formula reference: Georgia Tech research repository,
% "Vibration Reduction Using Command Generation in ...", Eq. (13):
% https://repository.gatech.edu/bitstreams/f2c6052d-a737-459c-8fb5-2cef18cf7107/download
% Additional derivation: "Combined Mechanical and Command Design for ...",
% Sec. 3.3.1.2, Eq. (3.22):
% https://repository.gatech.edu/bitstreams/78c3c895-1462-42fd-9262-b8379ba5e63d/download

%% 1. EDIT THESE SETTINGS
cfg.distanceM            = 2.00;  % Signed trolley movement [m]; negative reverses
cfg.maxSpeedMps          = 0.30;  % Chosen speed LIMIT [m/s], not a motor rating
cfg.maxAccelMps2         = 0.20;  % Symmetric accel/decel LIMIT [m/s^2]

cfg.designLengthM        = 1.00;  % Length used to calculate ZVD [m]
cfg.actualLengthM        = 1.00;  % Actual length of the SIMULATED pendulum [m]
cfg.designDampingRatio   = 0.02;  % Assumed damping used for ZVD [dimensionless]
cfg.actualDampingRatio   = 0.02;  % Actual damping of simulated plant
cfg.initialAngleDeg      = 0.00;  % Start angle [deg]; use 3 to try existing sway
cfg.initialRateDegps     = 0.00;  % Start angular velocity [deg/s]
cfg.gravityMps2          = 9.81;  % Gravitational acceleration [m/s^2]

cfg.sampleStepS          = 0.005; % Plot/reference spacing [s], NOT PWM period
cfg.postMovePeriods      = 4;     % Free-sway periods shown AFTER the ZVD move
cfg.residualWindowPeriods= 2;     % Equal observation window after EACH move
cfg.settlingBandDeg      = 0.25;  % EXAMPLE angle tolerance, not a course limit
cfg.smallAngleWarningDeg = 10.0;  % Warn if this small-angle model is stretched

cfg.runLengthSweep       = true; % Repeat with length errors, keeping ZVD fixed
cfg.lengthFactors       = 0.70:0.05:1.30; % Actual L = design L * each factor
cfg.showFigures          = true; % Show comparison, residual and sweep plots
cfg.animate              = false;% Set true for a side-by-side crane animation
cfg.animationSpeed       = 2.0;  % Playback speed; 2 means twice real time
cfg.saveOutputs          = true; % Save PNG, CSV and MAT results automatically
cfg.outputFolder         = '';   % Blank = anti_sway_results beside this file

%% 2. VALIDATE SETTINGS AND CALCULATE THE INPUT SHAPER
if nargin < 1
    overrides = struct();
end
assert(isstruct(overrides) && isscalar(overrides), ...
    'Overrides must be a scalar struct, or omit the argument.');
names = fieldnames(overrides);
for n = 1:numel(names)
    assert(isfield(cfg,names{n}),['Unknown setting: ' names{n}]);
    cfg.(names{n}) = overrides.(names{n});
end
validateSettings(cfg);

profile = motionParameters(cfg.distanceM,cfg.maxSpeedMps,cfg.maxAccelMps2);
wnDesign = sqrt(cfg.gravityMps2/cfg.designLengthM);
wdDesign = wnDesign*sqrt(1-cfg.designDampingRatio^2);
K = exp(-cfg.designDampingRatio*pi/sqrt(1-cfg.designDampingRatio^2));
shaper.weights = [1 2*K K^2]/(1+K)^2;
shaper.delaysS = [0 pi/wdDesign 2*pi/wdDesign];
shaper.designOmegaRadps = wnDesign;
shaper.designFrequencyHz = wnDesign/(2*pi);
shaper.addedTimeS = shaper.delaysS(end);
assert(all(shaper.weights > 0) && abs(sum(shaper.weights)-1) < 1e-12, ...
    'The ZVD weights must be positive and add to one.');

unshapedEndS = profile.durationS;
zvdEndS = unshapedEndS + shaper.addedTimeS;
caseLengths = cfg.actualLengthM;
if cfg.runLengthSweep
    caseLengths = [caseLengths cfg.designLengthM*cfg.lengthFactors(:).'];
end
% Use damped periods, matching the actual linear model for each case.
longestPeriodS = 2*pi*sqrt(max(caseLengths)/cfg.gravityMps2) ...
    /sqrt(1-cfg.actualDampingRatio^2);
stopS = zvdEndS + cfg.postMovePeriods*longestPeriodS;

% Insert EVERY acceleration-change time. Delays are never rounded to a
% whole sample: that would introduce an artificial input-shaping error.
baseEvents = [0 profile.accelTimeS ...
    profile.accelTimeS+profile.cruiseTimeS profile.durationS];
events = baseEvents;
for n = 1:3
    events = [events baseEvents+shaper.delaysS(n)]; %#ok<AGROW>
end
for n = 1:numel(caseLengths)
    period = 2*pi*sqrt(caseLengths(n)/cfg.gravityMps2) ...
        /sqrt(1-cfg.actualDampingRatio^2);
    events = [events unshapedEndS+cfg.residualWindowPeriods*period ...
        zvdEndS+cfg.residualWindowPeriods*period]; %#ok<AGROW>
end
t = sort([(0:cfg.sampleStepS:stopS).'; stopS; events(:)]);
t = t([true; diff(t)>1e-10]);
midT = (t(1:end-1)+t(2:end))/2;

[x0,v0,a0] = ordinaryReference(t,profile);
[xZ,vZ,aZ] = shapedReference(t,profile,shaper);
[~,~,a0Mid] = ordinaryReference(midT,profile);
[~,~,aZMid] = shapedReference(midT,profile,shaper);
initialState = [cfg.initialAngleDeg; cfg.initialRateDegps]*pi/180;

%% 3. RUN THE ORDINARY AND ZVD-SHAPED MOVES
y0 = pendulumResponse(t,a0Mid,cfg.actualLengthM,cfg,initialState);
yZ = pendulumResponse(t,aZMid,cfg.actualLengthM,cfg,initialState);
m0 = movementMetrics(t,y0,unshapedEndS,cfg.actualLengthM,v0,a0Mid,x0,cfg);
mZ = movementMetrics(t,yZ,zvdEndS,cfg.actualLengthM,vZ,aZMid,xZ,cfg);

metrics = table({'Unshaped';'ZVD shaped'}, ...
    [unshapedEndS;zvdEndS], [m0.peakDuringDeg;mZ.peakDuringDeg], ...
    [m0.residualPeakDeg;mZ.residualPeakDeg], ...
    [m0.residualRmsDeg;mZ.residualRmsDeg], ...
    [m0.envelopeAtStopDeg;mZ.envelopeAtStopDeg], ...
    [m0.envelopeSettlingS;mZ.envelopeSettlingS], ...
    [unshapedEndS+m0.envelopeSettlingS;zvdEndS+mZ.envelopeSettlingS], ...
    [m0.maxSpeedMps;mZ.maxSpeedMps], [m0.maxAccelMps2;mZ.maxAccelMps2], ...
    [m0.finalPositionM;mZ.finalPositionM], ...
    'VariableNames',{'Profile','CommandDuration_s','PeakDuringMove_deg', ...
    'ResidualPeak_deg','ResidualRMS_deg','EnvelopeAtStop_deg', ...
    'EnvelopeSettlingAfterStop_s','CommandPlusEnvelopeSettling_s', ...
    'MaxReferenceSpeed_mps','MaxReferenceAccel_mps2','FinalPosition_m'});
zvdParameters = table((1:3).',shaper.weights.',shaper.delaysS.', ...
    'VariableNames',{'Impulse','Weight','Delay_s'});

% These checks concern references in the MODEL, not physical motor limits.
tol = 1e-9;
assert(abs(x0(end)-cfg.distanceM)<tol && abs(xZ(end)-cfg.distanceM)<tol, ...
    'Both references must finish at the requested displacement.');
assert(abs(v0(end))<tol && abs(vZ(end))<tol, ...
    'Both references must finish at zero speed.');
assert(max(abs(v0))<=cfg.maxSpeedMps+tol ...
    && max(abs(vZ))<=cfg.maxSpeedMps+tol ...
    && max(abs(a0Mid))<=cfg.maxAccelMps2+tol ...
    && max(abs(aZMid))<=cfg.maxAccelMps2+tol, ...
    'A reference exceeds the selected speed or acceleration limits.');

%% 4. REPEAT WITH ROPE-LENGTH ERROR
% Keep the SAME shaper and reference. Change ONLY the simulated plant length.
lengthSweep = table();
if cfg.runLengthSweep
    lengthM = cfg.designLengthM*cfg.lengthFactors(:);
    b = zeros(numel(lengthM),1); z = b;
    for n = 1:numel(lengthM)
        yb = pendulumResponse(t,a0Mid,lengthM(n),cfg,initialState);
        yz = pendulumResponse(t,aZMid,lengthM(n),cfg,initialState);
        mb = movementMetrics(t,yb,unshapedEndS,lengthM(n),v0,a0Mid,x0,cfg);
        mz = movementMetrics(t,yz,zvdEndS,lengthM(n),vZ,aZMid,xZ,cfg);
        b(n) = mb.residualPeakDeg; z(n) = mz.residualPeakDeg;
    end
    lengthSweep = table(lengthM,100*(cfg.lengthFactors(:)-1),b,z, ...
        'VariableNames',{'ActualLength_m','LengthError_percent', ...
        'UnshapedResidualPeak_deg','ZVDResidualPeak_deg'});
end

%% 5. DISPLAY THE RESULTS
fprintf('\nANTI-SWAY SIMULATION: EXAMPLE INPUTS, NOT MEASURED CRANE RESULTS\n');
fprintf('Distance: %.3f m; design L: %.3f m; simulated actual L: %.3f m\n', ...
    cfg.distanceM,cfg.designLengthM,cfg.actualLengthM);
fprintf('Design natural frequency: %.4f Hz; added ZVD duration: %.4f s\n', ...
    shaper.designFrequencyHz,shaper.addedTimeS);
fprintf('ZVD splits and delays the same reference; it does not change the target.\n\n');
disp(zvdParameters); disp(metrics);
if m0.residualPeakDeg > 1e-8
    reduction = 100*(1-mZ.residualPeakDeg/m0.residualPeakDeg);
    fprintf('Change in residual peak relative to unshaped: %.2f%% reduction\n',reduction);
else
    fprintf('Unshaped residual is near zero; a percentage reduction is not meaningful.\n');
end
fprintf(['Residual metrics use equal %.1f-period windows starting at EACH move end.\n' ...
    'Envelope settling is a conservative LINEAR-MODEL calculation, not a measured time.\n'], ...
    cfg.residualWindowPeriods);
maxAngleDeg = max(abs([y0(:,1);yZ(:,1)]))*180/pi;
if maxAngleDeg > cfg.smallAngleWarningDeg
    warning('AntiSway:SmallAngle', ...
        'Predicted sway reaches %.2f deg. Review the small-angle model.',maxAngleDeg);
end

results.config = cfg;
results.profile = profile;
results.shaper = shaper;
results.zvdParameters = zvdParameters;
results.timeS = t;
results.unshaped = struct('positionM',x0,'speedMps',v0, ...
    'accelerationMps2',a0,'angleRad',y0(:,1),'angleRateRadps',y0(:,2), ...
    'endTimeS',unshapedEndS,'metrics',m0);
results.zvd = struct('positionM',xZ,'speedMps',vZ, ...
    'accelerationMps2',aZ,'angleRad',yZ(:,1),'angleRateRadps',yZ(:,2), ...
    'endTimeS',zvdEndS,'metrics',mZ);
results.metrics = metrics;
results.lengthSweep = lengthSweep;
results.outputFolder = '';

figures = {};
if cfg.showFigures
    figures = makePlots(results);
end

%% 6. SAVE DATA AND FIGURES
if cfg.saveOutputs
    out = cfg.outputFolder;
    if isempty(out)
        out = fullfile(fileparts(mfilename('fullpath')),'anti_sway_results');
    end
    try
        if ~exist(out,'dir')
            [ok,msg] = mkdir(out);
            assert(ok,['Could not create output folder: ' msg]);
        end
        results.outputFolder = out;
        writetable(metrics,fullfile(out,'Profile_Metrics.csv'));
        writetable(zvdParameters,fullfile(out,'ZVD_Parameters.csv'));
        if ~isempty(lengthSweep)
            writetable(lengthSweep,fullfile(out,'Length_Sweep.csv'));
        end
        timeHistory = table(t,x0,v0,a0,y0(:,1)*180/pi, ...
            xZ,vZ,aZ,yZ(:,1)*180/pi, ...
            'VariableNames',{'Time_s','UnshapedPosition_m','UnshapedSpeed_mps', ...
            'UnshapedAccel_mps2','UnshapedSway_deg','ZVDPosition_m', ...
            'ZVDSpeed_mps','ZVDAccel_mps2','ZVDSway_deg'});
        writetable(timeHistory,fullfile(out,'Time_History.csv'));
        active = t<=zvdEndS+1e-9;
        desiredReference = table(t(active),xZ(active),vZ(active),aZ(active), ...
            'VariableNames',{'Time_s','Position_m','Speed_mps','Acceleration_mps2'});
        writetable(desiredReference,fullfile(out,'Shaped_Reference.csv'));
        % The reference contains timestamps at exact input changes as well as
        % regular samples. Use its Time_s column; it is not a PWM duty table.
        save(fullfile(out,'AntiSway_Results.mat'),'results');
        plotNames = {'01_Motion_and_Sway','02_Post_Move_Sway','03_Length_Error'};
        for n = 1:numel(figures)
            print(figures{n},fullfile(out,[plotNames{n} '.png']),'-dpng','-r180');
        end
        fprintf('\nResults saved in:\n%s\n',out);
        fprintf('Re-running with the same folder overwrites this run.\n');
    catch err
        warning('AntiSway:SaveFailed', ...
            ['Could not save all outputs: %s\nResults remain in MATLAB. ' ...
            'Set cfg.outputFolder to a writable local folder and run again.'],err.message);
    end
end
if cfg.animate
    animateComparison(results);
end
end

%% HELPER FUNCTIONS -- normally leave these alone
function validateSettings(c)
positive = {'maxSpeedMps','maxAccelMps2','designLengthM','actualLengthM', ...
    'gravityMps2','sampleStepS','postMovePeriods','residualWindowPeriods', ...
    'settlingBandDeg','smallAngleWarningDeg','animationSpeed'};
for n = 1:numel(positive)
    validateattributes(c.(positive{n}),{'numeric'}, ...
        {'real','finite','scalar','positive'},mfilename,positive{n});
end
validateattributes(c.distanceM,{'numeric'},{'real','finite','scalar','nonzero'});
validateattributes(c.initialAngleDeg,{'numeric'},{'real','finite','scalar'});
validateattributes(c.initialRateDegps,{'numeric'},{'real','finite','scalar'});
validateattributes(c.designDampingRatio,{'numeric'}, ...
    {'real','finite','scalar','>=',0,'<',1});
validateattributes(c.actualDampingRatio,{'numeric'}, ...
    {'real','finite','scalar','>=',0,'<',1});
validateattributes(c.lengthFactors,{'numeric'}, ...
    {'real','finite','vector','nonempty','positive'});
assert(c.postMovePeriods>=c.residualWindowPeriods, ...
    'postMovePeriods must be at least residualWindowPeriods.');
assert(ischar(c.outputFolder),'Use single quotes for cfg.outputFolder.');
end

function p = motionParameters(distance,maxSpeed,maxAccel)
% Ordinary trapezoidal speed profile. Short moves become triangular.
p.distanceM = distance;
p.accelMps2 = maxAccel;
p.accelTimeS = min(maxSpeed/maxAccel,sqrt(abs(distance)/maxAccel));
p.peakSpeedMps = maxAccel*p.accelTimeS;
p.cruiseTimeS = max(0,(abs(distance)-maxAccel*p.accelTimeS^2)/p.peakSpeedMps);
p.durationS = 2*p.accelTimeS+p.cruiseTimeS;
end

function [x,v,a] = ordinaryReference(t,p)
x = zeros(size(t)); v = x; a = x;
ta = p.accelTimeS; tc = p.cruiseTimeS; total = p.durationS;
accel = p.accelMps2; peakV = p.peakSpeedMps;
q = t>=0 & t<ta;
x(q) = 0.5*accel*t(q).^2;
v(q) = accel*t(q); a(q) = accel;
q = t>=ta & t<ta+tc;
x(q) = 0.5*accel*ta^2+peakV*(t(q)-ta); v(q) = peakV;
q = t>=ta+tc & t<total;
remaining = total-t(q);
x(q) = abs(p.distanceM)-0.5*accel*remaining.^2;
v(q) = accel*remaining; a(q) = -accel;
x(t>=total) = abs(p.distanceM);
direction = sign(p.distanceM);
x = direction*x; v = direction*v; a = direction*a;
end

function [x,v,a] = shapedReference(t,p,s)
x = zeros(size(t)); v = x; a = x;
for n = 1:numel(s.weights)
    [xn,vn,an] = ordinaryReference(t-s.delaysS(n),p);
    x = x+s.weights(n)*xn;
    v = v+s.weights(n)*vn;
    a = a+s.weights(n)*an;
end
end

function y = pendulumResponse(t,aMid,lengthM,c,initialState)
% Exact linear state transition for piecewise-constant trolley acceleration.
% No Control System Toolbox: expm is a base-MATLAB matrix function.
wn = sqrt(c.gravityMps2/lengthM);
A = [0 1; -wn^2 -2*c.actualDampingRatio*wn]; B = [0;-1/lengthM];
y = zeros(numel(t),2); y(1,:) = initialState.';
lastH = -1; Phi = eye(2); Gamma = zeros(2,1);
for k = 1:numel(t)-1
    h = t(k+1)-t(k);
    if abs(h-lastH)>1e-11
        transition = expm([A B; zeros(1,3)]*h);
        Phi = transition(1:2,1:2); Gamma = transition(1:2,3); lastH = h;
    end
    y(k+1,:) = (Phi*y(k,:).'+Gamma*aMid(k)).';
end
end

function m = movementMetrics(t,y,endS,lengthM,v,aMid,x,c)
angleDeg = y(:,1)*180/pi;
wn = sqrt(c.gravityMps2/lengthM);
alpha = c.actualDampingRatio*wn;
wd = wn*sqrt(1-c.actualDampingRatio^2);
period = 2*pi/wd;
during = t<=endS+1e-9;
residual = t>=endS-1e-9 & t<=endS+c.residualWindowPeriods*period+1e-9;
tr = t(residual); yr = angleDeg(residual);
assert(numel(tr)>1,'Not enough post-move points for residual metrics.');
m.peakDuringDeg = max(abs(angleDeg(during)));
m.residualPeakDeg = max(abs(yr));
m.residualRmsDeg = sqrt(trapz(tr,yr.^2)/(tr(end)-tr(1)));
m.maxSpeedMps = max(abs(v)); m.maxAccelMps2 = max(abs(aMid));
m.finalPositionM = x(end);

% At command end the linear free response is
% e^(-alpha*tau)*(C*cos(wd*tau)+D*sin(wd*tau)).
% R*e^(-alpha*tau), R=sqrt(C^2+D^2), bounds its absolute angle.
% This avoids falsely calling an angle zero-crossing 'settled'.
[~,idx] = min(abs(t-endS));
assert(abs(t(idx)-endS)<1e-8,'Command end is missing from time grid.');
C = y(idx,1); D = (y(idx,2)+alpha*C)/wd;
m.envelopeAtStopDeg = hypot(C,D)*180/pi;
if m.envelopeAtStopDeg<=c.settlingBandDeg
    m.envelopeSettlingS = 0;
elseif alpha==0
    m.envelopeSettlingS = Inf;
else
    m.envelopeSettlingS = log(m.envelopeAtStopDeg/c.settlingBandDeg)/alpha;
end
end

function figures = makePlots(r)
c = r.config; t = r.timeS; b = r.unshaped; z = r.zvd;
blue = [0.00 0.36 0.65]; orange = [0.85 0.32 0.08];
f1 = figure('Color','w','Name','1. Motion and sway','Position',[60 60 1180 780]);
valuesB = {b.positionM,b.speedMps,b.accelerationMps2,b.angleRad*180/pi};
valuesZ = {z.positionM,z.speedMps,z.accelerationMps2,z.angleRad*180/pi};
labels = {'Trolley position (m)','Trolley speed (m/s)', ...
    'Trolley acceleration (m/s^2)','Payload sway angle (deg)'};
for n = 1:4
    ax = subplot(2,2,n,'Parent',f1);
    if n==3
        stairs(ax,t,valuesB{n},'Color',blue,'LineWidth',1.5); hold(ax,'on');
        stairs(ax,t,valuesZ{n},'Color',orange,'LineWidth',1.5);
    else
        plot(ax,t,valuesB{n},'Color',blue,'LineWidth',1.5); hold(ax,'on');
        plot(ax,t,valuesZ{n},'Color',orange,'LineWidth',1.5);
    end
    xlabel(ax,'Time (s)'); ylabel(ax,labels{n});
    title(ax,labels{n}); grid(ax,'on'); box(ax,'on');
    set(ax,'FontSize',10); xlim(ax,[0 t(end)]);
    legend(ax,{'Unshaped','ZVD shaped'},'Location','best');
    yl = ylim(ax);
    line(ax,[b.endTimeS b.endTimeS],yl,'Color',blue,'LineStyle',':', ...
        'HandleVisibility','off');
    line(ax,[z.endTimeS z.endTimeS],yl,'Color',orange,'LineStyle',':', ...
        'HandleVisibility','off');
end
annotation(f1,'textbox',[0.02 0.945 0.96 0.05], ...
    'String','Anti-sway comparison - simulated example', ...
    'EdgeColor','none','FontSize',16,'FontWeight','bold', ...
    'HorizontalAlignment','center');
annotation(f1,'textbox',[0.02 0.005 0.96 0.04], ...
    'String',sprintf(['Design/actual length %.2f/%.2f m; dotted lines mark each move end. ' ...
    'Straight travel, fixed length, ideal trolley tracking.'],c.designLengthM,c.actualLengthM), ...
    'EdgeColor','none','FontSize',10,'HorizontalAlignment','center');
set(f1,'PaperPositionMode','auto');

f2 = figure('Color','w','Name','2. Residual sway after each move', ...
    'Position',[100 100 1060 560]);
ax = axes('Parent',f2,'Position',[0.10 0.17 0.85 0.66]);
period = 2*pi*sqrt(c.actualLengthM/c.gravityMps2) ...
    /sqrt(1-c.actualDampingRatio^2);
window = c.residualWindowPeriods*period;
qb = t>=b.endTimeS-1e-9 & t<=b.endTimeS+window+1e-9;
qz = t>=z.endTimeS-1e-9 & t<=z.endTimeS+window+1e-9;
plot(ax,t(qb)-b.endTimeS,b.angleRad(qb)*180/pi,'Color',blue,'LineWidth',1.7);
hold(ax,'on');
plot(ax,t(qz)-z.endTimeS,z.angleRad(qz)*180/pi,'Color',orange,'LineWidth',1.7);
line(ax,[0 window],[c.settlingBandDeg c.settlingBandDeg], ...
    'Color',[0.4 0.4 0.4],'LineStyle','--','HandleVisibility','off');
line(ax,[0 window],[-c.settlingBandDeg -c.settlingBandDeg], ...
    'Color',[0.4 0.4 0.4],'LineStyle','--','HandleVisibility','off');
grid(ax,'on'); box(ax,'on'); xlim(ax,[0 window]); set(ax,'FontSize',11);
xlabel(ax,'Time since this profile finished (s)'); ylabel(ax,'Payload sway angle (deg)');
legend(ax,{'Unshaped','ZVD shaped'},'Location','best');
annotation(f2,'textbox',[0.03 0.90 0.94 0.07], ...
    'String','Residual sway - equal observation windows', ...
    'EdgeColor','none','FontSize',16,'FontWeight','bold','HorizontalAlignment','center');
annotation(f2,'textbox',[0.03 0.025 0.94 0.07], ...
    'String',sprintf(['Each trace starts at its OWN command end. Dashed band: +/- %.2f deg ' ...
    '(chosen test threshold). Simulation, not measured crane data.'],c.settlingBandDeg), ...
    'EdgeColor','none','FontSize',10,'HorizontalAlignment','center');
set(f2,'PaperPositionMode','auto');
figures = {f1,f2};

if ~isempty(r.lengthSweep)
    f3 = figure('Color','w','Name','3. Length-error sensitivity', ...
        'Position',[130 130 1060 560]);
    ax = axes('Parent',f3,'Position',[0.10 0.17 0.85 0.66]);
    s = r.lengthSweep;
    plot(ax,s.LengthError_percent,s.UnshapedResidualPeak_deg,'-o', ...
        'Color',blue,'LineWidth',1.7,'MarkerSize',5); hold(ax,'on');
    plot(ax,s.LengthError_percent,s.ZVDResidualPeak_deg,'-s', ...
        'Color',orange,'LineWidth',1.7,'MarkerSize',5);
    grid(ax,'on'); box(ax,'on'); set(ax,'FontSize',11);
    xlabel(ax,'Actual length error relative to design length (%)');
    ylabel(ax,'Residual peak sway angle (deg)');
    legend(ax,{'Unshaped','ZVD shaped'},'Location','best');
    annotation(f3,'textbox',[0.03 0.90 0.94 0.07], ...
        'String','Sensitivity to rope-length error', ...
        'EdgeColor','none','FontSize',16,'FontWeight','bold','HorizontalAlignment','center');
    annotation(f3,'textbox',[0.03 0.025 0.94 0.07], ...
        'String',sprintf(['Same shaper tuned to %.2f m in every case. Actual length is constant ' ...
        'during each move; simultaneous hoisting is not included.'],c.designLengthM), ...
        'EdgeColor','none','FontSize',10,'HorizontalAlignment','center');
    set(f3,'PaperPositionMode','auto'); figures{end+1} = f3;
end
end

function animateComparison(r)
% Geometry display only: dynamics were calculated before animation starts.
c = r.config; L = c.actualLengthM;
f = figure('Color','w','Name','Anti-sway animation - close to stop', ...
    'Position',[80 80 1160 570]);
blue = [0.00 0.36 0.65]; orange = [0.85 0.32 0.08];
colors = {blue,orange}; names = {'Unshaped','ZVD shaped'};
margin = max(0.4,0.4*L);
lowX = min(0,c.distanceM)-margin; highX = max(0,c.distanceM)+margin;
rope = cell(1,2); bob = rope; trolley = rope; clockText = rope;
for n = 1:2
    ax = subplot(1,2,n,'Parent',f); hold(ax,'on');
    plot(ax,[lowX highX],[0 0],'Color',[0.35 0.35 0.35],'LineWidth',2);
    plot(ax,[c.distanceM c.distanceM],[-1.15*L 0.15*L],'k:');
    trolley{n} = plot(ax,0,0,'s','Color',colors{n}, ...
        'MarkerFaceColor',colors{n},'MarkerSize',13);
    rope{n} = plot(ax,[0 0],[0 -L],'Color',colors{n},'LineWidth',2);
    bob{n} = plot(ax,0,-L,'o','Color',colors{n}, ...
        'MarkerFaceColor',colors{n},'MarkerSize',11);
    clockText{n} = text(ax,lowX+0.04*(highX-lowX),0.18*L,'', ...
        'FontSize',11,'VerticalAlignment','bottom');
    title(ax,names{n}); xlabel(ax,'Horizontal position (m)'); ylabel(ax,'Height (m)');
    axis(ax,'equal'); xlim(ax,[lowX highX]); ylim(ax,[-1.25*L 0.35*L]);
    grid(ax,'on'); box(ax,'on');
end
annotation(f,'textbox',[0.02 0.01 0.96 0.06], ...
    'String','Simulated geometry, true length/angle scale. Close this window to stop playback.', ...
    'EdgeColor','none','HorizontalAlignment','center','FontSize',10);
frameTime = 1/25;
endPlayback = min(r.timeS(end),r.zvd.endTimeS+2*pi*sqrt(L/c.gravityMps2));
for frameT = 0:c.animationSpeed*frameTime:endPlayback
    if ~ishandle(f), break; end
    pos = [interp1(r.timeS,r.unshaped.positionM,frameT), ...
        interp1(r.timeS,r.zvd.positionM,frameT)];
    theta = [interp1(r.timeS,r.unshaped.angleRad,frameT), ...
        interp1(r.timeS,r.zvd.angleRad,frameT)];
    for n = 1:2
        bobX = pos(n)+L*sin(theta(n)); bobY = -L*cos(theta(n));
        set(trolley{n},'XData',pos(n));
        set(rope{n},'XData',[pos(n) bobX],'YData',[0 bobY]);
        set(bob{n},'XData',bobX,'YData',bobY);
        set(clockText{n},'String',sprintf('t = %.2f s | sway = %.2f deg', ...
            frameT,theta(n)*180/pi));
    end
    drawnow;
    pause(frameTime);
end
end
