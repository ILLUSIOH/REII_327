function results = REII_Known_Obstacle_Tests(overrides)
% Editable, offline known-obstacle geometry test. Run the whole file, or:
%   results = REII_Known_Obstacle_Tests;
% BASE MATLAB ONLY. No hardware is driven; all dimensions below are examples.
%
% Coordinates are [s,h]: distance ALONG THE FIXED RAIL, and payload-centre
% height ABOVE THE FLOOR. This is NOT free XY movement or a top-down map.
% Each obstacle must first be conservatively mapped to blocked s/h intervals
% using the actual course, including bends and payload clearance in 3D.
% Changing rail curvature is NOT simulated. New/moving obstacles are not seen.
% Assumed sway is a clearance allowance, not a measured/guaranteed sway limit.

%% EDIT EXAMPLE SETTINGS HERE
c.start = [0.30 0.45];
c.goal = [2.70 0.45];
c.sLimitsM = [0.0 3.0];    % Permitted centre positions after travel margins
c.hLimitsM = [0.20 1.70];  % Permitted payload-centre heights
c.railHeightM = 2.20;     % Suspension-point height above floor
c.obstacles = [1.10 1.90 0.00 0.75]; % Rows: [sMin sMax hMin hMax]
c.payloadHalfWidthM = 0.10;
c.payloadHalfHeightM = 0.10;
c.clearanceM = 0.05;
c.positionUncertaintyM = 0.02;
c.assumedSwayDeg = 5.0;   % EXAMPLE bound requiring physical verification
c.minimumTravelHeightM = 1.20;
c.extraHeightM = 0.03;    % Additional separation above inflated obstacle
c.showFigure = true;
c.saveOutputs = true;

if nargin < 1, overrides = struct(); end
assert(isstruct(overrides) && isscalar(overrides),'Use a scalar override struct.');
names = fieldnames(overrides);
for n = 1:numel(names)
    assert(isfield(c,names{n}),['Unknown setting: ' names{n}]);
    c.(names{n}) = overrides.(names{n});
end
assert(all(isfinite([c.start c.goal c.sLimitsM c.hLimitsM])), ...
    'Start, goal and limits must be finite.');
assert(numel(c.start)==2 && numel(c.goal)==2 ...
    && numel(c.sLimitsM)==2 && numel(c.hLimitsM)==2, 'Use two-element coordinates/limits.');
assert(c.sLimitsM(1)<c.sLimitsM(2) && c.hLimitsM(1)<c.hLimitsM(2), ...
    'Limits must be ordered.');
assert(isempty(c.obstacles) || (size(c.obstacles,2)==4 ...
    && all(isfinite(c.obstacles(:))) ...
    && all(c.obstacles(:,1)<c.obstacles(:,2)) ...
    && all(c.obstacles(:,3)<c.obstacles(:,4))), 'Check obstacle rectangles.');
assert(c.railHeightM>c.hLimitsM(2),'Rail must be above the payload range.');
assert(all([c.payloadHalfWidthM c.payloadHalfHeightM c.clearanceM ...
    c.positionUncertaintyM c.assumedSwayDeg]>=0) && c.assumedSwayDeg<90 ...
    && c.extraHeightM>0,'Margins must be nonnegative and angle below 90 degrees.');

%% INFLATE OBSTACLES AND PLAN AXIS-BY-AXIS MOVEMENT
longestLengthM = c.railHeightM-c.hLimitsM(1);
marginS = c.payloadHalfWidthM+c.clearanceM+c.positionUncertaintyM ...
    +longestLengthM*sin(c.assumedSwayDeg*pi/180);
marginH = c.payloadHalfHeightM+c.clearanceM+c.positionUncertaintyM ...
    +longestLengthM*(1-cos(c.assumedSwayDeg*pi/180));
blocked = c.obstacles;
if ~isempty(blocked)
    blocked(:,1) = blocked(:,1)-marginS; blocked(:,2) = blocked(:,2)+marginS;
    blocked(:,3) = blocked(:,3)-marginH; blocked(:,4) = blocked(:,4)+marginH;
end
[route,planOK,planReason] = planLiftTraverseLower(c,blocked);
[directOK,directReason] = routeClear([c.start;c.goal],c,blocked);

%% FIXED REGRESSION CASES FOR THE VALIDATOR
% Use an independent fixed fixture so these tests remain meaningful when you
% edit the demonstration geometry above. These check software geometry only.
f.sLimitsM = [0 3]; f.hLimitsM = [0.2 1.7];
r = [1.0 2.0 0.0 0.9];
safe = [0.3 0.4;0.3 1.2;2.7 1.2;2.7 0.4];
cases = {
 'Clear endpoints but blocked segment', [0.3 0.4;2.7 0.4], r, false;
 'Lift traverse lower', safe, r, true;
 'Goal inside obstacle', [0.3 0.4;1.5 0.4], r, false;
 'Outside permitted travel', [-0.1 1.2;0.3 1.2], r, false;
 'Touching obstacle boundary', [0.3 0.9;2.7 0.9], r, false;
 'Reverse clear route', flipud(safe), r, true;
 'Stationary clear point', [0.3 0.4], r, true;
 'Stationary blocked point', [1.5 0.4], r, false;
 'No mapped obstacles', [0.3 0.4;2.7 0.4], zeros(0,4), true;
 'Nonfinite waypoint', [0.3 0.4;NaN 1.2], r, false
};
actual = false(size(cases,1),1); reasons = cell(size(actual));
for n = 1:size(cases,1)
    [actual(n),reasons{n}] = routeClear(cases{n,2},f,cases{n,3});
end
expected = cell2mat(cases(:,4));
testResults = table(cases(:,1),expected,actual,actual==expected,reasons, ...
    'VariableNames',{'Test','ExpectedClear','ActualClear','Pass','Reason'});
assert(all(testResults.Pass),'A geometry regression case failed.');
% Separate planner check: insufficient permitted height must reject the route.
f.start = [0.3 0.4]; f.goal = [2.7 0.4]; f.minimumTravelHeightM = 0.4;
f.extraHeightM = 0.03; f.hLimitsM = [0.2 0.8];
[~,tooHighOK] = planLiftTraverseLower(f,r);
assert(~tooHighOK,'Planner must reject insufficient permitted clearance height.');

fprintf('\nOFFLINE KNOWN-OBSTACLE GEOMETRY - EXAMPLE DIMENSIONS\n');
fprintf('Direct route clear: %d (%s)\n',directOK,directReason);
fprintf('Axis-by-axis route clear: %d (%s)\n',planOK,planReason);
fprintf('Applied margins: along rail %.3f m; height %.3f m\n',marginS,marginH);
disp(testResults);
fprintf('Ten geometry cases and one insufficient-height planner check passed.\n');
if planOK
    fprintf('Planned [distance-along-rail, height-above-floor] waypoints:\n'); disp(route);
end

fig = [];
if c.showFigure
    fig = figure('Color','w','Name','Known-obstacle geometry test','Position',[80 80 1100 650]);
    ax = axes('Parent',fig,'Position',[0.10 0.19 0.85 0.66]); hold(ax,'on');
    for n = 1:size(blocked,1)
        rectangle('Parent',ax,'Position',[blocked(n,1) blocked(n,3) ...
            blocked(n,2)-blocked(n,1) blocked(n,4)-blocked(n,3)], ...
            'FaceColor',[1.0 0.91 0.84],'EdgeColor',[0.85 0.40 0.15],'LineStyle','--');
        rectangle('Parent',ax,'Position',[c.obstacles(n,1) c.obstacles(n,3) ...
            c.obstacles(n,2)-c.obstacles(n,1) c.obstacles(n,4)-c.obstacles(n,3)], ...
            'FaceColor',[0.5 0.55 0.60],'EdgeColor',[0.2 0.25 0.3]);
    end
    a = plot(ax,[c.start(1) c.goal(1)],[c.start(2) c.goal(2)], ...
        'r:','LineWidth',2);
    handles = a; labels = {'Direct request'};
    if planOK
        b = plot(ax,route(:,1),route(:,2),'-o','Color',[0.0 0.4 0.65],'LineWidth',2);
        handles = [handles b]; labels{end+1} = 'Checked axis-by-axis route';
    end
    plot(ax,c.start(1),c.start(2),'go','MarkerFaceColor','g','MarkerSize',9);
    plot(ax,c.goal(1),c.goal(2),'ks','MarkerFaceColor','k','MarkerSize',8);
    xlim(ax,c.sLimitsM); ylim(ax,c.hLimitsM); grid(ax,'on'); box(ax,'on');
    xlabel(ax,'Distance along fixed rail, s (m)'); ylabel(ax,'Payload-centre height above floor, h (m)');
    legend(ax,handles,labels,'Location','best'); set(ax,'FontSize',11);
    title(ax,'Grey: mapped obstacle | orange: expanded exclusion region');
    annotation(fig,'textbox',[0.04 0.91 0.92 0.06], ...
        'String','Known-obstacle clearance - simulated example', ...
        'EdgeColor','none','FontSize',17,'FontWeight','bold','HorizontalAlignment','center');
    annotation(fig,'textbox',[0.04 0.035 0.92 0.075], ...
        'String',['This is a rail-distance/height diagram, not a top-down XY map. ' ...
        'Margins assume a bounded sway angle; actual curved-course clearance still needs verification.'], ...
        'EdgeColor','none','FontSize',10,'HorizontalAlignment','center');
    set(fig,'PaperPositionMode','auto');
end
results.config = c; results.expandedObstacles = blocked;
results.route = route; results.routeClear = planOK; results.reason = planReason;
results.tests = testResults; results.marginS = marginS; results.marginH = marginH;
if c.saveOutputs
    out = fullfile(fileparts(mfilename('fullpath')),'obstacle_test_results');
    if ~exist(out,'dir'), mkdir(out); end
    writetable(testResults,fullfile(out,'Obstacle_Test_Results.csv'));
    if planOK
        writetable(array2table(route,'VariableNames',{'RailDistance_m','HeightAboveFloor_m'}), ...
            fullfile(out,'Planned_Waypoints.csv'));
    end
    save(fullfile(out,'Obstacle_Test_Results.mat'),'results');
    if ~isempty(fig), print(fig,fullfile(out,'Obstacle_Path.png'),'-dpng','-r180'); end
    fprintf('Results: %s\n',out);
end
end

function [route,ok,reason] = planLiftTraverseLower(c,rects)
route = [c.start;c.goal];
sameHeight = abs(c.start(2)-c.goal(2))<1e-12;
sameRailPosition = abs(c.start(1)-c.goal(1))<1e-12;
[direct,~] = routeClear(route,c,rects);
if direct && (sameHeight || sameRailPosition)
    ok = true; reason = 'Clear single-axis route'; return;
end
crossHeight = max([c.minimumTravelHeightM c.start(2) c.goal(2)]);
left = min(c.start(1),c.goal(1)); right = max(c.start(1),c.goal(1));
for n = 1:size(rects,1)
    if rects(n,2)>=left && rects(n,1)<=right
        crossHeight = max(crossHeight,rects(n,4)+c.extraHeightM);
    end
end
if crossHeight>c.hLimitsM(2)
    route = zeros(0,2); ok = false;
    reason = 'No permitted lift-traverse-lower route: required height exceeds limit'; return;
end
route = [c.start;c.start(1) crossHeight;c.goal(1) crossHeight;c.goal];
route = route([true;any(abs(diff(route,1,1))>1e-12,2)],:);
[ok,reason] = routeClear(route,c,rects);
if ~ok, reason = ['No clear lift-traverse-lower route: ' reason]; end
end

function [ok,reason] = routeClear(route,c,rects)
ok = false;
if ~isnumeric(route) || isempty(route) || size(route,2)~=2 || any(~isfinite(route(:)))
    reason = 'Invalid/nonfinite waypoint data'; return;
end
if any(route(:,1)<c.sLimitsM(1) | route(:,1)>c.sLimitsM(2)) ...
        || any(route(:,2)<c.hLimitsM(1) | route(:,2)>c.hLimitsM(2))
    reason = 'Waypoint outside permitted centre-position limits'; return;
end
for n = 1:size(rects,1)
    inside = route(:,1)>=rects(n,1)-1e-12 & route(:,1)<=rects(n,2)+1e-12 ...
        & route(:,2)>=rects(n,3)-1e-12 & route(:,2)<=rects(n,4)+1e-12;
    if any(inside), reason = 'Waypoint touches/enters an expanded obstacle'; return; end
    for k = 1:size(route,1)-1
        if segmentHitsRectangle(route(k,:),route(k+1,:),rects(n,:))
            reason = sprintf('Segment %d touches/enters obstacle %d',k,n); return;
        end
    end
end
ok = true; reason = 'All points and complete segments clear under stated assumptions';
end

function hit = segmentHitsRectangle(p0,p1,r)
% Slab intersection checks the ENTIRE segment; touching counts as collision.
low = [r(1) r(3)]; high = [r(2) r(4)]; delta = p1-p0;
t0 = 0; t1 = 1;
for dim = 1:2
    if abs(delta(dim))<1e-12
        if p0(dim)<low(dim)-1e-12 || p0(dim)>high(dim)+1e-12
            hit = false; return;
        end
    else
        a = (low(dim)-p0(dim))/delta(dim);
        b = (high(dim)-p0(dim))/delta(dim);
        t0 = max(t0,min(a,b)); t1 = min(t1,max(a,b));
        if t0>t1+1e-12, hit = false; return; end
    end
end
hit = true;
end
