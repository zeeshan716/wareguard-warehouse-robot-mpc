%% WareGuard CEP - Step 2: Warehouse Robot with Variable-Speed Dynamic Obstacle
% Runs the warehouse mission (Charging [5,5] -> Sorting [52,15] ->
% Unloading [15,42] -> Charging [5,5]) with a dynamic circular obstacle
% moving back-and-forth along a straight diagonal path between the Sorting
% Station barrier and the upper-right Office Space wall at randomly
% changing speeds and intervals.

clc; close all;

% Ensure MATLAB's working folder is this Step 2 directory
scriptDir = fileparts(mfilename('fullpath'));
if ~isempty(scriptDir)
    cd(scriptDir);
end

%% 1. Load Static Warehouse Map & Mission Stations
% Note: Per CEP Section B.4, the dynamic obstacle is NOT added permanently
% to the static map; logicalMap stays completely unmodified.
load('warehouseMaps.mat', 'logicalMap');
map = binaryOccupancyMap(logicalMap);

chargingStn  = [5, 5];
loadingStn   = [52, 15];
unloadingStn = [15, 42];

%% 2. Configure Straight Diagonal Variable-Speed Moving Obstacle
% Diagonal straight line spanning the corridor after the turn from Sorting
% Station [52, 15] toward Unloading Station [15, 42]:
%   - Start point: just top-left of Sorting Station / conveyor barrier
%   - End point:   just below the bottom-left wall of Office Space
obsPathStart     = [41.5, 19.0];   % [x1, y1] (meters)
obsPathEnd       = [50.0, 34.5];   % [x2, y2] (meters)
obsRadius        = 0.85;           % Obstacle radius (meters)
obsSpeedRange    = [0.10, 0.30];   % Random speed limits [vMin, vMax] (m/s)
obsIntervalRange = [5.0, 14.0];    % Random time interval between speed changes [dtMin, dtMax] (s)

rng('shuffle');
obsRandomSeed    = randi([1, 99999]); % Fresh random speed/timing profile each run

% Pack into 1x10 vector read by the Simulink Obstacle Config block
obsParams = [obsPathStart, obsPathEnd, obsRadius, obsSpeedRange, obsIntervalRange, obsRandomSeed];

fprintf('=== Dynamic Obstacle Configuration ===\n');
fprintf('Straight Line : [%.1f, %.1f] <--> [%.1f, %.1f] (angle = %.1f deg)\n', ...
    obsPathStart(1), obsPathStart(2), obsPathEnd(1), obsPathEnd(2), ...
    atan2d(obsPathEnd(2) - obsPathStart(2), obsPathEnd(1) - obsPathStart(1)));
fprintf('Speed Range   : %.2f to %.2f m/s (changes randomly every %.1f - %.1f s)\n', ...
    obsSpeedRange(1), obsSpeedRange(2), obsIntervalRange(1), obsIntervalRange(2));
fprintf('Random Seed   : %d\n\n', obsRandomSeed);

%% 3. Preview Static Map with Stations & Diagonal Obstacle Track
figPreview = figure('Name', 'Warehouse Setup & Diagonal Obstacle Track', ...
    'Color', 'w', 'Position', [80, 80, 720, 620]);
axPrev = axes('Parent', figPreview);
show(map, 'Parent', axPrev);
hold(axPrev, 'on');
plot(axPrev, chargingStn(1), chargingStn(2), 'ks', 'MarkerSize', 10, 'MarkerFaceColor', [0.2 0.6 0.9]);
plot(axPrev, loadingStn(1), loadingStn(2), 'ks', 'MarkerSize', 10, 'MarkerFaceColor', [0.95 0.75 0.15]);
plot(axPrev, unloadingStn(1), unloadingStn(2), 'ks', 'MarkerSize', 10, 'MarkerFaceColor', [0.2 0.75 0.3]);
text(axPrev, chargingStn(1)+1, chargingStn(2), 'Charging [5,5]', 'FontWeight', 'bold');
text(axPrev, loadingStn(1)-8, loadingStn(2)-2.2, 'Sorting [52,15]', 'FontWeight', 'bold');
text(axPrev, unloadingStn(1)+1, unloadingStn(2)+1.5, 'Unloading [15,42]', 'FontWeight', 'bold');

plot(axPrev, [obsPathStart(1), obsPathEnd(1)], [obsPathStart(2), obsPathEnd(2)], ...
    'r-', 'LineWidth', 2.8);
plot(axPrev, [obsPathStart(1), obsPathEnd(1)], [obsPathStart(2), obsPathEnd(2)], ...
    'ro', 'MarkerSize', 7, 'MarkerFaceColor', 'r');
text(axPrev, mean([obsPathStart(1), obsPathEnd(1)]) + 1.2, ...
    mean([obsPathStart(2), obsPathEnd(2)]), 'Dynamic Obstacle Line', ...
    'Color', [0.8 0 0], 'FontWeight', 'bold');
title(axPrev, 'Warehouse Layout & Preset Straight Diagonal Obstacle Path');
hold(axPrev, 'off');
drawnow;

%% 4. Open and Run Simulink Model
modelName = 'wareGuardObstacleModel';
open_system([modelName '.slx']);
fprintf('Running Simulink simulation...\n');
simulation = sim([modelName '.slx']);
fprintf('Simulation complete!\n\n');

%% 5. Extract Logged Signals & Plot Verification Summary
if isa(simulation.Pose, 'timeseries')
    tVec     = simulation.Pose.Time;
    poseData = squeeze(simulation.Pose.Data);
else
    tVec     = simulation.tout;
    poseData = squeeze(simulation.Pose);
end
if size(poseData, 1) == 3 && size(poseData, 2) ~= 3
    poseData = poseData';
end

if isa(simulation.ObstacleState, 'timeseries')
    tObs    = simulation.ObstacleState.Time;
    obsData = squeeze(simulation.ObstacleState.Data);
else
    tObs    = simulation.tout;
    obsData = squeeze(simulation.ObstacleState);
end
if size(obsData, 1) == 5 && size(obsData, 2) ~= 5
    obsData = obsData';
end

if isa(simulation.ObstacleDist, 'timeseries')
    tDist    = simulation.ObstacleDist.Time;
    distData = squeeze(simulation.ObstacleDist.Data);
else
    tDist    = simulation.tout;
    distData = squeeze(simulation.ObstacleDist);
end
if size(distData, 1) == 3 && size(distData, 2) ~= 3
    distData = distData';
end

[minClearance, idxMin] = min(distData(:, 2));
fprintf('Minimum Robot-to-Obstacle Surface Clearance: %.2f m (at t = %.1f s)\n', ...
    minClearance, tDist(idxMin));

% Match robot pose index to closest approach timestamp
[~, idxRobMin] = min(abs(tVec - tDist(idxMin)));
[~, idxObsMin] = min(abs(tObs - tDist(idxMin)));

figSummary = figure('Name', 'Step 2 Verification: Trajectory, Variable Obstacle Speed & Distance', ...
    'Color', 'w', 'Position', [100, 60, 1280, 520]);

% Left Panel: Map + Robot Trajectory + Diagonal Obstacle Track
ax1 = subplot(1, 2, 1, 'Parent', figSummary);
show(map, 'Parent', ax1);
hold(ax1, 'on');
hRob = plot(ax1, poseData(:,1), poseData(:,2), 'b-', 'LineWidth', 1.8);
hObsLine = plot(ax1, [obsPathStart(1), obsPathEnd(1)], [obsPathStart(2), obsPathEnd(2)], ...
    'r--', 'LineWidth', 2.4);
hCloseRob = plot(ax1, poseData(idxRobMin,1), poseData(idxRobMin,2), 'bo', ...
    'MarkerSize', 8, 'MarkerFaceColor', 'c');
hCloseObs = plot(ax1, obsData(idxObsMin,1), obsData(idxObsMin,2), 'ro', ...
    'MarkerSize', 9, 'MarkerFaceColor', 'r');
legend(ax1, [hRob, hObsLine, hCloseRob, hCloseObs], ...
    {'Robot Trajectory (Pure Pursuit)', 'Diagonal Obstacle Track', ...
     'Robot @ Closest Approach', 'Obstacle @ Closest Approach'}, ...
    'Location', 'southwest');
title(ax1, sprintf('Robot Route vs. Diagonal Obstacle (Min Clearance = %.2f m)', minClearance));
hold(ax1, 'off');

% Top-Right Panel: Obstacle Randomly Varying Speed Profile
ax2 = subplot(2, 2, 2, 'Parent', figSummary);
plot(ax2, tObs, obsData(:,4), 'r-', 'LineWidth', 1.5);
grid(ax2, 'on');
xlabel(ax2, 'Simulation Time (s)');
ylabel(ax2, 'Obstacle Speed (m/s)');
ylim(ax2, [0, obsSpeedRange(2) + 0.1]);
title(ax2, 'Dynamic Obstacle Random Variable-Speed Profile');

% Bottom-Right Panel: Robot-to-Obstacle Distance Signals
ax3 = subplot(2, 2, 4, 'Parent', figSummary);
plot(ax3, tDist, distData(:,2), 'k-', 'LineWidth', 1.3);
hold(ax3, 'on');
plot(ax3, tDist, distData(:,3), 'm--', 'LineWidth', 1.2);
grid(ax3, 'on');
xlabel(ax3, 'Simulation Time (s)');
ylabel(ax3, 'Distance (m)');
legend(ax3, {'True Surface Clearance', 'Forward Sensor Distance'}, 'Location', 'northeast');
title(ax3, 'Robot-to-Obstacle Distance Signal Over Mission');
hold(ax3, 'off');
