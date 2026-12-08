%% WareGuard CEP - Step 3: Event-Triggered Finite-Set MPC + Dynamic Obstacle Avoidance
% Runs the upgraded warehouse mission (with cone-free shortcut-PRM path
% planning) using Pure Pursuit as the nominal path guide + Event-Triggered
% 6-Maneuver Finite-Set MPC + 5-Step Control Buffer + Hard Safety STOP.

clc; close all;

scriptDir = fileparts(mfilename('fullpath'));
if ~isempty(scriptDir)
    cd(scriptDir);
end

%% 1. Load Static Warehouse Map & Mission Coordinates
load('warehouseMaps.mat', 'logicalMap');
map = binaryOccupancyMap(logicalMap);

chargingStn  = [5, 5];
loadingStn   = [52, 15];
unloadingStn = [15, 42];

%% 2. Configure Variable-Speed Straight Diagonal Moving Obstacle
obsPathStart     = [41.5, 19.0];   % Bottom-left of diagonal track (near Sorting Station barrier)
obsPathEnd       = [50.0, 34.5];   % Top-right of diagonal track (below Office Space wall)
obsRadius        = 0.85;           % Obstacle radius (m)
obsSpeedRange    = [0.10, 0.30];   % Random speed range [vMin, vMax] (m/s)
obsIntervalRange = [5.0, 14.0];    % Random interval between speed changes (s)

rng('shuffle');
obsRandomSeed    = randi([1, 99999]); % Fresh random variable-speed profile every run
obsParams        = [obsPathStart, obsPathEnd, obsRadius, obsSpeedRange, obsIntervalRange, obsRandomSeed];

%% 3. Configure Event-Triggered MPC & Safety Thresholds (CEP Sections A.2 & A.3)
% [dtMPC, eThresh, dDetect, dStop, dResume, vMax, wMax, dtPred]
dtMPC   = 0.20;   % Discrete MPC control update interval (5 Hz, CEP Table 3)
eThresh = 0.18;   % Cross-track error trigger threshold |e| (m, scaled to 60m map)
dDetect = 6.50;   % Obstacle avoidance wake-up trigger distance (m, 60m map scale)
dStop   = 0.35;   % Emergency SAFETY STOP surface clearance threshold (m)
dResume = 0.65;   % Safe resume surface clearance after SAFETY STOP (m)
vMax    = 0.15;   % Forward speed limit (m/s, CEP Table 3)
wMax    = 0.80;   % Turning-rate limit (rad/s, CEP Table 3)
dtPred  = 2.00;   % 5-step predictive rollout step for dynamic obstacle avoidance (s)

mpcParams = [dtMPC, eThresh, dDetect, dStop, dResume, vMax, wMax, dtPred];

fprintf('=== WareGuard Event-Triggered MPC Configuration ===\n');
fprintf('Control Sample Time : %.2f s (5-step buffer = %.1f s)\n', dtMPC, 5*dtMPC);
fprintf('Speed / Turn Limits : v_max = %.2f m/s | omega_max = +/-%.2f rad/s\n', vMax, wMax);
fprintf('Trigger Thresholds  : |e| > %.2f m | d_detect < %.2f m | Stale >= 5 steps\n', eThresh, dDetect);
fprintf('Safety Override     : STOP at d < %.2f m | Resume at d > %.2f m\n', dStop, dResume);
fprintf('Obstacle Seed       : %d (Speeds %.2f - %.2f m/s)\n\n', obsRandomSeed, obsSpeedRange(1), obsSpeedRange(2));

%% 4. Open and Run Simulink Model
modelName = 'wareGuardMPCModel';
open_system([modelName '.slx']);
fprintf('Running Event-Triggered MPC simulation...\n');
simulation = sim([modelName '.slx']);
fprintf('Simulation complete!\n\n');

%% 5. Extract Logged Results & Compute CEP Performance Metrics
if isa(simulation.Pose, 'timeseries')
    tPose    = simulation.Pose.Time;
    poseData = squeeze(simulation.Pose.Data);
else
    tPose    = simulation.tout;
    poseData = squeeze(simulation.Pose);
end
if size(poseData, 1) == 3 && size(poseData, 2) ~= 3, poseData = poseData'; end

tObs    = simulation.ObstacleState.Time;
obsData = squeeze(simulation.ObstacleState.Data);
if size(obsData, 1) == 5 && size(obsData, 2) ~= 5, obsData = obsData'; end

tDist    = simulation.ObstacleDist.Time;
distData = squeeze(simulation.ObstacleDist.Data);
if size(distData, 1) == 3 && size(distData, 2) ~= 3, distData = distData'; end

tMPC    = simulation.MPCDebug.Time;
dbgData = squeeze(simulation.MPCDebug.Data);
if size(dbgData, 1) == 15 && size(dbgData, 2) ~= 15, dbgData = dbgData'; end

activeMask  = (dbgData(:, 1) > 0); % Exclude parked station loading pauses
rmseErr     = sqrt(mean(dbgData(activeMask, 2).^2));
meanErr     = mean(dbgData(activeMask, 2));
minClear    = min(distData(:, 2));
totalSolves = round(dbgData(end, 3));
totalSteps  = max(1, round(dbgData(end, 4)));
cpuSavedPct = 100.0 * (1.0 - totalSolves / totalSteps);

fprintf('================ STEP 3 PERFORMANCE SUMMARY ================\n');
fprintf('Mission Completion Time      : %.1f s\n', tPose(end));
fprintf('Minimum Obstacle Clearance   : %.2f m (Safety Collision = 0.00 m)\n', minClear);
fprintf('Path Tracking Error (Mean)   : %.3f m\n', meanErr);
fprintf('Path Tracking Error (RMSE)   : %.3f m\n', rmseErr);
fprintf('Active 0.2s Control Steps    : %d steps\n', totalSteps);
fprintf('Logged MPC Recalculations    : %d solves (%.1f%% fewer than every-step MPC!)\n', totalSolves, cpuSavedPct);
fprintf('============================================================\n');

%% 6. Plot 4-Panel Verification Dashboard
figDash = figure('Name', 'Step 3 Verification: Event-Triggered MPC & Obstacle Avoidance', ...
    'Color', 'w', 'Position', [70, 50, 1380, 780]);

% Panel 1: Full Warehouse Trajectory (Clean Cone-Free Path + Avoidance)
ax1 = subplot(2, 2, 1, 'Parent', figDash);
show(map, 'Parent', ax1); hold(ax1, 'on');
plot(ax1, poseData(:,1), poseData(:,2), 'Color', [0 0.62 0.15], 'LineWidth', 2.0);
plot(ax1, [obsPathStart(1), obsPathEnd(1)], [obsPathStart(2), obsPathEnd(2)], 'r--', 'LineWidth', 2.4);
plot(ax1, chargingStn(1), chargingStn(2), 'ks', 'MarkerSize', 9, 'MarkerFaceColor', [0.2 0.6 0.9]);
plot(ax1, loadingStn(1), loadingStn(2), 'ks', 'MarkerSize', 9, 'MarkerFaceColor', [0.95 0.75 0.15]);
plot(ax1, unloadingStn(1), unloadingStn(2), 'ks', 'MarkerSize', 9, 'MarkerFaceColor', [0.2 0.75 0.3]);
legend(ax1, {'Actual Robot Trajectory (MPC)', 'Diagonal Obstacle Track'}, 'Location', 'southwest');
title(ax1, sprintf('Full Mission Trajectory (Min Clearance = %.2f m, RMSE = %.3f m)', minClear, rmseErr));
hold(ax1, 'off');

% Panel 2: Zoomed Corridor Showing Obstacle Avoidance & Return-to-Path
ax2 = subplot(2, 2, 2, 'Parent', figDash);
show(map, 'Parent', ax2); hold(ax2, 'on');
plot(ax2, poseData(:,1), poseData(:,2), 'Color', [0 0.62 0.15], 'LineWidth', 2.4);
plot(ax2, [obsPathStart(1), obsPathEnd(1)], [obsPathStart(2), obsPathEnd(2)], 'r--', 'LineWidth', 2.2);
[~, idxClosest] = min(distData(:, 2));
[~, idxPoseCl]  = min(abs(tPose - tDist(idxClosest)));
[~, idxObsCl]   = min(abs(tObs - tDist(idxClosest)));
plot(ax2, poseData(idxPoseCl,1), poseData(idxPoseCl,2), 'go', 'MarkerSize', 9, 'MarkerFaceColor', 'c');
plot(ax2, obsData(idxObsCl,1), obsData(idxObsCl,2), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
xlim(ax2, [34, 56]); ylim(ax2, [14, 38]);
legend(ax2, {'Robot Path (Avoid + Return)', 'Obstacle Track', 'Robot @ Closest Point', 'Obstacle @ Closest Point'}, ...
    'Location', 'southwest');
title(ax2, 'Zoomed Diagonal Corridor: Avoidance & Smooth Return to Route');
hold(ax2, 'off');

% Panel 3: Obstacle Surface Clearance & Safety Thresholds
ax3 = subplot(2, 2, 3, 'Parent', figDash);
plot(ax3, tDist, distData(:,2), 'k-', 'LineWidth', 1.4); hold(ax3, 'on');
yline(ax3, dDetect, 'b:', 'Avoidance Trigger (5.5m)', 'LineWidth', 1.2);
yline(ax3, dStop, 'r--', 'Safety STOP (0.35m)', 'LineWidth', 1.3);
grid(ax3, 'on'); ylim(ax3, [0, 12]);
xlabel(ax3, 'Simulation Time (s)'); ylabel(ax3, 'Surface Clearance (m)');
title(ax3, 'Robot-to-Obstacle Surface Clearance Over Mission');
hold(ax3, 'off');

% Panel 4: Event-Triggered MPC Solve Count vs Standard Time-Triggered MPC
ax4 = subplot(2, 2, 4, 'Parent', figDash);
plot(ax4, tMPC, dbgData(:,4), 'k--', 'LineWidth', 1.4); hold(ax4, 'on');
plot(ax4, tMPC, dbgData(:,3), 'Color', [0.85 0.40 0.00], 'LineWidth', 2.0);
grid(ax4, 'on');
xlabel(ax4, 'Simulation Time (s)'); ylabel(ax4, 'Cumulative MPC Solves');
legend(ax4, {'Standard Every-Step MPC (0.2s)', ...
    sprintf('Event-Triggered MPC (%d / %d, %.1f%% Saved)', totalSolves, totalSteps, cpuSavedPct)}, ...
    'Location', 'northwest');
title(ax4, 'Computational Efficiency: Logged MPC Recalculations');
hold(ax4, 'off');
