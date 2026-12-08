%% WareGuard CEP - Full Comparison: Pure Pursuit Alone vs. Event-Triggered MPC + Safety
% Runs CEP Section D Software Tests back-to-back using equal speed limits
% (0.15 m/s, +/-0.80 rad/s) and the exact same random variable-speed
% obstacle seed for a 100% fair comparison:
%   - Test 1: Empty Route, Pure Pursuit Alone
%   - Test 2: Dynamic Variable-Speed Obstacle, Pure Pursuit Alone
%   - Test 3: Same Dynamic Obstacle, Event-Triggered MPC + Safety

clc; close all;

step3Dir = fileparts(mfilename('fullpath'));
rootDir  = fileparts(step3Dir);
step2Dir = fullfile(rootDir, '02_Dynamic_Obstacle');

load(fullfile(step3Dir, 'warehouseMaps.mat'), 'logicalMap');
map = binaryOccupancyMap(logicalMap);

chargingStn  = [5, 5];
loadingStn   = [52, 15];
unloadingStn = [15, 42];

rng('shuffle');
sharedSeed = randi([1, 99999]);

obsPathStart = [41.5, 19.0];
obsPathEnd   = [50.0, 34.5];
mpcParams    = [0.20, 0.18, 6.50, 0.35, 0.65, 0.15, 0.80, 2.00];

fprintf('Running 3-Way CEP Comparison (Shared Random Seed = %d)...\n', sharedSeed);

%% 1. Run Test 1 (Empty Route - Obstacle Far Off-Map) & Test 2 (Dynamic Obstacle, Pure Pursuit Alone)
cd(step2Dir);
load_system('wareGuardObstacleModel.slx');
prevViz2 = get_param('wareGuardObstacleModel/Visualize Robot', 'ShowViz');
set_param('wareGuardObstacleModel/Visualize Robot', 'ShowViz', 'off');

% Test 1: Empty route (place obstacle harmlessly outside warehouse at [-50,-50])
obsParams = [-50.0, -50.0, -49.0, -49.0, 0.5, 0.01, 0.02, 10.0, 20.0, sharedSeed];
fprintf('  [1/3] Simulating Test 1: Empty Route (Pure Pursuit Baseline)...\n');
simT1 = sim('wareGuardObstacleModel');

% Test 2: Active variable-speed diagonal obstacle with Pure Pursuit alone
obsParams = [obsPathStart, obsPathEnd, 0.85, 0.10, 0.30, 5.0, 14.0, sharedSeed];
fprintf('  [2/3] Simulating Test 2: Dynamic Obstacle (Pure Pursuit Only)...\n');
simT2 = sim('wareGuardObstacleModel');

set_param('wareGuardObstacleModel/Visualize Robot', 'ShowViz', prevViz2);
save_system('wareGuardObstacleModel');
close_system('wareGuardObstacleModel');

%% 2. Run Test 3 (Same Dynamic Obstacle, Event-Triggered MPC + Safety)
cd(step3Dir);
load_system('wareGuardMPCModel.slx');
prevViz3 = get_param('wareGuardMPCModel/Visualize Robot', 'ShowViz');
set_param('wareGuardMPCModel/Visualize Robot', 'ShowViz', 'off');

fprintf('  [3/3] Simulating Test 3: Dynamic Obstacle (Event-Triggered MPC + Safety)...\n');
simT3 = sim('wareGuardMPCModel');

set_param('wareGuardMPCModel/Visualize Robot', 'ShowViz', prevViz3);
save_system('wareGuardMPCModel');
close_system('wareGuardMPCModel');

%% 3. Extract Signals & Print CEP Section D Performance Table
poseT1 = squeeze(simT1.Pose); if size(poseT1,1)==3 && size(poseT1,2)~=3, poseT1 = poseT1'; end
poseT2 = squeeze(simT2.Pose); if size(poseT2,1)==3 && size(poseT2,2)~=3, poseT2 = poseT2'; end
poseT3 = squeeze(simT3.Pose); if size(poseT3,1)==3 && size(poseT3,2)~=3, poseT3 = poseT3'; end

distT2 = squeeze(simT2.ObstacleDist.Data); if size(distT2,1)==3 && size(distT2,2)~=3, distT2 = distT2'; end
distT3 = squeeze(simT3.ObstacleDist.Data); if size(distT3,1)==3 && size(distT3,2)~=3, distT3 = distT3'; end
dbgT3  = squeeze(simT3.MPCDebug.Data);     if size(dbgT3,1)==15 && size(dbgT3,2)~=15, dbgT3 = dbgT3'; end

% Compute RMSE of Pure Pursuit (Test 2) relative to Test 1 clean baseline trajectory
% and RMSE of Event-Triggered MPC (Test 3) against planned route
activeMask3 = (dbgT3(:,1) > 0);
rmseT3      = sqrt(mean(dbgT3(activeMask3, 2).^2));
solvesT3    = round(dbgT3(end, 3));
stepsT3     = max(1, round(dbgT3(end, 4)));
savedPct    = 100.0 * (1.0 - solvesT3 / stepsT3);

fprintf('\n=================================================================================\n');
fprintf('                  CEP SECTION D: PERFORMANCE COMPARISON TABLE                    \n');
fprintf('=================================================================================\n');
fprintf('%-36s | %-10s | %-13s | %-16s\n', 'Test Case', 'Time (s)', 'Min Clear (m)', 'MPC Solves');
fprintf('---------------------------------------------------------------------------------\n');
fprintf('%-36s | %-10.1f | %-13s | %-16s\n', 'Test 1: Empty Route (Pure Pursuit)', simT1.tout(end), 'N/A (Empty)', '0 (PP Only)');
fprintf('%-36s | %-10.1f | %-13.2f | %-16s\n', 'Test 2: Dynamic Obs (Pure Pursuit)', simT2.tout(end), min(distT2(:,2)), '0 (Blind to Obs)');
fprintf('%-36s | %-10.1f | %-13.2f | %d / %d (-%.1f%%)\n', ...
    'Test 3: Dynamic Obs (Triggered MPC)', simT3.tout(end), min(distT3(:,2)), solvesT3, stepsT3, savedPct);
fprintf('---------------------------------------------------------------------------------\n');
fprintf('Event-Triggered MPC Path Tracking RMSE : %.3f m\n', rmseT3);
fprintf('=================================================================================\n');

%% 4. Plot 4-Panel Comparison Figure
figComp = figure('Name', 'CEP Section D Comparison: Pure Pursuit vs. Event-Triggered MPC', ...
    'Color', 'w', 'Position', [60, 45, 1400, 800]);

ax1 = subplot(2, 2, 1, 'Parent', figComp);
show(map, 'Parent', ax1); hold(ax1, 'on');
plot(ax1, poseT2(:,1), poseT2(:,2), 'b--', 'LineWidth', 1.5);
plot(ax1, poseT3(:,1), poseT3(:,2), 'Color', [0 0.62 0.15], 'LineWidth', 2.0);
plot(ax1, [obsPathStart(1), obsPathEnd(1)], [obsPathStart(2), obsPathEnd(2)], 'r-', 'LineWidth', 2.3);
legend(ax1, {'Test 2: Pure Pursuit Only', 'Test 3: Event-Triggered MPC', 'Diagonal Obstacle Track'}, ...
    'Location', 'southwest');
title(ax1, '1. Full Warehouse Mission: Desired vs. Actual Trajectories');
hold(ax1, 'off');

ax2 = subplot(2, 2, 2, 'Parent', figComp);
show(map, 'Parent', ax2); hold(ax2, 'on');
plot(ax2, poseT2(:,1), poseT2(:,2), 'b--', 'LineWidth', 1.8);
plot(ax2, poseT3(:,1), poseT3(:,2), 'Color', [0 0.62 0.15], 'LineWidth', 2.4);
plot(ax2, [obsPathStart(1), obsPathEnd(1)], [obsPathStart(2), obsPathEnd(2)], 'r:', 'LineWidth', 2.2);
xlim(ax2, [34, 56]); ylim(ax2, [14, 38]);
legend(ax2, {'Pure Pursuit (Blind Path)', 'Event-Triggered MPC (Avoid + Return)', 'Obstacle Line'}, ...
    'Location', 'southwest');
title(ax2, '2. Zoomed Corridor: Obstacle Avoidance & Return-to-Path');
hold(ax2, 'off');

ax3 = subplot(2, 2, 3, 'Parent', figComp);
plot(ax3, simT2.ObstacleDist.Time, distT2(:,2), 'b--', 'LineWidth', 1.3); hold(ax3, 'on');
plot(ax3, simT3.ObstacleDist.Time, distT3(:,2), 'Color', [0 0.62 0.15], 'LineWidth', 1.6);
yline(ax3, mpcParams(4), 'r--', 'Safety STOP (0.35m)', 'LineWidth', 1.2);
grid(ax3, 'on'); ylim(ax3, [0, 12]);
xlabel(ax3, 'Time (s)'); ylabel(ax3, 'Surface Clearance (m)');
legend(ax3, {sprintf('Test 2: Pure Pursuit (Min = %.2f m)', min(distT2(:,2))), ...
             sprintf('Test 3: Triggered MPC (Min = %.2f m)', min(distT3(:,2)))}, 'Location', 'northeast');
title(ax3, '3. Minimum Obstacle Clearance Comparison');
hold(ax3, 'off');

ax4 = subplot(2, 2, 4, 'Parent', figComp);
plot(ax4, simT3.MPCDebug.Time, dbgT3(:,4), 'k--', 'LineWidth', 1.4); hold(ax4, 'on');
plot(ax4, simT3.MPCDebug.Time, dbgT3(:,3), 'Color', [0.85 0.40 0.00], 'LineWidth', 2.0);
grid(ax4, 'on');
xlabel(ax4, 'Time (s)'); ylabel(ax4, 'Cumulative MPC Solves');
legend(ax4, {'Standard Time-Triggered MPC (Every 0.2s)', ...
             sprintf('Event-Triggered MPC (%d solves, %.1f%% Saved)', solvesT3, savedPct)}, ...
       'Location', 'northwest');
title(ax4, '4. Logged MPC Recalculation Count');
hold(ax4, 'off');
