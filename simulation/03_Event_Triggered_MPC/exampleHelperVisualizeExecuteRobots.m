function exampleHelperVisualizeExecuteRobots(f, robotPoses, wayPoints, logicalMap, startLocations, goalLocations, loadingStations, showPaths, xLim, yLim, robotMeshes, obsState, obsParams, mpcDebug)
%EXAMPLEHELPERVISUALIZEEXECUTEROBOTS Visualizes warehouse robot, clean
%shortcut-PRM planned path, variable-speed diagonal obstacle, and live
%Event-Triggered MPC status + 5-step predicted maneuver arc.

%% Initialize working variables
map = binaryOccupancyMap(logicalMap);
numRobots = size(robotPoses, 2);
numLoad = size(loadingStations, 1);
numGoals = size(goalLocations, 1);
numStarts = size(startLocations, 1);

xyz = [robotPoses(1:2,:); zeros(1,numRobots)];
theta = robotPoses(3,:);

%% Visualize Results
ax = f.CurrentAxes;
if isempty(ax) || ~isvalid(ax)
    ax = axes('Parent', f);
end
show(map, 'Parent', ax);
light(ax);
hold(ax, 'on');

plotTransforms([goalLocations, zeros(numGoals, 1)], eul2quat(zeros(numGoals, 3)), 'MeshFilePath', 'exampleWarehouseBlockExecuteTasks.stl', 'MeshColor', 'g', 'Parent', ax);
plotTransforms([loadingStations, zeros(numLoad, 1)], eul2quat(zeros(numLoad, 3)), 'MeshFilePath', 'exampleWarehouseBlockExecuteTasks.stl', 'MeshColor', 'b', 'Parent', ax);
plotTransforms([startLocations, zeros(numStarts, 1)], eul2quat(zeros(numLoad, 3)), 'MeshFilePath', 'exampleWarehouseBlockExecuteTasks.stl', 'MeshColor', 'k', 'Parent', ax);
text(ax, loadingStations(:, 1), loadingStations(:, 2), 2, 'Sorting Station', 'FontSize', 11, 'FontWeight', 'bold');
text(ax, goalLocations(:, 1), goalLocations(:, 2), ones(numGoals, 1)*2, 'Unloading Station', 'FontSize', 11, 'FontWeight', 'bold');
text(ax, startLocations(:, 1), startLocations(:, 2), ones(numStarts, 1)*2, 'Charging Station', 'FontSize', 11, 'FontWeight', 'bold');

%% Plot Robots and Planned Paths
for robotIdx = 1:numRobots
    robotQuaternion = eul2quat([0 0 theta(robotIdx)], 'xyz');
    worldToRobotTForm = [axang2rotm([0 0 1 theta(robotIdx)]) xyz(:,robotIdx); 0 0 0 1];
    robotPathWaypoints = wayPoints(:,:,robotIdx);

    robotMesh = robotMeshes{1};
    meshTranslation = robotMeshes{2};
    robotTform = worldToRobotTForm * trvec2tform(meshTranslation);

    plotTransforms(robotTform(1:3,4)', robotQuaternion, 'MeshFilePath', robotMesh, 'Parent', ax);

    if showPaths
        plot(ax, robotPathWaypoints(:,1), robotPathWaypoints(:,2), 'b-x', 'LineWidth', 1.3, 'MarkerSize', 5);
    end
end

%% Plot Straight Diagonal Obstacle Path & Moving Obstacle
if nargin >= 13 && ~isempty(obsState) && ~isempty(obsParams)
    pStart = obsParams(1:2);
    pEnd   = obsParams(3:4);
    obsRad = obsParams(5);

    plot3(ax, [pStart(1), pEnd(1)], [pStart(2), pEnd(2)], [0.05, 0.05], ...
        'r--', 'LineWidth', 2.2);
    plot3(ax, [pStart(1), pEnd(1)], [pStart(2), pEnd(2)], [0.05, 0.05], ...
        'ro', 'MarkerSize', 6, 'MarkerFaceColor', [0.85 0.1 0.1]);

    ox = obsState(1);
    oy = obsState(2);
    oHeading = obsState(3);
    oSpeed = obsState(4);
    obsHeight = 1.2;

    nSides = 28;
    ang = linspace(0, 2*pi, nSides);
    cx = ox + obsRad * cos(ang);
    cy = oy + obsRad * sin(ang);

    surf(ax, [cx; cx], [cy; cy], [zeros(1, nSides); obsHeight*ones(1, nSides)], ...
        'FaceColor', [0.88 0.15 0.15], 'EdgeColor', 'none', 'FaceAlpha', 0.9);
    patch(ax, 'XData', cx, 'YData', cy, 'ZData', obsHeight*ones(1, nSides), ...
        'FaceColor', [0.95 0.25 0.25], 'EdgeColor', [0.55 0 0], 'LineWidth', 1.5);

    arrowLen = 1.2 + 2.5 * oSpeed;
    quiver3(ax, ox, oy, obsHeight + 0.05, ...
        arrowLen * cos(oHeading), arrowLen * sin(oHeading), 0, 0, ...
        'Color', [0.75 0 0], 'LineWidth', 2.0, 'MaxHeadSize', 0.9);

    text(ax, ox, oy, obsHeight + 0.45, ...
        sprintf('Obstacle (%.2f m/s)', oSpeed), ...
        'Color', [0.75 0 0], 'FontSize', 10, 'FontWeight', 'bold', ...
        'HorizontalAlignment', 'center', 'BackgroundColor', [1 1 1 0.75]);
end

%% Plot Live Event-Triggered MPC Predicted Arc & Status Badge
if nargin >= 14 && ~isempty(mpcDebug) && numel(mpcDebug) >= 15
    modeFlag   = round(mpcDebug(1));
    ctErr      = mpcDebug(2);
    solveCnt   = round(mpcDebug(3));
    ctrlSteps  = max(1, round(mpcDebug(4)));
    maneuverId = round(mpcDebug(5));
    predX      = mpcDebug(6:10);
    predY      = mpcDebug(11:15);

    rx = robotPoses(1,1);
    ry = robotPoses(2,1);

    % Draw 5-step predicted MPC horizon curve in front of the robot
    if modeFlag == 1 || modeFlag == 2
        plot3(ax, [rx; predX(:)], [ry; predY(:)], 0.25*ones(6,1), ...
            'c-o', 'LineWidth', 2.2, 'MarkerSize', 4, 'MarkerFaceColor', 'c');
    end

    if modeFlag == 3
        badgeStr = 'SAFETY STOP!';
        badgeCol = [0.85 0.05 0.05];
    elseif modeFlag == 2
        badgeStr = sprintf('MPC SOLVE (M#%d | e=%.2fm)', maneuverId, ctErr);
        badgeCol = [0.85 0.45 0.00];
    elseif modeFlag == 1
        badgeStr = sprintf('BUFFER (M#%d | e=%.2fm)', maneuverId, ctErr);
        badgeCol = [0.05 0.55 0.20];
    else
        badgeStr = 'AT STATION';
        badgeCol = [0.30 0.30 0.30];
    end

    text(ax, rx, ry, 1.55, badgeStr, ...
        'Color', badgeCol, 'FontSize', 9.5, 'FontWeight', 'bold', ...
        'HorizontalAlignment', 'center', 'BackgroundColor', [1 1 1 0.82]);

    savedPct = max(0.0, 100.0 * (1.0 - double(solveCnt) / double(ctrlSteps)));
    title(ax, sprintf('WareGuard Event-Triggered MPC | Solves: %d / %d steps (%.1f%% CPU Saved)', ...
        solveCnt, ctrlSteps, savedPct));
end

xlim(ax, xLim');
ylim(ax, yLim');
zlim(ax, [0 2.5]);

drawnow;
hold(ax, 'off');
end
