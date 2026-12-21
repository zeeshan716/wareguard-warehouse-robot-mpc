%% WareGuard CEP - Hardware Test 3: Static & Moving Obstacles (Event-Triggered MPC + Safety)
% Expected demonstration (CEP Section D):
%   - New 5-step Finite-Set MPC solves ONLY on event triggers:
%       1) Startup (first control step)
%       2) Tracking error |y| > 0.06 m
%       3) Obstacle enters d < 0.55 m (or approaching fast)
%       4) 5-step buffer refresh (1.0 s stale check)
%       5) Obstacle clears after emergency STOP
%   - Predicts obstacle closing speed (delta_d / delta_t) and actively curves
%     around BOTH static and moving obstacles, then merges back onto y = 0.
%   - Last-resort Safety STOP at d < 0.30 m (resume d > 0.45 m) — NOT counted as an MPC solve!

clc; close all;

cfg = WareGuardHW.defaultConfig();
[u, esp32IP] = WareGuardHW.connectESP32(cfg);
ui = WareGuardHW.initDashboard('CEP Test 3: Active Event-Triggered MPC + Ultrasonic Radar Cone', cfg);

rx = 0.0; ry = 0.0; rTheta = 0.0;
prevEncL = 0; prevEncR = 0; firstTel = true;
obsDistM = 2.06; prevObsDist = 2.06; vObsApproach = 0.0;

bufV = zeros(5, 1); bufW = zeros(5, 1);
bufStep = 1; stepsSinceSolve = 5;
solveCount = 0; ctrlSteps = 0;
chosenManeuver = 1; lockedSide = 0;
safetyStopped = false; wasInObsZone = false;
prevTrigErr = 0.0;

logT = []; logX = []; logY = []; logD = [];
logObsX = []; logObsY = [];
logSolves = []; logSteps = [];

input('Place car at START (0,0) with static/moving obstacles ahead and press ENTER... ', 's');
writeline(u, "RESET", esp32IP, cfg.esp32Port);
pause(0.15);
if u.NumBytesAvailable > 0, flush(u); end
tStart = tic;
nextTick = 0.0;

try
    while ishandle(ui.fig)
        [encL, encR, yawRad, dNew, ~, ~, ~, got] = WareGuardHW.readTelemetry(u);
        if got
            obsDistM = dNew;
            if firstTel
                prevEncL = encL; prevEncR = encR;
                prevObsDist = obsDistM;
                firstTel = false;
            else
                ds = 0.5 * ((encL - prevEncL) + (encR - prevEncR)) / cfg.countsPerMeter;
                prevEncL = encL; prevEncR = encR;
                rTheta = yawRad;
                rx = rx + ds * cos(rTheta);
                ry = ry + ds * sin(rTheta);
            end
        end

        tNow = toc(tStart);
        if tNow < nextTick
            pause(0.01); continue;
        end
        nextTick = nextTick + cfg.dtCtrl;

        if firstTel
            WareGuardHW.sendCmd(u, esp32IP, cfg.esp32Port, 0, 0);
            continue;
        end

        if hypot(cfg.goalDist - rx, -ry) <= cfg.goalTol || rx >= cfg.goalDist
            WareGuardHW.stopRobot(u, esp32IP, cfg.esp32Port);
            fprintf('\nGoal reached at (%.2f, %.2f) m in %.2f s!\n', rx, ry, tNow);
            break;
        end

        ctrlSteps = ctrlSteps + 1;
        ctErr = abs(ry);

        % Estimate obstacle closing speed along front cone (m/s)
        rawApproach = -(obsDistM - prevObsDist) / cfg.dtCtrl;
        vObsApproach = 0.5 * vObsApproach + 0.5 * max(-0.4, min(0.8, rawApproach));
        prevObsDist = obsDistM;

        [vPP, wPP] = WareGuardHW.purePursuit(rx, ry, rTheta, cfg);

        % 1. Last-Resort Safety Override (NOT counted as an MPC solve!)
        resumedFromStop = false;
        if safetyStopped
            if obsDistM > cfg.dResume
                safetyStopped   = false;
                resumedFromStop = true;
            else
                WareGuardHW.sendCmd(u, esp32IP, cfg.esp32Port, 0.0, 0.0);
                logObsX(end+1) = rx + obsDistM * cos(rTheta); %#ok<SAGROW>
                logObsY(end+1) = ry + obsDistM * sin(rTheta); %#ok<SAGROW>
                logT(end+1) = tNow; logX(end+1) = rx; logY(end+1) = ry; %#ok<SAGROW>
                logD(end+1) = obsDistM; logSolves(end+1) = solveCount; logSteps(end+1) = ctrlSteps; %#ok<SAGROW>
                WareGuardHW.updateDashboard(ui, cfg, logT, logX, logY, logD, logObsX, logObsY, logSolves, logSteps, obsDistM, 3, 0);
                continue;
            end
        elseif obsDistM < cfg.dStop
            safetyStopped = true;
            WareGuardHW.sendCmd(u, esp32IP, cfg.esp32Port, 0.0, 0.0);
            logObsX(end+1) = rx + obsDistM * cos(rTheta); %#ok<SAGROW>
            logObsY(end+1) = ry + obsDistM * sin(rTheta); %#ok<SAGROW>
            logT(end+1) = tNow; logX(end+1) = rx; logY(end+1) = ry; %#ok<SAGROW>
            logD(end+1) = obsDistM; logSolves(end+1) = solveCount; logSteps(end+1) = ctrlSteps; %#ok<SAGROW>
            WareGuardHW.updateDashboard(ui, cfg, logT, logX, logY, logD, logObsX, logObsY, logSolves, logSteps, obsDistM, 3, 0);
            continue;
        end

        % 2. Event-Trigger Checks (CEP Section A.2)
        inObsZone      = (obsDistM < cfg.dDetect);
        obsJustEntered = (inObsZone && ~wasInObsZone);
        if ~inObsZone, lockedSide = 0; end
        wasInObsZone   = inObsZone;

        errTriggered = (ctErr > cfg.eThresh) && ((prevTrigErr <= cfg.eThresh) || (ctErr > prevTrigErr + 0.04));
        if ctErr <= cfg.eThresh, prevTrigErr = ctErr; end

        triggerMPC = (ctrlSteps == 1) || ...
                     errTriggered || ...
                     obsJustEntered || ...
                     (inObsZone && chosenManeuver <= 2 && stepsSinceSolve >= 2) || ...
                     (stepsSinceSolve >= 5) || ...
                     resumedFromStop;

        if triggerMPC
            [bufV, bufW, chosenManeuver] = WareGuardHW.activePredictiveMPC( ...
                rx, ry, rTheta, vPP, wPP, obsDistM, vObsApproach, inObsZone, lockedSide, cfg);
            if inObsZone && lockedSide == 0
                if chosenManeuver == 3 || chosenManeuver == 5, lockedSide = 1;
                elseif chosenManeuver == 4 || chosenManeuver == 6, lockedSide = -1;
                end
            end
            bufStep         = 1;
            stepsSinceSolve = 1;
            solveCount      = solveCount + 1;
            prevTrigErr     = ctErr;
            modeFlag        = 2;
        else
            bufStep         = min(5, bufStep + 1);
            stepsSinceSolve = stepsSinceSolve + 1;
            modeFlag        = 1;
        end

        vCmd = bufV(bufStep);
        wCmd = bufW(bufStep);
        WareGuardHW.sendCmd(u, esp32IP, cfg.esp32Port, vCmd, wCmd);

        if inObsZone
            logObsX(end+1) = rx + obsDistM * cos(rTheta); %#ok<SAGROW>
            logObsY(end+1) = ry + obsDistM * sin(rTheta); %#ok<SAGROW>
        end

        logT(end+1) = tNow; logX(end+1) = rx; logY(end+1) = ry; %#ok<SAGROW>
        logD(end+1) = obsDistM; logSolves(end+1) = solveCount; logSteps(end+1) = ctrlSteps; %#ok<SAGROW>

        WareGuardHW.updateDashboard(ui, cfg, logT, logX, logY, logD, logObsX, logObsY, logSolves, logSteps, obsDistM, modeFlag, chosenManeuver);
    end
catch ME
    WareGuardHW.stopRobot(u, esp32IP, cfg.esp32Port);
    clear u;
    rethrow(ME);
end

WareGuardHW.stopRobot(u, esp32IP, cfg.esp32Port);
clear u;
WareGuardHW.saveAndReport('test3_obstacle_event_triggered_mpc', ui, cfg, logT, logX, logY, logD, logSolves, ctrlSteps);
