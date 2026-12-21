%% WareGuard CEP - Hardware Test 1: Empty Route, Pure Pursuit Only
% Expected demonstration (CEP Section D):
%   Robot drives cleanly along the 1.75 m taped straight line using Pure Pursuit
%   with no obstacles; logs trajectory, completion time, and RMSE.

clc; close all;

cfg = WareGuardHW.defaultConfig();
[u, esp32IP] = WareGuardHW.connectESP32(cfg);
ui = WareGuardHW.initDashboard('CEP Test 1: Empty Straight Route (Pure Pursuit Only)', cfg);

rx = 0.0; ry = 0.0; rTheta = 0.0;
prevEncL = 0; prevEncR = 0; firstTel = true;
obsDistM = 2.06;
ctrlSteps = 0;

logT = []; logX = []; logY = []; logD = [];
logSolves = []; logSteps = [];

input('Place car at START (0,0) facing straight ahead and press ENTER... ', 's');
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
                prevEncL = encL; prevEncR = encR; firstTel = false;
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
        [vCmd, wCmd] = WareGuardHW.purePursuit(rx, ry, rTheta, cfg);
        WareGuardHW.sendCmd(u, esp32IP, cfg.esp32Port, vCmd, wCmd);

        logT(end+1) = tNow; logX(end+1) = rx; logY(end+1) = ry; %#ok<SAGROW>
        logD(end+1) = obsDistM; logSolves(end+1) = 0; logSteps(end+1) = ctrlSteps; %#ok<SAGROW>

        WareGuardHW.updateDashboard(ui, cfg, logT, logX, logY, logD, [], [], logSolves, logSteps, obsDistM, 1, 1);
    end
catch ME
    WareGuardHW.stopRobot(u, esp32IP, cfg.esp32Port);
    clear u;
    rethrow(ME);
end

WareGuardHW.stopRobot(u, esp32IP, cfg.esp32Port);
clear u;
WareGuardHW.saveAndReport('test1_empty_pure_pursuit', ui, cfg, logT, logX, logY, logD, logSolves, ctrlSteps);
