%% WareGuard CEP - Hardware Test 2: Obstacles, Pure Pursuit + Separate Safety STOP
% Expected demonstration (CEP Section D):
%   Baseline Pure Pursuit response (does NOT steer around obstacles; includes
%   required physical Safety STOP at d < 0.30 m until d > 0.45 m).

clc; close all;

cfg = WareGuardHW.defaultConfig();
[u, esp32IP] = WareGuardHW.connectESP32(cfg);
ui = WareGuardHW.initDashboard('CEP Test 2: Obstacles — Pure Pursuit + Safety STOP (Baseline)', cfg);

rx = 0.0; ry = 0.0; rTheta = 0.0;
prevEncL = 0; prevEncR = 0; firstTel = true;
obsDistM = 2.06;
safetyStopped = false;
ctrlSteps = 0;

logT = []; logX = []; logY = []; logD = [];
logObsX = []; logObsY = [];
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
        [vPP, wPP] = WareGuardHW.purePursuit(rx, ry, rTheta, cfg);

        if safetyStopped
            if obsDistM > cfg.dResume
                safetyStopped = false;
                vCmd = vPP; wCmd = wPP; modeFlag = 1;
            else
                vCmd = 0.0; wCmd = 0.0; modeFlag = 3;
            end
        elseif obsDistM < cfg.dStop
            safetyStopped = true;
            vCmd = 0.0; wCmd = 0.0; modeFlag = 3;
        else
            vCmd = vPP; wCmd = wPP; modeFlag = 1;
        end

        WareGuardHW.sendCmd(u, esp32IP, cfg.esp32Port, vCmd, wCmd);

        if obsDistM <= cfg.dDetect
            logObsX(end+1) = rx + obsDistM * cos(rTheta); %#ok<SAGROW>
            logObsY(end+1) = ry + obsDistM * sin(rTheta); %#ok<SAGROW>
        end

        logT(end+1) = tNow; logX(end+1) = rx; logY(end+1) = ry; %#ok<SAGROW>
        logD(end+1) = obsDistM; logSolves(end+1) = 0; logSteps(end+1) = ctrlSteps; %#ok<SAGROW>

        WareGuardHW.updateDashboard(ui, cfg, logT, logX, logY, logD, logObsX, logObsY, logSolves, logSteps, obsDistM, modeFlag, 1);
    end
catch ME
    WareGuardHW.stopRobot(u, esp32IP, cfg.esp32Port);
    clear u;
    rethrow(ME);
end

WareGuardHW.stopRobot(u, esp32IP, cfg.esp32Port);
clear u;
WareGuardHW.saveAndReport('test2_obstacle_pure_pursuit_safety', ui, cfg, logT, logX, logY, logD, logSolves, ctrlSteps);
