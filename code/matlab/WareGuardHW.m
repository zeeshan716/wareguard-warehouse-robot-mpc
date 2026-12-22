classdef WareGuardHW
    %WAREGUARDHW Shared Wi-Fi UDP, Odometry, Pure Pursuit, Active Predictive
    %Event-Triggered MPC, and Ultrasonic Radar-Cone Dashboard helpers.

    methods (Static)
        function cfg = defaultConfig()
            cfg.esp32IP        = "172.16.67.119";%192.168.2.103
            cfg.esp32Port      = 8888;
            cfg.countsPerMeter = 1200.0;
            cfg.goalDist       = 2.5;   % 1.75 m straight taped floor track
            cfg.goalTol        = 0.10;   % Stop within 10 cm of goal
            cfg.dtCtrl         = 0.20;   % 5 Hz CEP control update (s)
            cfg.vMax           = 0.20;   % Smooth 4WD floor speed (above stall zone)
            cfg.wMax           = 1.60;   % 4WD skid-steer pivot turn-rate limit (rad/s)
            cfg.lookDist       = 0.30;   % Tighter Pure Pursuit lookahead for crisp return-to-line (m)
            cfg.eThresh        = 0.06;   % Cross-track error MPC trigger |y| > 0.06 m
            cfg.dDetect        = 0.85;   % Early obstacle wake-up trigger distance (m)
            cfg.dStop          = 0.30;   % Last-resort Safety STOP distance (m)
            cfg.dResume        = 0.45;   % Safe resume distance after STOP (m)
            cfg.radarMaxRange  = 1.20;   % Outer ring of Ultrasonic Radar Cone (m)
        end

        function [u, ip] = connectESP32(cfg)
            u = udpport("IPV4");
            ip = cfg.esp32IP;
            writeline(u, "PING", ip, cfg.esp32Port);
            pause(0.30);
            if u.NumBytesAvailable == 0
                fprintf('No reply at %s — scanning 192.168.2.100-130...\n', ip);
                for lastOct = 100:130
                    candIP = sprintf("192.168.2.%d", lastOct);
                    writeline(u, "PING", candIP, cfg.esp32Port);
                    pause(0.06);
                    if u.NumBytesAvailable > 0
                        ip = candIP;
                        fprintf('Found ESP32-S3 at %s!\n', ip);
                        break;
                    end
                end
            end
            if u.NumBytesAvailable > 0, flush(u); end
            writeline(u, "RESET", ip, cfg.esp32Port);
            pause(0.20);
            writeline(u, "CMD,0.000,0.000", ip, cfg.esp32Port);
            pause(0.10);
            fprintf('Connected & reset ESP32-S3 (%s:%d)\n', ip, cfg.esp32Port);
        end

        function [encL, encR, yawRad, distM, pwmL, pwmR, mpuOK, got] = readTelemetry(u)
            encL = 0; encR = 0; yawRad = 0; distM = 2.06;
            pwmL = 0; pwmR = 0; mpuOK = false; got = false;
            if u.NumBytesAvailable > 0
                raw = read(u, u.NumBytesAvailable, "string");
                lines = splitlines(strtrim(raw));
                for idx = numel(lines):-1:1
                    ln = strtrim(lines(idx));
                    if strlength(ln) == 0, continue; end
                    v = sscanf(ln, "TEL,%ld,%ld,%f,%f,%ld,%ld,%ld,%ld,%d,%d,%d,%lu");
                    if numel(v) >= 4
                        encL   = double(v(1));
                        encR   = double(v(2));
                        yawRad = double(v(3));
                        distM  = double(v(4));
                        if numel(v) >= 9, mpuOK = (v(9) > 0); end
                        if numel(v) >= 12
                            pwmL = double(v(10));
                            pwmR = double(v(11));
                        end
                        got = true;
                        return;
                    end
                end
            end
        end

        function sendCmd(u, ip, port, v, w)
            writeline(u, sprintf("CMD,%.3f,%.3f", v, w), ip, port);
        end

        function stopRobot(u, ip, port)
            for k = 1:4
                writeline(u, "CMD,0.000,0.000", ip, port);
                pause(0.04);
            end
        end

        function [vPP, wPP] = purePursuit(rx, ry, rTheta, cfg)
            xLook = min(cfg.goalDist, max(0.0, rx + cfg.lookDist));
            yLook = 0.0;
            angGoal = atan2(yLook - ry, xLook - rx);
            alpha = atan2(sin(angGoal - rTheta), cos(angGoal - rTheta));
            vPP = cfg.vMax;
            wPP = max(-cfg.wMax, min(cfg.wMax, vPP * (2.0 * sin(alpha)) / max(0.15, cfg.lookDist)));
        end

        function [bestV, bestW, bestIdx] = activePredictiveMPC( ...
                rx, ry, rTheta, vPP, wPP, obsDistM, vObsApproach, inObsZone, lockedSide, cfg)
            % 6-Maneuver Finite-Set MPC (N = 5 steps):
            % Predicts 2.5 s ahead (dtSim = 0.50 s), commits to ONE bypass side
            % while obstacle is in range (preventing left-right oscillation),
            % and uses M1 (Pure Pursuit) to merge back onto y = 0 once clear.
            vM = cfg.vMax;
            wM = cfg.wMax;

            candV = zeros(5, 6);
            candW = zeros(5, 6);

            % M1: Pure Pursuit nominal / smooth return-to-path
            candV(:,1) = vPP;
            candW(:,1) = wPP;

            % M2: Cautious slow-down (fallback only)
            candV(:,2) = 0.50 * vM;
            candW(:,2) = wPP;

            % M3: Smooth Left Bypass (brief pivot first, then drive past)
            candV(:,3) = [0.04; 0.12; 0.20; 0.20; 0.20];
            candW(:,3) = max(-wM, min(wM, [ 1.40;  1.10;  0.20;  0.00; 0.00]));

            % M4: Smooth Right Bypass (brief pivot first, then drive past)
            candV(:,4) = [0.04; 0.12; 0.20; 0.20; 0.20];
            candW(:,4) = max(-wM, min(wM, [-1.40; -1.10; -0.20;  0.00; 0.00]));

            % M5: Sharp Tank-Pivot Left Evasion (pivots ~40 deg in place BEFORE moving forward!)
            candV(:,5) = [0.00; 0.00; 0.16; 0.20; 0.20];
            candW(:,5) = max(-wM, min(wM, [ 1.60;  1.60;  0.40;  0.00; 0.00]));

            % M6: Sharp Tank-Pivot Right Evasion (pivots ~40 deg in place BEFORE moving forward!)
            candV(:,6) = [0.00; 0.00; 0.16; 0.20; 0.20];
            candW(:,6) = max(-wM, min(wM, [-1.60; -1.60; -0.40;  0.00; 0.00]));

            obsX0 = rx + obsDistM * cos(rTheta);
            obsY0 = ry + obsDistM * sin(rTheta);
            uxObs = -cos(rTheta);
            uyObs = -sin(rTheta);
            dtSim = 0.50;         % 2.5 s lookahead so M1 clearly sees upcoming collisions

            bestCost = 1e18;
            bestIdx  = 1;

            for m = 1:6
                % Lock bypass direction once committed (never flip Left <-> Right mid-dodge!)
                if inObsZone && lockedSide > 0 && (m == 4 || m == 6)
                    continue;
                elseif inObsZone && lockedSide < 0 && (m == 3 || m == 5)
                    continue;
                end

                xS = rx; yS = ry; thS = rTheta;
                cost = 0.0;
                minClr = 999.0;

                if inObsZone && m <= 2
                    cost = cost + 35.0; % Strongly prefer active bypass over straight/slow
                end

                for k = 1:5
                    vk = candV(k, m);
                    wk = candW(k, m);
                    xS  = xS + vk * cos(thS) * dtSim;
                    yS  = yS + vk * sin(thS) * dtSim;
                    thS = thS + wk * dtSim;

                    if inObsZone
                        tau = k * dtSim;
                        oxPred = obsX0 + vObsApproach * tau * uxObs;
                        oyPred = obsY0 + vObsApproach * tau * uyObs;
                        clr = hypot(xS - oxPred, yS - oyPred) - 0.26;
                        if clr < minClr, minClr = clr; end
                        if clr < 0.65
                            cost = cost + 30.0 * ((0.65 - clr) / max(0.05, clr))^2;
                        end
                    end

                    if abs(yS) > 0.75
                        cost = cost + 500.0 * (abs(yS) - 0.75)^2;
                    end

                    % When obstacle is in front, don't penalize yS^2 too hard so it actually swerves!
                    if inObsZone
                        cost = cost + 0.4 * (yS^2) + 2.0 * ((vM - vk) / vM)^2;
                    else
                        cost = cost + 3.0 * (yS^2) + 3.0 * ((vM - vk) / vM)^2;
                    end
                end

                cost = cost + 2.0 * abs(cfg.goalDist - xS);
                if inObsZone && minClr < 0.22
                    cost = cost + 50000.0 * (0.28 - minClr);
                end

                if cost < bestCost
                    bestCost = cost;
                    bestIdx  = m;
                end
            end

            bestV = candV(:, bestIdx);
            bestW = candW(:, bestIdx);
        end

        function ui = initDashboard(figTitle, cfg)
            ui.fig = figure('Name', figTitle, 'Color', 'w', 'Position', [60, 50, 1340, 780]);

            % Panel 1: Desired vs Actual Path (X vs Y)
            ui.axPath = subplot(2, 2, 1, 'Parent', ui.fig);
            plot(ui.axPath, [0, cfg.goalDist], [0, 0], 'b--', 'LineWidth', 2.0); hold(ui.axPath, 'on');
            ui.hObsMap = plot(ui.axPath, NaN, NaN, 'rx', 'MarkerSize', 8, 'LineWidth', 1.6);
            ui.hTrail  = plot(ui.axPath, 0, 0, 'g-', 'LineWidth', 2.4);
            ui.hRobot  = plot(ui.axPath, 0, 0, 'ko', 'MarkerSize', 9, 'MarkerFaceColor', 'c');
            grid(ui.axPath, 'on'); axis(ui.axPath, 'equal');
            xlim(ui.axPath, [-0.15, cfg.goalDist + 0.25]);
            ylim(ui.axPath, [-0.85, 0.85]);
            legend(ui.axPath, {'Desired Straight Line', 'Detected Obstacle', 'Actual Path', 'Robot'}, ...
                'Location', 'northwest');
            xlabel(ui.axPath, 'X Along Tape (m)');
            ylabel(ui.axPath, 'Y Cross-Track Offset (m)');
            title(ui.axPath, '1. Desired vs. Actual Floor Trajectory');

            % Panel 2: Fixed Forward Ultrasonic Radar-Cone (No Sweeping)
            ui.axRadar = subplot(2, 2, 2, 'Parent', ui.fig);
            hold(ui.axRadar, 'on');
            set(ui.axRadar, 'Color', [0.05 0.08 0.06]);
            Rmax = cfg.radarMaxRange;
            angFull = linspace(-pi/2, pi/2, 120);
            for rRing = [0.30, 0.55, 0.90, Rmax]
                plot(ui.axRadar, rRing * sin(angFull), rRing * cos(angFull), ':', ...
                    'Color', [0.30 0.55 0.35], 'LineWidth', 1.0);
            end
            % Highlight STOP ring (red) & MPC trigger ring (orange) inside +/-15 deg cone
            angCone = linspace(-deg2rad(15), deg2rad(15), 40);
            ui.hConeFill = patch(ui.axRadar, ...
                [0, Rmax*sin(angCone), 0], [0, Rmax*cos(angCone), 0], ...
                [0.1 0.85 0.2], 'FaceAlpha', 0.18, 'EdgeColor', [0.2 0.95 0.3], 'LineWidth', 1.8);
            plot(ui.axRadar, cfg.dDetect * sin(angCone), cfg.dDetect * cos(angCone), ...
                'Color', [1.0 0.65 0.0], 'LineWidth', 2.4);
            plot(ui.axRadar, cfg.dStop * sin(angCone), cfg.dStop * cos(angCone), ...
                'Color', [1.0 0.15 0.15], 'LineWidth', 2.6);
            ui.hBlip = plot(ui.axRadar, NaN, NaN, 'ro', 'MarkerSize', 14, 'MarkerFaceColor', [1 0.2 0.2]);
            ui.hRadarTxt = text(ui.axRadar, 0, Rmax * 1.08, 'CLEAR (> 0.85 m)', ...
                'Color', [0.2 1.0 0.3], 'FontSize', 11, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
            axis(ui.axRadar, 'equal');
            xlim(ui.axRadar, [-0.95, 0.95]);
            ylim(ui.axRadar, [-0.08, Rmax + 0.22]);
            xlabel(ui.axRadar, 'Lateral Sensor Cone (m)');
            ylabel(ui.axRadar, 'Forward Distance (m)');
            title(ui.axRadar, '2. HC-SR04 Forward Sensor Cone (+/-15 deg)');

            % Panel 3: Distance vs Time
            ui.axDist = subplot(2, 2, 3, 'Parent', ui.fig);
            ui.hDistLine = plot(ui.axDist, 0, 0, 'b-', 'LineWidth', 1.7); hold(ui.axDist, 'on');
            yline(ui.axDist, cfg.dDetect, 'Color', [0.9 0.5 0], 'LineStyle', '--', 'LineWidth', 1.3);
            yline(ui.axDist, cfg.dStop,   'r--', 'LineWidth', 1.4);
            grid(ui.axDist, 'on'); ylim(ui.axDist, [0, 2.2]);
            xlabel(ui.axDist, 'Time (s)'); ylabel(ui.axDist, 'HC-SR04 Distance (m)');
            title(ui.axDist, '3. Live Distance vs. Thresholds');

            % Panel 4: MPC Recalculation Count + Live Metrics
            ui.axMPC = subplot(2, 2, 4, 'Parent', ui.fig);
            ui.hEveryStep = plot(ui.axMPC, 0, 0, 'k--', 'LineWidth', 1.3); hold(ui.axMPC, 'on');
            ui.hSolves    = plot(ui.axMPC, 0, 0, 'Color', [0.88 0.42 0], 'LineWidth', 2.2);
            grid(ui.axMPC, 'on');
            legend(ui.axMPC, {'Every-Step MPC (0.2s)', 'Logged MPC Solves'}, 'Location', 'northwest');
            xlabel(ui.axMPC, 'Time (s)'); ylabel(ui.axMPC, 'Cumulative Solves');
            ui.hMetricTitle = title(ui.axMPC, '4. Solves & RMSE (Starting...)');
        end

        function updateDashboard(ui, cfg, logT, logX, logY, logD, logObsX, logObsY, logSolves, logSteps, distM, modeFlag, manIdx)
            if ~ishandle(ui.fig), return; end

            set(ui.hTrail, 'XData', logX, 'YData', logY);
            set(ui.hRobot, 'XData', logX(end), 'YData', logY(end));
            if ~isempty(logObsX)
                set(ui.hObsMap, 'XData', logObsX, 'YData', logObsY);
            end

            % Update Radar Cone color & blip
            if modeFlag == 3
                cCol = [1.0 0.15 0.15];
                lbl  = sprintf('SAFETY STOP! d = %.2f m', distM);
            elseif modeFlag == 2
                cCol = [1.0 0.55 0.0];
                lbl  = sprintf('MPC TRIGGERED (M#%d) | d = %.2f m', manIdx, distM);
            elseif distM < cfg.dDetect
                cCol = [0.95 0.70 0.0];
                lbl  = sprintf('BUFFER DODGE (M#%d) | d = %.2f m', manIdx, distM);
            else
                cCol = [0.15 0.90 0.25];
                lbl  = sprintf('CLEAR | d = %.2f m', distM);
            end
            set(ui.hConeFill, 'FaceColor', cCol, 'EdgeColor', cCol);
            set(ui.hRadarTxt, 'String', lbl, 'Color', cCol);

            if distM <= cfg.radarMaxRange
                set(ui.hBlip, 'XData', 0, 'YData', distM);
            else
                set(ui.hBlip, 'XData', NaN, 'YData', NaN);
            end

            set(ui.hDistLine, 'XData', logT, 'YData', logD);
            set(ui.hEveryStep, 'XData', logT, 'YData', logSteps);
            set(ui.hSolves,    'XData', logT, 'YData', logSolves);

            rmseNow = sqrt(mean(logY.^2));
            set(ui.hMetricTitle, 'String', sprintf( ...
                '4. Solves: %d/%d | RMSE: %.3fm | Min d: %.2fm', ...
                logSolves(end), logSteps(end), rmseNow, min(logD)));

            drawnow limitrate;
        end

        function saveAndReport(testTag, ui, cfg, logT, logX, logY, logD, logSolves, ctrlSteps)
            if isempty(logT)
                fprintf('No telemetry samples recorded.\n');
                return;
            end
            rmseY   = sqrt(mean(logY.^2));
            meanErr = mean(abs(logY));
            minD    = min(logD);
            solves  = logSolves(end);

            fprintf('\n================ %s RESULTS ================\n', upper(testTag));
            fprintf('Completion Time           : %.2f s\n', logT(end));
            fprintf('Final Pose (X, Y)         : (%.2f, %.2f) m\n', logX(end), logY(end));
            fprintf('Tracking Error (Mean)     : %.3f m\n', meanErr);
            fprintf('Tracking Error (RMSE)     : %.3f m\n', rmseY);
            fprintf('Min Measured Obstacle Dist: %.3f m\n', minD);
            fprintf('Active Control Steps      : %d\n', ctrlSteps);
            fprintf('Logged MPC Recalculations : %d solves (%.1f%% fewer than every-step)\n', ...
                solves, 100.0 * (1.0 - solves / max(1, ctrlSteps)));
            fprintf('========================================================\n');

            scriptDir = fileparts(mfilename('fullpath'));
            repoRoot  = fileparts(fileparts(scriptDir));
            logDir    = fullfile(repoRoot, 'docs', 'logs');
            mediaDir  = fullfile(repoRoot, 'media');
            if ~exist(logDir, 'dir'),   mkdir(logDir);   end
            if ~exist(mediaDir, 'dir'), mkdir(mediaDir); end

            stamp = datestr(now, 'yyyy-mm-dd_HH-MM-SS');
            txtPath = fullfile(logDir, sprintf('%s_%s.txt', testTag, stamp));
            fid = fopen(txtPath, 'w');
            fprintf(fid, '# WareGuard Hardware %s Log\n', testTag);
            fprintf(fid, '# Track: %.2f m | Time: %.2f s | MeanErr: %.3f m | RMSE: %.3f m | MinDist: %.3f m | MPCSolves: %d/%d\n', ...
                cfg.goalDist, logT(end), meanErr, rmseY, minD, solves, ctrlSteps);
            fprintf(fid, '# Columns: time_s | x_m | y_m | dist_m | mpc_solves\n');
            for k = 1:numel(logT)
                fprintf(fid, '%7.2f | %7.3f | %7.3f | %6.3f | %5d\n', ...
                    logT(k), logX(k), logY(k), logD(k), logSolves(k));
            end
            fclose(fid);
            fprintf('Saved data log : %s\n', txtPath);

            if ~isempty(ui) && ishandle(ui.fig)
                pngPath = fullfile(mediaDir, sprintf('%s_%s.png', testTag, stamp));
                exportgraphics(ui.fig, pngPath, 'Resolution', 150);
                fprintf('Saved plot PNG : %s\n', pngPath);
            end
        end
    end
end
