%% WareGuard CEP - Real-Time MATLAB Sensor & Telemetry Dashboard (Motors OFF)
% Connects to ESP32-S3 over Wi-Fi UDP (192.168.2.104:8888) and plots live:
%   1) HC-SR04 Ultrasonic Distance (m / cm)
%   2) MPU6050 Yaw (deg) + Connection Status
%   3) Individual 4-Wheel Encoder Counts (FL, FR, RL, RR)
%
% Close the figure window when done to stop cleanly and save a .txt log.

clc; close all;

%% 1. Configuration
esp32IP        = "192.168.2.104";  % Last known ESP32-S3 IP (auto-discovers if changed!)
esp32Port      = 8888;
countsPerMeter = 1200.0;

%% 2. Open UDP Socket, Auto-Discover ESP32-S3 if IP Changed, & Reset Odometry
u = udpport("IPV4");
u.EnableBroadcast = true;
writeline(u, "PING", esp32IP, esp32Port);
pause(0.30);
if u.NumBytesAvailable == 0
    fprintf('No reply at %s — scanning 192.168.2.100-130 for ESP32-S3...\n', esp32IP);
    for lastOct = 100:130
        candIP = sprintf("192.168.2.%d", lastOct);
        writeline(u, "PING", candIP, esp32Port);
        pause(0.06);
        if u.NumBytesAvailable > 0
            esp32IP = candIP;
            fprintf('Found ESP32-S3 at %s!\n', esp32IP);
            break;
        end
    end
end
if u.NumBytesAvailable > 0
    flush(u);
end
writeline(u, "RESET", esp32IP, esp32Port);
pause(0.15);
writeline(u, "PING", esp32IP, esp32Port);

fprintf('Connected to ESP32-S3 (%s:%d). Close the plot window to stop.\n', esp32IP, esp32Port);

%% 3. Build Live 4-Panel Real-Time Dashboard
fig = figure('Name', 'WareGuard Live Sensor Monitor (Wi-Fi UDP)', ...
    'Color', 'w', 'Position', [80, 60, 1280, 740]);

% Panel 1: Live Numeric Readout & Status
axInfo = subplot(2, 2, 1, 'Parent', fig);
axis(axInfo, 'off');
title(axInfo, 'Live Hardware Status & Sensor Readout', 'FontSize', 12, 'FontWeight', 'bold');
hText = text(axInfo, 0.04, 0.50, 'Waiting for ESP32-S3 packets...', ...
    'FontName', 'Consolas', 'FontSize', 11, 'VerticalAlignment', 'middle');

% Panel 2: HC-SR04 Ultrasonic Distance
axDist = subplot(2, 2, 2, 'Parent', fig);
hDist = plot(axDist, 0, 0, 'b-', 'LineWidth', 1.8); hold(axDist, 'on');
yline(axDist, 0.55, 'g--', 'MPC Trigger (0.55m)', 'LineWidth', 1.2);
yline(axDist, 0.35, 'r--', 'Safety STOP (0.35m)', 'LineWidth', 1.2);
grid(axDist, 'on'); ylim(axDist, [0, 3.6]);
xlabel(axDist, 'Time (s)'); ylabel(axDist, 'Distance (m)');
title(axDist, 'HC-SR04 Ultrasonic Distance (Real-Time)');

% Panel 3: MPU6050 Yaw (deg)
axYaw = subplot(2, 2, 3, 'Parent', fig);
hYaw = plot(axYaw, 0, 0, 'm-', 'LineWidth', 1.8);
grid(axYaw, 'on');
xlabel(axYaw, 'Time (s)'); ylabel(axYaw, 'Yaw Angle (deg)');
title(axYaw, 'MPU6050 Yaw Angle (Real-Time)');

% Panel 4: All 4 Individual Encoders (FL, FR, RL, RR)
axEnc = subplot(2, 2, 4, 'Parent', fig);
hEnc1 = plot(axEnc, 0, 0, 'r-',  'LineWidth', 1.5); hold(axEnc, 'on');
hEnc2 = plot(axEnc, 0, 0, 'b-',  'LineWidth', 1.5);
hEnc3 = plot(axEnc, 0, 0, 'g--', 'LineWidth', 1.5);
hEnc4 = plot(axEnc, 0, 0, 'k--', 'LineWidth', 1.5);
grid(axEnc, 'on');
legend(axEnc, {'FL (GPIO 38/39)', 'FR (GPIO 40/41)', 'RL (GPIO 42/1)', 'RR (GPIO 2/3)'}, ...
    'Location', 'northwest');
xlabel(axEnc, 'Time (s)'); ylabel(axEnc, 'Encoder Counts');
title(axEnc, '4-Wheel Encoder Counts (Individual Channels)');

%% 4. Real-Time Telemetry Loop
logT = []; logDist = []; logYaw = [];
logC1 = []; logC2 = []; logC3 = []; logC4 = [];

t0 = tic;
lastPing = -1.0;

try
    while ishandle(fig)
        tNow = toc(t0);
        if (tNow - lastPing) >= 0.20
            writeline(u, "PING", esp32IP, esp32Port);
            lastPing = tNow;
        end

        updated = false;
        if u.NumBytesAvailable > 0
            rawStr = read(u, u.NumBytesAvailable, "string");
            pkts = splitlines(strtrim(rawStr));
            for pIdx = 1:numel(pkts)
                line = strtrim(pkts(pIdx));
                if strlength(line) == 0, continue; end
                vals = sscanf(line, "TEL,%ld,%ld,%f,%f,%ld,%ld,%ld,%ld,%d");
                if numel(vals) >= 4
                    encL   = double(vals(1));
                    encR   = double(vals(2));
                    yawDeg = double(vals(3)) * 180.0 / pi;
                    distM  = double(vals(4));
                    if numel(vals) == 9
                        c1 = double(vals(5)); c2 = double(vals(6));
                        c3 = double(vals(7)); c4 = double(vals(8));
                        mpuOK = (vals(9) > 0);
                    else
                        c1 = encL; c2 = encR; c3 = encL; c4 = encR;
                        mpuOK = true;
                    end

                    logT(end+1)    = toc(t0); %#ok<SAGROW>
                    logDist(end+1) = distM;   %#ok<SAGROW>
                    logYaw(end+1)  = yawDeg;  %#ok<SAGROW>
                    logC1(end+1)   = c1;      %#ok<SAGROW>
                    logC2(end+1)   = c2;      %#ok<SAGROW>
                    logC3(end+1)   = c3;      %#ok<SAGROW>
                    logC4(end+1)   = c4;      %#ok<SAGROW>
                    updated = true;
                end
            end
        end

        if updated && ishandle(fig)
            distRollM = 0.5 * (encL + encR) / countsPerMeter;
            if mpuOK
                mpuStr = 'CONNECTED';
            else
                mpuStr = 'NOT DETECTED (Check GPIO 8/9 & 3V3!)';
            end

            infoStr = sprintf([ ...
                'ESP32-S3 IP    : %s:%d\n' ...
                'Time Elapsed   : %.1f s (%d samples)\n\n' ...
                'MPU6050 Status : %s\n' ...
                'MPU6050 Yaw    : %7.2f deg\n\n' ...
                'HC-SR04 Dist   : %6.3f m  (%.1f cm)\n\n' ...
                'Encoders (FL/FR): %6d  |  %6d\n' ...
                'Encoders (RL/RR): %6d  |  %6d\n' ...
                'Avg Left / Right: %6d  |  %6d\n' ...
                'Est. Travel    : %.3f m'], ...
                esp32IP, esp32Port, logT(end), numel(logT), ...
                mpuStr, yawDeg, distM, distM * 100.0, ...
                round(c1), round(c2), round(c3), round(c4), ...
                round(encL), round(encR), distRollM);

            set(hText, 'String', infoStr);
            set(hDist, 'XData', logT, 'YData', logDist);
            set(hYaw,  'XData', logT, 'YData', logYaw);
            set(hEnc1, 'XData', logT, 'YData', logC1);
            set(hEnc2, 'XData', logT, 'YData', logC2);
            set(hEnc3, 'XData', logT, 'YData', logC3);
            set(hEnc4, 'XData', logT, 'YData', logC4);
            drawnow limitrate;
        end
        pause(0.02);
    end
catch ME
    clear u;
    rethrow(ME);
end
clear u;

%% 5. Save Log to docs/logs/ on Exit
if ~isempty(logT)
    scriptDir = fileparts(mfilename('fullpath'));
    repoRoot  = fileparts(fileparts(scriptDir));
    logDir    = fullfile(repoRoot, 'docs', 'logs');
    if ~exist(logDir, 'dir'), mkdir(logDir); end
    logFile   = fullfile(logDir, ['matlab_sensor_test_' datestr(now, 'yyyy-mm-dd_HH-MM-SS') '.txt']);
    fid = fopen(logFile, 'w');
    fprintf(fid, '# WareGuard MATLAB Live Sensor Test Log\n');
    fprintf(fid, '# Columns: time_s | dist_m | yaw_deg | FL | FR | RL | RR\n');
    for k = 1:numel(logT)
        fprintf(fid, '%7.2f | %6.3f | %7.2f | %6d | %6d | %6d | %6d\n', ...
            logT(k), logDist(k), logYaw(k), round(logC1(k)), round(logC2(k)), round(logC3(k)), round(logC4(k)));
    end
    fclose(fid);
    fprintf('Saved %d samples to %s\n', numel(logT), logFile);
end
