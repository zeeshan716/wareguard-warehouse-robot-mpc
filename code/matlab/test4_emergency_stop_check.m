%% WareGuard CEP - Hardware Test 4: Communication-Loss Emergency STOP Check
% Expected demonstration (CEP Section D):
%   Drives forward for 2.5 s, then intentionally stops sending Wi-Fi commands
%   (simulating Wi-Fi interruption / MATLAB crash). Verifies the ESP32-S3's
%   1000 ms watchdog halts all motors automatically with zero collision.

clc; close all;

cfg = WareGuardHW.defaultConfig();
[u, esp32IP] = WareGuardHW.connectESP32(cfg);

fprintf('==============================================================\n');
fprintf('  CEP TEST 4: EMERGENCY COMMUNICATION-LOSS WATCHDOG CHECK       \n');
fprintf('==============================================================\n');
input('Place car in clear 1 m space and press ENTER to drive 2.5s then drop Wi-Fi... ', 's');

% 1. Drive forward normally for 2.5 s
fprintf('[1/2] Driving forward (+0.15 m/s) for 2.5 s...\n');
t0 = tic;
while toc(t0) < 2.5
    WareGuardHW.sendCmd(u, esp32IP, cfg.esp32Port, cfg.vMax, 0.0);
    pause(0.15);
end

% 2. Intentionally STOP sending packets (do NOT send CMD,0,0!) for 1.8 s
fprintf('[2/2] Stopping MATLAB heartbeat NOW (waiting 1.8 s for ESP32 watchdog)...\n');
pause(1.8);

% 3. Read telemetry once via PING to verify PWM == 0 and encoders frozen
if u.NumBytesAvailable > 0, flush(u); end
writeline(u, "PING", esp32IP, cfg.esp32Port);
pause(0.15);
[encL1, encR1, ~, ~, pL1, pR1, ~, ok1] = WareGuardHW.readTelemetry(u);
pause(0.40);
[encL2, encR2, ~, ~, pL2, pR2, ~, ok2] = WareGuardHW.readTelemetry(u);

fprintf('\n==================== TEST 4 RESULT ====================\n');
if ok1 && ok2 && pL1 == 0 && pR1 == 0 && pL2 == 0 && pR2 == 0 && abs(encL2 - encL1) <= 2 && abs(encR2 - encR1) <= 2
    fprintf('  [PASS] Watchdog stopped motors automatically (PWM=0/0, encoders frozen)!\n');
else
    fprintf('  [CHECK] PWM=(%d/%d -> %d/%d), encL=(%d -> %d), encR=(%d -> %d)\n', ...
        round(pL1), round(pR1), round(pL2), round(pR2), ...
        round(encL1), round(encL2), round(encR1), round(encR2));
end
fprintf('=======================================================\n');
clear u;
