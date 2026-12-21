%% WareGuard CEP - Pre-Flight Check: Wheels-Off-Floor Motor, Encoder & Yaw Polarity
% Lift the car off the floor (wheels spinning freely in the air!) before running.
% Verifies:
%   1) Forward command (+v): FL, FR, RL, RR encoders all count POSITIVE (+)
%   2) Left turn command (+w): Right wheels spin forward (+), Left wheels backward (-)
%   3) Manual 90 deg CCW (left) rotation: MPU6050 Yaw reads POSITIVE (+90 deg)

clc; close all;

%% 1. Connect & Auto-Discover ESP32-S3
esp32IP   = "192.168.2.102";
esp32Port = 8888;

u = udpport("IPV4");
writeline(u, "PING", esp32IP, esp32Port);
pause(0.30);
if u.NumBytesAvailable == 0
    fprintf('No reply at %s — scanning 192.168.2.100-130...\n', esp32IP);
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
if u.NumBytesAvailable > 0, flush(u); end

writeline(u, "RESET", esp32IP, esp32Port);
pause(0.20);

fprintf('==============================================================\n');
fprintf('  WAREGUARD PRE-FLIGHT CHECK (KEEP WHEELS LIFTED OFF FLOOR!)  \n');
fprintf('==============================================================\n');
input('Press ENTER when wheels are lifted safely off the floor... ', 's');

%% Helper to drain latest packet
    function [c1, c2, c3, c4, yawDeg, distM, mpuOK, pwmL, pwmR, cmdAge, ok] = readLatest(udpObj)
        c1=0; c2=0; c3=0; c4=0; yawDeg=0; distM=0; mpuOK=false; pwmL=0; pwmR=0; cmdAge=0; ok=false;
        if udpObj.NumBytesAvailable > 0
            raw = read(udpObj, udpObj.NumBytesAvailable, "string");
            lines = splitlines(strtrim(raw));
            for idx = numel(lines):-1:1
                ln = strtrim(lines(idx));
                if strlength(ln) == 0, continue; end
                v = sscanf(ln, "TEL,%ld,%ld,%f,%f,%ld,%ld,%ld,%ld,%d,%d,%d,%lu");
                if numel(v) >= 9
                    yawDeg = double(v(3)) * 180.0 / pi;
                    distM  = double(v(4));
                    c1 = double(v(5)); c2 = double(v(6));
                    c3 = double(v(7)); c4 = double(v(8));
                    mpuOK = (v(9) > 0);
                    if numel(v) >= 12
                        pwmL = double(v(10));
                        pwmR = double(v(11));
                        cmdAge = double(v(12));
                    end
                    ok = true;
                    return;
                end
            end
        end
    end

%% 2. Phase 1: Forward Test (v = +0.14 m/s, w = 0.0) for 2.5 s
fprintf('\n[1/3] Testing FORWARD (+v = 0.14 m/s) for 2.5 s...\n');
writeline(u, "RESET", esp32IP, esp32Port);
pause(0.15);
if u.NumBytesAvailable > 0, flush(u); end
tStart = tic;
lastPrint = -1;
while toc(tStart) < 2.5
    writeline(u, "CMD,0.140,0.000", esp32IP, esp32Port);
    if toc(tStart) - lastPrint >= 0.45
        lastPrint = toc(tStart);
        [c1L, c2L, c3L, c4L, ~, ~, ~, pL, pR, age, got] = readLatest(u);
        if got
            fprintf('  t=%.1fs | PWM L/R=%+4d/%+4d | age=%3dms | FL=%+5d FR=%+5d RL=%+5d RR=%+5d\n', ...
                toc(tStart), round(pL), round(pR), round(age), round(c1L), round(c2L), round(c3L), round(c4L));
        end
    end
    pause(0.10);
end
[c1F, c2F, c3F, c4F, ~, distF, mpuOK, pLF, pRF, ageF, ok1] = readLatest(u);
writeline(u, "CMD,0.000,0.000", esp32IP, esp32Port);
pause(0.25);
if ~ok1
    [c1F, c2F, c3F, c4F, ~, distF, mpuOK, pLF, pRF, ageF, ok1] = readLatest(u);
end
fprintf('  Forward Final -> FL: %+6d | FR: %+6d | RL: %+6d | RR: %+6d | LastPWM: %+d/%+d\n', ...
    round(c1F), round(c2F), round(c3F), round(c4F), round(pLF), round(pRF));

%% 3. Phase 2: Left Turn Test (v = 0.0, w = +0.60 rad/s) for 2.5 s
fprintf('\n[2/3] Testing LEFT TURN (+omega = +0.60 rad/s) for 2.5 s...\n');
writeline(u, "RESET", esp32IP, esp32Port);
pause(0.15);
if u.NumBytesAvailable > 0, flush(u); end
tStart = tic;
lastPrint = -1;
while toc(tStart) < 2.5
    writeline(u, "CMD,0.000,0.600", esp32IP, esp32Port);
    if toc(tStart) - lastPrint >= 0.45
        lastPrint = toc(tStart);
        [c1L, c2L, c3L, c4L, ~, ~, ~, pL, pR, age, got] = readLatest(u);
        if got
            fprintf('  t=%.1fs | PWM L/R=%+4d/%+4d | age=%3dms | FL=%+5d FR=%+5d RL=%+5d RR=%+5d\n', ...
                toc(tStart), round(pL), round(pR), round(age), round(c1L), round(c2L), round(c3L), round(c4L));
        end
    end
    pause(0.10);
end
[c1T, c2T, c3T, c4T, ~, ~, ~, pLT, pRT, ~, ok2] = readLatest(u);
writeline(u, "CMD,0.000,0.000", esp32IP, esp32Port);
pause(0.25);
if ~ok2
    [c1T, c2T, c3T, c4T, ~, ~, ~, pLT, pRT, ~, ok2] = readLatest(u);
end
fprintf('  Left-Turn Final -> FL: %+6d | FR: %+6d | RL: %+6d | RR: %+6d | LastPWM: %+d/%+d\n', ...
    round(c1T), round(c2T), round(c3T), round(c4T), round(pLT), round(pRT));

%% 4. Phase 3: Manual 90 deg Left (CCW) Yaw Sign Check
fprintf('\n[3/3] Motors STOPPED. Resetting Yaw to 0 deg...\n');
writeline(u, "RESET", esp32IP, esp32Port);
pause(0.20);
if u.NumBytesAvailable > 0, flush(u); end
input('Rotate the car ~90 deg LEFT (counter-clockwise) by hand, then press ENTER... ', 's');
writeline(u, "PING", esp32IP, esp32Port);
pause(0.20);
[~, ~, ~, ~, yaw90, distEnd, mpuOK3, ~, ~, ~, ok3] = readLatest(u);
fprintf('  Measured Yaw after 90 deg LEFT turn: %+.2f deg | HC-SR04: %.3f m | MPU: %d\n', ...
    yaw90, distEnd, mpuOK3);

%% 5. Diagnostic Summary
fprintf('\n==================== PRE-FLIGHT DIAGNOSIS ====================\n');
if ok1 && c1F > 50 && c2F > 50 && c3F > 50 && c4F > 50
    fprintf('  [PASS] All 4 encoders & motors spin FORWARD positively.\n');
else
    fprintf('  [CHECK] Forward test counts: FL=%d, FR=%d, RL=%d, RR=%d\n', ...
        round(c1F), round(c2F), round(c3F), round(c4F));
end
if ok2 && c1T < -30 && c3T < -30 && c2T > 30 && c4T > 30
    fprintf('  [PASS] Left-turn (+omega) spins Right forward & Left backward.\n');
else
    fprintf('  [CHECK] Left-turn counts: FL=%d, FR=%d, RL=%d, RR=%d\n', ...
        round(c1T), round(c2T), round(c3T), round(c4T));
end
if ok3 && mpuOK3 && yaw90 > 45
    fprintf('  [PASS] IMU Yaw sign is POSITIVE (+%.1f deg) on left turn.\n', yaw90);
elseif ok3 && mpuOK3 && yaw90 < -45
    fprintf('  [FIX NEEDED] IMU Yaw is INVERTED (%.1f deg) — we will flip yaw sign!\n', yaw90);
else
    fprintf('  [CHECK] IMU status=%d, yaw=%.2f deg\n', mpuOK3, yaw90);
end
fprintf('==============================================================\n');
clear u;
