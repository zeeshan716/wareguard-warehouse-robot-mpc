"""
WareGuard CEP - Wi-Fi UDP Sensor Telemetry Reader & Logger
Reads live (encL, encR, yaw_deg, dist_m) from ESP32-S3 over Wi-Fi UDP
and saves a clean timestamped .txt log into docs/logs/ for inspection.

Usage:
  python wifi_telemetry_logger.py --ip 192.168.1.50 --duration 15
"""

import argparse
import os
import socket
import time
from datetime import datetime


def main():
    parser = argparse.ArgumentParser(description="Log ESP32-S3 Wi-Fi UDP telemetry to .txt")
    parser.add_argument("--ip", required=True, help="ESP32-S3 IP address on Wi-Fi")
    parser.add_argument("--port", type=int, default=8888, help="ESP32-S3 UDP port (default 8888)")
    parser.add_argument("--duration", type=float, default=15.0, help="Logging duration in seconds")
    parser.add_argument("--reset", action="store_true", help="Send RESET before logging")
    args = parser.parse_args()

    script_dir = os.path.dirname(os.path.abspath(__file__))
    repo_root = os.path.abspath(os.path.join(script_dir, "..", ".."))
    log_dir = os.path.join(repo_root, "docs", "logs")
    os.makedirs(log_dir, exist_ok=True)

    stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    log_path = os.path.join(log_dir, f"wifi_telemetry_{stamp}.txt")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.25)

    if args.reset:
        sock.sendto(b"RESET\n", (args.ip, args.port))
        time.sleep(0.15)

    print(f"Connecting over Wi-Fi UDP to {args.ip}:{args.port} for {args.duration:.1f} s...")
    print(f"Saving readings to: {log_path}\n")

    header = (
        f"# WareGuard ESP32-S3 Wi-Fi Telemetry Log\n"
        f"# Timestamp: {datetime.now().isoformat()}\n"
        f"# ESP32 IP : {args.ip}:{args.port}\n"
        f"# Columns  : time_s | encL_cnt | encR_cnt | yaw_deg | dist_m | dist_cm\n"
    )

    rows = []
    t0 = time.time()
    next_ping = 0.0

    try:
        while (time.time() - t0) < args.duration:
            elapsed = time.time() - t0
            if elapsed >= next_ping:
                sock.sendto(b"PING\n", (args.ip, args.port))
                next_ping = elapsed + 0.20

            try:
                data, _ = sock.recvfrom(256)
                msg = data.decode("utf-8", errors="ignore").strip()
                if msg.startswith("TEL,"):
                    parts = msg.split(",")
                    if len(parts) == 5:
                        enc_l = int(parts[1])
                        enc_r = int(parts[2])
                        yaw_rad = float(parts[3])
                        yaw_deg = yaw_rad * 57.2957795
                        dist_m = float(parts[4])
                        dist_cm = dist_m * 100.0
                        line = (
                            f"{elapsed:7.2f} | {enc_l:8d} | {enc_r:8d} | "
                            f"{yaw_deg:7.2f} | {dist_m:6.3f} | {dist_cm:6.1f}"
                        )
                        print(line)
                        rows.append(line)
            except socket.timeout:
                pass
    finally:
        sock.close()

    with open(log_path, "w", encoding="utf-8") as f:
        f.write(header)
        f.write("-" * 62 + "\n")
        for r in rows:
            f.write(r + "\n")

    print(f"\nSaved {len(rows)} samples to {log_path}")


if __name__ == "__main__":
    main()
