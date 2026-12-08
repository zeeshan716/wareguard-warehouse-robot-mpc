# WareGuard — TODO

> **Folder:** `WareGuard Intelligent Warehouse Mobile Robot Using Pure Pursuit and Event-Triggered MPC`  
> **Author:** Muhammad Zeeshan Jamil  
> **Created:** 2026-12-08

---

## Simulation Milestones
- [x] **v1 (`simulation/01_Base_Model`):** Baseline MathWorks warehouse mission (`[5,5] -> [52,15] -> [15,42] -> [5,5]`)
- [x] **v2 (`simulation/02_Dynamic_Obstacle`):** Added straight diagonal variable-speed obstacle + front-cone distance sensor
- [x] **v3 (`simulation/03_Event_Triggered_MPC`):** Upgraded PRM planner (no corner cones) + 6-maneuver Event-Triggered Finite-Set MPC + Safety STOP + Pure Pursuit comparison script
- [ ] Save final high-resolution plots (`Test 1`, `Test 2`, `Test 3`) into `media/`

---

## Hardware & Firmware (`code/firmware/`, `code/matlab/`, `hardware/`)
- [ ] Assemble 2WD differential-drive chassis (ESP32, motor driver, wheel encoders, HC-SR04 front ultrasonic sensor)
- [ ] Create `code/firmware/secrets.h` from `secrets.example.h` (kept out of Git)
- [ ] Write ESP32 sketch (`code/firmware/`) with PWM motor control, encoder ticks, HC-SR04 reading, UDP/Wi-Fi link, and communication-loss STOP watchdog
- [ ] Write MATLAB hardware-control script (`code/matlab/`) using scaled `Charging -> Sorting` waypoints
- [ ] Verify live encoder counts & ultrasonic readings in MATLAB
- [ ] Execute 4 physical floor tests (Empty PP, Obstacle PP+Safety, Obstacle Event-Triggered MPC, Wi-Fi/Power Emergency STOP)

---

## Documentation & Media
- [ ] Add hardware wiring diagram & BOM to `hardware/`
- [ ] Add hardware photos, MATLAB screenshots, and test plots to `media/`
- [ ] Complete final CEP report (Section G format) in `docs/`

---

## GitHub & Version Control
- [ ] Initialize Git repository and commit staged milestones (`v1-base`, `v2-obstacle`, `v3-mpc`)
- [ ] Push public repository to GitHub (`zeeshan716`)
- [ ] Commit and tag hardware & report updates at each milestone
