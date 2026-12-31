# NIHILO-1 / VESPER TVC v6.2 — One-Stop Flight Computer & Flight Test Sim

This folder is the **single source of truth** for the `NIHILO-1` flight computer.
Any change you make inside `src/core/` (gains, Kalman filter tuning, FSM transitions, or VESPER v6.2 geometry) **automatically updates BOTH**:
1. The **Python 6-DOF Flight Test Simulator** (auto-compiled in `< 1 s` into a native C++17 SIL DLL).
2. The **ESP32-S3 Flight Computer Firmware** (open `nihilo_fc.ino` in the Arduino IDE and click Upload).

---

## Quick Commands (from Repo Root)

### 1. Run a Single 6-DOF Flight Test (Exact C++17 Firmware SIL)
```powershell
py sim/flight_sim/run_sim.py
```

### 2. Run the 9-Scenario Hardware & Fault Stress Suite
Tests heavy gimbal backlash, `3×` thrust-coupled IMU vibration, `25%` LiDAR exhaust-wash spikes, `10 s` GPS blackout, cold/hot solid-motor impulse dispersion, thrust misalignment + roll swirl, and extreme wind gusts:
```powershell
py sim/flight_sim/run_sim.py --stress-suite
```

### 3. Run an N-Seed Monte Carlo Sweep
```powershell
py sim/flight_sim/run_sim.py --monte-carlo 20
```

### 4. Fly a Real ESP32-S3 Live Over USB (Hardware-in-the-Loop / HIL)
1. Open `firmware/nihilo_fc/nihilo_fc.ino` in Arduino IDE.
2. Set `#define NIHILO_ENABLE_HIL_SERIAL 1` and upload to your ESP32-S3 (pyros are hard-locked `LOW` in HIL mode).
3. Run:
```powershell
py sim/flight_sim/run_sim.py --hil COM5
```
*(Requires `pyserial`: `py -m pip install pyserial`.)*

---

## Dual-Core ESP32-S3 Architecture

- **Core 1 (Priority 5, `200 Hz` deterministic):** Sensor poll / COBS-CRC16 HIL → 9-DOF Mahony AHRS → 3-State Vertical KF (`[h, vz, b_az]`) + 2D Horizontal KFs → Torque-Normalized PID / RHP-Zero-Safe LQR → VESPER v6.2 Heim IK → `333 Hz` HV Servos & Pyro MOSFETs → Lock-Free SPSC Ring Buffer. Zero `malloc`, zero blocking SD writes, zero Wi-Fi calls.
- **Core 0 (Priority 1, non-blocking):** Drains the lock-free ring buffer to microSD (with automatic `LittleFS` failover), streams `10 Hz` telemetry, and hosts a bench-only Soft-AP Wi-Fi PID tuner (`SSID: NIHILO1_BENCH_TUNER`) that **automatically shuts off the Wi-Fi radio the instant the ARM switch is engaged or the vehicle leaves ground**.
