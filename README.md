# VESPER TVC v6.2 & NIHILO-1

Solid-propellant vertical takeoff, vertical landing (VTVL) rocket project. The current thrust vector control hardware is **VESPER TVC v6.2**, integrated into the **NIHILO-1** airframe (`190 mm` OD, `2.85 m` launch stack).

| VESPER TVC v6.2 — 8° Diagonal + Shutoff | VESPER TVC v6.2 — +8° Pitch Open | VESPER TVC v6.2 — XZ Cutaway |
| :---: | :---: | :---: |
| ![VESPER TVC v6.2 diagonal tilt and shutoff](media/vesper_tvc_v6_2_diag8_shutoff_render.png) | ![VESPER TVC v6.2 pitch 8 deg open](media/vesper_tvc_v6_2_pitch8_render.png) | ![VESPER TVC v6.2 XZ cutaway](media/vesper_tvc_v6_2_section_render.png) |

## What VESPER TVC v6.2 Is

`v6.2` is a whole-motor 2-DOF Cardan gimbal built around an AeroTech `K185W` (`54 mm`) landing motor, with two blunt ceramic throttle jaws riding directly on the moving nozzle end so steering and throttling happen at the same time with no interlock.

It replaces the free-bearing swivel servo turrets from `v6.1`. In `v6.1`, the bearing post sat offset behind the servo horn, which created a twisting kick on the servo body under load, allowed slight lateral flop before loading up, and hung the weight of each metal-gear servo off a single flat bearing during a 17–20 G ascent. `v6.2` bolts both TVC servos rigidly to the upper structural ring and uses `M5` high-misalignment steel rod-end Heim joints on turnbuckle pushrods down to a lowered double-shear collar.

- **Gimbal range:** `±8.0°` full 360° cone (`2-DOF` stainless/Ti Cardan U-joint spider with `4× MR85ZZ` bearings)
- **TVC actuators:** `2× AGFRC A50BHL` HV brushless servos rigidly bolted at `0°` and `90°` (`Z = -40..-32 mm` upper ring)
- **Pushrods:** `M5` high-misalignment steel Heim-joint turnbuckles (`FK JMXL5T` / `Aurora AM-M5` class), `L = 85.45 mm`, `Ø7.4 mm` 4130 chromoly shaft (`5,700 N` static load rating, `15.30°` worst-case misalignment vs `±24°` rated)
- **Gimbal collar:** 2-piece bolted collar lowered to `Z = -162 mm` with integral double-shear `M5` clevis lugs (`20.66 N·m`/axis stall torque capability)
- **Throttle:** `2×` identical `AGFRC A50BHL` servos mounted on the moving motor casing driving blunt ceramic clamshell jaws (`-20°` open to `+58°` shut)
- **CAD check:** `44/44` valid solids, `0` colliding pairs (`0.00 mm³`) across `neutral`, `pitch8_open`, and `diag8_shutoff` in OpenCASCADE (`cad/vesper_tvc_v6_2/`), and `61/61` valid solids with `0` collisions inside the full `NIHILO-1` landing configuration (`cad/nihilo_1/nihilo_1_landing_config.step`)

### Want to Help Build This?

I am building this as a solo prototyping project right now and would genuinely love to collaborate with other hobbyists, students, university rocketry clubs, or anyone who enjoys solid-motor GNC and mechanisms. If you have access to a CNC mill, lathe, test stand, CFD tools, or just want to tear apart the CAD, kinematics, or ESP32 firmware and spot mistakes I missed, open an issue or send a PR. Even small reviews or printed fit-check photos help a lot.

---

## NIHILO-1 Flight Simulation (Latest Run — `v6.1` Bay)

Before finishing `v6.2`, I put together a full 6-DOF flight simulation of the `NIHILO-1` mother rocket carrying the `v6.1` gimbal bay (`sim/nihilo_1_sim.py`). The rocket launches off a tilted `6.0 m` rail (`3.8°` lean) on an `AeroTech N2000W` booster, sheds the fairing and spent booster at apogee roughly `878–1,172 m` downrange, weathervane-flips `180°`, glides back on 4 articulated wing flaps (`±35°`), and lands on an `AeroTech K185W` motor with `58°` deployed carbon legs.

| Launch Stack (`N2000W` + Fairing) | Landing Config (`v6.1` Bay + `58°` Legs + Flaps) |
| :---: | :---: |
| ![NIHILO-1 launch stack](media/nihilo_1_launch_render.png) | ![NIHILO-1 landing config](media/nihilo_1_landing_render.png) |

### Telemetry & 10-Seed Monte Carlo

![NIHILO-1 6-DOF flight telemetry and Monte Carlo bullseye](media/nihilo_1_telemetry.png)

### What the Simulation Actually Models

A few things I wanted to make sure were honest rather than optimistic:

- **Blind flight controller:** The onboard controller gets zero wind data and zero knowledge of the real bleed thrust. It only reads noisy IMU, barometer, GPS, and LiDAR signals and reacts to whatever the wind is doing.
- **Stochastic wind and gusts:** Hidden wind field with a continuous surface-to-altitude shear plus randomized Ornstein-Uhlenbeck gusts (`16.4–21.8 m/s` peak across the 10 seeds).
- **Supersonic closed-paddle bleed thrust:** When the two throttle jaws clamp shut (`0%` command) on a live solid motor, supersonic exhaust still slips around the jaws and produces residual upward thrust. The sim injects a randomized `18%–20%` average bleed floor (`19.1–21.5 N` at shutoff) that the MCU has to deal with and shut off around.
- **2nd-order loaded servo physics:** Earlier animation tests had unrealistically snappy servos. I replaced the simple rate clamp with a 2nd-order actuator model (`8 ms` digital PWM delay, `ωn = 52 rad/s`, `ζ = 0.80`, loaded speed caps of `110°/s` gimbal / `420°/s` jaw / `360°/s` flap, and finite accel limits of `2,200°/s²` gimbal / `5,000°/s²` jaw / `20,000°/s²` flap), plus single-stage IMU filtering and a pre-ignition TVC arm ramp. That cut hard pitch direction reversals from `38` down to `17` and got rid of pre-ignition thrashing.
- **Active aero glide return:** The 4 trailing-edge wing flaps (`±35°`) steer the rocket back toward `(0, 0)` during the unpowered descent instead of only relying on the landing burn to fix horizontal error.

### 10-Seed Monte Carlo Results (`data/nihilo_1_monte_carlo.json`)

7 of 10 runs landed inside the `4.0 m` bullseye, and 9 of 10 landed upright (`0.00°–0.35°` tilt). Seed 43 landed `1.68 m` from the pad center but tipped over in a `21.8 m/s` peak gust.

| Seed | Apogee AGL | Downrange | Peak Wind | Mean Bleed | Shutoff Bleed | Touchdown `Vz` / `Vh` | Tilt | Pad Error | Result |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **42 (Base)** | 3,617.7 m | 877.5 m | 20.5 m/s | 19.39% | 19.7 N | -1.14 / 0.57 m/s | 0.00° | 3.76 m | Pass |
| 43 | 3,634.2 m | 944.6 m | 21.8 m/s | 17.59% | 19.8 N | -0.73 / 1.25 m/s | 94.76° | 1.68 m | Tipped (gust) |
| 44 | 3,622.5 m | 951.6 m | 18.0 m/s | 18.46% | 19.8 N | -1.31 / 0.14 m/s | 0.00° | 3.99 m | Pass |
| 45 | 3,639.4 m | 926.0 m | 17.8 m/s | 17.76% | 19.7 N | -1.10 / 0.17 m/s | 0.01° | 5.90 m | Upright (5.9 m) |
| 46 | 3,563.9 m | 1,172.2 m | 17.5 m/s | 20.21% | 21.5 N | -1.03 / 0.22 m/s | 0.00° | 13.37 m | Upright (13.4 m) |
| 47 | 3,653.8 m | 945.7 m | 16.4 m/s | 17.96% | 19.1 N | -1.26 / 0.45 m/s | 0.01° | 0.65 m | Pass |
| 48 | 3,593.4 m | 1,097.8 m | 16.4 m/s | 19.78% | 19.7 N | -1.02 / 0.35 m/s | 0.01° | 3.08 m | Pass |
| 49 | 3,716.3 m | 704.3 m | 16.5 m/s | 17.89% | 19.9 N | -1.04 / 0.90 m/s | 0.35° | 3.77 m | Pass |
| 50 | 3,700.1 m | 688.1 m | 18.6 m/s | 19.55% | 21.5 N | -1.38 / 0.71 m/s | 0.00° | 0.86 m | Pass |
| 51 | 3,644.3 m | 909.2 m | 17.2 m/s | 18.48% | 20.8 N | -0.96 / 0.28 m/s | 0.00° | 2.77 m | Pass |

### Blender Simunimation Previews (`v6.1` Bay)

Two videos were rendered straight from the flight telemetry (`nihilo_1_simunimation.blend`): a full-flight 3rd-person camera (`media/nihilo_1_simunimation_3rd_person.mp4`) and an internal bay camera overlooking the moving motor, servos, and exhaust end (`media/nihilo_1_simunimation_tvc_bay.mp4`).

| Launch | Apogee Staging & Flip | Bleed Shutoff Touchdown |
| :---: | :---: | :---: |
| ![3rd person launch preview](media/nihilo_1_anim_previews/prev_3p_1_launch.png) | ![3rd person apogee flip preview](media/nihilo_1_anim_previews/prev_3p_2_apogee_flip.png) | ![3rd person touchdown preview](media/nihilo_1_anim_previews/prev_3p_3_bleed_touchdown.png) |
| **Bay Cam — Max Gimbal** | **Bay Cam — Mid Throttle** | **Bay Cam — Bleed Shutoff** |
| ![Bay camera max gimbal](media/nihilo_1_anim_previews/prev_bay_1_max_gimbal.png) | ![Bay camera mid throttle](media/nihilo_1_anim_previews/prev_bay_2_mid_throttle.png) | ![Bay camera bleed shutoff](media/nihilo_1_anim_previews/prev_bay_3_bleed_shutoff.png) |

*(An offline interactive 3D replay is also in `media/nihilo_1_flight_viewer_3d.html`. Note that the Blender videos were rendered with the `v6.1` bay before the `v6.2` Heim-joint redesign.)*

---

## Major Version Changes (`v6.2` back to `v1`)

Each revision lives in its own folder under `cad/` so nothing gets overwritten when testing a new idea.

### `v6.1` — Free-Bearing Swivel Servo Platforms (`cad/vesper_tvc_v6_1/`)

| `v6.1` 8° Diag + Shutoff | `v6.1` Pitch +8° Open | `v6.1` XZ Cutaway |
| :---: | :---: | :---: |
| ![VESPER v6.1 diag shutoff](media/vesper_tvc_v6_1_diag8_shutoff_render.png) | ![VESPER v6.1 pitch 8](media/vesper_tvc_v6_1_pitch8_render.png) | ![VESPER v6.1 cutaway](media/vesper_tvc_v6_1_section_render.png) |

Removed the small 2-DOF ball joints from `v6.0` to get `800 N` peak axial capability using heavy `9.5 × 5.2 mm` 1-DOF flat bars, double-shear `M4` pins, and `6000-2RS` bearings that let the servo mounts swivel. Also lowered the gimbal collar from `Z = -140 mm` to `Z = -162 mm` (`+15.7%` leverage). Verified `48/48` valid solids, `0` collisions. **Replaced by `v6.2`** after catching the offset-torque kick, linkage slop, and 20 G cantilevered bearing stress.

### `v6.0` — First Full-Motor Cardan Gimbal (`cad/vesper_tvc_v6_0/`)

| `v6.0` 8° Diag + Shutoff | `v6.0` Pitch +8° Open | `v6.0` XZ Cutaway |
| :---: | :---: | :---: |
| ![VESPER v6.0 diag shutoff](media/vesper_tvc_v6_0_diag8_shutoff_render.png) | ![VESPER v6.0 pitch 8](media/vesper_tvc_v6_0_pitch8_render.png) | ![VESPER v6.0 cutaway](media/vesper_tvc_v6_0_section_render.png) |

Moved away from exhaust paddles entirely for TVC. Mounted the `54 mm` landing motor on a low-profile 2-DOF Cardan U-joint (`MR85ZZ` bearings) inside the `190 mm` viewing-window hull, pushed by `2× AGFRC A50BHL` servos with 3D ball-link pushrods (`±8.0°` cone). Kept 2 identical servos riding on the moving motor for simultaneous blunt-jaw throttling (`38/38` solids, `0` collisions). **Changed in `v6.1`** because small ball links didn't inspire confidence at `800 N`.

### `v5` Beta — 6-Paddle Decoupled Hybrid (`cad/tvc_v5/`)

| `v5` Blunt 2-Jaw Shutoff | `v5` Diagonal TVC | `v5` Dual-Diagonal Cardinal | `v5` XZ Cutaway |
| :---: | :---: | :---: | :---: |
| ![v5 shutoff](media/tvc_v5_shutoff_render.png) | ![v5 diag TVC](media/tvc_v5_diag_tvc_render.png) | ![v5 cardinal TVC](media/tvc_v5_cardinal_tvc_render.png) | ![v5 cutaway](media/tvc_v5_shutoff_section.png) |

Cut from `8` servos to `6` by dropping two cardinal paddles and splitting roles: `2×` blunt ceramic throttle jaws (`0°, 180°`) and `4×` wider `22.5 mm` diagonal TVC paddles (`45°, 135°, 225°, 315°`). Used an interlock so the throttle jaws parked open at `-20°` during TVC and the diagonal paddles folded to `-90°` during throttling. Added 2-piece M3 split clamps (`49/49` solids, `0` collisions). **Changed in `v6.0`** to allow true simultaneous throttle + TVC without paddles in the exhaust.

### `v4` → `v4.2` — 8-Paddle Sunflower Hybrid (`cad/tvc_v4_8paddle/`, `cad/tvc_v4_2/`)

| `v4` Diagonal TVC | `v4.2` Diagonal TVC | `v4.2` Shutoff + Fold | `v4.2` XZ Cutaway |
| :---: | :---: | :---: | :---: |
| ![v4 diag](media/tvc_v4_render.png) | ![v4.2 diag](media/tvc_v4_2_diag_render.png) | ![v4.2 shutoff](media/tvc_v4_2_shutoff_render.png) | ![v4.2 cutaway](media/tvc_v4_2_closeup_section.png) |

`v4` added 4 corner TVC-only "pinched cylinder" paddles on piggybacked low-profile servos that folded flat outward (`-90°`) before the 4 cardinal throttle paddles closed. `v4.2` fixed exposed hardware in the exhaust: switched cardinal paddles to a single `5.4 mm` shielded post inside a blind pocket and lowered the diagonal clevis forks below `Z = 0` (`61/61` solids, `0` collisions).

### `v1` → `v3.3` — Early 4-Paddle Concepts (`cad/tvc_assembly/` .. `cad/tvc_v3_3/`)

| `v1` Open (Blender) | `v1` Closed (Blender) | `v3` Full 4-Paddle | `v3.2` Raised Forks | `v3.3` Flipped Dome (`-20°`) |
| :---: | :---: | :---: | :---: | :---: |
| ![v1 open](media/tvc_1_open_tvc_pose.png) | ![v1 closed](media/tvc_2_closed_diverter_pose.png) | ![v3 open](media/tvc_v3_full_render.png) | ![v3.2 closed](media/tvc_v3_2_render.png) | ![v3.3 wide open](media/tvc_v3_3_render.png) |

- **`v1`:** Initial gas-dynamics sizing (`sim/tvc_paddle_physics.py`) and Blender mockup.
- **`v2`:** Rebuilt parametrically in OpenCASCADE (`Build123d`) as a 1-of-4 proof with flat-mounted servos.
- **`v3` / `v3.2`:** Full 4-paddle layout inside the `190 mm` hull, then thicker `6.0 mm` gusseted crown ears.
- **`v3.3`:** Flipped paddles into a concave-upward dome and extended the rear arm so the opposite paddle actively pulled open to `-20°` during steering.

---

## Flight Computer Firmware (`NIHILO-1` / `VESPER TVC v6.2`)

[`firmware/nihilo_1_flight_computer.ino`](firmware/nihilo_1_flight_computer.ino) targets an **ESP32-S3** and includes:

- **Fixed-servo Heim-joint IK:** Closed-form `solve_vesper_v62_tvc_ik()` and `solve_throttle_jaw_horn_deg()` matching the `v6.2` CAD dimensions.
- **10-mode flight state machine:** `PAD_CALIBRATION` → `PAD_ARMED` → `ASCENT_POWERED` → `ASCENT_COAST` → `APOGEE_STAGE_FLIP` → `AERO_GLIDE_RETURN` → `HOVERSLAM_PID` → `TERMINAL_HOVER_LQR` → `BLEED_SHUTOFF_SETTLE` → `LANDED_SAFE`, with explicit actuator ownership per phase, bumpless integrator resets, and pyro interlocks.
- **100 Hz navigation:** Pad gyro-bias and QNH calibration, WGS84→ENU projection, IMU + Baro + RTK-GPS + LiDAR fusion with dead-reckoning fallback on GPS loss, live range/bearing to pad, and an online bleed-thrust estimator.
- **50 Hz flight logging:** 108-byte packed records buffered in a 4 KB RAM ring buffer, written to microSD with `LittleFS` failover, flushed immediately on flight events, plus a 10 Hz serial telemetry stream.

---

## Interactive Offline 3D Simulators

Open any of these HTML files directly in a browser (no internet or CDN required):

- `media/nihilo_1_flight_viewer_3d.html` — 3D replay of the latest `NIHILO-1` flight
- `media/vesper_tvc_v6_1_joystick_sim.html` — `v6.1` swivel-turret gimbal + throttle
- `media/vesper_tvc_v6_0_joystick_sim.html` — `v6.0` Cardan gimbal + throttle
- `media/tvc_v5_joystick_sim.html` — `v5` 6-paddle hybrid (Option B interlock)
- `media/tvc_v4_2_joystick_sim.html` — `v4.2` 8-paddle hybrid
- `media/tvc_v3_3_joystick_sim.html` — `v3.3` 4-paddle differential TVC

---

## Repository Layout

```text
├── cad/
│   ├── nihilo_1/                  # Full launch/landing STEPs, STLs, anim parts, .blend
│   ├── vesper_tvc_v6_2/           # Latest fixed-servo + M5 Heim-joint TVC CAD
│   ├── vesper_tvc_v6_1/           # Swivel-turret 800 N TVC CAD
│   ├── vesper_tvc_v6_0/           # First Cardan gimbal CAD
│   ├── tvc_v5/                    # 6-paddle beta CAD
│   └── tvc_assembly/ .. tvc_v4_2/ # Earlier exhaust-paddle revisions
├── config/
│   ├── nihilo_1_mission.json      # NIHILO-1 masses, motors, winds & servo limits
│   └── mission.json               # Earlier M1315W/J275W baseline config
├── data/
│   ├── nihilo_1_flight.{json,csv} # Latest baseline flight telemetry
│   ├── nihilo_1_monte_carlo.json  # Latest 10-seed Monte Carlo summary
│   └── nihilo_1_motors.json       # N2000W & K185W thrust curves
├── docs/
│   ├── PROJECT_HANDOFF.md         # Full lab notes, dimensions & file history
│   └── TVC_SYSTEM_DESIGN.md       # Nozzle sizing, COTS specs & FoS notes
├── firmware/
│   ├── nihilo_1_flight_computer.ino  # ESP32-S3 firmware (v6.2 IK, nav, logging)
│   └── esp32_flight_computer.ino     # Earlier 4-vane starter sketch
├── media/                         # Renders, telemetry plots, MP4s, offline HTML sims
└── sim/
    ├── nihilo_1_sim.py            # 6-DOF sim w/ 2nd-order servos & Monte Carlo
    ├── build_vesper_tvc_v6_2_cad.py
    ├── build_nihilo_1_{cad,plots,viewer,simunimation}.py
    └── build_tvc_*.py             # Earlier CAD & joystick sim scripts
```

---

## Motors Used (`NIHILO-1`)

- **Ascent (`M1`):** `AeroTech N2000W` (`Ø98 × 1,046 mm`, `13,263 N·s`, `7.68 s` burn, ejected aft at apogee)
- **Landing (`M2`):** `AeroTech K185W` (`Ø54 × 437 mm`, `1,358 N·s`, `7.71 s` burn, `~19%` closed-paddle bleed floor)

Earlier `M1315W-PS` / `J275W` baseline files are still kept in `sim/vtol_6dof.py` and `data/latest_flight.json`.

---

## Running Locally

### `NIHILO-1` 6-DOF Sim, Plots & 3D Viewer
```bash
py sim/nihilo_1_sim.py
py sim/build_nihilo_1_plots.py
py sim/build_nihilo_1_viewer.py
```

### `VESPER TVC v6.2` CAD (`Build123d` + `numpy`)
```bash
py sim/build_vesper_tvc_v6_2_cad.py
```
Outputs all STEP/STL assemblies and individual prototyping parts into `cad/vesper_tvc_v6_2/`.

### ESP32-S3 Firmware
Open [`firmware/nihilo_1_flight_computer.ino`](firmware/nihilo_1_flight_computer.ino) in the Arduino IDE and select an ESP32-S3 board. Bench-test strictly with no motors or igniters connected.
