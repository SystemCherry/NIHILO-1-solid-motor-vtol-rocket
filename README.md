# Solid Motor VTOL Rocket

Opposed-motor solid-propellant VTVL rocket simulation, parametric TVC CAD (now at **`v4.2`**, 8-paddle hybrid with shielded anchors), offline interactive WebGL joystick simulators, 1:1 real-time Blender animation, and starter ESP32 flight computer firmware.

![Rocket Preview](media/rocket_preview.png)

> **Current status (2026-12-30):** Flight simulation is complete for the baseline `M1315W-PS` + `J275W` mission, and the landing motor TVC mechanism is at **`v4.2`** (`cad/tvc_v4_2/`). Both full-assembly poses (`diag_tvc` and `shutoff_sunflower`) pass OpenCASCADE interference checks with **0 colliding pairs (`0.00 mm³` overlap)** across all 1,830 solid pairs.  
> For full chronological lab notes, exact constants, and a file list sorted newest-to-oldest, see **[`docs/PROJECT_HANDOFF.md`](docs/PROJECT_HANDOFF.md)**.

---

## M2 TVC Hardware Evolution (`v1` → `v4.2`)

Every design change lives in its own folder so we can compare or roll back anytime.

### `v1` (Blender concept) → `v3` (First full Build123d assembly)

| `v1` Open TVC Pose (Blender) | `v1` Closed Diverter Pose (Blender) | `v3` Full 4-Paddle Colored Assembly (Build123d) |
| :---: | :---: | :---: |
| ![v1 Open](media/tvc_1_open_tvc_pose.png) | ![v1 Closed](media/tvc_2_closed_diverter_pose.png) | ![v3 Open](media/tvc_v3_full_render.png) |

- **`v1` (`cad/tvc_assembly/`):** Initial gas-dynamics sizing (`sim/tvc_paddle_physics.py`) and Blender prototype. Vertical servos took too much leverage and radial space, and the low-poly linkages clipped.
- **`v2` (`cad/tvc_v2/`):** Rebuilt in parametric OpenCASCADE (`Build123d`) as a 1-of-4 proof. Mounted servos flat/tangentially against the motor casing with a 1-DOF slotted pin on the paddle back and a 2-DOF ball-link end on the horn.
- **`v3` (`cad/tvc_v3_full/`):** Shortened and tapered the paddles, added 45° mitered closed tips, and multiplied to all 4 sides inside the `190 mm` hull cutaway.

### `v3.2` (Stronger gusseted ears) → `v3.3` (Flipped concave dome + `-20°` active wide-open)

| `v3.2` Closed (`+58°`, raised forks) | `v3.3` Wide-Open (`-20°`, flipped dome) |
| :---: | :---: |
| ![v3.2 Closed](media/tvc_v3_2_render.png) | ![v3.3 Wide-Open](media/tvc_v3_3_render.png) |

- **`v3.2` (`cad/tvc_v3_2/`):** Thickened the crown ears (`6.0 mm` gussets) and thinned the paddles for better radial exhaust spill when closed.
- **`v3.3` (`cad/tvc_v3_3/`):** Flipped the paddles inside-out into a concave-upward dome (`Z_ceiling = +17.0 mm`), lowered the anchor to `(25.5, +3.5 mm)` to keep steel pushrods in the paddle shadow, and extended the rear linkage arm with a deeper slot (`ROD_T_LEN = 53.9 mm`) so the opposite paddle actively pulls **open to `-20°`** during steering instead of blocking the deflected plume. Added the first offline WebGL joystick simulator: `media/tvc_v3_3_joystick_sim.html`.

### `v4` (8-paddle sunflower hybrid) → `v4.2` (Shielded 1-post cardinal + lowered diagonal anchors)

| `v4` Diagonal TVC (exposed anchors) | `v4.2` Diagonal TVC (latest) | `v4.2` Shutoff + Sunflower Fold | `v4.2` XZ Cutaway |
| :---: | :---: | :---: | :---: |
| ![v4 Diag](media/tvc_v4_render.png) | ![v4.2 Diag](media/tvc_v4_2_diag_render.png) | ![v4.2 Shutoff](media/tvc_v4_2_shutoff_render.png) | ![v4.2 Section](media/tvc_v4_2_closeup_section.png) |

- **`v4` (`cad/tvc_v4_8paddle/`):** Added 4 diagonal TVC-only **"90°-pinched cylinder"** corner paddles (`45°, 135°, 225°, 315°`) — narrow tangentially at the root (`7.2 × 5.8 mm`), round through the middle, flaring to `16.0 mm wide × 3.2 mm thick` at the tip. Piggybacked 4 low-profile HV corner servos (`AGFRC B44BLS` / `Savöx SC-1251MG` class) on under-servo gusset bridges (`Z = -92.0..-85.5 mm`) inside the `186 mm` hull ID. Above `20%` throttle, an interlock folds all 4 corners flat outward at **`-90°` ("sunflower")** before the cardinal dome closes.
- **`v4.2` (`cad/tvc_v4_2/` — current latest):** Fixed anchor exhaust exposure spotted in the `v4` simulator:
  - **Cardinal paddles (`0°, 90°, 180°, 270°`):** Inverted to a **single `5.4 mm` central post** hidden inside a blind pocket in the paddle hood (`4.4 mm` solid side cheeks + unslotted solid front/top ceramic wall). Flush hinge pin shortened to `16.4 mm`.
  - **Diagonal paddles (`45°, 135°, 225°, 315°`):** Lowered the twin `3.6 mm` clevis forks to `(34.5, -4.5 mm)` so the fork tops end at **`Z = -0.5 mm`** — strictly below the `Z = 0.0` nozzle exit plane. Extended the pinched-cylinder blade height (`Z_local = 33.5 mm`, `ROD_C_LEN = 62.4 mm`) to keep the same `+38°` plume angle of attack while folding flat below `Z = 0.0`.
  - **Zero collisions verified:** `61/61` valid watertight solids, `0` colliding pairs (`0.00 mm³`) on both `m2_tvc_v4_2_diag_tvc.step` and `m2_tvc_v4_2_shutoff_sunflower.step`.

### Interactive Offline 3D Joystick Simulators
Open any of these directly in a browser (100% offline, zero external CDNs):
- `media/tvc_v4_2_joystick_sim.html` — Latest 8-paddle hybrid with shielded 1-post cardinal + lowered corner anchors, throttle interlock, and live bending exhaust plume
- `media/tvc_v4_8paddle_joystick_sim.html` — Previous `v4` 8-paddle simulator
- `media/tvc_v3_3_joystick_sim.html` — 4-paddle `-20° .. +58°` differential TVC simulator

---

## Vehicle Architecture & Flight Sequence

The vehicle keeps the entire aluminum + carbon hull reusable in one piece by opposing the two solid motors inside a `190 mm` OD × `2.85 m` airframe:

1. **Ascent (`M1`):** `AeroTech M1315W-PS` at the aft end pushes the rocket passively on 4 fixed fins to ~`2.58 km` (`Mach 0.85`). No ascent TVC gimbal is needed at high liftoff TWR.
2. **Apogee Staging & Flip:** The tangent-ogive payload fairing ejects forward and the spent `M1` casing ejects aft, shifting the CG toward the `M2` end. The 4 fins naturally weathervane upward, flipping the vehicle `180°` in `~1.27 s` so `M2` points straight down.
3. **Fin-Guided Descent:** Trailing-edge fin flaps (`±18°`) steer reactively toward the pad `(0, 0)` with zero knowledge of world wind.
4. **Curve-Matched Hoverslam & Micro-Hover (`M2`):** `AeroTech J275W` fires around `55.9 m` AGL (`90.5%` avg open during braking). Below `1.2 m`, a bottom laser/ultrasonic ToF sensor guides a brief micro-hover before clamping the 4 cardinal paddles shut to settle onto the 4 hinged carbon legs.

| Staging & Flip | Micro-Hover (Laser Guided) | Landed on Pad |
| :---: | :---: | :---: |
| ![Apogee Flip](media/kf_2_apogee_flip.png) | ![Micro-Hover](media/kf_4_micro_hover.png) | ![Landed](media/kf_5_landed.png) |

---

## Repository Layout

```text
├── cad/
│   ├── mother_rocket_vtol.{blend,glb,stl}   # Base 190 mm OD rocket model
│   ├── tvc_assembly/                        # v1 Blender concept + component STLs
│   ├── tvc_v2/                              # v2 Build123d 1-of-4 proof
│   ├── tvc_v3_full/                         # v3 4-paddle colored assembly
│   ├── tvc_v3_2/                            # v3.2 raised gusseted forks
│   ├── tvc_v3_3/                            # v3.3 flipped dome, -20 deg open
│   ├── tvc_v4_8paddle/                      # v4 8-paddle sunflower hybrid
│   └── tvc_v4_2/                            # v4.2 shielded anchors (LATEST)
├── config/
│   └── mission.json                         # Editable rocket, motor, wind & landing inputs
├── data/
│   ├── latest_flight.{json,csv}             # 24 Hz telemetry from baseline run
│   └── tvc_paddle_analysis.json             # TVC deflection / side-force sweep
├── docs/
│   ├── PROJECT_HANDOFF.md                   # Timestamped notes + full ordered file index
│   └── TVC_SYSTEM_DESIGN.md                 # COTS parts, nozzle sizing & FoS notes
├── firmware/
│   └── esp32_flight_computer.ino            # Starter ESP32 sketch (4-vane mixer)
├── media/
│   ├── flight_viewer_3d.html                # Offline 3D flight replay with slider
│   ├── tvc_v4_2_joystick_sim.html           # Latest 8-paddle WebGL joystick sim
│   ├── tvc_v4_8paddle_joystick_sim.html     # v4 8-paddle WebGL joystick sim
│   ├── tvc_v3_3_joystick_sim.html           # v3.3 4-paddle WebGL joystick sim
│   ├── vtol_simunimation.mp4                # 1:1 real-time 24 fps Blender video
│   └── *.png                                # Flight keyframes & TVC studio renders
└── sim/
    ├── vtol_6dof.py                         # 6-DOF quaternion physics + pad contact
    ├── build_viewer.py                      # Generates media/flight_viewer_3d.html
    ├── blender_animate.py                   # Keyframes Blender scene from latest_flight.json
    ├── tvc_paddle_physics.py                # De Laval + oblique-shock TVC solver
    └── build_tvc_*.py                       # Parametric CAD & joystick sim generators
```

---

## Assumed Hardware & Bill of Materials

### Structure (Mother Rocket)
- **Outer Hull:** `190 mm` OD, `2.05 m` length, `1.0–1.2 mm` 6061-T6 aluminum sheet (`~3.4 kg`)
- **Internal Frame:** `6×` carbon bulkheads + `6×` longitudinal carbon rods (`~1.8 kg`)
- **Fins:** `4×` swept composite fins (`498 mm` tip-to-tip span) + `4×` trailing-edge steering flaps (`±18°`, `~1.6 kg`)
- **Landing Legs:** `4×` `0.52 m` hinged carbon rods + footpads, stowed at `-5°` inside the fairing and deployed to `+42°`
- **Reusable Dry Mass (no motors/fairing):** **`9.80 kg`**
- **Ejectable Fairing:** `0.80 m` tangent-ogive nose fairing (**`1.20 kg`**)

### Avionics & TVC Actuators (`v4.2` 8-Paddle Setup)
- **MCU:** `ESP32 DevKit` (or `Teensy 4.1` upgrade)
- **Sensors:** `MPU-6050` (starter) / `ICM-42688-P` (flight IMU), `BMP280` / `BMP390` barometer, bottom `VL53L1X` / LiDAR ToF rangefinder (`0.01–45 m`)
- **Cardinal Paddles (4×):** Isostatic graphite / ceramic dome paddles (`-20° .. +58°`), inverted 1-post shielded anchor
- **Cardinal Servos (4×):** `DS3235 PRO` HV digital metal-gear (`40 × 20 × 38.5 mm`, `4.02 N·m` @ `7.4 V`)
- **Diagonal Corner Paddles (4×):** Pinched-cylinder TVC-only paddles (`-90°` sunflower .. `+38°` active), lowered 2-post forks below `Z = 0`
- **Corner Servos (4×):** Low-profile HV metal-gear (`40 × 20 × 26.5 mm`, `AGFRC B44BLS` / `Savöx SC-1251MG` class), piggybacked on under-servo gussets
- **Nozzle Insert:** Custom single-throat graphite De Laval (`Ø50.4 mm` OD, `d_t = 7.00 mm`, `d_e = 19.50 mm` — replaces stock Medusa multi-throat insert; verify in [openMotor](https://github.com/reilleya/openMotor) before machining)
- **Pyro & Power:** `2×` `IRLZ44N` logic-level MOSFETs + `10 kΩ` pull-downs, `2S` LiPo, dedicated high-current HV servo bus

---

## Certified Motor Data & Thrust Curves

Data sourced from official AeroTech TRA/NAR spec sheets and ThrustCurve.org.

### Launch Motor — AeroTech M1315W-PS (RMS-75/6400)
| Spec | Value |
| :--- | :--- |
| Total Impulse | `6,714 N·s` |
| Burn Time | `5.40 s` |
| Peak Thrust | `2,002 N` (`450 lb`) |
| Loaded / Propellant Mass | `5.675 kg` / `3.351 kg` (`2.324 kg` empty case ejected) |

| Time (s) | Thrust (N) | Time (s) | Thrust (N) | Time (s) | Thrust (N) |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0.00 | 0.0 | 0.70 | 380 lbf (1690) | 3.50 | 286 lbf (1272) |
| 0.08 | 260 lbf (1157) | 1.00 | 375 lbf (1668) | 3.85 | 250 lbf (1112) |
| 0.15 | 415 lbf (1846) | 1.50 | 355 lbf (1579) | 4.10 | 185 lbf (823) |
| 0.18 | 450 lbf (2002) | 2.00 | 338 lbf (1504) | 4.40 | 108 lbf (480) |
| 0.28 | 405 lbf (1801) | 2.50 | 326 lbf (1450) | 4.75 | 55 lbf (245) |
| 0.40 | 385 lbf (1713) | 3.00 | 308 lbf (1370) | 5.10 / 5.40 | 18 lbf (80) / 0.0 |

*(Curves in `sim/vtol_6dof.py` are normalized directly to `6,714 N·s`.)*

### Landing Motor — AeroTech J275W (RMS-54/852)
Curve-matched to the `~10.5 kg` landing mass so the natural regressive tail crosses hover weight (`~105 N`) right around `3.13 s`.

| Spec | Value |
| :--- | :--- |
| Total Impulse | `774 N·s` |
| Burn Time | `3.90 s` |
| Peak Thrust | `336.4 N` (raw RASP curve) |
| Loaded / Propellant Mass | `0.864 kg` / `0.472 kg` (`0.392 kg` empty case) |

| Time (s) | Thrust (N) | Time (s) | Thrust (N) | Time (s) | Thrust (N) |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0.000 | 0.0 | 1.298 | 329.5 | 2.674 | 167.9 |
| 0.075 | 239.7 | 1.451 | 325.3 | 2.827 | 153.0 |
| 0.227 | 289.1 | 1.604 | 310.0 | 2.980 | 138.1 |
| 0.380 | 299.8 | 1.756 | 292.9 | 3.133 | 105.6 |
| 0.533 | 312.7 | 1.909 | 275.7 | 3.285 | 67.4 |
| 0.686 | 323.9 | 2.063 | 257.3 | 3.439 | 29.2 |
| 0.840 | 332.2 | 2.216 | 234.9 | 3.592 | 14.6 |
| 0.992 | 336.4 | 2.369 | 213.1 | 3.745 | 6.7 |
| 1.145 | 335.1 | 2.521 | 182.5 | 3.898 | 0.0 |

*(An alternate `AEROTECH_K185W` — `1,500 N·s`, `8.0 s`, `1.418 kg` loaded — is kept in `sim/vtol_6dof.py` for comparison.)*

---

## Baseline Simulation Results

Hidden wind field: `(2.2, -1.4) m/s` surface → `(5.5, -2.8) m/s` aloft at `2 km`, `±1.2 m/s` gusts (never passed to the flight controller).

| Metric | Result |
| :--- | :---: |
| Apogee / Max Mach | `2,577.0 m` / `0.85` |
| Staging → Natural 180° Flip | `21.07 s` → `22.34 s` (`1.27 s`) |
| `J275W` Ignition Altitude | `55.91 m` (`80.62 s`) |
| Landing Burn Used / Margin | `3.13 s` / `0.77 s` (`9.7 g` left, `97.9%` burned) |
| Avg Hoverslam Throttle (Open %) | `90.5%` |
| Micro-Hover (Laser Sensor) | `6.99 cm` (`0.163 s`) → clamped shut |
| Touchdown Speed (Vert / Horiz) | `-0.620 m/s` / `0.301 m/s` |
| Touchdown Tilt / Pad Error | `0.49°` / `2.52 m` (`[1.28, -2.17] m`) |
| Initial Pad Z / Min Footpad Z | `0.0000 m` / `-0.0047 m` (`4.7 mm` spring flex) |
| Real-Time Flight Duration | `85.50 s` (`2,053 frames` @ `24 fps`) |

---

## How to Run

### 1. 6-DOF Flight Simulation (Python 3, stdlib only)
Edit `config/mission.json` to change masses, motors, wind, or landing parameters:
```bash
py sim/vtol_6dof.py
```
Outputs `data/latest_flight.json` and `data/latest_flight_log.csv`.

### 2. Offline 3D Flight Replay
```bash
py sim/build_viewer.py
```
Open `media/flight_viewer_3d.html` in any browser.

### 3. Parametric TVC CAD (`Build123d`) & Joystick Sim
Requires Python with `build123d` and `numpy`:
```bash
py sim/build_tvc_v4_2_cad.py
py sim/build_tvc_v4_2_joystick_sim.py
```
Outputs all `v4.2` STEP/STL files in `cad/tvc_v4_2/` and `media/tvc_v4_2_joystick_sim.html`.

### 4. Real-Time Blender Animation (Optional)
Requires Blender 4.x/5.x:
```bash
blender -b cad/mother_rocket_vtol.blend -P sim/blender_animate.py
```
Outputs `cad/mother_rocket_simunimation.blend` and `media/vtol_simunimation.mp4`.

### 5. ESP32 Firmware (Starter 4-Vane)
Open `firmware/esp32_flight_computer.ino` in the Arduino IDE, install `ESP32Servo`, `Adafruit MPU6050`, `Adafruit BMP280`, and `Adafruit Unified Sensor`, select your ESP32 board, and upload. Always bench-test with no motors or igniters connected.
