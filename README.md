# Solid Motor VTOL Rocket

Opposed-motor solid-propellant VTVL rocket simulation, 3D CAD assets, Blender 1:1 real-time animation, and starter ESP32 flight computer firmware.

![Rocket Preview](media/rocket_preview.png)

## Architecture

The vehicle keeps the entire aluminum + carbon hull reusable in one piece by opposing the two solid motors inside a `190 mm` OD × `2.85 m` airframe:

1. **Ascent (`M1`):** `AeroTech M1315W-PS` at the aft end pushes the rocket passively on 4 fixed fins to ~`2.58 km` (`Mach 0.85`). No ascent TVC gimbal is needed at high liftoff TWR.
2. **Apogee Staging & Flip:** The tangent-ogive payload fairing ejects forward and the spent `M1` casing ejects aft, shifting the CG toward the `M2` end. The 4 fins naturally weathervane upward, flipping the vehicle `180°` in `~1.27 s` so `M2` points straight down.
3. **Fin-Guided Descent:** Trailing-edge fin flaps (`±18°`) steer reactively toward the pad `(0, 0)` with zero knowledge of world wind.
4. **Curve-Matched Hoverslam & Micro-Hover (`M2`):** `AeroTech J275W` fires right around `55.9 m` AGL. Four orthogonal ceramic/graphite paddles downstream of the nozzle act as a unified TVC + `10 Hz` PWM thrust trimmer (`90.5%` open during braking). Below `1.2 m`, a bottom laser/ultrasonic ToF sensor guides a brief micro-hover before clamping all 4 paddles shut (`72°`) to settle gently onto the 4 hinged carbon legs.

| Staging & Flip | Micro-Hover (Laser Guided) | Landed on Pad |
| :---: | :---: | :---: |
| ![Apogee Flip](media/kf_2_apogee_flip.png) | ![Micro-Hover](media/kf_4_micro_hover.png) | ![Landed](media/kf_5_landed.png) |

## Repository Layout

```text
├── cad/
│   ├── mother_rocket_vtol.blend   # Base 3D CAD scene
│   ├── mother_rocket_vtol.glb     # Interactive 3D preview model
│   └── mother_rocket_vtol.stl     # Printable / importable mesh
├── config/
│   └── mission.json               # Editable rocket, motor, wind & landing inputs
├── data/
│   └── latest_flight_log.csv      # 24 Hz telemetry CSV from baseline run
├── firmware/
│   └── esp32_flight_computer.ino  # Starter ESP32 Arduino sketch (4-vane mixer)
├── media/
│   ├── flight_viewer_3d.html      # Offline interactive 3D replay with slider
│   ├── vtol_simunimation.mp4      # 1:1 real-time 24 fps Blender EEVEE video
│   └── *.png                      # Verified keyframe stills
└── sim/
    ├── vtol_6dof.py               # 6-DOF quaternion physics + 4-leg pad contact
    ├── build_viewer.py            # Generates media/flight_viewer_3d.html
    └── blender_animate.py         # Keyframes Blender scene from latest_flight.json
```

## Assumed Hardware & Bill of Materials

### Structure (Mother Rocket)
- **Outer Hull:** `190 mm` OD, `2.05 m` length, `1.0–1.2 mm` 6061-T6 aluminum sheet (`~3.4 kg`)
- **Internal Frame:** `6×` carbon bulkheads + `6×` longitudinal carbon rods (`~1.8 kg`)
- **Fins:** `4×` swept composite fins (`498 mm` tip-to-tip span) + `4×` trailing-edge steering flaps (`±18°`, `~1.6 kg`)
- **Landing Legs:** `4×` `0.52 m` hinged carbon rods + footpads, stowed at `-5°` inside the fairing and deployed smoothly to `+42°`
- **Reusable Dry Mass (no motors/fairing):** **`9.80 kg`**
- **Ejectable Fairing:** `0.80 m` tangent-ogive nose fairing (**`1.20 kg`**)

### Avionics & Actuators (Included in Dry Mass)
- **MCU:** `ESP32 DevKit` (or `Teensy 4.1` upgrade)
- **Sensors:** `MPU-6050` (starter) / `ICM-42688-P` (flight IMU), `BMP280` / `BMP390` barometer, bottom `VL53L1X` / LiDAR ToF rangefinder (`0.01–45 m`)
- **Exhaust Paddles:** `4×` orthogonal isostatic-graphite or alumina ceramic paddles downstream of `M2` exit (`0–60°` PWM/TVC, `60–72°` radial clamp-shut diverter)
- **Servos:** `4×` high-torque digital metal-gear servos (`~650°/s` slew) + `4×` micro servos for fin flaps
- **Pyro & Power:** `2×` `IRLZ44N` logic-level MOSFETs + `10 kΩ` pull-downs, `2S` LiPo, dedicated `5V 3A` UBEC (separate servo rail)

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

## How to Run

### 1. Run the 6-DOF Simulation (Python 3, zero external deps)
Edit `config/mission.json` to change masses, motors, wind, or landing parameters, then run from the repo root:
```bash
py sim/vtol_6dof.py
```
Outputs `data/latest_flight.json` and `data/latest_flight_log.csv`.

### 2. Rebuild the Interactive 3D HTML Replay
```bash
py sim/build_viewer.py
```
Open `media/flight_viewer_3d.html` in any browser (offline, includes timeline slider, camera follow/pad toggle, and jump buttons).

### 3. Render the 1:1 Real-Time Blender Animation (Optional)
Requires Blender 4.x/5.x:
```bash
blender -b cad/mother_rocket_vtol.blend -P sim/blender_animate.py
```
Outputs `cad/mother_rocket_simunimation.blend` and `media/vtol_simunimation.mp4`.

### 4. ESP32 Firmware
Open `firmware/esp32_flight_computer.ino` in the Arduino IDE, install `ESP32Servo`, `Adafruit MPU6050`, `Adafruit BMP280`, and `Adafruit Unified Sensor`, select your ESP32 board, and upload. Always bench-test with no motors or igniters connected.
