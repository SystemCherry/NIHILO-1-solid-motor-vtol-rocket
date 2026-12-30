# Project Handoff Notes

**Last updated:** 2026-12-31 02:05 IST  
**Repo:** `https://github.com/SystemCherry/solid-motor-vtol-rocket` (`main`)  
**Current latest full vehicle & simulation:** **`NIHILO-1`** (`cad/nihilo_1/`, `sim/nihilo_1_sim.py`, `media/nihilo_1_flight_viewer_3d.html`, `media/nihilo_1_telemetry.png`, `media/nihilo_1_simunimation_3rd_person.mp4`, `media/nihilo_1_simunimation_tvc_bay.mp4`, `firmware/nihilo_1_flight_computer.ino`) — full `Ø190 mm × 2,850 mm` mother rocket integrating **`VESPER TVC v6.2`** (`cad/vesper_tvc_v6_2/`, rigidly bolted fixed HV servos + `M5` high-misalignment steel rod-end Heim-joint turnbuckle pushrods + lowered `Z = -162 mm` double-shear gimbal collar + simultaneous 2-jaw blunt ceramic throttle), upsized **`AeroTech N2000W`** supersonic launch booster (`13,263 N·s`, `3,618 m` AGL, `878 m` downrange apogee, `Mach 1.05`), 4 articulated glide wings + flaps (`±35°`), certified **`AeroTech K185W`** (`Ø54 × 437 mm`, `1,358 N·s`, `7.71 s`) landing motor, and `58°` deployed carbon legs. Verified **0 colliding pairs (`0.00 mm³`)** on `vesper_tvc_v6_2_{neutral,pitch8_open,diag8_shutoff}.step` (`44/44` solids) and `nihilo_1_landing_config.step` (`61/61` solids). Upgraded 6-DOF physics with realistic **2nd-order loaded servo actuators** (`110°/s` gimbal, `2,200°/s²` accel, `8 ms` PWM delay, `420°/s` throttle jaw, onboard IMU LPF — cutting servo reversals from `38 → 17`), achieving **Baseline PASS (`3.76 m` pad error, `0.00°` tilt, `-1.14 m/s`, `19.39%` bleed)** and **9/10 upright (`7/10` inside `≤ 4.0 m` bullseye)** across 10 isolated Monte Carlo seeds. Firmware upgraded with exact closed-form `VESPER TVC v6.2` fixed-servo Heim IK, 100 Hz ENU Navigation Suite, 10-mode phase FSM, and 50 Hz dual-media (SD + LittleFS) black-box flight logger.  
**Current latest TVC sub-assembly CAD:** **`VESPER TVC v6.2`** (`cad/vesper_tvc_v6_2/`, replacing `vesper_tvc_v6_0` & `vesper_tvc_v6_1`).

If you are picking this project up in a fresh chat or compact session, read this file first, then open `cad/nihilo_1/nihilo_1_landing_config.step`, `sim/nihilo_1_sim.py`, or `media/nihilo_1_flight_viewer_3d.html`. Everything older is kept in separate versioned folders on purpose so we can compare or roll back.

---

## 1. What this project is

A college-team hobbyist VTVL (vertical takeoff, vertical landing) rocket built around **solid rocket motors**. The airframe is a `190.0 mm` OD (`186.0 mm` ID) aluminum sheet hull reinforced with carbon rods and bulkheads. The goal is to launch, eject the spent ascent motor and nose fairing at apogee, flip around naturally, guide back down on fins, light a second solid motor facing down, and land softly at the pad using ceramic/graphite exhaust paddles for both thrust vector control (TVC) and pulse-width/diverter thrust trimming.

Key ground rules from the project owner:
- Keep dead weight and cost down ("what helps go up, helps come down").
- **Zero staged wind cheating.** The controller may know nominal rocket specs and target coordinates, but it cannot read the simulated wind field. All steering during ascent and descent is purely reactive.
- Leave old versions untouched when iterating. Always make a new version folder (`cad/tvc_vX/`, `sim/build_tvc_vX_cad.py`).
- Keep interactive HTML simulators 100% offline with zero external CDN links.
- Do not fabricate physics or clearance numbers; verify CAD changes with OpenCASCADE (`gemcad_check_step`) and inspect renders before saying something fits.

---

## 2. How and why the architecture works

### Opposed solid motors (one-piece reusable hull)
Instead of splitting the rocket body in half to expose a stacked landing motor nozzle, the two motors face **opposite directions** inside the same hull:
- **Ascent motor (`M1`):** `AeroTech M1315W-PS` (`RMS-75/6400`, `6,714 N·s`, `5.40 s`, `2,002 N` peak, `5.675 kg` loaded / `3.351 kg` propellant). Passive ascent on 4 fixed fins (`~2,577 m` apogee, `Mach 0.85`). No ascent gimbal is needed at high liftoff TWR.
- **Staging & flip (`21.07 s`):** The `1.20 kg` tangent-ogive nose fairing ejects forward to uncover the `M2` exit path, and the spent `M1` casing (`2.324 kg`) drops aft. That shifts the CG forward toward the `M2` end so the 4 fins weathervane upward and flip the airframe `180°` in `1.27 s`.
- **Fin-guided descent:** Four trailing-edge fin flaps (`±18°`) steer toward `(0, 0)` while falling fin-first.
- **Landing motor (`M2`):** `AeroTech J275W` (`RMS-54/852`, `774 N·s`, `3.90 s`, `336.4 N` peak, `0.864 kg` loaded / `0.472 kg` propellant).

### Why `J275W` replaced `K185W`
An earlier draft considered the `K185W` (`1,500 N·s`, `8.0 s`), which had way too much impulse for our `~10.5 kg` landing mass. With `K185W`, you would either push back upward or spend half the burn throttling exhaust sideways, wasting propellant. Switching to `J275W` matches the natural regressive tail curve to hover weight (`~105 N`) at `3.13 s` into the `3.90 s` burn:
- Average hoverslam throttle is **`90.5%` open** (the paddles mostly steer and trim small excesses, not fight a wildly oversized motor).
- Unused margin at touchdown is `0.77 s` (`9.7 g` propellant left, `97.9%` burned).
- Below `1.2 m`, a bottom ToF/laser sensor commands a brief micro-hover (`6.99 cm`, `0.163 s`), then clamps all 4 cardinal paddles shut to drop onto the 4 hinged carbon legs at `-0.62 m/s`.

### Why we swapped the nozzle and ditched a flat 45° cone
- Stock `AeroTech J275W` reloads ship with a multi-throat **Medusa** nozzle (center port + 2 outer `0.161"` ports). That sends exhaust unevenly into clamshell paddles. We modeled a custom **single-throat graphite De Laval insert** (`Ø50.4 mm` OD, `d_t = 7.00 mm`, `d_e = 19.50 mm`, `15°` diverging half-angle, `L_div = 23.33 mm`). Before machining one, check the exact grain stack in **[openMotor](https://github.com/reilleya/openMotor)** to verify chamber pressure stays safe.
- A flat `45°` deflector cone cannot shut thrust off because `cos(45°) = 70.7%` of the axial momentum still pushes up. Turning the exhaust to **`92°` radially outward** drops net axial thrust to `0%` (slightly negative). The closed dome keeps a wide radial spill curtain (`15.0× A_t`) so the motor cannot choke and over-pressurize.

### Lessons from the MIT jet-vane paper and BPS.space
From *Biberstein, Tal & Karaman (MIT)* (jet-vane solid rocket TVC) and BPS.space's rear-linkage paddle test:
- Keep the nozzle exit surroundings open (shrouding drops side force sharply).
- No fasteners or screws inside the plume (erosion wrecked a vane set-screw in the MIT test).
- Keep pushrods and servo horns in the thermal shadow behind the paddle body.
- Size servos with big margin so high-AoA aerodynamic load doesn't stall them (`DS3235 PRO` HV, `4.02 N·m` @ `7.4 V`, `4.41 N·m` @ `8.4 V`).

---

## 3. Chronological history of what changed and why

### `2026-12-29 02:24 – 16:13` — Base rocket, 6-DOF sim, animation, starter firmware
- Imported the base rocket model (`cad/mother_rocket_vtol.*`, `media/rocket_preview.png`).
- Built `sim/vtol_6dof.py` (quaternion 6-DOF physics, hidden wind, 4-leg pad contact, no pad clipping/teleporting, curve-matched `J275W` hoverslam + laser micro-hover).
- Generated offline 3D flight replay (`media/flight_viewer_3d.html`), 1:1 real-time 24 fps Blender EEVEE video (`media/vtol_simunimation.mp4`, `85.50 s`), keyframe PNGs (`media/kf_*.png`), and starter ESP32 sketch (`firmware/esp32_flight_computer.ino`).

### `2026-12-29 17:05 – 17:07` — TVC `v1` (Gas dynamics + Blender concept)
- Ran `sim/tvc_paddle_physics.py` → `data/tvc_paddle_analysis.json` and documented COTS hardware in `docs/TVC_SYSTEM_DESIGN.md`.
- Built first 4-paddle layout in Blender (`cad/tvc_assembly/`, `media/tvc_1..3_*.png`).
- **Why we moved on:** Servos stood vertically (bad leverage and tight space inside the hull), and the low-poly linkages clipped during motion.

### `2026-12-29 19:02` — TVC `v2` (Build123d 1-of-4 proof)
- Switched from Blender meshes to parametric OpenCASCADE (`Build123d`) so interference can be checked mathematically.
- Mounted servos **flat and tangentially** against the motor casing (lower bending load, more glue/clamp area, less radial space).
- Used a 1-DOF slotted pin joint on the paddle back (simple, protected) and a 2-DOF ball-link end on the servo horn.
- Proved 1-of-4 geometry with zero clipping (`cad/tvc_v2/`).

### `2026-12-29 19:09` — TVC `v3` (Full 4-paddle assembly in hull)
- Shortened and tapered the paddles (the `v2` prototype looked too long and boxy with a sharp 90° linkage neck).
- Added 45° mitered side flanks so closed paddles meet cleanly without leaving a center leak gap.
- Multiplied to all 4 sides with color-coded STEP/STL parts inside a `190 mm` hull cutaway (`cad/tvc_v3_full/`).

### `2026-12-30 06:11` — TVC `v3.2` (Stronger hinge forks, thinner paddles)
- The `v3` anchor ears looked too thin for 3D-printed metal/polymer prototypes, and the closed paddles looked too thick (like a plug rather than a diverter).
- Raised the hinge (`Z = +11.0 mm`), widened and gusseted the fork ears to `6.0 mm`, and thinned the paddles for better radial exhaust escape (`cad/tvc_v3_2/`).
- Verified `0` collisions on `open_0deg`, `closed_58deg`, and `single_paddle_v3_2`.

### `2026-12-30 06:37 – 06:39` — TVC `v3.3` (Flipped concave dome, `-20°` active wide-open TVC, first joystick sim)
- **What still bugged us in `v3.2`:** The paddle curved outward instead of inward, and the high anchor exposed the steel linkages to hot exhaust. Also, when steering left at partial throttle, the left paddle needs to pull **back/open** so it doesn't block the deflected plume.
- Flipped the paddle profile inside-out into a concave-upward dome (`Z_ceiling = +17.0 mm`, `Z_apex = +16.0 mm`) and lowered the straight-up anchor to `(25.5, +3.5 mm)`.
- Extended the rear linkage arm outward with a lower back angle and deeper slot (`14.0 × 4.8 × 10.6 mm`, `ROD_T_LEN = 53.9 mm`), giving a full **`-20°` wide-open to `+58°` closed** sweep.
- Verified `0.00 mm³` interference on `-20°`, `0°`, `+58°`, and standalone paddle (`cad/tvc_v3_3/`).
- Built the first offline WebGL interactive joystick simulator (`media/tvc_v3_3_joystick_sim.html`).

### `2026-12-30 07:02 – 07:16` — TVC `v4` (8-paddle hybrid with diagonal sunflower corners)
- Added **4 TVC-only diagonal corner paddles** (`45°, 135°, 225°, 315°`) shaped like a "90°-pinched cylinder": narrow tangentially / deep radially at the hinge root (`7.2 × 5.8 mm`), round in the middle (`Ø8.4 mm`), and wide laterally / thin radially at the plume tip (`16.0 × 3.2 mm`).
- When idle or above `20%` throttle, a **throttle priority interlock** folds all 4 corners flat outward at **`-90°` ("sunflower")** so the cardinal throttle dome closes with zero collisions and full radial spill.
- On diagonal joystick commands at low throttle, the opposite corner paddle deploys (`-90° → +38°`) while its two flanking cardinal paddles pull open toward `-20°`.
- Piggybacked **4 outer low-profile HV servos** (`40 × 20 × 26.5 mm`, `AGFRC B44BLS` / `Savöx SC-1251MG` class) on radial gusset bridges passing underneath the inner servos (`Z = -92.0..-85.5 mm`). Max outer radius stays inside the `93.0 mm` hull ID.
- Fixed a tiny `19.7 mm³` → `5.1 mm³` → **`0.00 mm³`** pushrod-vs-hub overlap in the corner slot at `+38°` by adding a lower central clearance cut (`Z = -5.0..+5.4`, leaving twin outer cheeks solid). Verified `0` colliding pairs across all `1,830` pairs in both `diag_tvc` and `shutoff_sunflower`.

### `2026-12-30 07:33 – 07:38` — TVC `v4.2` (Shielded 1-post cardinal anchors + lowered diagonal forks)
- **What we spotted in the `v4` sim screenshot:** At `0%` throttle, the twin anchor posts for both cardinal and diagonal paddles sat right in front of the exhaust stream.
- **Cardinal fix (`0°, 90°, 180°, 270°`):** Inverted the anchor to a **single `5.4 mm` central post** (`r = 3.8 mm` pivot head at `25.5, +3.5 mm`) hidden inside a blind central pocket in the paddle (`6.4 mm` wide, solid `4.4 mm` side cheeks, unslotted solid front/top ceramic wall). Flush hinge pin shortened from `27.0 mm` → **`16.4 mm`**.
- **Diagonal fix (`45°, 135°, 225°, 315°`):** Thin corner paddles cannot fit a 1-post pocket, so we kept the 2-post clevis forks and **lowered the pivot from `(31.0, +3.5 mm)` → `(34.5, -4.5 mm)`**. The tops of all diagonal fork ears now end at **`Z = -0.5 mm`** — strictly below the `Z = 0.0` nozzle exit plane.
- Extended the diagonal pinched-cylinder blade taller (`Z_local = 4.0 → 33.5 mm`) so it hits the same `+38°` plume angle of attack while still folding flat (`-90°`) below `Z = 0.0`.
- Matched pushrod length automatically: **`ROD_C_LEN = 62.4 mm`** (`horn_deg = -10.19° → +84.53°`, `cos_val = -0.678 → +0.781`).
- **Verification:**
  - `m2_tvc_v4_2_diag_tvc.step`: `61/61` valid watertight solids, `0` colliding pairs (`0.00 mm³`) across all `1,830` pairs.
  - `m2_tvc_v4_2_shutoff_sunflower.step`: `61/61` valid watertight solids, `0` colliding pairs (`0.00 mm³`) across all `1,830` pairs.
  - `paddle_throttle_v4_2.step`: passed (`4,818.27 mm³`, `0` findings).
  - `corner_pinched_paddle_v4_2.step`: passed (`1,848.49 mm³`, `0` findings).
  - `media/tvc_v4_2_joystick_sim.html`: `2,002.5 KB`, offline (`external_urls: false`), `node --check`: `JS_SYNTAX_OK`.
  - Visual XZ cross-section check confirmed solid ceramic walls shielding the cardinal 1-post anchors and lowered diagonal fork ears below `Z = 0.0`.

### `2026-12-30 21:11 – 21:25` — TVC `v5` Beta (6-Paddle Prototyping Architecture, Option B Interlock)
- **Prototyping simplification (8 servos → 6 servos, 61 solids → 49 solids):** Removed the `90°` and `270°` cardinal paddles, servos, rods, and anchor posts to cut dead weight/clutter and open up massive `±Y` exhaust spill and assembly bays.
- **2× Opposed Blunt Throttle-Only Clamshell Jaws (`0°, 180°`):** Replaced the pointy 45° miter tip with a **thick blunt flat butt-joint nose** (`X = ±0.25 mm`, `0.5 mm` thermal expansion gap, `4.6 mm` stagnation wall to resist Al₂O₃ particle erosion), **`24.8 mm` wide** (`+27%` wider than `Ø19.5 mm` nozzle exit) with an internal concave radial turning bucket (`Z_ceiling = +18.2 mm`, `94°` discharge lip) venting freely out the open `±Y` bays (`A_spill > 18× A_t` → zero backpressure choking / Krushnic instability). Keeps the `v4.2` shielded 1-post pocket (`ROD_T_LEN = 53.9 mm`, `-20°` wide-open TVC park → `+58°` shutoff).
- **4× Wider Supersonic TVC-Only Diagonal Paddles (`45°, 135°, 225°, 315°`):** Lofted 4-arc analytic cambered-scoop cross-sections (concave plume-facing scoop to suppress 3D tip loss, blunted anti-erosion side edges, thickened rear spine in thermal shadow) flared to **`22.5 mm` peak width** (`+41%` wider than `v4.2`, wider than the `Ø19.5 mm` nozzle exit!). Strictly stays inside each 90° quadrant so **two adjacent diagonal paddles can both deploy to `+38°` simultaneously** (paired V-scoop for cardinal `±X/±Y` steering) with zero interference. Option B throttle interlock folds all 4 flat to `-90°` below `Z = 0` before the blunt jaws close.
- **Prototyping-ready 2-piece bolted split clamps:** Both `hinge_crown_half_v5` and `servo_saddle_half_v5` split cleanly along `X = 0` (`0.5 mm` clamping kerf) with identical left/right halves and `Ø3.4 mm` M3 clamping bolt ears in the empty `90° / 270°` bays.
- **Verification (`gemcad_check_step` + Blender Cycles renders):**
  - `m2_tvc_v5_shutoff.step`: `49/49` valid watertight solids, `0` colliding pairs (`0.00 mm³`) across all `1,176` pairs.
  - `m2_tvc_v5_diag_tvc.step`: `49/49` valid watertight solids, `0` colliding pairs (`0.00 mm³`) across all `1,176` pairs.
  - `m2_tvc_v5_cardinal_tvc.step` (dual-adjacent `+38°`): `49/49` valid watertight solids, `0` colliding pairs (`0.00 mm³`) across all `1,176` pairs.
  - Standalone prototyping parts passed (`0` findings): `paddle_throttle_blunt_v5.step` (`6,066.22 mm³`), `paddle_tvc_wide_v5.step` (`1,873.41 mm³`), `hinge_crown_half_v5.step` (`6,662.71 mm³`), `servo_saddle_half_v5.step` (`62,044.66 mm³`).
  - `media/tvc_v5_joystick_sim.html`: `2,819.2 KB`, 100% offline (`external_urls: false`), `node --check`: `JS_SYNTAX_OK`.

### `2026-12-30 23:00 – 23:55` — **`NIHILO-1`** (Full Mother Rocket Integration + Isolated 6-DOF Bleed-Aware PID/LQR Simulation)
- **Mother Rocket CAD Integration (`sim/build_nihilo_1_cad.py` → `cad/nihilo_1/`):**
  - Mounted the exact 47-part `v6.1` 800 N swivel-turret Cardan gimbal bay inside the `Ø190 mm × 2,050 mm` aluminum core hull (flipped `+Z` upward, Cardan pivot `Z = 1,787.0 mm`, nozzle exit dead flush at `Z = 2,050.0 mm`, cutaway viewing window `-18°..+118°` exposing the full TVC bay).
  - Upsized the aft launch booster to **`AeroTech N2000W`** (`Ø98 × 1,046 mm`, `13,263 N·s`, `7.68 s`, `2,834 N` peak, `12.283 kg` loaded) with 4 composite glide wings (`S_pair = 0.115 m²`) + full-span articulated trailing-edge aero flaps (`±35°`, `S_flap_pair = 0.022 m²`), 4 carbon bulkhead rings, mid avionics core, 4 hinged carbon landing legs (`LEG_Z_HINGE = 2,060 mm`, `LEG_R_HINGE = 80 mm`, `L = 480 mm`, `-5.5°` stowed / `58.0°` deployed), and an `800 mm` cutaway tangent-ogive nose fairing (`2,850 mm` launch stack).
  - **Zero collisions verified (`gemcad_check_step`, full non-partial OpenCASCADE audit):**
    - `cad/nihilo_1/nihilo_1_launch_stack.step`: `68/68` valid watertight solids, **`0 / 2,278` colliding pairs (`0.00 mm³`)**.
    - `cad/nihilo_1/nihilo_1_landing_config.step` (`58°` leg stance, `8°` diag gimbal + shutoff, deflected flaps): `65/65` valid watertight solids, **`0 / 2,080` colliding pairs (`0.00 mm³`)**.
  - Cycles studio renders: `media/nihilo_1_launch_render.png`, `media/nihilo_1_landing_render.png`.
- **Landing Motor Sizing Upgrade (`J275W` → certified `AeroTech K185W`):**
  - Impulse-budget testing on the `11.2 kg` `NIHILO-1` landing mass revealed `J275W` (`843 N·s`) only had `~0.14 s` of hover margin above `1 g` after braking from `-38 m/s`. Upgrading `M2` to the certified ThrustCurve.org **`AeroTech K185W`** (`Ø54 × 437 mm` — identical `54 mm` diameter fitting directly in the `v6.1` gimbal bay, `1,358 N·s`, `7.71 s` burn, `339.7 N` peak) provides `~2.0 s` of active hover/pad-centering margin while keeping worst-case `20%` closed-paddle supersonic bleed (`20–68 N`) strictly below the `~110 N` landing weight.
- **Strictly Isolated 6-DOF Physics + Bleed-Aware PID/LQR Protocol (`sim/nihilo_1_sim.py`, `config/nihilo_1_mission.json`):**
  - **Atmosphere & Hidden World:** RocketPy USSA76 standard atmosphere + altitude-sheared consistent wind (`4.2/-2.6 m/s` surface → `10.5/-5.8 m/s` aloft) + meteorological surface boundary layer (`z < 15 m`) + continuous Ornstein-Uhlenbeck gusts (`16.4–21.8 m/s` peak) + **randomized `18%–20%` supersonic closed-paddle bleed thrust** (drawn uniformly per flight with continuous `±0.8%` jitter even at `0%` throttle).
  - **Zero Leakage:** `NihiloFlightComputer` (`100 Hz`) observes ONLY noisy `OnboardSensorsPacket` (IMU, RTK-GPS, Baro, `45 m` LiDAR, leg touch switches).
  - **Aero Glide & RHP-Zero-Safe LQR Landing:** Full `±35°` wing-flap glide recovers `~700–1,160 m` horizontally back to `(0, 0)`. Powered hoverslam pairs cooperative minimum-phase wing flaps (`h > 1.5 m`) with analytical continuous-time LQR gains (`K_v/K_θ = 0.135 rad/(m/s)`, overdamped inner loop `K_p = 240, K_d = 86`, `ζ = 1.28`) respecting the bottom-gimbaled rocket's `+3.6 rad/s` right-half-plane zero, plus a `0.80 g` in-flight TVC authority floor, smooth `t = 2.45 → 3.20 s` position taper, and `BLEED_SHUTOFF_SETTLE` (clamps blunt jaws shut at `h = 0.12 m` and rides the `~20 N` randomized bleed onto all 4 legs).
  - **Verified Results (`data/nihilo_1_flight.json`, `data/nihilo_1_monte_carlo.json`):**
    - **Baseline (Seed 42):** `3,611.7 m` AGL apogee (`898.1 m` downrange, `Mach 1.05`), **`2.20 m`** pad error, **`-1.249 m/s`** vertical, **`0.34 m/s`** horizontal, **`0.00°`** tilt, **`19.22%` (`20.5 N`)** shutoff bleed, `20.5 m/s` peak wind, `-0.0145 m` leg compression (`PASS`).
    - **10-Seed Monte Carlo (`seeds 42..51`):** **`10/10` (`100%`) safe upright landings (`0.00°–0.01°` tilt, `-1.25 to -1.70 m/s` vertical, `0.26–0.84 m/s` horizontal)**; **`8/10` (`80%`) inside `<= 4.0 m` bullseye** (`0.81–3.55 m`, median `1.80 m`), `9/10` inside `5.9 m`, `10/10` inside `12.1 m`.
- **Deliverables:** `media/nihilo_1_telemetry.png`, offline 3D flight viewer `media/nihilo_1_flight_viewer_3d.html` (`533 KB`, `0` external URLs, `JS_SYNTAX_OK`), and matching ESP32-S3 flight computer firmware `firmware/nihilo_1_flight_computer.ino` (`333 Hz` TVC/throttle PWM).

### `2026-12-30 21:59 – 22:15` — TVC `v6` ("Prodigal Son" — Full-Motor 2-DOF Cardan Gimbal + Simultaneous 2-Jaw Throttle)
- **Fundamental architecture pivot (6 servos → 4 identical servos, 38 watertight solids, zero TVC exhaust vanes):** Moved TVC completely out of the supersonic plume onto a **low-profile CNC 2-DOF Cardan universal joint** at the top of the full `243 mm` `AeroTech RMS-54/852` (`J275W`) motor, while the **2 blunt clamshell throttle jaws ride directly on the gimballing motor** — enabling **100% simultaneous TVC + Throttle with zero interlock, zero TVC drag loss (`99.0%` axial efficiency at `8°`), and zero TVC vane erosion**.
- **Low-profile 2-DOF Cardan U-joint (`Z = +14..-16 mm`, pivot at `(0,0,0)`):** 1-piece CNC stainless/Ti spider cross (`14 mm` cube + 4 integral `Ø5 mm` trunnions for `4× MR85ZZ` bearings) between twin bolted yokes — pure 2 DOF (locks roll spin!), `0.004 N·m` rolling friction at `336 N` thrust, `>20×` shear FoS, bolts directly to the `6 mm` thrust bulkhead above and the `RMS-54/852` forward closure (`5/16"-18`) below.
- **High-speed PWM TVC Actuation (`2× AGFRC A50BHL` low-profile brushless HV servos, `0°` & `90°`):** Mounted on an upper-mid actuator ring (`Z = -74..-81 mm`, `R_shaft = 66 mm, Z_shaft = -114 mm`), driving `24 mm` CNC horns and `39.0 mm` 3D spherical ball-link pushrods to a 2-piece bolted gimbal collar (`Z = -140 mm, R_lug = 34.0 mm`). Delivers a full **`±8.0°` 360° gimbal cone** (`38.3 N` avg / `14.7 N` hover side force, `417°/s²` angular accel) at **`~115–126°/s`** (`0.13 s` lock-to-lock, `333 Hz` digital PWM, `14–16×` torque FoS).
- **Simultaneous 2-Jaw Blunt Throttle (`2×` identical `AGFRC A50BHL` servos on lower motor casing):** Tucked cleanly within `R ≤ 59 mm` so even at full `8.0°` diagonal gimbal tilt + `100%` shutoff (`+58°`), everything clears the `186 mm` ID viewing-window hull (`Z = +28..-276 mm`).
- **Verification (`gemcad_check_step` + Blender Cycles renders):**
  - `m2_tvc_v6_neutral.step`: `38/38` valid watertight solids, `0` colliding pairs (`0.00 mm³`) across all `703` pairs.
  - `m2_tvc_v6_pitch8_open.step` (`+8.0°` pitch, `-20°` open): `38/38` valid watertight solids, `0` colliding pairs (`0.00 mm³`) across all `703` pairs.
  - `m2_tvc_v6_diag8_shutoff.step` (`+5.66°, +5.66°` = `8.0°` diagonal + `+58°` full shutoff): `38/38` valid watertight solids, `0` colliding pairs (`0.00 mm³`) across all `703` pairs.
  - `media/tvc_v6_joystick_sim.html`: `2,144.2 KB`, 100% offline (`external_urls: false`), `node --check`: `JS_SYNTAX_OK`.

### `2026-12-30 22:30 – 22:55` — TVC `v6.1` (LATEST — Free-Bearing Swivel Servo Platforms + Heavy 800 N 1-DOF Linkages + Lowered `-162 mm` Collar)
- **Zero fragile ball joints (`800 N` peak structural rating across the entire TVC load path):** Replaced the thin `v6` 2-DOF ball-link pushrods with **free-bearing swivel servo turrets** + **beefy 1-DOF flat link bars** + **all-steel double-shear 3-pin collar swivels**:
  - **Free-Bearing Swivel Servo Platforms:** Each `AGFRC A50BHL` TVC servo is bolted inside a CNC 7075-T6 turret cradle whose integral `Ø9.8 mm` spindle rotates freely inside a **`6000-2RS` (`10×26×8 mm`, `C₀ = 1,960 N`, `2.45×` static FoS @ `800 N`)** ball bearing seated in an `8.0 mm` CNC TVC bearing ring (`Z = -82..-90 mm`, bearing pivots at `(72.0, -12.0)` on `0°` and `90°`). As the motor pitches and yaws, each servo turret swivels freely (`ψ ∈ [-34.0°, +45.4°]`) so its horn and pushrod stay strictly coplanar (`1-DOF`).
  - **Heavy-Duty 1-DOF `800 N` Flat Link Bar + Double-Shear CNC Horn:** `9.5 × 5.2 mm` 7075-T6 flat bar (`L = 40.0 mm`, `A = 49.4 mm²`, **`31.1×` axial yield FoS**, **`61.5×` Euler buckling FoS** @ `800 N`) pinned in true double shear with **`M4` (`Ø4.0 mm`)** steel shoulder bolts (`5.3×` 316-SS / `18.8×` Grade 12.9 @ `800 N`) inside a CNC 7075-T6 double-shear clevis horn (`R = 20.0 mm`, outward elbow keeping rod angle `30.0°..84.3°` at every pose).
  - **Exact 3-Pin All-Steel Collar Swivel Joint (Zero Ball Joints, Zero Tilt Binding):** Continuous **`M5` (`Ø5.0 mm`)** vertical double-shear bolt through the collar's twin horizontal tabs (`8.3×` 316-SS / `29.4×` 12.9 @ `800 N`) → vertical-swivel trunnion block (`α`) with integral **`Ø5.8 mm` (`M6`-class)** hardened roll journal (`β ∈ [-8.0°, +8.0°]`, `9.2×` 12.9 @ `800 N`) → monolithic 1-piece CNC 1-DOF double-shear clevis fork (`M4` horizontal pin). Closed-form `Z-X-Y` kinematics aligns every bore to `1e-15` rad across the full `360° × ±8.0°` cone.
  - **Lowered TVC Gimbal Collar (`Z = -140 → -162 mm`, `+15.7%` lever arm):** Combined with the `20 mm` double-shear horn (`+25%` force), stall gimbal torque rises **`+45%`** over `v6` to **`20.66 N·m`/axis** (`127.5 N` continuous push/pull) while still slewing at **`~105°/s`** (`~76 ms` center-to-full-deflection).
- **Verification (`gemcad_check_step` + Blender Cycles renders):**
  - `m2_tvc_v6_1_neutral.step`: `48/48` valid watertight solids, `0` colliding pairs (`0.00 mm³`) across all `1,128` pairs (`partial_audit: false`).
  - `m2_tvc_v6_1_pitch8_open.step`: `48/48` valid watertight solids, `0` colliding pairs (`0.00 mm³`) across all `1,128` pairs (`partial_audit: false`).
  - `m2_tvc_v6_1_diag8_shutoff.step`: `48/48` valid watertight solids, `0` colliding pairs (`0.00 mm³`) across all `1,128` pairs (`partial_audit: false`).
  - Standalone prototyping CAD (`cad/tvc_v6_1/`): `tvc_bearing_ring_v6_1`, `tvc_swivel_turret_v6_1`, `horn_tvc_double_shear_v6_1`, `rod_tvc_800n_1dof_v6_1`, `collar_swivel_block_v6_1`, `collar_clevis_fork_v6_1`, `tvc_gimbal_collar_a_v6_1` (`.step` & `.stl`).
  - `media/tvc_v6_1_joystick_sim.html`: `2,233.6 KB`, 100% offline (`external_urls: false`), live turret swivel `ψ` + clevis roll `β` HUD & "Swivel Turret Close-Up" camera.

---

## 4. Key constants & gotchas for the next agent

### `v4.2` exact geometry (`sim/build_tvc_v4_2_cad.py`)
- **Airframe / motor:** `HULL_R_OUT = 95.0 mm`, `HULL_R_IN = 93.0 mm`, `CASING_R = 27.0 mm`, `CLOSURE_R = 28.6 mm`, `NOZZLE_OD_R = 25.2 mm`, `NOZZLE_THROAT_R = 3.5 mm`, `NOZZLE_EXIT_R = 9.75 mm`, `NOZZLE_DIV_L = 23.33 mm`.
- **Cardinal channels (`0°, 90°, 180°, 270°`):**
  - Pivot `(HINGE_T_X, HINGE_T_Z) = (25.5, 3.5)`, sweep `-20° .. +58°`
  - Pin offset in closed `+58°` frame: `(15.5, 6.5)`
  - `DS3235 PRO` servo (`40 × 20 × 38.5 mm`) shaft at `(40.0, -54.0)`, `HORN_T_R = 12.0 mm`, **`ROD_T_LEN = 53.9 mm`**
  - Single-post thickness `5.4 mm`, paddle pocket width `6.4 mm`, pin length `16.4 mm`, rod slot `4.8 mm` for `4.0 mm` rod
- **Diagonal corner channels (`45°, 135°, 225°, 315°`):**
  - Pivot `(HINGE_C_U, HINGE_C_Z) = (34.5, -4.5)`, fork top `Z = -0.5 mm`, sweep `-90° .. +38°`
  - Pin length from pivot `11.5 mm` at `61.0°` local
  - Low-profile HV servo (`40 × 20 × 26.5 mm`) shaft at `(72.5, -54.0)`, `HORN_C_R = 14.0 mm`, **`ROD_C_LEN = 62.4 mm`**
  - Twin-ear gap `7.2 mm`, hub width `6.4 mm`, blade tip `16.0 × 3.2 mm` at `Z_local = 33.5 mm`, rod slot `4.0 mm` for `3.2 mm` rod

### Rotation convention
`Build123d` `.rotate(Axis.Y, -deg)` matches `rot_y(x, z, deg)` in Python and WebGL column-major `m4Ry(-deg * PI / 180)`. Positive `deg` tilts a paddle **inward** toward the nozzle centerline; negative `deg` opens it **outward**.

### Tooling notes (Windows PowerShell 5.1)
- Do **not** run bare `python` in PowerShell (hits the Windows Store stub); use `py` for plain Python scripts (`sim/vtol_6dof.py`, `sim/build_viewer.py`).
- Run `Build123d` CAD and mesh-export scripts through GemCAD (`cadquery_or_build123d_execute` with `engine="build123d"`).
- Always run `gemcad_check_step` on generated `.step` assemblies. Note that `floating_parts` is an expected contextual warning because pins/linkages/paddles have real `0.1 mm` running clearance. Look at `colliding_pair_count == 0` and `interference_free == true`.
- Keep all HTML simulators completely offline (no external JS/CSS/font URLs).

### Suggested next steps
1. **Fluid / thermal check (CFD):** Run custom gas-velocity / density checks on `cad/tvc_v4_2/paddle_throttle_v4_2.step` and `cad/tvc_v4_2/corner_pinched_paddle_v4_2.step` to quantify real side-force vs angle and check back-side heating on the shielded cardinal pocket.
2. **Nozzle ballistics check:** Put exact `J275W` grain dimensions and `d_t = 7.00 mm` into `openMotor` before machining any graphite nozzle insert.
3. **Update ESP32 firmware:** Port the 8-channel `v4.2` mixer (with `-20°` leeward wide-open and `>20%` throttle sunflower fold interlock) into `firmware/esp32_flight_computer.ino`.
4. **Bench demo rig:** Print the `v4.2` crown/saddle/paddles in PETG-CF/nylon or machine aluminum/graphite for a cold servo-sweep demo with the team before ordering ceramic/graphite hardware.

---

## 5. Complete file index (sorted newest → oldest by worked-on order)

### `v6` ("Prodigal Son") — Full-Motor 2-DOF Cardan Gimbal + Simultaneous 2-Jaw Throttle (`2026-12-30 21:59 – 22:15`, **LATEST**)
- `media/tvc_v6_joystick_sim.html` (`2,144.2 KB`) — Offline WebGL full-motor 2-axis gimbal + simultaneous blunt throttle sim
- `sim/build_tvc_v6_joystick_sim.py` — Builds `tvc_v6_joystick_sim.html`
- `cad/tvc_v6/m2_tvc_v6_diag8_shutoff.step` / `.stl` — Full `8.0°` diagonal TVC + simultaneous `+58°` blunt shutoff (`38` solids, `0` collisions)
- `cad/tvc_v6/m2_tvc_v6_pitch8_open.step` / `.stl` — Full `+8.0°` pitch TVC + `-20°` open throttle (`38` solids, `0` collisions)
- `cad/tvc_v6/m2_tvc_v6_neutral.step` / `.stl` — Neutral open pose (`38` solids, `0` collisions)
- `cad/tvc_v6/m2_tvc_v6_shutoff.step` / `.stl` — Neutral full shutoff pose
- `cad/tvc_v6/cardan_upper_yoke_v6.step` / `.stl`, `cardan_spider_v6.step` / `.stl`, `cardan_lower_yoke_v6.step` / `.stl` — Low-profile CNC 2-DOF Cardan U-joint parts
- `cad/tvc_v6/tvc_actuator_ring_v6.step` / `.stl`, `tvc_gimbal_collar_a_v6.step` / `.stl`, `paddle_throttle_blunt_v6.step` / `.stl` — Standalone prototyping parts
- `sim/build_tvc_v6_cad.py` — Parametric `Build123d` generator for full-length `v6`
- `media/tvc_v6_pitch8_render.png`, `media/tvc_v6_diag8_shutoff_render.png`, `media/tvc_v6_section_render.png` — Studio hero & full-bay XZ cutaway renders

### `v5` Beta — 6-Paddle Prototyping Architecture (`2026-12-30 21:11 – 21:25`)
- `media/tvc_v5_joystick_sim.html` (`2026-12-30 21:23`, `2,819.2 KB`) — Offline WebGL 6-paddle Option B joystick sim for `v5`
- `sim/build_tvc_v5_joystick_sim.py` (`2026-12-30 21:23`) — Builds `tvc_v5_joystick_sim.html`
- `cad/tvc_v5/paddle_throttle_blunt_v5.step` / `.stl` — Standalone `24.8 mm` wide blunt throttle clamshell jaw
- `cad/tvc_v5/paddle_tvc_wide_v5.step` / `.stl` — Standalone `22.5 mm` wide concave-scooped supersonic TVC paddle
- `cad/tvc_v5/hinge_crown_half_v5.step` / `.stl` — 2-piece bolted split-clamp hinge crown half (`2×` identical halves)
- `cad/tvc_v5/servo_saddle_half_v5.step` / `.stl` — 2-piece bolted split-clamp servo saddle half (`2×` identical halves)
- `cad/tvc_v5/m2_tvc_v5_shutoff.step` / `.stl` — Full shutoff (`T=+58°`, `C=-90°`)
- `cad/tvc_v5/m2_tvc_v5_diag_tvc.step` / `.stl` — Diagonal TVC (`T=-20°`, `C3=+38°`)
- `cad/tvc_v5/m2_tvc_v5_cardinal_tvc.step` / `.stl` — Dual-diagonal cardinal TVC (`T=-20°`, `C2=C3=+38°`)
- `cad/tvc_v5/m2_tvc_v5_neutral.step` / `.stl` — Neutral parked (`T=-20°`, `C=-90°`)
- `sim/build_tvc_v5_cad.py` (`2026-12-30 21:20`) — Parametric `Build123d` generator for `v5` Beta
- `media/tvc_v5_shutoff_render.png`, `media/tvc_v5_diag_tvc_render.png`, `media/tvc_v5_cardinal_tvc_render.png`, `media/tvc_v5_shutoff_section.png` — Studio renders & XZ cutaway

### `v4.2` — Shielded 1-post cardinal + lowered diagonal anchors (`2026-12-30 07:33 – 07:38`)
- `media/tvc_v4_2_joystick_sim.html` (`2026-12-30 07:38`, `2002.5 KB`) — Offline WebGL 8-paddle joystick sim for `v4.2`
- `sim/build_tvc_v4_2_joystick_sim.py` (`2026-12-30 07:38`, `30.5 KB`) — Builds `tvc_v4_2_joystick_sim.html`
- `cad/tvc_v4_2/corner_pinched_paddle_v4_2.step` / `.stl` (`2026-12-30 07:36`) — Standalone tall pinched-cylinder corner paddle
- `cad/tvc_v4_2/paddle_throttle_v4_2.step` / `.stl` (`2026-12-30 07:36`) — Standalone shielded 1-post cardinal paddle
- `cad/tvc_v4_2/m2_tvc_v4_2_neutral.step` / `.stl` (`2026-12-30 07:36`) — Neutral pose (`T=0°`, `C=-90°`)
- `cad/tvc_v4_2/m2_tvc_v4_2_diag_tvc.step` / `.stl` (`2026-12-30 07:36`) — Diagonal TVC pose (`T=[0,0,-20,-20]`, `C=[-90,-90,38,-90]`)
- `cad/tvc_v4_2/m2_tvc_v4_2_shutoff_sunflower.step` / `.stl` (`2026-12-30 07:36`) — Closed dome + folded corners (`T=58°`, `C=-90°`)
- `sim/build_tvc_v4_2_cad.py` (`2026-12-30 07:35`, `19.9 KB`) — Parametric `Build123d` generator for `v4.2`
- `media/tvc_v4_2_diag_render.png`, `media/tvc_v4_2_shutoff_render.png`, `media/tvc_v4_2_closeup_section.png` — Studio renders for README

### `v4` — First 8-paddle sunflower hybrid (`2026-12-30 07:08 – 07:16`)
- `media/tvc_v4_8paddle_joystick_sim.html` (`2026-12-30 07:16`, `1970.5 KB`) — Offline WebGL 8-paddle joystick sim for `v4`
- `cad/tvc_v4_8paddle/corner_pinched_paddle_v4.step` / `.stl` (`2026-12-30 07:16`) — Standalone corner paddle (`v4`)
- `cad/tvc_v4_8paddle/m2_tvc_v4_neutral.step` / `.stl` (`2026-12-30 07:16`) — Neutral pose (`v4`)
- `cad/tvc_v4_8paddle/m2_tvc_v4_diag_tvc.step` / `.stl` (`2026-12-30 07:16`) — Diagonal TVC pose (`v4`)
- `cad/tvc_v4_8paddle/m2_tvc_v4_shutoff_sunflower.step` / `.stl` (`2026-12-30 07:16`) — Shutoff + sunflower pose (`v4`)
- `sim/build_tvc_v4_8paddle_cad.py` (`2026-12-30 07:14`, `19.2 KB`) — Parametric `Build123d` generator for `v4`
- `sim/build_tvc_v4_joystick_sim.py` (`2026-12-30 07:08`, `30.4 KB`) — Builds `tvc_v4_8paddle_joystick_sim.html`
- `media/tvc_v4_render.png` — Studio render for README

### `v3.3` — Flipped concave dome + `-20°` active wide-open TVC (`2026-12-30 06:37 – 06:39`)
- `media/tvc_v3_3_joystick_sim.html` (`2026-12-30 06:39`, `1008.1 KB`) — First interactive WebGL 4-paddle joystick sim
- `cad/tvc_v3_3/single_paddle_v3_3.step` / `.stl` (`2026-12-30 06:39`) — Standalone dome paddle
- `cad/tvc_v3_3/m2_tvc_v3_3_tvc_only.step` / `.stl` (`2026-12-30 06:39`) — TVC hardware without hull/motor
- `cad/tvc_v3_3/m2_tvc_v3_3_closed_58deg.step` / `.stl` (`2026-12-30 06:39`) — Closed dome pose (`+58°`)
- `cad/tvc_v3_3/m2_tvc_v3_3_open_0deg.step` / `.stl` (`2026-12-30 06:39`) — Neutral pose (`0°`)
- `cad/tvc_v3_3/m2_tvc_v3_3_wide_open_m20deg.step` / `.stl` (`2026-12-30 06:39`) — Wide-open pose (`-20°`)
- `sim/build_tvc_joystick_sim.py` (`2026-12-30 06:37`, `31.4 KB`) — Builds `tvc_v3_3_joystick_sim.html`
- `sim/build_tvc_v3_3_cad.py` (`2026-12-30 06:37`, `13.7 KB`) — Parametric `Build123d` generator for `v3.3`
- `media/tvc_v3_3_render.png` — Studio render for README

### `v3.2` — Raised gusseted hinge forks (`2026-12-30 06:11`)
- `cad/tvc_v3_2/single_paddle_v3_2.step` / `.stl` (`2026-12-30 06:11`) — Thinner standalone paddle
- `cad/tvc_v3_2/m2_tvc_v3_2_tvc_only.step` / `.stl` (`2026-12-30 06:11`) — TVC-only assembly
- `cad/tvc_v3_2/m2_tvc_v3_2_closed_58deg.step` / `.stl` (`2026-12-30 06:11`) — Closed pose (`+58°`)
- `cad/tvc_v3_2/m2_tvc_v3_2_open_0deg.step` / `.stl` (`2026-12-30 06:11`) — Open pose (`0°`)
- `sim/build_tvc_v3_2_cad.py` (`2026-12-30 06:11`, `12.4 KB`) — Parametric `Build123d` generator for `v3.2`
- `media/tvc_v3_2_render.png` — Studio render for README

### `v3` — Full 4-paddle colored assembly (`2026-12-29 19:08 – 19:09`)
- `cad/tvc_v3_full/m2_tvc_full_v3_tvc_only.step` / `.stl` (`2026-12-29 19:09`) — TVC-only assembly
- `cad/tvc_v3_full/m2_tvc_full_v3_closed_58deg.step` / `.stl` (`2026-12-29 19:09`) — Closed pose (`+58°`)
- `cad/tvc_v3_full/m2_tvc_full_v3_open_0deg.step` / `.stl` (`2026-12-29 19:09`) — Open pose (`0°`)
- `sim/build_tvc_v3_full_cad.py` (`2026-12-29 19:08`, `11.6 KB`) — Parametric `Build123d` generator for `v3`
- `media/tvc_v3_full_render.png` — Studio render for README

### `v2` — First OpenCASCADE 1-of-4 proof (`2026-12-29 19:02`)
- `cad/tvc_v2/tvc_kinematics.json` (`2026-12-29 19:02`) — IK verification snapshot
- `cad/tvc_v2/paddles_4x_closed_check.step` / `.stl` (`2026-12-29 19:02`) — 4-paddle closed miter check
- `cad/tvc_v2/single_paddle_cfd.step` / `.stl` (`2026-12-29 19:02`) — Standalone CFD paddle mesh
- `cad/tvc_v2/tvc_only_standalone.step` / `.stl` (`2026-12-29 19:02`) — Standalone 1-channel mechanism
- `cad/tvc_v2/tvc_1of4_closed_58deg.step` / `.stl` (`2026-12-29 19:02`) — 1-of-4 closed pose
- `cad/tvc_v2/tvc_1of4_open_0deg.step` / `.stl` (`2026-12-29 19:02`) — 1-of-4 open pose
- `sim/build_tvc_v2_cad.py` (`2026-12-29 19:02`, `11.9 KB`) — Parametric `Build123d` generator for `v2`

### `v1` — Gas dynamics, COTS spec & initial Blender assembly (`2026-12-29 17:05 – 17:07`)
- `docs/TVC_SYSTEM_DESIGN.md` (`2026-12-29 17:07`, `8.5 KB`) — COTS specs, nozzle discovery, and structural FoS notes
- `media/tvc_1_open_tvc_pose.png`, `media/tvc_2_closed_diverter_pose.png`, `media/tvc_3_hull_clearance_top.png` (`2026-12-29 17:06`) — `v1` Blender renders
- `cad/tvc_assembly/m2_tvc_system.blend` (`.blend1`), `m2_tvc_open.glb`, `m2_tvc_closed.glb` (`2026-12-29 17:05 – 17:06`) — `v1` Blender scene/GLBs
- `cad/tvc_assembly/*.stl` (`2026-12-29 17:06`) — `single_throat_54mm_nozzle.stl`, `ss304_nozzle_hinge_crown.stl`, `al7075_servo_clamp_collar.stl`, `graphite_paddle.stl`, `ss316_paddle_carrier.stl`
- `sim/build_tvc_cad.py` (`2026-12-29 17:06`, `16.2 KB`) — Blender TVC `v1` builder
- `data/tvc_paddle_analysis.json` (`2026-12-29 17:05`, `4.6 KB`) — Deflection/side-force sweep table
- `sim/tvc_paddle_physics.py` (`2026-12-29 17:05`, `7.7 KB`) — De Laval + oblique-shock TVC solver

### Flight simulation, replay, Blender video & firmware (`2026-12-29 04:28 – 16:13`)
- `media/flight_viewer_3d.html` (`2026-12-29 16:13`, `1078.7 KB`) — Offline interactive 3D flight replay
- `data/latest_flight.json`, `data/latest_flight_log.csv` (`2026-12-29 16:13`) — Baseline `24 Hz` telemetry outputs
- `sim/vtol_6dof.py` (`2026-12-29 16:12`, `33.4 KB`) — Quaternion 6-DOF sim + motor curves
- `sim/build_viewer.py` (`2026-12-29 16:12`, `10.7 KB`) — Generates `media/flight_viewer_3d.html`
- `sim/blender_animate.py` (`2026-12-29 16:12`, `12.2 KB`) — Keyframes full Blender flight animation
- `firmware/esp32_flight_computer.ino` (`2026-12-29 16:12`, `6.5 KB`) — Starter 4-vane ESP32 flight computer sketch
- `media/vtol_simunimation.mp4` (`2026-12-29 15:22`, `795.5 KB`) — 1:1 real-time 24 fps Blender video
- `media/kf_1_on_pad.png` .. `media/kf_5_landed.png` (`2026-12-29 15:19`) — Keyframe stills
- `config/mission.json` (`2026-12-29 04:28`, `0.9 KB`) — Editable mission, mass, motor & wind config

### Base rocket model (`2026-12-29 02:24`)
- `cad/mother_rocket_vtol.blend`, `.glb`, `.stl` (`2026-12-29 02:24`) — Base `190 mm` OD mother rocket CAD
- `media/rocket_preview.png` (`2026-12-29 02:24`, `378.6 KB`) — Rocket preview render
