# M2 4-Paddle Ceramic/Graphite TVC + Radial-Diverter System Design

Detailed hardware, gas-dynamics, linkage, and CAD specification for the `M2` landing motor (`AeroTech RMS-54/852`, `J275W` equivalent) inside the `190 mm` OD (`186 mm` ID) mother rocket.

---

## 1. Key Findings From Your Uploaded MIT Paper & BPS.space Photo

From *Biberstein, Tal & Karaman (MIT)* — **"Thrust Vectoring of Small-scale Solid Rocket Motors Using Additively Manufactured Jet Vanes"** — and your **BPS.space** rear-linkage close-up:

| Lesson / Failure Mode | What Happened in Paper / Photo | How Our Design Solves It |
| :--- | :--- | :--- |
| **Shrouding loss** | Closed test-stand tube created adverse pressure that dropped side force from `~1 N/deg` to `~0.6 N/deg`. | `4×` narrow double-shear clevis forks with **4 wide open `90°` radial exhaust spill corridors** (`A_curtain = 577.7 mm² = 15.0× A_t`). |
| **Al₂O₃ particle erosion & melting** | Even low-metal (`5% Al`, `2366 K`) white-lightning exhaust eroded titanium vanes up to `3%` and rippled the leading edge. | **Isostatic graphite inserts** (cheap, machinable, zero melting) cradled inside **external `316-SS` carrier shoes** (cool rear load path). |
| **Set-screw erosion & shaft slip** | Paper's Vane 4 set-screw head eroded in the exhaust, and single-flat axial shaft mounting slipped under zero-angle load. | **Zero fasteners inside the plume.** Paddles are bolted from *behind* into the `316-SS` shoe; `M4` double-shear hinge pins sit outside the nozzle lip. |
| **Linkage thermal protection** | BPS.space photo keeps the steel rod & servo horn **behind** the paddle body, shielded from the flame. | All `4×` `24 mm` rear control horns, `M3` stainless ball-link pushrods, and `DS3235 PRO` servos sit `100%` inside the paddle thermal shadow. |
| **Servo torque stall** | Paper's `0.68 N·m` geared servo stalled past `12°` vane AoA. | Upgraded to **`4× DS3235 PRO` HV (`4.02 N·m` @ `7.4V` / `4.41 N·m` @ `8.4V`)** with **`1.714:1`** lever advantage (`FoS = 5.64×` at `336 N` peak, **`18.0×` at hover**). |

---

## 2. Public COTS Parts, Ratings & Dimensions

| Part | Spec / Rating | Dimensions / Mass | Notes & Sourcing |
| :--- | :--- | :--- | :--- |
| **Motor Casing** | **AeroTech RMS-54/852** | `Ø54.0 mm` OD × `211.3 mm`, `864 g` loaded w/ J275W | [aerotech-rocketry.com](https://www.aerotech-rocketry.com/) |
| **Aft Closure** | **AeroTech 54AAC** | `Ø57.2 mm` OD (`~2.25"`) retaining ring | Standard 54 mm high-power closure |
| **Nozzle Insert** | **Single-Throat Graphite De Laval** *(replaces stock Medusa!)* | `Ø50.4 mm` (`1.985"`) OD, `d_t = 7.00 mm`, `d_e = 19.50 mm` | Custom CNC graphite; verify grain/pressure in **openMotor** |
| **Servos (4×)** | **DS3235 PRO HV Digital Metal-Gear** (`25T` spline) | `40.0 × 20.0 × 38.5 mm`, `~60–87 g` ea, `41 kg·cm` (`4.02 N·m`) @ `7.4V`, `0.095 s/60°` @ `8.4V` | Direct 2S LiPo HV power via dedicated bus |
| **Servo Horns (4×)** | **25T CNC Aluminum Horn** | `Ø5.9 mm` `25T` spline, `14.0 mm` hole radius | Paired with `24.0 mm` rear paddle horn (`1.714:1` MA) |
| **Pushrods (4×)** | **M3 304-SS Threaded Rod + Ball Links** | `Ø3.0 mm` (`2.5 mm` root), `58 mm` length | Euler buckling crit `1,086 N` (`FoS = 21.3×`) |
| **Hinge Pins (4×)** | **ISO 4762 / Shoulder Bolt M4 316-SS** | `Ø4.0 mm`, double-shear clevis + flanged dry bushings | Shear stress `5.6 MPa` (`FoS = 30.4×`) |
| **Paddle Inserts (4×)** | **Isostatic Graphite (or SiC/Alumina Ceramic)** | `90°`-sector mitered concave clamshell, `23.5 mm` arc | Consumable bolt-on insert |
| **Carrier Shoes (4×)** | **316-SS** (CNC or DMLS) | Rear spine + `24.0 mm` horn (`t = 14.0 mm` offset) | Reusable across firings |
| **Hinge Crown (1×)** | **304-SS** clamp ring + `4×` clevis forks | `Ø57.2 mm` ID, hinges at `r = 18.0 mm`, `z = +2.0 mm` | Wide open `90°` radial corridors |
| **Servo Collar (1×)** | **7075-T6 Al** 2-half split clamp | `Ø54.0 mm` ID, `4 mm` wall, `z = -48..-94 mm` | Places servos cleanly inside `186 mm` hull ID |

---

## 3. Critical Nozzle Discovery (Stock Medusa vs. Single-Throat)

Public AeroTech/ThrustCurve records show the stock **`J275W` reload uses a multi-throat "Medusa" nozzle** (center port + 2 outer `0.161"` ports, `18.51 mm` effective exit). A multi-port plume spreads off-axis and hits clamshell paddles unevenly.

**Solution:** Swap the stock nozzle insert for an equivalent **single-throat `54 mm` graphite De Laval nozzle** (`Ø50.4 mm` OD, matching standard AeroTech `1.985"` insert fit) sized to the identical throat area & chamber pressure:
* **Gas properties (`AP/HTPB/5% Al`):** `γ = 1.20`, `R = 315 J/(kg·K)`, `T_c = 2,366 K`, `P_c,peak = 5.80 MPa` (`336.4 N` peak).
* **Calculated geometry:** `d_t = 7.00 mm` (`A_t = 38.48 mm²`), **`15°` half-angle diverging cone** (`L_div = 23.33 mm`), **`d_e = 19.50 mm`** (`A_e = 298.65 mm²`, `ε = 7.76`, `M_e = 3.10`, `V_e = 2,095 m/s`, `C_F = 1.511`).
* **Recommended verification tool:** Before CNC machining, enter your exact propellant grain dimensions and `d_t = 7.00 mm` into **[openMotor](https://github.com/reilleya/openMotor)** (open-source internal ballistics solver) to confirm `P_c` never exceeds the `RMS-54/852` hardware rating.

---

## 4. Exact 2-Zone Compound Paddle Geometry

Why a **flat `45°` cone fails** for full-close shutoff:
* Turning supersonic exhaust by `45°` leaves $\cos(45^\circ) = \mathbf{70.7\%}$ of axial thrust pushing UP (cannot zero thrust!).
* Turning to **`90–92°`** yields $\cos(92^\circ) = \mathbf{-3.5\%}$ (true zero/slight retro shutoff!).

**Our 2-Zone Compound Splitter-Bucket Paddle:**
1. **Zone 1 — Tip Oblique-Shock TVC Ramp (`0° → 38°`):** `22°` entry wedge dips into the `Ø19.5 mm` supersonic plume boundary while the opposite paddle stays retracted at `0°`, producing up to **`124.1 N` side force at peak / `101.4 N` at avg thrust (`24.7°` effective gimbal)**.
2. **Zone 2 — Concave `R = 14.5 mm` Radial-Diverter Bowl (`38° → 58°`):** All 4 `45°`-mitered side flanks meet cleanly at `(r = 0.0 mm, z = +14.5 mm)` downstream of the exit plane, diverting all 4 quadrants **`92°` radially outward** through the `11.5 mm` open curtain gap (`A_curtain = 577.7 mm² = 15.0× A_t = 1.93× A_e` → **zero throat choking**).

### Computed TVC Performance (`sim/tvc_paddle_physics.py`)

| Paddle Angle | Jet Intercepted | Flow Turn | Side Force (`275 N` avg / `336 N` peak) | Axial Retained | Effective Gimbal |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **`0°` (Open)** | `0.0%` | `22.0°` | `0.0` / `0.0 N` | `100.0%` | `0.0°` |
| **`10°`** | `11.2%` | `29.9°` | `13.8` / `16.9 N` | `98.5%` | `2.9°` |
| **`20°`** | `24.9%` | `37.8°` | `37.7` / `46.1 N` | `94.8%` | `8.2°` |
| **`30°`** | `39.6%` | `45.7°` | `70.2` / `85.8 N` | `88.1%` | `16.2°` |
| **`38°` (Max TVC)** | `52.0%` | `52.0°` | **`101.4` / `124.1 N`** | `80.0%` | **`24.7°`** |
| **`48°`** | `76.0%` | `72.0°` | `50.7` / `62.0 N` | `47.5%` | `21.2°` |
| **`58°` (Closed)** | `100.0%` | `92.0°` | `0.0` / `0.0 N` | **`0.0%`** | `0.0°` |

### 95° Wind-Knockdown Recovery & Structural Safety Factors

* **`95° → 0°` Upright Recovery (`I_trans = 4.10 kg·m²`, `L_cg = 0.78 m`):**
  * At `85 N` side force: `α = 926.5°/s²` → **`0.64 s`** recovery
  * At `105 N` side force: `α = 1,144.5°/s²` → **`0.58 s`** recovery
* **Worst-Case Full Clamp (`336.4 N` peak thrust, `87.0 N` axial load/paddle):**
  * Hinge torque: `1.222 N·m` peak (`0.384 N·m` at hover)
  * Servo torque (`1.714:1` MA): `0.713 N·m` peak → **`FoS = 5.64×` (`7.4V`) / `6.19×` (`8.4V`)**, **`18.0×` at hover**
  * Full `0° → 58°` stroke (`99.4°` servo travel): **`0.157 s`**
  * `M3` SS pushrod (`50.9 N` peak vs. `1,086 N` Euler buckling): **`FoS = 21.3×`**
  * `M4` SS double-shear hinge pin (`5.6 MPa`): **`FoS = 30.4×`**
  * Hull packaging (`r_servo_outer = 69.5 mm` vs. `93.0 mm` hull ID): **`+23.5 mm` radial clearance**

---

## 5. Generated CAD Files & Verification Renders

* **Assembled scenes:** `cad/tvc_assembly/m2_tvc_system.blend`, `cad/tvc_assembly/m2_tvc_open.glb`, `cad/tvc_assembly/m2_tvc_closed.glb`
* **Machinable / printable STLs:**
  * `cad/tvc_assembly/single_throat_54mm_nozzle.stl`
  * `cad/tvc_assembly/ss304_nozzle_hinge_crown.stl`
  * `cad/tvc_assembly/al7075_servo_clamp_collar.stl`
  * `cad/tvc_assembly/graphite_paddle.stl`
  * `cad/tvc_assembly/ss316_paddle_carrier.stl`
* **Verification renders:** `media/tvc_1_open_tvc_pose.png`, `media/tvc_2_closed_diverter_pose.png`, `media/tvc_3_hull_clearance_top.png`
* **Physics script & report:** `sim/tvc_paddle_physics.py`, `data/tvc_paddle_analysis.json`
