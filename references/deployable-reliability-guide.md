# Mechanism Reliability Engineering Playbook (MSC/Hexagon Adams)

Universal domain reference for configuring, verifying, and troubleshooting mechanical assemblies and folding/deployable mechanisms (deployable booms, solar arrays, folding wings, pantograph/scissor linkages, robotic actuators, locking hinges, latches, industrial closures) imported from **any mainstream 3D CAD system** into MSC/Hexagon Adams View.

---

## 1. Multi-CAD Export & Pre-Import Hygiene

Choosing the right CAD exchange format prevents 80% of solid-contact faceting and missing-volume errors:

| Source CAD System | Preferred Format | Fallback Format | Key Export & Inertia Notes |
| :--- | :--- | :--- | :--- |
| **SolidWorks** | **Parasolid (`.x_t`)** *(native Adams kernel!)* | STEP AP214 (`.stp`) | Zero B-rep translation loss via `.x_t`; Mass Properties can be displayed directly in `kg·mm^2`. |
| **Siemens NX** | **Parasolid (`.x_t`)** *(native Adams kernel!)* | STEP AP214 (`.stp`) | Same Parasolid kernel as Adams View — cleanest solid contact geometry. |
| **CATIA V5 / 3DEXPERIENCE** | **STEP AP214 (`.stp`)** (`Compatibility -> STEP -> 214 iso`) | IGES (avoid if possible) | Preserves assembly tree & B-rep solids. **Watch units**: CATIA *Measure Inertia* often reports `kg·m^2` -> multiply by **`1e6`** for Adams `MMKS` (`kg·mm^2`)! |
| **PTC Creo (Pro/E)** | **Parasolid (`.x_t`)** | STEP AP214 (`.stp`) | Export as solid assembly; verify coordinate system orientation (`+Y` vs `+Z` up). |
| **Autodesk Inventor / Fusion 360** | **STEP AP214 (`.stp`)** | Parasolid (`.x_t`) | Check multi-body component export so moving sub-parts stay distinct rigid bodies. |

### Universal Pre-Import CAD Checklist
1. **Initial Configuration**: Assemble in the exact initial state (e.g., folded/retracted) with **>= 0.1 mm clearance** at every hard stop and latch interface (initial solid overlap causes an instant `IMPACT` force explosion at $t = 0$).
2. **Rigid Sub-Assembly Merging**: Suppress cosmetic screws, washers, and fillets; merge rigidly bolted sub-parts into single rigid bodies to minimize part count and redundant constraints.
3. **Pure ASCII Naming & Paths**: Use ASCII English (`Base`, `Arm_1`, `Latch_Pin`) for all folders, CAD files, model names, parts, and markers (prevents silent Adams Solver, Parasolid `.xmt_txt`, and Adams Insight crashes).
4. **Verify Mass & Gravity Units**: In `MMKS`, gravity is **`9806.65 mm/s^2`** (NOT `9.81`!), density is **`kg/mm^3`** (Steel `7.801e-6`, Al 7075 `2.81e-6`, Ti-6Al-4V `4.43e-6`), and inertia is **`kg·mm^2`**.

### Recommended 2-Minute Marker Convention in Adams View
Place reference Markers with **Z-axis aligned along the rotation/slide axis**:
- Hinges / Revolutes: `M_H1`, `M_H2`, `M_H3` (on parent/stationary part at hinge center)
- Linear Sliders / Latch Pins: `M_Latch_Axis` (Z-axis along slide direction)
- Accuracy Targets: `M_Tip` (on moving end-effector) and `M_Target` (on `ground` at ideal locked pose)

---

## 2. Anti-Overconstraint Topology & 3D Gruebler DOF Verification

Overconstrained models (`Redundant Constraints > 0`) force Adams Solver to drop constraint equations arbitrarily, **corrupting joint reaction forces, hinge friction torques, and FEA load extraction**.

### 3D Gruebler Formula
$$\text{DOF} = 6 \times N_{\text{moving}} - \sum c_i$$

*(Implemented automatically in `scripts/generate_adams_cmd.py`!)*

| Joint / Primitive | Remaining DOF | Constraints Removed ($c_i$) | Primary Engineering Role |
| :--- | :---: | :---: | :--- |
| `Fixed` | 0 | 6 | Lock base to `ground` or rigidly join sub-parts |
| `Revolute` | 1 (Rz) | 5 | Primary locating hinge bearing |
| `Translational` | 1 (Tz) | 5 | Latch pin / linear guide rail |
| `Cylindrical` | 2 (Rz, Tz) | 4 | Floating coaxial bearing (releases axial Z) |
| `Hooke / Universal` | 2 (Rx, Ry) | 4 | Cardan / angular misalignment link |
| `Spherical` | 3 (Rx, Ry, Rz) | 3 | Ball joint / closing spatial linkage loops |
| `Planar` | 3 (Tx, Ty, Rz) | 3 | Flat surface guide |
| `Inline` (primitive) | 4 | 2 | Point stays on line (pin-in-slot / anti-overconstraint) |
| `Inplane` (primitive) | 5 | 1 | Point stays on plane |
| `Coupler` (complex) | -1 | 1 | Synchronized dual-wing / gear-linked motion |
| `Bushing` (force) | 6 (elastic) | **0** | Compliant bearing (zero redundancy + captures real play) |

### Worked Example: Folding 4-Bar Linkage ($N_{\text{moving}} = 3$ links, target = 1 DOF)
- **Naive (WRONG)**: 4× `Revolute` -> $\text{DOF} = 6(3) - 4(5) = -2$ -> **3 Redundant Constraints!** Reaction forces & friction torques are invalid.
- **Static-Determinate (CORRECT)**: 2× `Revolute` + 1× `Cylindrical` + 1× `Spherical` -> $\text{DOF} = 6(3) - (5 + 5 + 4 + 3) = \mathbf{1}$ -> **0 Redundant Constraints!**

### Quick Anti-Overconstraint Replacement Table

| Mechanical Feature | Naive Setup (WRONG) | Static-Determinate Setup (CORRECT) |
| :--- | :--- | :--- |
| Coaxial double hinge (left + right bearings on one shaft) | `Revolute` + `Revolute` | **`Revolute`** (locating) + **`Cylindrical`** (floating axial Z) |
| Planar 4-bar / folding linkage loop | 4× `Revolute` | 2× `Revolute` + 1× `Cylindrical` + 1× `Spherical` (or `Inline`) |
| Parallel scissor / pantograph pair | All `Revolute` | Master plane `Revolute`, parallel slave plane `Spherical` / `Cylindrical` |
| Hinge where bearing stiffness & axial play matter | `Revolute` | **`Bushing`** (6-DOF elastic element with $K_{\theta z} = 0$) |

**Golden Rule**: Always confirm `Redundant Constraints = 0` via Stage 1 `model verify` BEFORE adding friction or 3D contacts.

---

## 3. Three Common Latching & Stop Modeling Patterns

### Pattern A: Spring-Loaded Sliding Latch Pin + Striker Ramp + Catch
- **Kinematics**: `Translational` joint on `Latch_Pin` (Z-axis along pin travel) + `Translational Spring-Damper` preload.
- **Contact**: Pair 1: `Arm` hard stop vs `Base` stop; Pair 2: `Latch_Pin` vs striker/catch solid.
- **Pass Check**: Verify with `evaluate_results.py` that `latch_disp` exceeds lock depth AND stays above lock threshold in steady state (no post-impact bounce-out!).

### Pattern B: Over-Center Toggle Lock (Dead-Center Folding Strut)
- **Topology**: 4-bar / knee linkage snapping slightly past $180^\circ$ (e.g., $181^\circ \sim 183^\circ$) onto a stop.
- **CRITICAL RULE**: **NEVER** drive an over-center toggle across dead center with a displacement `MOTION` — the Jacobian goes singular at $180^\circ$! Drive with a **spring/motor torque `SFORCE`** and capture lock via a stop (`BISTOP` or 3D `Contact`).

### Pattern C: Two-Track Stop Strategy (`BISTOP` vs 3D `solid_to_solid` Contact)
1. **Track 1 — Fast Surrogate Stop (`BISTOP` SFORCE)**: Zero CAD-facet noise, 50–100× faster runtime. Ideal for Stage 1.5 dynamic tuning, torque margin checks, and 100–500 run Adams Insight Monte Carlo sweeps.
2. **Track 2 — High-Fidelity 3D `solid_to_solid` Contact**: Required in Stage 2 final verification to validate real latch-pin chamfer engagement, rebound timing, and local stop contact load paths for FEA.

---

## 4. Five Reliability Failure Modes: Setup & Pass Criteria

### Failure Mode 1 & 2: Jamming / Fail-to-Deploy (卡死 / 打不开)
- **Typical Friction Parameters**:
  | Interface | $\mu_s$ (Static) | $\mu_d$ (Dynamic) | Notes |
  | :--- | :---: | :---: | :--- |
  | Rolling bearing (lubricated) | 0.02 – 0.05 | 0.01 – 0.03 | Check cold grease viscosity |
  | Dry bronze / steel bushing | 0.15 – 0.22 | 0.12 – 0.18 | Always set real `pin_radius` |
  | Dry steel-on-steel / aluminum | 0.20 – 0.35 | 0.15 – 0.25 | High binding risk under lateral load |
  | Solid lubricant ($\text{MoS}_2$ / PTFE) | 0.08 – 0.15 | 0.05 – 0.10 | Common in aerospace/vacuum hinges |
- **Worst-Case Verification Matrix (Stage 3)**:
  | Uncertainty Axis | Nominal | Jamming Worst-Case (Case A) | Peak-Impact Worst-Case (Case B) |
  | :--- | :---: | :---: | :---: |
  | Joint & contact friction ($\mu_s, \mu_d$) | $1.0\times$ | **$1.5\times \sim 2.0\times$** | **$0.7\times$** |
  | Drive spring preload & stiffness | $1.0\times$ | **$0.85\times$** ($-15\%$) | **$1.15\times$** ($+15\%$) |
  | Cable / harness resistive drag | $1.0\times$ | **$1.5\times \sim 2.0\times$** | **$0.7\times$** |
  | Gravity orientation | Nominal | **1g opposed** & **1g lateral** (pin binding!) | **1g assisted** (max impact energy!) |
- **Pass Criteria**: Reaches target angle within allowable time AND **Torque Margin** $T_{\text{drive}} / T_{\text{resist}} \ge 2.0$ (aerospace; $\ge 1.5$ general industrial) across full stroke.

### Failure Mode 3: Excessive Latching Impact & Rebound (冲击太大 / 弹回锁不住)
- **Contact `IMPACT` Baseline Parameters (`MMKS`: N, mm, s)**:
  | Contact Pair | Stiffness $K$ ($\text{N/mm}^{1.5}$) | Exponent $e$ | Damping $C$ ($\text{N}\cdot\text{s/mm}$) | $d_{\max}$ ($\text{mm}$) |
  | :--- | :---: | :---: | :---: | :---: |
  | Steel – Steel (rigid stop) | `5e4 – 1e5` | `1.5` (or `2.2`) | `10 – 50` (~0.1%–0.5% of $K$) | `0.05 – 0.10` |
  | Aluminum – Aluminum | `2e4 – 5e4` | `1.5` | `10 – 30` | `0.05 – 0.10` |
  | Metal – Polyurethane / Rubber bumper | `5e2 – 5e3` | `1.5` | `5 – 20` | `0.20 – 0.50` |
- **Solver Settings for Impact**: **`HHT`** integrator, `Error = 1.0e-4` (tighten to `1.0e-5` if energy spikes occur), `Steps = 2000–5000` (or `Hmax <= 1e-4 s` around impact).
- **Mitigation Knobs**: Add rotary viscous damper, reduce terminal spring torque, add elastomer bumper (lower $K$, higher $C$), strengthen latch spring / widen catch chamfer.

### Failure Mode 4: Positioning Inaccuracy (定位不准)
- **Compliance Method (Fast & Stable)**: Swap critical hinge `Revolute` for **`Bushing`** ($K_x, K_y, K_z$ radial/axial stiffness, $K_{\theta x}, K_{\theta y}$ tilt stiffness, $K_{\theta z} = 0$). Verify steady-state `DM(M_Tip, M_Target)` under worst-case loads/gravity.
- **Explicit Clearance Method**: Model real radial clearance (e.g., `0.05 mm`) between shaft and hole solids via `Contact` on only the 1–2 most sensitive hinges.

### Failure Mode 5: Structural Overload / Part Failure (零件承受不住)
- **Route A — Rigid Simultaneous Load Extraction -> FEA (Fastest, Do First)**:
  1. Run `evaluate_results.py` on exported PostProcessor `.csv`/`.tab` data to extract **peak magnitudes** AND the **simultaneous load vector at the peak-impact instant**.
  2. Apply extracted loads to pin bores and stop faces in **ANSYS Workbench, Abaqus, Nastran, SolidWorks Simulation, CATIA GPS/GAS, or Creo Simulate** -> verify max von Mises stress $\le \sigma_y / \text{SF}$ ($\text{SF} \ge 1.5$).
- **Route B — Adams Flex Coupled Rigid-Flexible Dynamics (Slender/Thin Arms)**:
  - Required when arms are long, thin, or lightweight because elastic bending both **alters impact peak loads** and **can misalign latch pins**. Export `.mnf` from FEA -> replace rigid body via `Bodies -> Flexible Bodies -> Adams Flex`.

---

## 5. Post-Run Numerical Sanity & Probabilistic Reliability

### Four Mandatory Sanity Checks (Automated in `evaluate_results.py`)
1. **Peak Aliasing**: Impact pulse MUST span **`>= 10` output samples**; fewer samples means the true peak force was clipped — increase `Steps` or shrink `Hmax`!
2. **Contact Penetration**: Max penetration depth should stay roughly `<= 2 * dmax` (`< 0.2 mm` for rigid metal stops); `> 1 mm` indicates tunneling or overly soft `K`.
3. **Energy Conservation**: Kinetic energy must never spike upward after impact (if it does, confirm `HHT` is active and tighten `Error = 1e-5`).
4. **Torque Margin Pinch Point**: Verify `T_drive > T_resist` throughout the stroke, especially right before lock where spring torque decays.

### Probabilistic Reliability (Adams Insight DOE + Monte Carlo)
1. Use the `DV_SPRING_SCALE`, `DV_FRIC_SCALE`, `DV_DRAG_SCALE` Design Variables already created by Stage 2 (plus geometric hinge tolerances if needed).
2. Export to **Adams Insight** (`Design Exploration -> Adams Insight -> Export`): run Screening DOE first to rank sensitivity, then Monte Carlo ($N = 100 \sim 500$ runs, preferably with `BISTOP`) -> reliability $R = (1 - N_{\text{fail}} / N) \times 100\%$.

---

## 6. Adams Solver Troubleshooting Quick-Reference

| Symptom in `.msg` / PostProcessor | Most Likely Root Cause | First-Line Fix |
| :--- | :--- | :--- |
| `Redundant constraint removed` | Loop / coaxial `Revolute` overconstraint | Swap redundant `Revolute` -> `Cylindrical` / `Spherical` / `Inline` / `Bushing` |
| Crash at $t = 0$ (`IC failed`) | Misaligned I/J markers or initial CAD overlap | Clone markers via `relative_to`; ensure $\ge 0.1\text{ mm}$ clearance; start `STEP5` at `0.0d` |
| `Static equilibrium failed` | Ran Static before Dynamic on free-deploying arm | Run **Dynamic (Transient)** directly — no static equilibrium exists before the stop |
| `HMIN` / `Corrector failed` on impact | Using default `GSTIFF` or overly stiff contact `K` | Switch to **`HHT`** (`Error=1e-4`), lower `K` (`5e4 -> 2e4`), raise `dmax` (`0.05 -> 0.1`), raise `v_s` |
| `Singular Jacobian` mid-stroke | Zero-mass part or displacement `MOTION` at dead center | Assign real mass/inertia; switch toggle drive from `MOTION` to `SFORCE` |
| Gravity 1000× too weak or part flies away | Unit mismatch (`gravity=-9.81` or `density=7800` in `MMKS`, or `deg` in `AZ`) | Use `generate_adams_cmd.py` / check `MMKS` table (`9806.65`, `7.8e-6`, radians in `AZ`) |
| Joint friction torque reads ~0 | Used `FM(I,J)` instead of `JOINT()` / native friction | Use native Joint Friction or `JOINT(jnt, 0, comp, rm)` reaction force |
