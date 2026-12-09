# Folding & Deployable Mechanism Reliability Engineering Playbook (Adams)

Domain reference for configuring, verifying, and troubleshooting the 5 primary failure modes of folding/deployable mechanisms (solar arrays, deployable booms, folding wings, pantograph/scissor linkages, spring-driven locking hinges) imported from CATIA/CAD into MSC/Hexagon Adams.

---

## 1. Pre-Import CAD Hygiene (CATIA -> Adams)

| Item | Requirement | Why It Matters |
| :--- | :--- | :--- |
| Format | **STEP AP214 (`.stp`)** from CATIA (`Tools -> Options -> General -> Compatibility -> STEP -> 214 iso`) | Preserves assembly tree and watertight B-rep solids cleanly |
| Initial State | Exact folded configuration with **>= 0.1 mm clearance** at all stops/latches | Initial solid overlap causes instant `IMPACT` force explosion at $t = 0$ |
| Simplification | Remove cosmetic screws/washers; merge rigidly bolted sub-parts into single rigid bodies | Cuts part count and prevents accidental redundant constraints |
| Multi-Body Parts | Check whether multi-body CATParts import as 1 part with multiple `SOLID*` or split parts | Determines exact `SOLID1/SOLID2` paths for `contact create` |
| Naming & Paths | Pure ASCII English (`Base`, `Arm_1`, `Latch_Pin`) & ASCII working directory | Prevents Adams Solver, Parasolid `.xmt_txt`, and Adams Insight silent crashes |
| Mass & Inertia | Record real mass (`kg`) and inertia (`kg·mm^2`) via CATIA *Measure Inertia* | Catches wrong density or shell/hollow CAD parts. **Warning**: CATIA often displays `kg·m^2` -> multiply by `1e6` for Adams `MMKS` (`kg·mm^2`), and check whether values are about Principal Axes vs Part Origin! |

### Recommended 2-Minute Marker Naming Convention in Adams View
Place Markers with **Z-axis aligned along the rotation/slide axis**:
- Hinges: `M_H1`, `M_H2`, `M_H3` (on the stationary/parent part at each hinge center)
- Latch pin / slider: `M_Latch_Axis` (Z-axis along pin slide direction)
- Accuracy target: `M_Tip` (on deployed tip) and `M_Target` (on `ground` at ideal locked tip coordinate)

---

## 2. Anti-Overconstraint Topology & 3D Gruebler DOF Verification

Overconstrained models (`Redundant Constraints > 0`) force Adams Solver to arbitrarily drop constraint equations, **corrupting joint reaction forces, friction torques, and FEA load extraction**.

### 3D Gruebler Formula
$$\text{DOF} = 6 \times N_{\text{moving}} - \sum c_i$$

| Joint / Primitive | Remaining DOF | Constraints Removed ($c_i$) | Primary Engineering Role |
| :--- | :---: | :---: | :--- |
| `Fixed` | 0 | 6 | Lock base to `ground` or weld sub-parts |
| `Revolute` | 1 (Rz) | 5 | Primary locating hinge bearing |
| `Translational` | 1 (Tz) | 5 | Latch pin / linear rail |
| `Cylindrical` | 2 (Rz, Tz) | 4 | Floating coaxial bearing (releases axial Z!) |
| `Hooke / Universal` | 2 (Rx, Ry) | 4 | Cardan / angular misalignment link |
| `Spherical` | 3 (Rx, Ry, Rz) | 3 | Ball joint / closing spatial linkage loops |
| `Planar` | 3 (Tx, Ty, Rz) | 3 | Flat surface sliding guide |
| `Inline` (primitive) | 4 | 2 | Point stays on line (pin-in-slot / anti-overconstraint) |
| `Inplane` (primitive) | 5 | 1 | Point stays on plane |
| `Bushing` (force) | 6 (elastic) | **0** | Compliant bearing (eliminates all redundancy + captures play) |

### Worked Example: Folding 4-Bar Linkage ($N_{\text{moving}} = 3$ links, target = 1 DOF)
- **Naive (WRONG)**: 4× `Revolute` -> $\text{DOF} = 6(3) - 4(5) = -2$ -> **3 Redundant Constraints!** Adams drops 3 equations silently -> reaction forces & friction are WRONG!
- **Static-Determinate (CORRECT)**: 2× `Revolute` + 1× `Cylindrical` + 1× `Spherical` -> $\text{DOF} = 6(3) - (5 + 5 + 4 + 3) = \mathbf{1}$ -> **0 Redundant Constraints!**

### Quick Anti-Overconstraint Replacement Table

| Mechanical Feature | Naive Setup (WRONG) | Static-Determinate Setup (CORRECT) |
| :--- | :--- | :--- |
| Coaxial double hinge (left + right lugs on one shaft) | `Revolute` + `Revolute` | **`Revolute`** (locating) + **`Cylindrical`** (floating axial Z) |
| Planar 4-bar / folding linkage loop | 4× `Revolute` | 2× `Revolute` + 1× `Cylindrical` + 1× `Spherical` (or `Inline`) |
| Parallel scissor / pantograph pair | All `Revolute` | Master plane `Revolute`, parallel slave plane `Spherical` / `Cylindrical` |
| Hinge where bearing stiffness & axial play matter | `Revolute` | **`Bushing`** (6-DOF elastic element with $K_{\theta z} = 0$) |

**Golden Rule**: Always verify `Redundant Constraints = 0` in Stage 1 (`model verify`) BEFORE adding friction or contacts!

---

## 3. Three Typical Latching & Locking Modeling Patterns

### Pattern A: Spring-Loaded Sliding Latch Pin + Striker Ramp + Hole
- **Kinematics**: `Translational` joint on `Latch_Pin` relative to housing (Z-axis along pin stroke) + `Translational Spring-Damper` with preload pushing pin toward striker.
- **Contact**: Two `solid_to_solid` contacts: (1) `Arm` stop vs `Base` hard stop, (2) `Latch_Pin` vs striker/catch block.
- **Verification**: Overlay `latch_pin_disp(t)` and `deploy_angle(t)` — pin must cross full lock depth BEFORE arm rebounds out of the catch window!

### Pattern B: Over-Center Toggle Lock (Dead-Center Folding Strut)
- **Topology**: 4-bar / folding knee strut that travels slightly past $180^\circ$ (e.g., $181^\circ \sim 183^\circ$) onto a mechanical stop.
- **CRITICAL WARNING**: **NEVER** drive an over-center toggle past dead center using a displacement `MOTION` on the input crank — Jacobian becomes singular at $180^\circ$ and crashes! Always drive with a **spring/motor torque `SFORCE`** and restrain the over-center position with a stop (`BISTOP` or `Contact`).

### Pattern C: Two-Track Stop Strategy (`BISTOP` vs 3D `solid_to_solid` Contact)
1. **Track 1 — Fast Surrogate Stop (`BISTOP` SFORCE)**: Use in Stage 1.5 and for 100–500 run Adams Insight Monte Carlo sweeps. Zero CAD-facet errors, 50–100× faster, cleanly checks deployment time, torque margin, and gross stop impact torque.
2. **Track 2 — Full 3D `solid_to_solid` Contact**: Use in Stage 2 final verification to capture real latch-pin chamfer engagement, rebound-vs-latch timing, edge contact stress locations, and local impact forces for FEA.

---

## 4. Five Reliability Failure Modes: Setup & Pass Criteria

### Failure Mode 1 & 2: Jamming / Fail-to-Deploy (卡死 / 打不开)
- **Typical Friction Parameters**:
  | Interface | $\mu_s$ (Static) | $\mu_d$ (Dynamic) | Notes |
  | :--- | :---: | :---: | :--- |
  | Rolling bearing (lubricated) | 0.02 – 0.05 | 0.01 – 0.03 | Check cold-temperature grease viscosity |
  | Dry bronze / steel bushing | 0.15 – 0.22 | 0.12 – 0.18 | Must set real `pin_radius` |
  | Dry steel-on-steel / aluminum | 0.20 – 0.35 | 0.15 – 0.25 | High galling/binding risk under side load |
  | Solid lubricant ($\text{MoS}_2$ / PTFE) | 0.08 – 0.15 | 0.05 – 0.10 | Common in aerospace hinges |
- **Worst-Case Verification Matrix**:
  | Worst-Case Axis | Baseline | Worst-Case Override (Stage 3) |
  | :--- | :---: | :---: |
  | Joint & contact friction ($\mu_s, \mu_d$) | Nominal | **$1.5\times \sim 2.0\times$** (wear, cold, contamination) |
  | Drive spring preload & stiffness | Nominal | **$-10\% \sim -15\%$** (manufacturing + relaxation) |
  | Cable / harness resistive drag | Nominal | **$1.5\times \sim 2.0\times$** (cold stiffness) |
  | Gravity orientation (ground/flight envelope) | Nominal | Test **1g opposed** (hardest to open), **1g assisted** (highest impact!), and **1g lateral** (highest hinge bending & pin friction binding!) |
- **Pass Criteria**: Mechanism reaches target angle within allowable time AND **Torque Margin** $T_{\text{drive}} / T_{\text{resist}} \ge 2.0$ (aerospace; $\ge 1.5$ industrial) across the full stroke (especially at end-of-stroke!).

### Failure Mode 3: Excessive Latching Impact & Rebound (冲击太大 / 弹回锁不住)
- **Contact `IMPACT` Baseline Parameters (`MMKS`: N, mm, s)**:
  | Contact Pair | Stiffness $K$ ($\text{N/mm}^{1.5}$) | Exponent $e$ | Damping $C$ ($\text{N}\cdot\text{s/mm}$) | $d_{\max}$ ($\text{mm}$) |
  | :--- | :---: | :---: | :---: | :---: |
  | Steel – Steel (rigid stop) | `5e4 – 1e5` | `1.5` (or `2.2`) | `10 – 50` (~0.1%–0.5% of $K$) | `0.05 – 0.10` |
  | Aluminum – Aluminum | `2e4 – 5e4` | `1.5` | `10 – 30` | `0.05 – 0.10` |
  | Metal – Polyurethane / Rubber bumper | `5e2 – 5e3` | `1.5` | `5 – 20` | `0.20 – 0.50` |
- **Solver Settings for Impact**:
  - Integrator: **`HHT`** (superior numerical damping vs default GSTIFF).
  - `Error`: `1.0e-4` (tighten to `1.0e-5` if energy spikes occur).
  - Output steps: `2000 – 5000` steps across deployment (or `Hmax <= 1e-4 s` around impact window) to prevent tunneling or missed force peaks.
- **Pass Criteria**:
  - Peak stop contact force < structural allowable; peak tip G-load < payload allowable.
  - Latch pin seats cleanly before arm rebounds past latch window (check both **cold/high-friction** and **hot/low-friction + 1g gravity-assisted** cases!).
- **Mitigation Knobs**: Add rotary viscous damper, lower terminal spring torque, add compliant elastomer stop bumper, increase latch pin spring force / widen catch chamfer.

### Failure Mode 4: Positioning Inaccuracy (定位不准)
- **Why ideal joints hide this**: Ideal `Revolute` has zero radial/axial play and infinite stiffness.
- **Modeling Methods**:
  1. **Compliance Method (Fast & Stable)**: Replace critical hinge `Revolute` with **`Bushing`** ($K_x, K_y, K_z$ radial/axial stiffness, $K_{\theta x}, K_{\theta y}$ tilting stiffness, $K_{\theta z} = 0$). Measure steady-state `DM(M_Tip, M_Target)` and angular error under worst-case operating loads/gravity.
  2. **Explicit Clearance Method**: Model real radial clearance (e.g., `0.05 mm`) between pin and bore solids via `Contact` on only the 1–2 most sensitive hinges.
- **Pass Criterion**: Post-lock steady-state tip position & pointing error within drawing tolerance under all gravity/load cases.

### Failure Mode 5: Structural Overload / Part Failure (零件承受不住)
- **Route A — Rigid Load Extraction -> FEA (Fastest, Do First)**:
  1. Locate worst-case instant (almost always **latching impact peak under 1g-assisted / low-friction / +15% spring**!).
  2. In Adams PostProcessor, export peak joint reactions (`FX, FY, FZ, FM, TX, TY, TZ`) and peak stop contact force as `.csv`/`.tab`.
  3. Apply peak loads to pin bores and stop faces in **CATIA GPS/GAS** or **ANSYS Workbench** -> verify max von Mises stress $\le \sigma_y / \text{SF}$ ($\text{SF} \ge 1.5$).
- **Route B — Adams Flex Coupled Rigid-Flexible Dynamics (For Slender/Thin Arms)**:
  - Required when arms are long/thin/lightweight, since elastic bending both **changes impact peak loads** and **can misalign latch pins**.
  - Export `.mnf` from ANSYS/Nastran -> swap rigid body via `Bodies -> Flexible Bodies -> Adams Flex` -> check dynamic stress and latch alignment.

---

## 5. Post-Run Verification & Numerical Sanity Checklist

Even when a simulation finishes without errors, ALWAYS check these 4 physical sanity indicators before trusting the numbers:
1. **Penetration Sanity**: Max contact penetration depth should be roughly $\le 2\times d_{\max}$ (typically `< 0.2 mm` for metal stops). Penetration `> 1 mm` means `K` is too soft or `Hmax` is too large (tunneling).
2. **Peak Aliasing Check**: Zoom into the impact force pulse in Adams PostProcessor — a physically resolved impact pulse must contain **at least 10–15 output points** across its width. If the peak is a 1-point triangle, increase output `Steps` or shrink `Hmax`.
3. **Zero-Rebound Energy Check**: Check that kinetic energy does not artificially jump upward after impact (if it does, tighten `Error` from `1e-4` to `1e-5` and verify `HHT` is active).
4. **Torque Margin Margin-of-Safety Plot**: Plot `T_drive(t)` vs `|T_resist(t)|` across the entire deployment stroke to confirm no hidden pinch point where net torque nearly hits zero.

---

## 6. Probabilistic Reliability (Adams Insight DOE + Monte Carlo)

Once deterministic nominal + worst-case runs pass:
1. Promote 3–6 dominant uncertain parameters to `Design Variables` ($\mu_{\text{hinge}}$, $K_{\text{spring}}$, $T_{\text{preload}}$, $C_{\text{damper}}$, hinge center tolerance $\Delta x, \Delta y$).
2. Define quantitative pass/fail `Measures`: `M_DEPLOY_OK`, `M_LATCH_OK`, `M_PEAK_IMPACT`, `M_TIP_ERR`.
3. Export to **Adams Insight** (`Design Exploration -> Adams Insight -> Export`):
   - Run **DOE (Screening / Fractional Factorial)** first to identify top sensitivity drivers.
   - Run **Monte Carlo** ($N = 100 \sim 500$ runs, preferably using `BISTOP` or tuned fast contact) -> compute reliability $R = (1 - N_{\text{fail}} / N) \times 100\%$.

---

## 7. Adams Solver Troubleshooting Quick-Reference

| Symptom in `.msg` / PostProcessor | Most Likely Root Cause | First-Line Fix |
| :--- | :--- | :--- |
| `Redundant constraint removed` | Loop/coaxial `Revolute` overconstraint | Swap redundant `Revolute` -> `Cylindrical` / `Spherical` / `Inline` / `Bushing` |
| Instant crash at $t = 0$ (`IC failed`) | Misaligned I/J markers or initial CAD overlap | Clone markers via `relative_to`; ensure $\ge 0.1\text{ mm}$ CAD clearance; start `STEP5` at `0.0d` |
| `Static equilibrium failed` | Clicked Static before Dynamic on free-deploying arm | Run **Dynamic (Transient)** directly — folding mechanisms have no pre-stop static equilibrium |
| `HMIN` / `Corrector failed` during impact | Default `GSTIFF` or overly stiff contact `K` | Switch to **`HHT`** (`Error=1e-4`), lower `K` (e.g. `5e4 -> 2e4`), raise `dmax` (`0.05 -> 0.1`), raise `v_s` |
| `Singular Jacobian` mid-stroke | Zero-mass part or displacement `MOTION` hitting dead center | Assign real mass/inertia; switch toggle drive from `MOTION` to `SFORCE` |
| Force spikes by 1000× or arm flies away | `MMKS` unit mismatch (`density = 7800` or `deg` vs `rad` in `AZ`) | Fix density to `kg/mm^3` (`7.8e-6`); verify `AZ`/`WZ` are in radians |
| Friction torque reads ~0 despite high load | Used `FM(I,J)` instead of `JOINT()` / native friction | Use native Joint Friction or `JOINT(jnt, 0, comp, rm)` reaction force |
