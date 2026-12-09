---
name: adams-mechanism-skill
description: >-
  High-speed, high-accuracy AI engineering skill for MSC/Hexagon Adams View mechanism modeling and
  reliability verification across any CAD source (SolidWorks, Siemens NX, CATIA, PTC Creo, Inventor,
  Fusion 360). Inspects exported .cmd models with automatic spatial hinge/overconstraint detection,
  compiles unit-consistent staged .cmd scripts deterministically with 3D Gruebler DOF verification
  and static linting, diagnoses Adams Solver (.msg/.log) failures with patch snippets, and
  quantitatively evaluates PostProcessor (.csv/.tab) results for jamming, latching impact, peak
  aliasing, positioning accuracy, and FEA load extraction.
---

# Adams Mechanism Setup & Reliability Verification Skill

This skill implements a **closed-loop, compiler-backed engineering workflow** for MSC/Hexagon Adams View (works with **SolidWorks, Siemens NX, CATIA, PTC Creo, Inventor, Fusion 360**, and **MMKS / MKS / IPS** unit systems):

> **CAD Export -> Adams View 2-Min Prep -> `inspect_adams_cmd.py` (Spatial + Blocker Audit) -> Confirm Plan -> `generate_adams_cmd.py` (3D Gruebler + Deterministic Compile + Auto-Lint) -> User Imports & Runs -> `parse_adams_msg.py` (Log Diagnosis + Patch) / `evaluate_results.py` (Quantitative Scorecard + FEA Loads)**

## Core Principles (Speed & Accuracy First)

1. **Inspect before prescribing**: Always run [inspect_adams_cmd.py](./scripts/inspect_adams_cmd.py) on the user's exported `model_base.cmd`. Never invent Part, Marker, or Geometry names; act immediately on `Pre-Flight Checks & Blockers` (especially gravity/unit mismatch, zero mass, and coaxial hinge alerts).
2. **Compile deterministically — don't hand-type 300 lines of `.cmd` boilerplate**: Prefer writing a compact JSON spec and compiling all 3 staged scripts in milliseconds via [generate_adams_cmd.py](./scripts/generate_adams_cmd.py). This guarantees exact 3D Gruebler DOF checks, zero `MMKS`/`MKS`/`IPS` unit conversion mistakes, exact `deg -> rad` conversions, pure ASCII output, and automatic inline validation via [validate_adams_cmd.py](./scripts/validate_adams_cmd.py).
3. **Confirm before generating**: Present a single concise confirmation table (kinematic topology + 3D Gruebler DOF = target & 0 redundancy, actuation, `BISTOP` vs 3D contact plan, reliability allowables) and batch any missing numbers in one turn.
4. **Progressive staging**: Always separate clean kinematics (`01`), nonlinear physics (`02`), and worst-case overrides (`03`). Never dump friction and 3D contact into a model before verifying `Redundant Constraints = 0`.
5. **Validate every `.cmd` before delivery**: Even for manual edits or Stage 4 patch scripts, always run [validate_adams_cmd.py](./scripts/validate_adams_cmd.py) with `--base model_base.cmd` and eliminate all `ERROR`s before handing files to the user.
6. **Quantify results — don't eyeball plots**: Whenever the user exports Adams PostProcessor `.csv`/`.tab` data, run [evaluate_results.py](./scripts/evaluate_results.py) to compute exact deployment time, rebound, impact peak aliasing (`< 10 pts` check), latch engagement, steady-state error, and simultaneous FEA peak loads.

---

## End-to-End Workflow

### Phase 0: 2-Minute Multi-CAD & Adams View Prep (When No `.cmd` Exists Yet)

Guide the user based on their CAD tool (see [deployable-reliability-guide.md](./references/deployable-reliability-guide.md) for CAD-specific export settings):

1. **In CAD (SolidWorks / Siemens NX / CATIA / PTC Creo / Inventor / Fusion 360)**:
   - Place the mechanism in its **exact initial state** (e.g., folded/retracted) with **>= 0.1 mm clearance** at all stops/latches.
   - Suppress cosmetic fasteners; merge rigidly bolted sub-parts; record real mass & inertia (`kg`, `kg·mm^2` or `kg·m^2`) from CAD Mass/Inertia Properties.
   - Export with **pure ASCII English paths and filenames**:
     - **SolidWorks / Siemens NX / Creo**: prefer **Parasolid (`.x_t`)** (native Adams geometry kernel — zero translation loss) or STEP AP214.
     - **CATIA / Inventor / Fusion 360**: export **STEP AP214 (`.stp`)**.
2. **In Adams View**:
   - New Model -> set Units (`MMKS` / `MKS` / `IPS`) and Gravity vector matching CAD (in `MMKS`, gravity is `9806.65 mm/s^2`, NOT `9.81`!).
   - `File -> Import` the CAD file; rename moving Parts to clean ASCII names (`Base`, `Arm_1`, `Arm_2`, `Latch_Pin`).
   - Drop **Markers** at hinge/slide centers with **Z-axis aligned along the rotation/slide axis** (`M_H1`, `M_H2`, `M_Latch_Axis`) plus tip/target points (`M_Tip`, `M_Target`).
   - Export baseline snapshot: `File -> Export -> Adams View Command File` -> save as `model_base.cmd`.

---

### Phase 1: High-Speed Model & Spatial Topology Inspection

Run [inspect_adams_cmd.py](./scripts/inspect_adams_cmd.py) (use `python` or `py -3` on Windows, `python3` on macOS/Linux):

```bash
python3 "<skill_dir>/scripts/inspect_adams_cmd.py" "<path/to/model_base.cmd>"
```
*(Optional: pass `--emit-spec` to generate a pre-populated starter JSON skeleton for Phase 3.)*

Report a crisp summary covering:
- Model name, detected Unit System (`MMKS`/`MKS`/`IPS`), Gravity vector, Materials, and CAD/Parasolid import files.
- **Pre-Flight Checks & Blockers**: flag any gravity/unit mismatch, non-ASCII/unsafe names, missing or zero-mass parts, or missing user Markers immediately.
- **Spatial Topology Hints**: highlight auto-detected **co-located marker pairs** (ready-to-connect mating hinges) and **coaxial bearing warnings** (`Revolute + Cylindrical` required).
- Exact Parts, Solid geometry paths (`SOLID1`, etc.), and Markers with computed 3-1-3 Euler **Z-axis unit vectors**.

---

### Phase 2: Confirm Simulation Plan & Batch Missing Inputs

Consult [deployable-reliability-guide.md](./references/deployable-reliability-guide.md) and present one concise confirmation table:

1. **Fixed Ground Part(s)**: Which part(s) lock to `ground`.
2. **Joint Topology & 3D Gruebler DOF Check**: Exact joint types (`fixed`, `revolute`, `cylindrical`, `spherical`, `translational`, `hooke`, `planar`, `inline`, `inplane`, `coupler`, `bushing`) verifying $\text{DOF} = 6 N_{\text{moving}} - \sum c_i = \text{target}$ with **`Redundant Constraints = 0`**.
3. **Actuation & Resistive Loads**: Torsion/linear spring parameters (preload, stiffness, damping, harness drag) or smooth `STEP5` motion law (never use displacement `MOTION` across over-center toggle dead points).
4. **Two-Track Stop & Contact Plan**:
   - **Track 1 (`BISTOP` fast stop)**: Recommended first for deployment dynamics, torque margin, and fast Adams Insight Monte Carlo sweeps.
   - **Track 2 (3D `solid_to_solid` Contact)**: Exact `SOLID*` pairs, Hertzian `K/e/C/dmax`, and joint friction (`pin_radius`, $\mu_s/\mu_d$).
5. **Reliability Allowables**: Target angle/time, torque margin ($\ge 2.0$ aerospace / $\ge 1.5$ industrial), max impact force, latch lock travel, tip error tolerance, max shock G-load.

Ask for any missing numbers in one compact bulleted list and wait for user confirmation.

---

### Phase 3: Deterministic Staged `.cmd` Compilation & Auto-Validation

Consult [cmd-syntax-cheatsheet.md](./references/cmd-syntax-cheatsheet.md) for any custom AVCL expressions.

#### Fast-Path (Recommended — 100% Syntax & Unit Safe)
Write a concise JSON engineering spec (`setup_spec.json`, e.g. via `--emit-spec`) and compile + validate all 3 staged scripts in a single command:

```bash
python3 "<skill_dir>/scripts/generate_adams_cmd.py" setup_spec.json \
  --base "<path/to/model_base.cmd>" \
  --out-dir "<output_dir>"
```

This automatically:
- Runs the **3D Gruebler DOF & coaxial overconstraint analyzer**;
- Converts all units (`N·m -> N·mm`, `deg -> rad`, `kg·m^2 -> kg·mm^2`, material densities in `kg/mm^3` / `kg/m^3` / `lbm/in^3`);
- Emits pure-ASCII **`01_base_kinematics.cmd`**, **`02_physics_reliability.cmd`**, and **`03_worst_case_overrides.cmd`** (Cold/Jamming, Hot/Peak-Impact, Multi-Orientation Gravity templates);
- Runs **`validate_adams_cmd.py`** inline against `model_base.cmd`!

#### Custom / Manual `.cmd` Edits or Patches
Whenever you hand-edit a `.cmd` file or author a custom `patch_XX_<issue>.cmd` (using `modify` / `attributes`, never duplicating `create`), validate it before delivering:

```bash
python3 "<skill_dir>/scripts/validate_adams_cmd.py" --base "<path/to/model_base.cmd>" 01_base_kinematics.cmd 02_physics_reliability.cmd
```

---

### Phase 4A: Run Checklist & Automated Log Diagnosis

Hand validated scripts to the user with this concise **Run Checklist**:
1. Save a backup `.bin` copy of the clean CAD database first (`File -> Save Database As`).
2. Import `01_base_kinematics.cmd` (`File -> Import -> Adams View Command File`).
3. Confirm in `Model Verify`: **`Redundant Constraints = 0`** and expected DOF, then run **Dynamic (Transient)** directly (NOT Static+Dynamic for free-deploying mechanisms; e.g. `End Time = 2.0`, `Steps = 500`).
4. Only after Stage 1 passes cleanly, import `02_physics_reliability.cmd`, configure Solver via GUI (`Settings -> Solver -> Dynamics -> Integrator: HHT, Error: 1e-4, Formulation: I3/SI2, Hmax <= 1e-3`), set `Steps = 2000–5000`, and click **Run**.

#### When Solver Fails or Import Errors Occur
Ask for the Adams Solver `.msg` file or `aview.log` snippet and run [parse_adams_msg.py](./scripts/parse_adams_msg.py):

```bash
python3 "<skill_dir>/scripts/parse_adams_msg.py" "<path/to/run.msg>"
```

Translate the output into:
1. Exact root cause (citing offending `JOINT/n`, `CONTACT/n`, `.MODEL.*`, detected integrator `GSTIFF` vs `HHT`, and crash timestamp).
2. A minimal validated **`patch_XX_<issue>.cmd`** using `modify`/`attributes` (leverage the auto-generated patch snippet when applicable).

---

### Phase 4B: Quantitative Post-Run Evaluation & FEA Load Extraction

When a run succeeds, ask the user to export their key Measures from Adams PostProcessor as `.csv` or `.tab` (`File -> Export -> Table`), then run [evaluate_results.py](./scripts/evaluate_results.py):

```bash
python3 "<skill_dir>/scripts/evaluate_results.py" "<path/to/results.csv>" \
  --target-deg 180 --max-time 2.0 --max-impact 1500 --latch-threshold 5.0 --max-tip-err 0.2 --max-g 25
```

Deliver:
1. **Numerical Sanity Verdict**: Flag any **peak aliasing** (`pulse_samples < 10`), excessive penetration (`> 2 * dmax`), or unphysical energy jump.
2. **5-Dimension Reliability Scorecard**: Deployment/Jamming, Latching Impact & Rebound, Latch Engagement (catching bounce-out), Steady-State Positioning Accuracy, and Tip Shock G-Load.
3. **Simultaneous FEA Peak Load Table**: Ready to import into **ANSYS, Abaqus, Nastran, SolidWorks Simulation, CATIA GPS/GAS, or Creo Simulate** (and recommend Adams Flex `.mnf` if slender arms exhibit significant dynamic bending).
