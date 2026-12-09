---
name: adams-mechanism-skill
description: >-
  Assist engineers in inspecting imported CAD mechanism models in MSC/Hexagon Adams View,
  designing reliability verification setups (especially folding/deployable mechanisms from CATIA/SolidWorks),
  generating and statically validating staged Adams View Command Language (.cmd) setup scripts so the user
  can import and click Run, diagnosing Adams Solver (.msg/.log) errors, and evaluating simulation results
  across jamming, latching impact, positioning accuracy, structural load extraction, and worst-case/Monte Carlo.
---

# Adams Mechanism Setup & Reliability Verification Skill

This skill implements an end-to-end **"User imports CAD -> Agent inspects `.cmd` -> Confirm plan -> Generate & validate staged `.cmd` -> User imports & clicks Run -> Agent diagnoses logs & scores reliability"** workflow for MSC/Hexagon Adams View.

## Core Principles

1. **Inspect before prescribing**: Always parse the user's exported `.cmd` file using [inspect_adams_cmd.py](./scripts/inspect_adams_cmd.py) before writing any setup command. Never invent Part, Marker, or Geometry names.
2. **Confirm before scripting**: Present a concise confirmation table (kinematic topology with 3D Gruebler DOF = target & 0 redundancy, actuation, stop/contact pairs, reliability metrics) and batch any missing engineering parameters in a single turn.
3. **Progressive staging (never dump everything into one script)**: Always separate ideal kinematics (`01`), nonlinear reliability physics (`02`), and worst-case/parametric overrides (`03`) so the user verifies `Redundant Constraints = 0` and interference-free motion before adding friction and impact contact.
4. **Validate before delivery**: Run [validate_adams_cmd.py](./scripts/validate_adams_cmd.py) against the user's `model_base.cmd` on every generated `.cmd` script (including patches) and fix all `ERROR`s before handing files to the user. Keep all generated `.cmd` code **and `!` comments** pure ASCII English.
5. **Version-safe `.cmd` generation**: If `model_base.cmd` already contains an entity type or solver block, mirror its exact keyword syntax. For version-sensitive settings (native joint friction, HHT integrator dialog), include an explicit 10-second GUI checklist and remind the user they can click once in GUI and paste the last 10 lines of `aview.log` to align syntax.
6. **Respect CAD geometry limits**: An AI cannot infer unmarked 3D hole axes from raw STEP solids. If hinge Markers are missing, guide the user through the 2-minute Marker prep instead of guessing coordinates.

---

## End-to-End Workflow

### Phase 0: Guide User's 2-Minute Prep (When No `.cmd` File Exists Yet)

If the user has not exported a `.cmd` file from Adams View yet, give them this checklist:

1. **In CAD (e.g., CATIA)**:
   - Place the mechanism in its **exact initial folded state** with **>= 0.1 mm clearance** at all hard stops and latches.
   - Remove cosmetic fasteners; merge rigidly bolted sub-assemblies; record real mass (`kg`) and inertia (`kg·mm^2`, note CATIA `kg·m^2 × 1e6`) via *Measure Inertia*.
   - Export as **STEP AP214 (`.stp`)** (CATIA) or **Parasolid (`.x_t`)** (SolidWorks/NX/Creo) using **pure ASCII English paths and filenames**.
2. **In Adams View**:
   - New Model -> set Units (`MMKS`) and Gravity (`-Y` or `-Z` matching CAD).
   - `File -> Import` the CAD file.
   - Rename key moving Parts to clean ASCII names (e.g., `Base`, `Arm_1`, `Arm_2`, `Latch_Pin`).
   - Drop **Markers** at hinge centers with **Z-axis aligned along the rotation/slide axis** (`M_H1`, `M_H2`, `M_Latch_Axis`) plus tip/target points (`M_Tip`, `M_Target`).
   - Export baseline snapshot: `File -> Export -> Adams View Command File` -> save as `model_base.cmd` and share its path.

---

### Phase 1: Inspect & Understand the Model

Run [inspect_adams_cmd.py](./scripts/inspect_adams_cmd.py) (resolve relative to this `SKILL.md` directory; use `python` or `py -3` on Windows, `python3` on macOS/Linux):

```bash
python3 "<skill_dir>/scripts/inspect_adams_cmd.py" "<path/to/model_base.cmd>"
```

Report back a compact summary covering:
- Model name (e.g., `.MODEL_1`), Units, Gravity vector, Materials, and CAD/Parasolid import files.
- Parts list with exact database paths, mass/inertia status, and exact Solid geometry names (`SOLID1`, etc., required for `contact create`).
- User-placed Markers with coordinates, orientations, and computed **Z-axis unit vectors**.
- Any existing Joints, Motions, Forces, Contacts, or Solver settings.

**Check `Pre-Flight Checks & Blockers` immediately**:
- **Non-ASCII or unsafe names** (spaces/hyphens)? Ask user to rename to ASCII before simulating.
- **Missing or zero mass** on moving rigid parts? Ask which material (`steel`, `aluminum`, `titanium`, custom density in `kg/mm^3`) or explicit CAD mass/inertia (`kg`, `kg·mm^2`) to assign.
- **Missing hinge Markers**? Ask user to drop reference Markers (or provide coordinates & axis vectors) before writing joints.

---

### Phase 2: Confirm Simulation Plan & Missing Inputs (One Turn)

Consult [deployable-reliability-guide.md](./references/deployable-reliability-guide.md) when planning folding/deployable reliability verification. Present a concise confirmation table covering:

1. **Fixed Ground Part(s)**: Which part(s) lock to `ground`.
2. **Joint Topology & Anti-Overconstraint Plan**: Exact joint types (`Revolute`, `Cylindrical`, `Spherical`, `Translational`, `Inline`, `Coupler`, `Bushing`) with a quick **3D Gruebler DOF check** confirming expected DOF and `Redundant Constraints = 0`.
3. **Actuation & Resistive Loads**:
   - Spring-driven: preload torque (`N·mm`), stiffness (`N·mm/rad` or `N·mm/deg`), damping, harness drag.
   - Motion-driven: smooth `STEP5(time, ...)` starting from exact initial angle (`0.0d`). Warn against displacement `MOTION` through over-center toggle dead points.
4. **Stop & Latching Strategy (Two-Track Option)**:
   - **Track 1 (`BISTOP` fast stop)**: Recommended first when validating deployment timing, torque margin, or running Monte Carlo sweeps.
   - **Track 2 (3D `solid_to_solid` Contact)**: Exact `i_geometry_name` vs `j_geometry_name` pairs, Hertzian `K/e/C/dmax`, and joint friction parameters (`pin_radius`, $\mu_s/\mu_d$).
5. **Reliability Verification Targets & Pass Criteria**: Deployment angle/time, torque margin ($\ge 2.0$ aerospace / $\ge 1.5$ industrial), latch lock confirmation, peak stop impact force / tip G-load, steady-state tip error, peak joint reactions for FEA.

If any key engineering numbers are missing, ask for them in one compact bulleted block (Adams version, drive parameters, target angle/time, latch type, load/accuracy allowables) and wait for confirmation before scripting.

---

### Phase 3: Generate & Statically Validate Staged `.cmd` Scripts

Consult [cmd-syntax-cheatsheet.md](./references/cmd-syntax-cheatsheet.md) for verified AVCL syntax, `MMKS` unit consistency (`density` in `kg/mm^3`, `AZ`/`WZ` in radians), and `relative_to` marker cloning.

Generate modular, **pure-ASCII** incremental `.cmd` files in the user's working directory:

1. **`01_base_kinematics.cmd`** (Stage 1 — Verify DOF & interference-free motion):
   - Assign materials/mass properties (`part modify rigid_body mass_properties`).
   - Create paired `AI_MAR_*_I` and `AI_MAR_*_J` markers via `relative_to` cloning (zero assembly error, `AZ = 0` at folded state).
   - Create static-determinate joints (`Redundant Constraints = 0`).
   - Create baseline drive (ideal SFORCE torsion spring or smooth `STEP5` motion) and kinematic measures.
   - End with `model verify model_name = .<MODEL>`.

2. **`02_physics_reliability.cmd`** (Stage 2 — Nonlinear physics & reliability instrumentation):
   - Add joint friction (native syntax if known, `JOINT()` SFORCE fallback, or explicit 10-second GUI checklist — **never** `FM(I,J)`) and cable/harness drag.
   - Add `BISTOP` surrogate stop and/or 3D `solid_to_solid` `contact create` (using verified `SOLID*` paths).
   - Add reliability measures (contact force, joint reaction force, latch pin displacement, tip G-load, tip positioning error `DM`).
   - Include the 3-step **HHT Solver GUI checklist** (`Settings -> Solver -> Dynamics -> Integrator: HHT, Error: 1e-4, Formulation: I3/SI2, Hmax <= 1e-3`).

3. **`03_worst_case_overrides.cmd`** (Stage 3 — Optional worst-case margin & parametric checks):
   - Define `variable create` / `variable modify` overrides for cold/high-friction jamming ($1.5\times \sim 2.0\times$ friction, $-10\% \sim -15\%$ spring, $+1.5\times$ harness drag, 1g opposed/lateral gravity) and hot/low-friction peak impact ($+15\%$ spring, 1g assisted gravity).

#### Mandatory Pre-Delivery Validation Step
Before sending scripts to the user, run [validate_adams_cmd.py](./scripts/validate_adams_cmd.py) against `model_base.cmd`:

```bash
python3 "<skill_dir>/scripts/validate_adams_cmd.py" --base "<path/to/model_base.cmd>" 01_base_kinematics.cmd 02_physics_reliability.cmd
```

Fix every reported `ERROR` (and inspect any `WARNING` such as MMKS density mismatch or abrupt motion law) before delivering the files.

---

### Phase 4A: Handover Checklist & Error Log Diagnosis

Hand validated scripts to the user with this concise **Run Checklist**:
1. Save a backup `.bin` copy of the clean CAD database first (`File -> Save Database As`).
2. Import `01_base_kinematics.cmd` (`File -> Import -> Adams View Command File`).
3. Confirm in the `Model Verify` window: **`Redundant Constraints = 0`** and expected DOF, then run a **Dynamic (Transient)** simulation (NOT Static+Dynamic for free-deploying arms; e.g., `End Time = 2.0`, `Steps = 500`) to verify smooth motion with no CAD penetration.
4. Only after Stage 1 passes, import `02_physics_reliability.cmd`, switch Solver to **`HHT`** (`Error = 1e-4`), increase `Steps` (`2000–5000` for impact), and click **Run**.

#### When the User Reports Solver Failure or Import Errors
Ask for the Adams Solver **`.msg`** file or **`aview.log`** / Command Window error snippet, then run [parse_adams_msg.py](./scripts/parse_adams_msg.py):

```bash
python3 "<skill_dir>/scripts/parse_adams_msg.py" "<path/to/run.msg>"
```

Translate the diagnostic output into:
1. **Plain-language root cause** referencing the exact offending entities (`JOINT/n`, `CONTACT/n`, `.MODEL.AI_...`), detected integrator (`GSTIFF` vs `HHT`), and failure timestamp.
2. A minimal **`patch_XX_<issue>.cmd`** file using `modify` / `attributes` commands (never duplicating `create`!), validated via `validate_adams_cmd.py` before delivery.

---

### Phase 4B: Post-Run Result Review (When Simulation Succeeds)

When the user shares peak values, exported measure `.csv`/`.tab` data, or Adams PostProcessor screenshots after a successful run:
1. **Verify Numerical Sanity First**:
   - Contact penetration `< 2 * dmax` (no tunneling)?
   - Impact pulse sampled by `>= 10` output points (no peak aliasing)?
   - No unphysical post-impact kinetic energy spikes?
2. **Deliver a 5-Dimension Reliability Scorecard**:
   - **Deployment / Jamming**: Achieved target angle & time? Torque margin $\ge 2.0$ (or $\ge 1.5$) even in Stage 3 worst-case?
   - **Impact & Rebound**: Peak stop contact force & tip G-load within allowables?
   - **Latching Engagement**: Did latch pin seat fully before arm rebound?
   - **Positioning Accuracy**: Steady-state post-lock `DM(M_Tip, M_Target)` within tolerance (with `Bushing` compliance)?
   - **Structural Load Extraction**: Summarize peak joint reaction forces/torques (`FX, FY, FZ, FM, TX, TY, TZ`) and peak stop contact load ready for CATIA GPS/GAS or ANSYS static FEA (and flag if slender arm flexibility warrants Adams Flex `.mnf`).
