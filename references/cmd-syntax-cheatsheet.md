# Adams View Command Language (`.cmd`) Syntax Cheatsheet

Verified reference for generating clean, incremental, version-safe `.cmd` setup scripts for MSC/Hexagon Adams View (2018–2025+).

---

## 1. General Rules & MMKS Unit Consistency

- **Comments**: Start with `!` — **always use pure ASCII English** even in comments (avoids encoding errors on Windows GBK Adams installs).
- **Line continuation**: End continued lines with `&` (never leave `&` on the last line of a file or omit `&` before a parameter line).
- **Database paths**: Always use full dot-prefixed paths: `.MODEL_NAME.PART_NAME.OBJECT_NAME`.
- **Units in expressions**: Angles in command parameters use `d` suffix (e.g., `90.0d`, `180.0d`) when angle unit is degrees. Inside Adams Solver functions (`AZ`, `WZ`, `BISTOP`, `IMPACT`), angular quantities are ALWAYS in **radians** (`rad`, `rad/s`)! Multiply by `RTOD` (`57.2957795`) to display degrees, or `DTOR` to convert degrees to radians.
- **No non-ASCII or spaces**: Model, Part, Marker, Geometry, Joint, Contact, Variable, and file paths MUST be ASCII `[A-Za-z_][A-Za-z0-9_]*`.
- **Idempotency convention**: Prefix all AI-generated entities cleanly (`AI_MAR_`, `AI_JNT_`, `AI_JPRIM_`, `AI_MOT_`, `AI_SPR_`, `AI_TRQ_`, `AI_BUSH_`, `AI_CNT_`, `AI_MEA_`, `DV_`) so they never collide with CAD-imported names and are easy to modify or toggle off.

### Multi-Unit Quick-Reference Table (`MMKS` / `MKS` / `IPS`)
> **Fast-Path Tip**: Using `scripts/generate_adams_cmd.py` performs all `MMKS` / `MKS` / `IPS` unit conversions (`N·m -> N·mm`, `kg·m^2 -> kg·mm^2`, `deg -> rad`, material density) automatically with zero arithmetic errors!

| Quantity | `MMKS` (Most CAD) | `MKS` (SI) | `IPS` (Imperial) | Pitfall Warning |
| :--- | :---: | :---: | :---: | :--- |
| Length / `dmax` | `mm` | `m` | `in` | `0.05 mm` = `5e-5 m` |
| Mass | `kg` | `kg` | `lbm` | Adams handles `F=m*a` scaling internally |
| Force | `N` | `N` | `lbf` | — |
| Gravity | **`9806.65`** `mm/s^2` | `9.80665` `m/s^2` | `386.0886` `in/s^2` | Never enter `9.81` in `MMKS`! |
| Torque / Moment | **`N·mm`** (`1 N·m = 1000`) | `N·m` | `lbf·in` | Watch 1000× factor vs `MKS`! |
| **Material Density** | **`kg/mm^3`** (Steel `7.801e-6`, Al `2.74e-6`) | `kg/m^3` (`7801`) | `lbm/in^3` (`0.282`) | **NEVER enter `7800` in `MMKS`!** |
| Young's Modulus | `N/mm^2` (`MPa`, Steel `2.07e5`) | `Pa` (`2.07e11`) | `psi` (`3.0e7`) | — |
| **Inertia (`Ixx/Iyy/Izz`)** | **`kg·mm^2`** (`1 kg·m^2 = 1e6`) | `kg·m^2` | `lbm·in^2` | CATIA often outputs `kg·m^2`! |
| SFORCE Rot. Stiffness (`AZ`) | `N·mm/rad` (`×57.2958` from `/deg`) | `N·m/rad` | `lbf·in/rad` | `AZ` & `WZ` are ALWAYS radians! |
| Contact `K` / `C` / `v_s` | `5e4` / `30` / `1.0 mm/s` | `5e7` / `3e4` / `0.001 m/s` | `1e5` / `50` / `0.04 in/s` | Scale `K` & `dmax` with length unit! |

---

## 2. Materials & Mass Properties

### Create a custom material (MMKS density in `kg/mm^3`!)
```cmd
material create &
   material_name = .MODEL_1.AL7075_T6 &
   density = 2.81e-6 &
   youngs_modulus = 7.17e4 &
   poissons_ratio = 0.33
```

### Assign material (Adams computes mass/inertia from watertight solid geometry)
```cmd
part modify rigid_body mass_properties &
   part_name = .MODEL_1.Arm_1 &
   material_type = .MODEL_1.aluminum
! Check inspect_adams_cmd.py output to confirm whether built-in materials live
! under .MODEL_1.aluminum or .materials.aluminum.
```

### Assign explicit mass & inertia from CATIA Inertia Measure
> **Caution**: Ensure `ixx/iyy/izz` are converted to **`kg·mm^2`** about the part's CM marker axes! If CATIA gave principal inertia axes, orient the CM marker accordingly or verify products of inertia (`ixy`, `izx`, `iyz`).
```cmd
part modify rigid_body mass_properties &
   part_name = .MODEL_1.Arm_1 &
   mass = 1.25 &
   center_of_mass_marker = .MODEL_1.Arm_1.cm &
   ixx = 4.5e4 &
   iyy = 4.2e4 &
   izz = 3.8e3
```

---

## 3. Markers (Reference Frames) & `AZ(I, J)` Safety

Adams joints, rotational springs, and motions act about the **Marker Z-axis**.
- `orientation` uses **Body-fixed 3-1-3 (Z-X-Z) Euler angles** `(\psi, \theta, \phi)`.
- Local Z-axis in the reference frame: `Z = (sin(\psi)sin(\theta), -cos(\psi)sin(\theta), cos(\theta))`:
  - `+Z`: `(0.0d, 0.0d, 0.0d)` | `-Z`: `(0.0d, 180.0d, 0.0d)`
  - `-Y`: `(0.0d, 90.0d, 0.0d)` | `+Y`: `(180.0d, 90.0d, 0.0d)`
  - `+X`: `(90.0d, 90.0d, 0.0d)` | `-X`: `(-90.0d, 90.0d, 0.0d)`

### Zero-Error Marker Cloning via `relative_to` (Strongly Preferred!)
If the user placed `.MODEL_1.Base.M_Hinge_1`, clone its exact position and Z-axis onto both mating parts with `relative_to` — **zero Euler-angle conversion risk and zero initial assembly misalignment**:

```cmd
marker create &
   marker_name = .MODEL_1.Arm_1.AI_MAR_H1_I &
   location = 0.0, 0.0, 0.0 &
   orientation = 0.0d, 0.0d, 0.0d &
   relative_to = .MODEL_1.Base.M_Hinge_1

marker create &
   marker_name = .MODEL_1.Base.AI_MAR_H1_J &
   location = 0.0, 0.0, 0.0 &
   orientation = 0.0d, 0.0d, 0.0d &
   relative_to = .MODEL_1.Base.M_Hinge_1
```

### `AZ(I, J)` Sign & ±180° Folding Safety Note
- Because `AI_MAR_H1_I` and `AI_MAR_H1_J` are identical at $t = 0$, **`AZ(I, J) = 0.0` at the folded initial state**. This avoids the ambiguous `±pi` branch selection at $t = 0$ (never initialize a joint near `±180°`).
- Verify deployment direction using the **right-hand rule around `+Z`**: if the arm deploys in the **negative Z** rotation direction, either rotate both `I` and `J` markers `180°` about X (flipping Z) or invert the signs in your spring/stop expressions.

---

## 4. Kinematic Joints (Anti-Overconstraint Set)

### Fixed Joint (0 DOF — removes 6 DOF; lock base to ground or rigidly join parts)
```cmd
constraint create joint fixed &
   joint_name = .MODEL_1.AI_JNT_FIX_BASE &
   i_marker_name = .MODEL_1.Base.AI_MAR_BASE_I &
   j_marker_name = .MODEL_1.ground.AI_MAR_BASE_J
```

### Revolute Joint (1 DOF — removes 5 DOF; rotation about Z-axis)
```cmd
constraint create joint revolute &
   joint_name = .MODEL_1.AI_JNT_REV_H1 &
   i_marker_name = .MODEL_1.Arm_1.AI_MAR_H1_I &
   j_marker_name = .MODEL_1.Base.AI_MAR_H1_J
```

### Cylindrical Joint (2 DOF — removes 4 DOF; rotation + slide along Z; anti-overconstraint coaxial mate)
```cmd
constraint create joint cylindrical &
   joint_name = .MODEL_1.AI_JNT_CYL_H1B &
   i_marker_name = .MODEL_1.Arm_1.AI_MAR_H1B_I &
   j_marker_name = .MODEL_1.Base.AI_MAR_H1B_J
```

### Translational Joint (1 DOF — removes 5 DOF; slide along Z-axis, e.g., latch pin)
```cmd
constraint create joint translational &
   joint_name = .MODEL_1.AI_JNT_TRA_LATCH &
   i_marker_name = .MODEL_1.Latch_Pin.AI_MAR_PIN_I &
   j_marker_name = .MODEL_1.Arm_1.AI_MAR_PIN_J
```

### Spherical Joint (3 DOF — removes 3 DOF; eliminates spatial loop overconstraints)
```cmd
constraint create joint spherical &
   joint_name = .MODEL_1.AI_JNT_SPH_LINK &
   i_marker_name = .MODEL_1.Link_1.AI_MAR_L1_I &
   j_marker_name = .MODEL_1.Arm_2.AI_MAR_L1_J
```

### Universal / Hooke Joint (2 DOF — removes 4 DOF) & Planar Joint (3 DOF — removes 3 DOF)
```cmd
constraint create joint hooke &
   joint_name = .MODEL_1.AI_JNT_HOOKE_1 &
   i_marker_name = .MODEL_1.Link_1.AI_MAR_U1_I &
   j_marker_name = .MODEL_1.Arm_1.AI_MAR_U1_J

constraint create joint planar &
   joint_name = .MODEL_1.AI_JNT_PLN_1 &
   i_marker_name = .MODEL_1.Slider.AI_MAR_P1_I &
   j_marker_name = .MODEL_1.Base.AI_MAR_P1_J
```

### Primitive Joints (`inline`: removes 2 DOF; `inplane`: removes 1 DOF; `parallel_axes`: removes 2 DOF)
```cmd
constraint create primitive_joint inline &
   jprim_name = .MODEL_1.AI_JPRIM_INL_1 &
   i_marker_name = .MODEL_1.Link_2.AI_MAR_L2_I &
   j_marker_name = .MODEL_1.Arm_2.AI_MAR_L2_J

constraint create primitive_joint inplane &
   jprim_name = .MODEL_1.AI_JPRIM_INP_1 &
   i_marker_name = .MODEL_1.Link_2.AI_MAR_L3_I &
   j_marker_name = .MODEL_1.Base.AI_MAR_L3_J
```

### Coupler Complex Joint (Synchronized Dual-Wing / Gear-Linked Deployment!)
Enforces `scale_1 * q_1 + scale_2 * q_2 = 0` across two revolute or translational joints (e.g., `scales = 1.0, 1.0` for opposite rotation or `1.0, -1.0` for identical rotation):
```cmd
constraint create complex_joint coupler &
   coupler_name = .MODEL_1.AI_CPL_SYNC &
   joint_name = .MODEL_1.AI_JNT_REV_H1, .MODEL_1.AI_JNT_REV_H2 &
   type_of_freedom = rotational, rotational &
   scales = 1.0, -1.0
```

---

## 5. Motions (Kinematic Drives)

Always use `STEP` (C1 cubic) or `STEP5` (C2 quintic smooth) starting at the **exact initial joint displacement** (`0.0d` when I & J are aligned) to avoid infinite acceleration at $t = 0$:

```cmd
constraint create motion_generator &
   motion_name = .MODEL_1.AI_MOT_DEPLOY &
   joint_name = .MODEL_1.AI_JNT_REV_H1 &
   type_of_freedom = rotational &
   time_derivative = displacement &
   function = "STEP5(time, 0.0, 0.0d, 2.0, 180.0d)"
```
*(For translational joints: `type_of_freedom = translational`, e.g., `function = "STEP5(time, 0.0, 0.0, 1.5, 50.0)"`. **Never** drive an over-center toggle lock through its dead center with a displacement motion — switch to a torque/force drive!)*

---

## 6. Forces, Springs, `BISTOP` End-Stops & Bushings

### Universal Version-Proof Torsion Spring + Damper + Harness Drag via SFORCE (Recommended!)
Works in **100% of Adams versions** with transparent units (`AZ` in **rad**, `WZ` in **rad/s**, torque in **`N·mm`**):

```cmd
! T = T_preload - K * AZ(I,J) - C * WZ(I,J) - T_drag * STEP(WZ(I,J), -0.05, -1.0, 0.05, 1.0)
! Example: Preload = 3000 N*mm, K = 500 N*mm/rad, C = 80 N*mm*s/rad, Harness drag = 200 N*mm
force create direct single_component_force &
   single_component_force_name = .MODEL_1.AI_TRQ_SPRING_H1 &
   action_only = off &
   type_of_freedom = rotational &
   i_marker_name = .MODEL_1.Arm_1.AI_MAR_H1_I &
   j_marker_name = .MODEL_1.Base.AI_MAR_H1_J &
   function = "3000.0 - 500.0 * AZ(.MODEL_1.Arm_1.AI_MAR_H1_I, .MODEL_1.Base.AI_MAR_H1_J) - 80.0 * WZ(.MODEL_1.Arm_1.AI_MAR_H1_I, .MODEL_1.Base.AI_MAR_H1_J) - 200.0 * STEP(WZ(.MODEL_1.Arm_1.AI_MAR_H1_I, .MODEL_1.Base.AI_MAR_H1_J), -0.05, -1.0, 0.05, 1.0)"
```

### Fast Surrogate Angular / Linear End-Stop via `BISTOP` (Recommended for Stage 1.5 & Monte Carlo!)
`BISTOP(x, xdot, x1, x2, k, e, cmax, d)` applies zero torque between `x1` and `x2`, positive restoring torque for `x < x1`, and negative restoring torque for `x > x2`. It has **zero CAD-facet noise** and runs **50–100x faster** than 3D solid-to-solid contact!
- For rotational `AZ`/`WZ`, **ALL arguments `x1, x2, d` MUST be in radians** (`180 deg = 3.14159265 rad`, `0.1 deg = 0.001745 rad`).

```cmd
! Angular stops at -1 deg (-0.0175 rad) and +180 deg (3.14159 rad)
force create direct single_component_force &
   single_component_force_name = .MODEL_1.AI_TRQ_BISTOP_H1 &
   action_only = off &
   type_of_freedom = rotational &
   i_marker_name = .MODEL_1.Arm_1.AI_MAR_H1_I &
   j_marker_name = .MODEL_1.Base.AI_MAR_H1_J &
   function = "BISTOP(AZ(.MODEL_1.Arm_1.AI_MAR_H1_I, .MODEL_1.Base.AI_MAR_H1_J), WZ(.MODEL_1.Arm_1.AI_MAR_H1_I, .MODEL_1.Base.AI_MAR_H1_J), -0.0175, 3.14159, 5.0e7, 1.5, 2.0e5, 0.002)"
```

### Translational Spring-Damper (e.g., Latch Pin Spring)
```cmd
force create element_like translational_spring_damper &
   spring_damper_name = .MODEL_1.AI_TSPR_LATCH &
   i_marker_name = .MODEL_1.Latch_Pin.AI_MAR_PIN_I &
   j_marker_name = .MODEL_1.Arm_1.AI_MAR_PIN_J &
   stiffness = 2.5 &
   damping = 0.05 &
   preload = 15.0
```

### Six-DOF Bushing (Bearing Compliance & Positioning Accuracy)
```cmd
force create element_like bushing &
   bushing_name = .MODEL_1.AI_BUSH_H1 &
   i_marker_name = .MODEL_1.Arm_1.AI_MAR_H1_I &
   j_marker_name = .MODEL_1.Base.AI_MAR_H1_J &
   stiffness = 1.0e5, 1.0e5, 5.0e4 &
   damping = 50.0, 50.0, 25.0 &
   tstiffness = 1.0e7, 1.0e7, 0.0 &
   tdamping = 100.0, 100.0, 0.0
! tstiffness Z = 0.0 leaves hinge free to rotate around Z while capturing radial/axial/tilt play!
```

---

## 7. Solid-to-Solid Contact (Real Limit Stops, Latch Pin Engagement, Clearance)

```cmd
contact create &
   contact_name = .MODEL_1.AI_CNT_STOP_1 &
   type = solid_to_solid &
   i_geometry_name = .MODEL_1.Arm_1.SOLID1 &
   j_geometry_name = .MODEL_1.Base.SOLID1 &
   stiffness = 5.0e4 &
   damping = 30.0 &
   exponent = 1.5 &
   dmax = 0.05 &
   coulomb_friction = on &
   mu_static = 0.20 &
   mu_dynamic = 0.15 &
   stiction_transition_velocity = 1.0 &
   friction_transition_velocity = 10.0
```
- **Always verify exact geometry paths** (`SOLID1`, `SOLID2`, etc.) from `inspect_adams_cmd.py`!
- Never pair two geometries belonging to the same part, and ensure $\ge 0.1\text{ mm}$ initial clearance in CAD at $t = 0$.

---

## 8. Measures & Design Variables

### Function & Object Measures (Reliability Metrics)
```cmd
! 1. Deployment angle in degrees
measure create function &
   measure_name = .MODEL_1.AI_MEA_DEPLOY_DEG &
   function = "AZ(.MODEL_1.Arm_1.AI_MAR_H1_I, .MODEL_1.Base.AI_MAR_H1_J) * RTOD" &
   units = angle

! 2. Point-to-point positioning error or latch travel (mm)
measure create function &
   measure_name = .MODEL_1.AI_MEA_TIP_ERR &
   function = "DM(.MODEL_1.Arm_2.M_Tip, .MODEL_1.ground.M_Target)" &
   units = length

! 3. Tip peak shock acceleration in G's (MMKS: divide mm/s^2 by 9806.65)
measure create function &
   measure_name = .MODEL_1.AI_MEA_TIP_G &
   function = "ACCM(.MODEL_1.Arm_2.M_Tip) / 9806.65" &
   units = no_units

! 4. Joint reaction force magnitude (N) for structural FEA load extraction
measure create object &
   measure_name = .MODEL_1.AI_MEA_JNT_FORCE &
   object = .MODEL_1.AI_JNT_REV_H1 &
   characteristic = force &
   component = mag_component

! 5. Contact impact force magnitude (N)
measure create object &
   measure_name = .MODEL_1.AI_MEA_CNT_FORCE &
   object = .MODEL_1.AI_CNT_STOP_1 &
   characteristic = force &
   component = mag_component
```

### Design Variables (For Worst-Case Overrides & Adams Insight Monte Carlo)
```cmd
variable create &
   variable_name = .MODEL_1.DV_MU_FRIC &
   real_value = 0.15 &
   range = 0.08, 0.30

variable create &
   variable_name = .MODEL_1.DV_SPRING_PRELOAD &
   real_value = 3000.0 &
   range = 2550.0, 3450.0
```
*(Reference design variables inside SFORCE/motion functions using `(eval(.MODEL_1.DV_SPRING_PRELOAD))`, or directly as `.MODEL_1.DV_MU_FRIC` in numeric command parameters.)*

---

## 9. Verification & Version-Sensitive Blocks

### Model Verify (Always put at the end of Stage 1 script)
```cmd
model verify &
   model_name = .MODEL_1
```

### Joint Friction (Version-Sensitive — Read Carefully!)
> **CRITICAL PITFALL**: **NEVER** use `FM(I, J)` inside an SFORCE to model joint friction! In Adams Solver, `FM(I, J)` measures only *applied* forces (springs/SFORCEs), **NOT** joint constraint reaction forces!

Choose one of these two **physically valid** approaches:
1. **Option A — Native Adams Joint Friction (Recommended; most accurate & no algebraic loop)**:
   - If `inspect_adams_cmd.py` found an existing `friction create` block in the user's `.cmd`, mirror its exact syntax.
   - Otherwise, give the user the 10-second GUI step: *Right-click Joint -> Modify -> click Friction icon -> enter `Mu Static`, `Mu Dynamic`, `Pin Radius`, `Reaction Arm`, `Bending Reaction Arm`*, and copy the generated lines from `aview.log` to script all remaining joints cleanly.
2. **Option B — Scripted Friction Torque SFORCE using `JOINT()` Constraint Reaction (100% Version-Proof Fallback)**:
   - Use `JOINT(joint_name, jflag, comp, rm)` where `jflag = 0` (I-marker), `comp`: `1=FM, 2=FX, 3=FY, 4=FZ, 5=TM, 6=TX, 7=TY, 8=TZ`, and `rm` = J-marker (local hinge frame).
   - Radial normal load on pin: `SQRT(JOINT(.MODEL_1.AI_JNT_REV_H1, 0, 2, .MODEL_1.Base.AI_MAR_H1_J)**2 + JOINT(.MODEL_1.AI_JNT_REV_H1, 0, 3, .MODEL_1.Base.AI_MAR_H1_J)**2)`.
   - Axial thrust load on washer face: `ABS(JOINT(.MODEL_1.AI_JNT_REV_H1, 0, 4, .MODEL_1.Base.AI_MAR_H1_J))`.
   - **Algebraic-loop caution**: Because torque depends on joint reaction, use a gentle velocity transition (`0.05 rad/s` or larger) in `STEP(WZ, -0.05, -1.0, 0.05, 1.0)` so the HHT corrector stays smooth!

```cmd
! Scripted pin friction fallback: T_f = -mu * R_pin * F_radial * STEP(WZ, -0.05, -1, 0.05, 1)
! Example: mu = 0.20, R_pin = 4.0 mm (Note: verify radial load magnitude in PostProcessor)
force create direct single_component_force &
   single_component_force_name = .MODEL_1.AI_TRQ_FRIC_H1 &
   action_only = off &
   type_of_freedom = rotational &
   i_marker_name = .MODEL_1.Arm_1.AI_MAR_H1_I &
   j_marker_name = .MODEL_1.Base.AI_MAR_H1_J &
   function = "-0.20 * 4.0 * SQRT(JOINT(.MODEL_1.AI_JNT_REV_H1, 0, 2, .MODEL_1.Base.AI_MAR_H1_J)**2 + JOINT(.MODEL_1.AI_JNT_REV_H1, 0, 3, .MODEL_1.Base.AI_MAR_H1_J)**2) * STEP(WZ(.MODEL_1.Arm_1.AI_MAR_H1_I, .MODEL_1.Base.AI_MAR_H1_J), -0.05, -1.0, 0.05, 1.0)"
```

### Solver HHT Integrator Settings (Version-Sensitive!)
Always provide the explicit 3-step GUI checklist alongside Stage 2:
1. `Settings -> Solver -> Dynamics`
2. Set **Integrator = `HHT`**, **Error = `1.0e-4`**, **Hmax = `1.0e-3`** (shrink to `1.0e-4` around sharp impacts)
3. Set **Formulation = `I3`** (smooth positions/forces) or **`SI2`** (sharper impact accelerations/velocities)
- To automate in `.cmd` for the user's exact Adams build, have them click it once in GUI and paste the last 10 lines of `aview.log`.

---

## 10. Patch / `modify` & Debug Isolation Commands (Phase 4)

When fixing a solver failure, **NEVER duplicate objects with `create`** — always emit a small `patch_XX_<issue>.cmd` using `modify` or `attributes`:

```cmd
! Soften stiff contact / raise damping after HMIN crash
contact modify &
   contact_name = .MODEL_1.AI_CNT_STOP_1 &
   stiffness = 2.0e4 &
   damping = 40.0 &
   dmax = 0.10

! Update SFORCE expression (e.g., widen stiction transition velocity)
force modify direct single_component_force &
   single_component_force_name = .MODEL_1.AI_TRQ_SPRING_H1 &
   function = "2550.0 - 500.0 * AZ(.MODEL_1.Arm_1.AI_MAR_H1_I, .MODEL_1.Base.AI_MAR_H1_J) - 80.0 * WZ(.MODEL_1.Arm_1.AI_MAR_H1_I, .MODEL_1.Base.AI_MAR_H1_J)"

! Override Design Variable for Worst-Case run
variable modify &
   variable_name = .MODEL_1.DV_MU_FRIC &
   real_value = 0.30

! Temporarily deactivate a suspect contact, motion, or force during debugging
contact attributes &
   contact_name = .MODEL_1.AI_CNT_STOP_1 &
   active = off

constraint attributes &
   constraint_name = .MODEL_1.AI_MOT_DEPLOY &
   active = off

force attributes &
   force_name = .MODEL_1.AI_TRQ_FRIC_H1 &
   active = off
```
