#!/usr/bin/env python3
"""
Deterministic, high-speed Staged Adams View (.cmd) Compiler & 3D Gruebler DOF Analyzer.

Instead of hand-typing hundreds of lines of error-prone AVCL syntax, pass a compact JSON
engineering spec + `--base model_base.cmd` to generate all 3 pure-ASCII, unit-consistent,
pre-validated staged scripts in milliseconds:
  - 01_base_kinematics.cmd     (materials/mass, relative_to I/J markers, joints, STEP5/ideal drive, verify)
  - 02_physics_reliability.cmd (SFORCE springs/drag, BISTOP/3D contacts, JOINT() friction, bushings, measures)
  - 03_worst_case_overrides.cmd (Design Variable worst-case jamming / peak-impact / multi-gravity overrides)

Built-in engineering safeguards:
  1. Automatic 3D Gruebler DOF & coaxial overconstraint analysis BEFORE writing files
  2. Automatic MMKS / MKS / IPS unit conversion (deg->rad, N*m->N*mm, kg*m^2->kg*mm^2, density kg/mm^3)
  3. Built-in aerospace/industrial material library (steel, al6061, al7075, ti6al4v, stainless_304, bronze, pom, cfrp)
  4. Automatic post-generation validation via `validate_adams_cmd.py` against `model_base.cmd`

Zero external dependencies (Python 3.8+ standard library only).
"""

import argparse
import json
import math
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from inspect_adams_cmd import inspect_cmd_file, split_db_path  # noqa: E402
from validate_adams_cmd import validate_scripts  # noqa: E402


JOINT_CONSTRAINTS = {
    "fixed": 6,
    "revolute": 5,
    "translational": 5,
    "cylindrical": 4,
    "hooke": 4,
    "universal": 4,
    "spherical": 3,
    "planar": 3,
    "inline": 2,
    "inplane": 1,
    "parallel_axes": 2,
    "perpendicular": 1,
    "orientation": 3,
    "coupler": 1,
    "bushing": 0,
}

PRIMITIVE_JOINTS = {"inline", "inplane", "parallel_axes", "perpendicular", "orientation"}

# Material library in SI (density kg/m^3, Young's modulus MPa = N/mm^2, Poisson ratio)
MATERIAL_LIBRARY_SI = {
    "steel": (7801.0, 2.07e5, 0.29),
    "stainless_304": (7930.0, 1.93e5, 0.29),
    "al6061": (2700.0, 6.89e4, 0.33),
    "al7075": (2810.0, 7.17e4, 0.33),
    "aluminum": (2740.0, 7.17e4, 0.33),
    "ti6al4v": (4430.0, 1.14e5, 0.34),
    "titanium": (4430.0, 1.14e5, 0.34),
    "bronze": (8800.0, 1.10e5, 0.34),
    "brass": (8500.0, 1.00e5, 0.34),
    "pom": (1410.0, 2.80e3, 0.35),
    "cfrp": (1600.0, 7.00e4, 0.30),
}

GRAVITY_MAG = {
    "MMKS": 9806.65,
    "MKS": 9.80665,
    "IPS": 386.0886,
    "CGS": 980.665,
}


def unit_density(density_kg_m3: float, unit_system: str) -> float:
    if unit_system == "MMKS":
        return density_kg_m3 * 1e-9  # kg/mm^3
    if unit_system == "MKS":
        return density_kg_m3  # kg/m^3
    if unit_system == "CGS":
        return density_kg_m3 * 1e-3  # g/cm^3
    if unit_system == "IPS":
        return density_kg_m3 * 3.61273e-5  # lbm/in^3
    return density_kg_m3 * 1e-9


def unit_youngs(e_mpa: float, unit_system: str) -> float:
    if unit_system == "MMKS":
        return e_mpa  # N/mm^2
    if unit_system == "MKS":
        return e_mpa * 1e6  # N/m^2 (Pa)
    if unit_system == "IPS":
        return e_mpa * 145.0377  # psi
    return e_mpa


def unit_torque(spec_item: Dict[str, Any], key_base: str, unit_system: str, default: float = 0.0) -> float:
    """Resolve torque from either `<key>_nm` (N*m, auto-converted) or `<key>` (native model unit)."""
    nm_key = f"{key_base}_nm"
    if nm_key in spec_item and spec_item[nm_key] is not None:
        val_nm = float(spec_item[nm_key])
        if unit_system == "MMKS":
            return val_nm * 1000.0
        if unit_system == "MKS":
            return val_nm
        if unit_system == "IPS":
            return val_nm * 8.850746
    return float(spec_item.get(key_base, default))


def unit_rot_stiffness_rad(spec_item: Dict[str, Any], unit_system: str) -> float:
    """Resolve rotational stiffness in model torque / rad (required for SFORCE AZ in radians)."""
    if "stiffness_nm_per_deg" in spec_item:
        k_nm_rad = float(spec_item["stiffness_nm_per_deg"]) * (180.0 / math.pi)
        return k_nm_rad * (1000.0 if unit_system == "MMKS" else 1.0)
    if "stiffness_nm_per_rad" in spec_item:
        k_nm_rad = float(spec_item["stiffness_nm_per_rad"])
        return k_nm_rad * (1000.0 if unit_system == "MMKS" else 1.0)
    if "stiffness_per_deg" in spec_item:
        return float(spec_item["stiffness_per_deg"]) * (180.0 / math.pi)
    return float(spec_item.get("stiffness_per_rad", 0.0))


def full_part_path(model: str, part: str) -> str:
    if part.startswith("."):
        return part
    return f"{model}.{part}"


def full_obj_path(model: str, name: str, prefix: str = "AI_") -> str:
    if name.startswith("."):
        return name
    clean = name if name.startswith(prefix) else f"{prefix}{name}"
    return f"{model}.{clean}"


def analyze_gruebler_dof(
    spec: Dict[str, Any],
    base_summary: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Compute 3D Gruebler DOF and detect overconstrained pairs / floating bodies."""
    model = spec["model_name"]
    moving_parts = set()

    if base_summary:
        for p_path, p in base_summary.get("parts", {}).items():
            if p["short_name"].lower() != "ground":
                moving_parts.add(p_path)
    for pm in spec.get("parts_mass", []):
        pp = full_part_path(model, pm["part"])
        if not pp.lower().endswith(".ground"):
            moving_parts.add(pp)

    total_constraints = 0
    connected_parts = set()
    pair_joints: Dict[Tuple[str, str], List[Dict[str, Any]]] = defaultdict(list)
    warnings: List[str] = []

    for j in spec.get("joints", []):
        jtype = j["type"].lower()
        c_val = JOINT_CONSTRAINTS.get(jtype)
        if c_val is None:
            warnings.append(f"Unknown joint type `{jtype}` on `{j['name']}` — DOF count may be inaccurate.")
            continue
        total_constraints += c_val
        if jtype != "coupler":
            ip = full_part_path(model, j["i_part"])
            jp = full_part_path(model, j["j_part"])
            for pp in (ip, jp):
                if not pp.lower().endswith(".ground"):
                    moving_parts.add(pp)
                    connected_parts.add(pp)
            pair_key = tuple(sorted([ip, jp]))
            pair_joints[pair_key].append(j)

    # Account for displacement motions (each removes 1 DOF)
    motion_constraints = len(spec.get("motions", []))
    n_moving = len(moving_parts)
    kinematic_dof = 6 * n_moving - total_constraints
    net_dof_with_motions = kinematic_dof - motion_constraints

    # Detect coaxial/parallel overconstraints between the same pair of parts
    for pair_key, jlist in pair_joints.items():
        if len(jlist) > 1:
            types = [x["type"].lower() for x in jlist]
            pair_c = sum(JOINT_CONSTRAINTS.get(t, 0) for t in types)
            if pair_c > 6 or types.count("revolute") >= 2:
                warnings.append(
                    f"OVERCONSTRAINED PAIR `{pair_key[0]}` <-> `{pair_key[1]}` has joints {types} "
                    f"(sum={pair_c} constraints > 6 max between two rigid bodies!). "
                    f"Replace redundant Revolute with Cylindrical or Bushing."
                )

    floating = sorted(moving_parts - connected_parts)
    if floating:
        warnings.append(f"Unconstrained/floating part(s) with no joint: {', '.join(floating)}")

    expected_dof = spec.get("expected_dof")
    if kinematic_dof < 0:
        warnings.append(
            f"3D Gruebler DOF = {kinematic_dof} < 0 -> AT LEAST {abs(kinematic_dof)} REDUNDANT CONSTRAINT(S)! "
            f"Replace redundant Revolute joints with Cylindrical/Spherical/Inline or Bushings."
        )
    elif expected_dof is not None and kinematic_dof != expected_dof:
        warnings.append(
            f"3D Gruebler DOF = {kinematic_dof} differs from expected_dof = {expected_dof} "
            f"(N_moving={n_moving}, sum_c={total_constraints}). Verify closed-loop anti-overconstraint topology."
        )

    return {
        "n_moving_parts": n_moving,
        "joint_constraints": total_constraints,
        "motion_constraints": motion_constraints,
        "kinematic_dof": kinematic_dof,
        "net_dof_with_motions": net_dof_with_motions,
        "expected_dof": expected_dof,
        "floating_parts": floating,
        "warnings": warnings,
    }


def generate_staged_scripts(
    spec: Dict[str, Any],
    out_dir: Path,
    base_file: Optional[Path] = None,
) -> Dict[str, Any]:
    base_summary = inspect_cmd_file(base_file) if base_file else None
    model = spec.get("model_name") or (base_summary["models"][0] if base_summary and base_summary["models"] else ".MODEL_1")
    unit_sys = (spec.get("unit_system") or (base_summary["unit_system"] if base_summary else "MMKS")).upper()
    if unit_sys == "UNKNOWN":
        unit_sys = "MMKS"

    dof_report = analyze_gruebler_dof(spec, base_summary)
    existing_materials = {m["name"].lower() for m in (base_summary.get("materials", []) if base_summary else [])}

    # Marker lookup produced during Stage 1 for Stage 2 springs/bistops/friction/measures
    joint_markers: Dict[str, Tuple[str, str, str]] = {}  # short/full joint -> (full_jnt, i_mar, j_mar)

    # =========================================================================
    # STAGE 1: 01_base_kinematics.cmd
    # =========================================================================
    s1: List[str] = [
        "! =========================================================================",
        f"! Stage 1: Base Kinematics & DOF Verification ({model} | Units: {unit_sys})",
        "! Auto-generated by generate_adams_cmd.py (pure ASCII, unit-consistent)",
        f"! 3D Gruebler check: N_moving={dof_report['n_moving_parts']}, "
        f"Constraints={dof_report['joint_constraints']}, Kinematic DOF={dof_report['kinematic_dof']}",
        "! =========================================================================",
        "",
    ]

    # 1.1 Custom materials if requested and not built-in
    created_mats = set()
    builtin_adams_mats = {"steel", "aluminum", "titanium", "brass", "cast_iron", "copper", "magnesium", "stainless_steel"}
    for pm in spec.get("parts_mass", []):
        mat_key = (pm.get("material") or "").lower()
        if mat_key and mat_key not in builtin_adams_mats and mat_key in MATERIAL_LIBRARY_SI and mat_key not in created_mats:
            mat_path = f"{model}.AI_MAT_{mat_key.upper()}"
            if mat_path.lower() not in existing_materials:
                rho_si, e_mpa, nu = MATERIAL_LIBRARY_SI[mat_key]
                s1.extend([
                    f"! Custom material {mat_key} ({unit_sys})",
                    "material create &",
                    f"   material_name = {mat_path} &",
                    f"   density = {unit_density(rho_si, unit_sys):.6e} &",
                    f"   youngs_modulus = {unit_youngs(e_mpa, unit_sys):.6e} &",
                    f"   poissons_ratio = {nu}",
                    "",
                ])
                created_mats.add(mat_key)

    # 1.2 Mass properties
    if spec.get("parts_mass"):
        s1.append("! --- 1. Part Mass & Inertia Properties ---")
        for pm in spec["parts_mass"]:
            pp = full_part_path(model, pm["part"])
            if "mass" in pm and pm["mass"] is not None:
                mass_val = float(pm["mass"])
                scale_i = 1e6 if (unit_sys == "MMKS" and pm.get("inertia_unit", "").lower() == "kg_m2") else 1.0
                cm = pm.get("cm_marker", f"{pp}.cm")
                block = [
                    "part modify rigid_body mass_properties &",
                    f"   part_name = {pp} &",
                    f"   mass = {mass_val:.6g} &",
                    f"   center_of_mass_marker = {cm}" + (" &" if any(k in pm for k in ("ixx", "iyy", "izz")) else ""),
                ]
                inertia_keys = [k for k in ("ixx", "iyy", "izz") if k in pm and pm[k] is not None]
                for idx, ik in enumerate(inertia_keys):
                    val = float(pm[ik]) * scale_i
                    amp = " &" if idx < len(inertia_keys) - 1 else ""
                    block.append(f"   {ik} = {val:.6g}{amp}")
                s1.extend(block)
                s1.append("")
            elif pm.get("material"):
                mat_raw = pm["material"]
                mat_key = mat_raw.lower()
                if mat_raw.startswith("."):
                    mat_path = mat_raw
                elif mat_key in builtin_adams_mats:
                    mat_path = f"{model}.{mat_key}"
                elif mat_key in MATERIAL_LIBRARY_SI:
                    mat_path = f"{model}.AI_MAT_{mat_key.upper()}"
                else:
                    mat_path = f"{model}.{mat_raw}"
                s1.extend([
                    "part modify rigid_body mass_properties &",
                    f"   part_name = {pp} &",
                    f"   material_type = {mat_path}",
                    "",
                ])

    # 1.3 Paired Markers + Joints
    if spec.get("joints"):
        s1.append("! --- 2. Reference-Cloned I/J Markers & Anti-Overconstraint Joints ---")
        for j in spec["joints"]:
            jtype = j["type"].lower()
            short = j["name"]
            if jtype == "coupler":
                c_name = full_obj_path(model, short, "AI_CPL_")
                j_refs = [joint_markers[jn][0] if jn in joint_markers else full_obj_path(model, jn, "AI_JNT_") for jn in j["joints"]]
                dofs = ", ".join(j.get("dofs", ["rotational"] * len(j_refs)))
                scales = ", ".join(str(float(x)) for x in j.get("scales", [1.0, -1.0]))
                s1.extend([
                    "constraint create complex_joint coupler &",
                    f"   coupler_name = {c_name} &",
                    f"   joint_name = {', '.join(j_refs)} &",
                    f"   type_of_freedom = {dofs} &",
                    f"   scales = {scales}",
                    "",
                ])
                continue

            ip = full_part_path(model, j["i_part"])
            jp = full_part_path(model, j["j_part"])
            i_mar = f"{ip}.AI_MAR_{short}_I"
            j_mar = f"{jp}.AI_MAR_{short}_J"
            ref = j.get("ref_marker")
            loc = j.get("location", [0.0, 0.0, 0.0])
            ori = j.get("orientation", [0.0, 0.0, 0.0])

            for mar in (i_mar, j_mar):
                if ref:
                    s1.extend([
                        "marker create &",
                        f"   marker_name = {mar} &",
                        "   location = 0.0, 0.0, 0.0 &",
                        "   orientation = 0.0d, 0.0d, 0.0d &",
                        f"   relative_to = {ref}",
                        "",
                    ])
                else:
                    loc_s = ", ".join(f"{float(v):.6g}" for v in loc)
                    ori_s = ", ".join(f"{float(v):.6g}d" for v in ori)
                    s1.extend([
                        "marker create &",
                        f"   marker_name = {mar} &",
                        f"   location = {loc_s} &",
                        f"   orientation = {ori_s}",
                        "",
                    ])

            if jtype == "bushing":
                # Compliant bushing replaces rigid joint — emit in Stage 1 or 2 as requested
                b_name = full_obj_path(model, short, "AI_BUSH_")
                k_t = ", ".join(f"{float(v):.6g}" for v in j.get("stiffness", [1e5, 1e5, 5e4]))
                c_t = ", ".join(f"{float(v):.6g}" for v in j.get("damping", [50.0, 50.0, 25.0]))
                k_r = ", ".join(f"{float(v):.6g}" for v in j.get("tstiffness", [1e7, 1e7, 0.0]))
                c_r = ", ".join(f"{float(v):.6g}" for v in j.get("tdamping", [100.0, 100.0, 0.0]))
                s1.extend([
                    "force create element_like bushing &",
                    f"   bushing_name = {b_name} &",
                    f"   i_marker_name = {i_mar} &",
                    f"   j_marker_name = {j_mar} &",
                    f"   stiffness = {k_t} &",
                    f"   damping = {c_t} &",
                    f"   tstiffness = {k_r} &",
                    f"   tdamping = {c_r}",
                    "",
                ])
                joint_markers[short] = (b_name, i_mar, j_mar)
            elif jtype in PRIMITIVE_JOINTS:
                j_name = full_obj_path(model, short, "AI_JPRIM_")
                s1.extend([
                    f"constraint create primitive_joint {jtype} &",
                    f"   jprim_name = {j_name} &",
                    f"   i_marker_name = {i_mar} &",
                    f"   j_marker_name = {j_mar}",
                    "",
                ])
                joint_markers[short] = (j_name, i_mar, j_mar)
            else:
                avcl_type = "hooke" if jtype == "universal" else jtype
                j_name = full_obj_path(model, short, "AI_JNT_")
                s1.extend([
                    f"constraint create joint {avcl_type} &",
                    f"   joint_name = {j_name} &",
                    f"   i_marker_name = {i_mar} &",
                    f"   j_marker_name = {j_mar}",
                    "",
                ])
                joint_markers[short] = (j_name, i_mar, j_mar)

    # 1.4 Kinematic Motions (optional Stage 1 smooth STEP5 check)
    if spec.get("motions"):
        s1.append("! --- 3. Smooth Kinematic Motion Drive (STEP5) ---")
        for mo in spec["motions"]:
            m_name = full_obj_path(model, mo["name"], "AI_MOT_")
            j_ref = joint_markers[mo["joint"]][0] if mo["joint"] in joint_markers else full_obj_path(model, mo["joint"], "AI_JNT_")
            dof_type = mo.get("type_of_freedom", "rotational")
            t0 = float(mo.get("t_start", 0.0))
            t1 = float(mo.get("t_end", 2.0))
            if dof_type == "rotational":
                v0 = f"{float(mo.get('start_deg', 0.0)):.6g}d"
                v1 = f"{float(mo.get('target_deg', 180.0)):.6g}d"
            else:
                v0 = f"{float(mo.get('start_val', 0.0)):.6g}"
                v1 = f"{float(mo.get('target_val', 50.0)):.6g}"
            fn = mo.get("function") or f"STEP5(time, {t0:.6g}, {v0}, {t1:.6g}, {v1})"
            s1.extend([
                "constraint create motion_generator &",
                f"   motion_name = {m_name} &",
                f"   joint_name = {j_ref} &",
                f"   type_of_freedom = {dof_type} &",
                f"   time_derivative = {mo.get('time_derivative', 'displacement')} &",
                f'   function = "{fn}"',
                "",
            ])

    # 1.5 Baseline kinematic angle measures for all revolute/cylindrical joints
    s1.append("! --- 4. Baseline Kinematic Measures ---")
    for j in spec.get("joints", []):
        jtype = j["type"].lower()
        if jtype in ("revolute", "cylindrical") and j["name"] in joint_markers:
            _, i_mar, j_mar = joint_markers[j["name"]]
            mea_name = full_obj_path(model, f"ANGLE_{j['name']}", "AI_MEA_")
            s1.extend([
                "measure create function &",
                f"   measure_name = {mea_name} &",
                f'   function = "AZ({i_mar}, {j_mar}) * RTOD" &',
                "   units = angle",
                "",
            ])

    s1.extend([
        "! --- 5. Mandatory Model Verification (Confirm Redundant Constraints = 0) ---",
        "model verify &",
        f"   model_name = {model}",
        "",
    ])

    # =========================================================================
    # STAGE 2: 02_physics_reliability.cmd
    # =========================================================================
    s2: List[str] = [
        "! =========================================================================",
        f"! Stage 2: Nonlinear Physics, Stops, Friction & Reliability Measures ({model})",
        "! Import ONLY after Stage 1 passes Model Verify with Redundant Constraints = 0!",
        "! Solver Checklist (GUI): Settings -> Solver -> Dynamics ->",
        "!   Integrator = HHT | Error = 1.0e-4 | Formulation = I3 (or SI2) | Hmax <= 1.0e-3",
        "! =========================================================================",
        "",
    ]

    # Design Variables (created cleanly in Stage 2 so Stage 3 can override with `variable modify`!)
    s2.extend([
        "! --- 1. Parameterized Design Variables (Nominal = 1.0 multipliers for Worst-Case / Insight) ---",
        "variable create &",
        f"   variable_name = {model}.DV_SPRING_SCALE &",
        "   real_value = 1.0 &",
        "   range = 0.80, 1.20",
        "",
        "variable create &",
        f"   variable_name = {model}.DV_FRIC_SCALE &",
        "   real_value = 1.0 &",
        "   range = 0.50, 2.50",
        "",
        "variable create &",
        f"   variable_name = {model}.DV_DRAG_SCALE &",
        "   real_value = 1.0 &",
        "   range = 0.50, 2.00",
        "",
    ])

    # 2.1 Universal SFORCE Torsion Springs + Damping + Harness Drag
    if spec.get("torsion_springs"):
        s2.append("! --- 2. Universal Version-Proof Torsion Springs + Dampers + Harness Drag (SFORCE) ---")
        for sp in spec["torsion_springs"]:
            jkey = sp["joint"]
            _, i_mar, j_mar = joint_markers[jkey]
            f_name = full_obj_path(model, sp.get("name", f"SPRING_{jkey}"), "AI_TRQ_")
            sign = -1.0 if sp.get("invert_direction") else 1.0
            t_pre = unit_torque(sp, "preload", unit_sys, 0.0)
            k_rad = unit_rot_stiffness_rad(sp, unit_sys)
            c_rad = unit_torque(sp, "damping_per_rad", unit_sys, float(sp.get("damping", 0.0)))
            t_drag = unit_torque(sp, "harness_drag", unit_sys, 0.0)
            v_trans = float(sp.get("drag_transition_rad_s", 0.05))

            az_expr = f"AZ({i_mar}, {j_mar})"
            wz_expr = f"WZ({i_mar}, {j_mar})"
            sign_prefix = "-1.0 * " if sign < 0 else ""
            terms = [
                f"(eval({model}.DV_SPRING_SCALE)) * ({sign_prefix}({t_pre:.6g} - {k_rad:.6g} * ({sign_prefix}{az_expr})))",
            ]
            if c_rad > 0.0:
                terms.append(f"- {c_rad:.6g} * {wz_expr}")
            if t_drag > 0.0:
                terms.append(
                    f"- (eval({model}.DV_DRAG_SCALE)) * {t_drag:.6g} * STEP({wz_expr}, -{v_trans:.6g}, -1.0, {v_trans:.6g}, 1.0)"
                )
            fn_str = " ".join(terms)
            s2.extend([
                "force create direct single_component_force &",
                f"   single_component_force_name = {f_name} &",
                "   action_only = off &",
                "   type_of_freedom = rotational &",
                f"   i_marker_name = {i_mar} &",
                f"   j_marker_name = {j_mar} &",
                f'   function = "{fn_str}"',
                "",
            ])

    # 2.2 Translational Springs (e.g., Latch Pin Spring)
    if spec.get("translational_springs"):
        s2.append("! --- 2B. Translational Springs (e.g., Latch Pin) ---")
        for ts in spec["translational_springs"]:
            jkey = ts["joint"]
            _, i_mar, j_mar = joint_markers[jkey]
            f_name = full_obj_path(model, ts.get("name", f"TSPR_{jkey}"), "AI_TSPR_")
            s2.extend([
                "force create element_like translational_spring_damper &",
                f"   spring_damper_name = {f_name} &",
                f"   i_marker_name = {i_mar} &",
                f"   j_marker_name = {j_mar} &",
                f"   stiffness = {float(ts.get('stiffness', 2.0)):.6g} &",
                f"   damping = {float(ts.get('damping', 0.05)):.6g} &",
                f"   preload = {float(ts.get('preload', 10.0)):.6g}",
                "",
            ])

    # 2.3 BISTOP Fast End-Stops (auto-converts deg -> rad!)
    if spec.get("bistops"):
        s2.append("! --- 3. Fast Surrogate End-Stops via BISTOP (Zero Facet Noise, Radian-Exact) ---")
        for bs in spec["bistops"]:
            jkey = bs["joint"]
            _, i_mar, j_mar = joint_markers[jkey]
            f_name = full_obj_path(model, bs.get("name", f"BISTOP_{jkey}"), "AI_TRQ_")
            x1 = math.radians(float(bs.get("lower_deg", -1.0)))
            x2 = math.radians(float(bs.get("upper_deg", 180.0)))
            dmax = math.radians(float(bs.get("dmax_deg", 0.1)))
            k_stop = float(bs.get("stiffness", 5.0e7 if unit_sys == "MMKS" else 5.0e4))
            e_stop = float(bs.get("exponent", 1.5))
            c_stop = float(bs.get("damping", 2.0e5 if unit_sys == "MMKS" else 200.0))
            fn_str = f"BISTOP(AZ({i_mar}, {j_mar}), WZ({i_mar}, {j_mar}), {x1:.6f}, {x2:.6f}, {k_stop:.6g}, {e_stop:.4g}, {c_stop:.6g}, {dmax:.6f})"
            s2.extend([
                f"! Limits: [{bs.get('lower_deg', -1.0)} deg, {bs.get('upper_deg', 180.0)} deg], dmax={bs.get('dmax_deg', 0.1)} deg",
                "force create direct single_component_force &",
                f"   single_component_force_name = {f_name} &",
                "   action_only = off &",
                "   type_of_freedom = rotational &",
                f"   i_marker_name = {i_mar} &",
                f"   j_marker_name = {j_mar} &",
                f'   function = "{fn_str}"',
                "",
            ])

    # 2.4 Joint Friction (Scripted JOINT() fallback; NEVER uses FM()!)
    if spec.get("joint_frictions"):
        s2.append("! --- 4. Hinge Pin Friction (Version-Proof JOINT() Reaction Torque SFORCE) ---")
        for jf in spec["joint_frictions"]:
            jkey = jf["joint"]
            j_full, i_mar, j_mar = joint_markers[jkey]
            f_name = full_obj_path(model, jf.get("name", f"FRIC_{jkey}"), "AI_TRQ_")
            mu = float(jf.get("mu", 0.18))
            r_pin = float(jf.get("pin_radius", 4.0 if unit_sys == "MMKS" else 0.004))
            r_thrust = float(jf.get("thrust_radius", 0.0))
            v_s = float(jf.get("transition_rad_s", 0.05))
            radial = f"SQRT(JOINT({j_full}, 0, 2, {j_mar})**2 + JOINT({j_full}, 0, 3, {j_mar})**2)"
            if r_thrust > 0.0:
                torque_mag = f"({r_pin:.6g} * {radial} + {r_thrust:.6g} * ABS(JOINT({j_full}, 0, 4, {j_mar})))"
            else:
                torque_mag = f"({r_pin:.6g} * {radial})"
            fn_str = f"-(eval({model}.DV_FRIC_SCALE)) * {mu:.6g} * {torque_mag} * STEP(WZ({i_mar}, {j_mar}), -{v_s:.6g}, -1.0, {v_s:.6g}, 1.0)"
            s2.extend([
                "force create direct single_component_force &",
                f"   single_component_force_name = {f_name} &",
                "   action_only = off &",
                "   type_of_freedom = rotational &",
                f"   i_marker_name = {i_mar} &",
                f"   j_marker_name = {j_mar} &",
                f'   function = "{fn_str}"',
                "",
            ])

    # 2.5 Solid-to-Solid Contacts
    if spec.get("contacts"):
        s2.append("! --- 5. 3D Solid-to-Solid Contacts (IMPACT + Coulomb Friction) ---")
        for cnt in spec["contacts"]:
            c_name = full_obj_path(model, cnt["name"], "AI_CNT_")
            default_k = 5.0e4 if unit_sys == "MMKS" else 5.0e7
            default_c = 30.0 if unit_sys == "MMKS" else 3.0e4
            default_dmax = 0.05 if unit_sys == "MMKS" else 5.0e-5
            default_vs = 1.0 if unit_sys == "MMKS" else 0.001
            default_vd = 10.0 if unit_sys == "MMKS" else 0.01
            s2.extend([
                "contact create &",
                f"   contact_name = {c_name} &",
                f"   type = {cnt.get('type', 'solid_to_solid')} &",
                f"   i_geometry_name = {cnt['i_geometry']} &",
                f"   j_geometry_name = {cnt['j_geometry']} &",
                f"   stiffness = {float(cnt.get('stiffness', default_k)):.6g} &",
                f"   damping = {float(cnt.get('damping', default_c)):.6g} &",
                f"   exponent = {float(cnt.get('exponent', 1.5)):.4g} &",
                f"   dmax = {float(cnt.get('dmax', default_dmax)):.6g} &",
                f"   coulomb_friction = {cnt.get('coulomb_friction', 'on')} &",
                f"   mu_static = {float(cnt.get('mu_static', 0.20)):.4g} &",
                f"   mu_dynamic = {float(cnt.get('mu_dynamic', 0.15)):.4g} &",
                f"   stiction_transition_velocity = {float(cnt.get('stiction_transition_velocity', default_vs)):.6g} &",
                f"   friction_transition_velocity = {float(cnt.get('friction_transition_velocity', default_vd)):.6g}",
                "",
            ])

    # 2.6 Reliability Instrumentation Measures
    s2.append("! --- 6. Reliability Verification Measures (Forces, Impact, Accuracy, G-Load) ---")
    for j in spec.get("joints", []):
        if j["type"].lower() not in ("coupler", "bushing") and j["name"] in joint_markers:
            j_short = j["name"]
            j_full = joint_markers[j_short][0]
            s2.extend([
                "measure create object &",
                f"   measure_name = {full_obj_path(model, f'JNT_FORCE_{j_short}', 'AI_MEA_')} &",
                f"   object = {j_full} &",
                "   characteristic = force &",
                "   component = mag_component",
                "",
            ])
    for cnt in spec.get("contacts", []):
        c_short = cnt["name"]
        c_name = full_obj_path(model, c_short, "AI_CNT_")
        s2.extend([
            "measure create object &",
            f"   measure_name = {full_obj_path(model, f'CNT_FORCE_{c_short}', 'AI_MEA_')} &",
            f"   object = {c_name} &",
            "   characteristic = force &",
            "   component = mag_component",
            "",
        ])
    g_mag = GRAVITY_MAG.get(unit_sys, 9806.65)
    for me in spec.get("measures", []):
        m_name = full_obj_path(model, me["name"], "AI_MEA_")
        mkind = me.get("kind", "distance")
        if mkind == "distance":
            fn = f"DM({me['i_marker']}, {me['j_marker']})"
            units = "length"
        elif mkind == "g_load":
            fn = f"ACCM({me['marker']}) / {g_mag:.6g}"
            units = "no_units"
        else:
            fn = me["function"]
            units = me.get("units", "no_units")
        s2.extend([
            "measure create function &",
            f"   measure_name = {m_name} &",
            f'   function = "{fn}" &',
            f"   units = {units}",
            "",
        ])

    # =========================================================================
    # STAGE 3: 03_worst_case_overrides.cmd
    # =========================================================================
    wc = spec.get("worst_case", {})
    grav_name = spec.get("gravity_field_name") or (
        base_summary["gravity"].get("gravity_field_name") if base_summary else f"{model}.gravity"
    )
    s3: List[str] = [
        "! =========================================================================",
        f"! Stage 3: Worst-Case Reliability Margin Overrides ({model} | {unit_sys})",
        "! Active by default: CASE A (Cold / High-Friction Jamming Check)",
        "! Uncomment CASE B for Hot / Low-Friction Peak Impact Check.",
        "! =========================================================================",
        "",
        "! --- CASE A (ACTIVE): Jamming / Minimum Torque Margin Worst-Case ---",
        "variable modify &",
        f"   variable_name = {model}.DV_FRIC_SCALE &",
        f"   real_value = {float(wc.get('friction_high_factor', 1.8)):.4g}",
        "",
        "variable modify &",
        f"   variable_name = {model}.DV_SPRING_SCALE &",
        f"   real_value = {float(wc.get('spring_low_factor', 0.85)):.4g}",
        "",
        "variable modify &",
        f"   variable_name = {model}.DV_DRAG_SCALE &",
        f"   real_value = {float(wc.get('drag_high_factor', 1.5)):.4g}",
        "",
        "! --- CASE B (COMMENTED): Peak Latching Impact Worst-Case ---",
        f"! variable modify variable_name = {model}.DV_FRIC_SCALE real_value = {float(wc.get('friction_low_factor', 0.7)):.4g}",
        f"! variable modify variable_name = {model}.DV_SPRING_SCALE real_value = {float(wc.get('spring_high_factor', 1.15)):.4g}",
        f"! variable modify variable_name = {model}.DV_DRAG_SCALE real_value = {float(wc.get('drag_low_factor', 0.7)):.4g}",
        "",
        "! --- Multi-Orientation Gravity Envelope Templates (Uncomment to test 1g lateral/opposed) ---",
        f"! force modify body gravitational gravity_field_name = {grav_name} x_component_gravity = 0.0 y_component_gravity = -{g_mag:.6g} z_component_gravity = 0.0",
        f"! force modify body gravitational gravity_field_name = {grav_name} x_component_gravity = 0.0 y_component_gravity = {g_mag:.6g} z_component_gravity = 0.0",
        f"! force modify body gravitational gravity_field_name = {grav_name} x_component_gravity = {g_mag:.6g} y_component_gravity = 0.0 z_component_gravity = 0.0",
        "",
    ]

    out_dir.mkdir(parents=True, exist_ok=True)
    p1 = out_dir / "01_base_kinematics.cmd"
    p2 = out_dir / "02_physics_reliability.cmd"
    p3 = out_dir / "03_worst_case_overrides.cmd"
    p1.write_text("\n".join(s1), encoding="ascii")
    p2.write_text("\n".join(s2), encoding="ascii")
    p3.write_text("\n".join(s3), encoding="ascii")

    # Inline pre-delivery static validation!
    val_report = validate_scripts([p1, p2, p3], base_file=base_file)
    return {
        "model_name": model,
        "unit_system": unit_sys,
        "generated_files": [str(p1), str(p2), str(p3)],
        "dof_analysis": dof_report,
        "validation": val_report,
    }


def format_markdown(res: Dict[str, Any]) -> str:
    dof = res["dof_analysis"]
    val = res["validation"]
    lines = [
        f"# Adams Staged `.cmd` Generation Report: `{res['model_name']}` ({res['unit_system']})",
        "",
        f"- **Generated Files**: " + ", ".join(f"`{Path(f).name}`" for f in res["generated_files"]),
        f"- **3D Gruebler DOF**: `N_moving = {dof['n_moving_parts']}`, `Constraints = {dof['joint_constraints']}`, "
        f"`Kinematic DOF = {dof['kinematic_dof']}`, `With Motions = {dof['net_dof_with_motions']}`",
        f"- **Inline Static Validation**: **{'PASS' if val['passed'] else 'FAIL'}** "
        f"(Errors: **{val['error_count']}**, Warnings: **{val['warning_count']}**)",
    ]
    if dof["warnings"]:
        lines.append("")
        lines.append("## DOF & Topology Alerts")
        for w in dof["warnings"]:
            lines.append(f"- {w}")
    if val["issues"]:
        lines.append("")
        lines.append("## Validation Findings")
        for i in val["issues"]:
            lines.append(f"- [{i['severity']}] `{Path(i['file']).name}:{i['line']}` (**{i['code']}**): {i['message']}")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description="Compile JSON engineering spec into validated staged Adams .cmd files.")
    parser.add_argument("spec_json", help="Path to JSON setup specification")
    parser.add_argument("--base", type=str, default=None, help="Baseline exported model_base.cmd for cross-checks")
    parser.add_argument("--out-dir", type=str, default=".", help="Output directory for generated 01/02/03 .cmd files")
    parser.add_argument("--json", action="store_true", help="Output JSON report instead of Markdown")
    args = parser.parse_args()

    spec_path = Path(args.spec_json)
    if not spec_path.is_file():
        print(f"ERROR: Spec file not found: {spec_path}", file=sys.stderr)
        sys.exit(1)

    base_path = Path(args.base) if args.base else None
    if base_path is not None and not base_path.is_file():
        print(f"ERROR: Base file not found: {base_path}", file=sys.stderr)
        sys.exit(1)

    spec = json.loads(spec_path.read_text(encoding="utf-8"))
    res = generate_staged_scripts(spec, out_dir=Path(args.out_dir), base_file=base_path)
    if args.json:
        print(json.dumps(res, indent=2, ensure_ascii=False))
    else:
        print(format_markdown(res))

    if not res["validation"]["passed"]:
        sys.exit(1)


if __name__ == "__main__":
    main()
