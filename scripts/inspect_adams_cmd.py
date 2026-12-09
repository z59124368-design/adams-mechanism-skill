#!/usr/bin/env python3
"""
Parse an MSC/Hexagon Adams View exported Command File (.cmd) and produce a compact,
structured summary of models, units, gravity, materials, parts, solid geometries
(including CAD/Parasolid imports), markers (with 3-1-3 Euler Z-axis vectors),
joints, motions, forces, contacts, measures, variables, solver settings, and blockers.

Zero external dependencies (Python 3.8+ standard library only).
"""

import argparse
import json
import math
import re
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


GEOM_NAME_KEYS = (
    "solid_name",
    "parasolid_name",
    "shell_name",
    "cylinder_name",
    "box_name",
    "block_name",
    "extrusion_name",
    "revolution_name",
    "link_name",
    "ellipsoid_name",
    "frustum_name",
    "torus_name",
    "plate_name",
    "polygon_name",
    "general_part_name",
    "geometry_name",
    "curve_name",
    "outline_name",
)

GEOM_SHORT_PREFIX_RE = re.compile(
    r"^(?:SOLID|SHELL|EXTRUSION|CYLINDER|BOX|BLOCK|ELLIPSOID|PLATE|LINK|"
    r"REVOLUTION|POLYGON|FRUSTUM|TORUS|PARASOLID|BREP|BODY|GEOM)[A-Za-z0-9_]*$",
    re.I,
)

FORCE_NAME_KEYS = (
    "spring_damper_name",
    "rotational_spring_damper_name",
    "bushing_name",
    "single_component_force_name",
    "vector_force_name",
    "general_force_name",
    "beam_name",
    "field_name",
    "force_name",
)


def strip_comment(line: str) -> str:
    """Remove Adams '!' comments outside single or double quotes."""
    in_double = False
    in_single = False
    escaped = False
    for idx, ch in enumerate(line):
        if escaped:
            escaped = False
            continue
        if ch == "\\" and (in_double or in_single):
            escaped = True
            continue
        if ch == '"' and not in_single:
            in_double = not in_double
        elif ch == "'" and not in_double:
            in_single = not in_single
        elif ch == "!" and not in_double and not in_single:
            return line[:idx]
    return line


def iter_adams_commands(filepath: Path):
    """Yield (start_line_no, joined_command) with '&' continuations joined."""
    buf: List[str] = []
    start_line = 0
    with filepath.open("r", encoding="utf-8", errors="replace") as fh:
        for line_no, raw_line in enumerate(fh, 1):
            cleaned = strip_comment(raw_line).strip()
            if not cleaned:
                continue
            if not buf:
                start_line = line_no
            if cleaned.endswith("&"):
                buf.append(cleaned[:-1].strip())
            else:
                buf.append(cleaned)
                full_cmd = " ".join(part for part in buf if part)
                buf.clear()
                if full_cmd:
                    yield start_line, full_cmd
    if buf:
        full_cmd = " ".join(part for part in buf if part)
        if full_cmd:
            yield start_line, full_cmd


def parse_command(cmd: str) -> Tuple[str, Dict[str, str]]:
    """
    Split an Adams View command into (normalized_verb, {param_lower: raw_value}).

    Uses a top-level scanner that respects quotes, escapes, nested parentheses (...),
    and curly braces {...}, properly handling multi-line comma-separated quoted strings,
    Adams expressions like (LOC_RELATIVE_TO({0, 0, 0}, .M.P.MAR)), and vector lists.
    """
    in_double = False
    in_single = False
    escaped = False
    paren_depth = 0
    brace_depth = 0

    eq_entries: List[Tuple[int, str, int]] = []  # (key_start, key_lower, eq_pos)
    n = len(cmd)
    i = 0
    while i < n:
        ch = cmd[i]
        if escaped:
            escaped = False
            i += 1
            continue
        if ch == "\\" and (in_double or in_single):
            escaped = True
            i += 1
            continue
        if ch == '"' and not in_single:
            in_double = not in_double
        elif ch == "'" and not in_double:
            in_single = not in_single
        elif not in_double and not in_single:
            if ch == "(":
                paren_depth += 1
            elif ch == ")":
                paren_depth = max(0, paren_depth - 1)
            elif ch == "{":
                brace_depth += 1
            elif ch == "}":
                brace_depth = max(0, brace_depth - 1)
            elif ch == "=" and paren_depth == 0 and brace_depth == 0:
                prev_ch = cmd[i - 1] if i > 0 else ""
                next_ch = cmd[i + 1] if i + 1 < n else ""
                if prev_ch not in ("=", "!", "<", ">") and next_ch != "=":
                    # Scan backward over spaces to find parameter identifier
                    k_end = i - 1
                    while k_end >= 0 and cmd[k_end].isspace():
                        k_end -= 1
                    k_start = k_end
                    while k_start >= 0 and (cmd[k_start].isalnum() or cmd[k_start] == "_"):
                        k_start -= 1
                    k_start += 1
                    if k_start <= k_end and (cmd[k_start].isalpha() or cmd[k_start] == "_"):
                        key = cmd[k_start : k_end + 1].lower()
                        eq_entries.append((k_start, key, i))
        i += 1

    if not eq_entries:
        return " ".join(cmd.lower().split()), {}

    verb = " ".join(cmd[: eq_entries[0][0]].lower().split())
    params: Dict[str, str] = {}
    for idx, (_, key, eq_pos) in enumerate(eq_entries):
        val_end = eq_entries[idx + 1][0] if idx + 1 < len(eq_entries) else n
        val = cmd[eq_pos + 1 : val_end].strip()
        params[key] = val
    return verb, params


def normalize_string_expr(raw_val: Optional[str]) -> Optional[str]:
    """Join Adams multi-line comma-separated quoted strings like '"a", "b"' -> '"a b"'."""
    if not raw_val:
        return raw_val
    val = raw_val.strip()
    # Match sequence of quoted strings separated by commas or '//'
    parts = re.findall(r'"((?:[^"\\]|\\.)*)"', val)
    if len(parts) > 1:
        reconstructed = re.sub(r'"(?:[^"\\]|\\.)*"', "", val)
        if re.fullmatch(r"[\s,/]+", reconstructed):
            return '"' + " ".join(p.strip() for p in parts if p.strip()) + '"'
    return val


def clean_token(val: Optional[str]) -> str:
    if not val:
        return ""
    return val.strip().strip('"').strip("'")


def split_db_path(db_path: str) -> List[str]:
    """Split '.MODEL.PART.OBJ' into ['MODEL', 'PART', 'OBJ']."""
    cleaned = db_path.strip().strip('"').strip("'").strip("()")
    return [seg for seg in cleaned.split(".") if seg]


def resolve_db_path(
    raw_path: Optional[str],
    default_model: Optional[str] = None,
    default_part: Optional[str] = None,
    expect_part_child: bool = False,
) -> Optional[str]:
    """Resolve relative Adams names against active defaults when possible."""
    if not raw_path:
        return None
    cleaned = clean_token(raw_path)
    if not cleaned:
        return None
    if cleaned.startswith("."):
        return cleaned
    if expect_part_child and default_part:
        return f"{default_part}.{cleaned}"
    if default_model:
        return f"{default_model}.{cleaned}"
    return cleaned


def infer_parent_part(obj_path: str) -> Optional[str]:
    segs = split_db_path(obj_path)
    if len(segs) >= 3:
        return f".{segs[0]}.{segs[1]}"
    return None


def is_ascii(text: str) -> bool:
    try:
        text.encode("ascii")
        return True
    except UnicodeEncodeError:
        return False


def has_unsafe_name_chars(db_path: str) -> bool:
    """Detect spaces or invalid characters in Adams database object segments."""
    if not db_path:
        return False
    for seg in split_db_path(db_path):
        if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", seg):
            return True
    return False


def parse_float_safe(raw: Optional[str]) -> Optional[float]:
    if raw is None:
        return None
    s = raw.strip().strip("()")
    try:
        return float(s)
    except ValueError:
        return None


def parse_euler_z_axis(orientation: Optional[str], default_angle_unit: str = "deg") -> Optional[Tuple[float, float, float]]:
    """
    Compute the local Z-axis unit vector from Adams Body-fixed 3-1-3 (Z-X-Z) Euler angles
    (psi, theta, phi):
        z_local = (sin(psi)*sin(theta), -cos(psi)*sin(theta), cos(theta))
    """
    if not orientation:
        return None
    raw = orientation.strip().strip("()")
    tokens = [t.strip() for t in raw.split(",")]
    if len(tokens) != 3:
        return None

    angles_rad: List[float] = []
    for tok in tokens:
        m = re.fullmatch(r"([+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[Ee][+-]?\d+)?)\s*([dDrR]?)", tok)
        if not m:
            return None
        val = float(m.group(1))
        suffix = m.group(2).lower()
        if suffix == "d":
            angles_rad.append(math.radians(val))
        elif suffix == "r":
            angles_rad.append(val)
        else:
            if default_angle_unit.lower().startswith("rad"):
                angles_rad.append(val)
            else:
                angles_rad.append(math.radians(val))

    psi, theta, _ = angles_rad
    zx = math.sin(psi) * math.sin(theta)
    zy = -math.cos(psi) * math.sin(theta)
    zz = math.cos(theta)
    snap = lambda v: 0.0 if abs(v) < 1e-9 else round(v, 4)
    return (snap(zx), snap(zy), snap(zz))


def is_auto_geometry_marker(marker_short_name: str) -> bool:
    """Heuristic to distinguish noisy CAD/Parasolid auto markers from user/key markers."""
    low = marker_short_name.lower()
    if low == "cm":
        return False
    if re.fullmatch(r"psmar\d+", low):
        return True
    if re.fullmatch(r"marker_\d+", low):
        return True
    if re.fullmatch(r"mar_\d+", low):
        return True
    return False


def inspect_cmd_file(filepath: Path) -> Dict[str, Any]:
    summary: Dict[str, Any] = {
        "file": str(filepath),
        "models": [],
        "units": {},
        "gravity": {},
        "materials": [],
        "imported_files": [],
        "solver_settings": [],
        "parts": {},
        "joints": [],
        "motions": [],
        "forces": [],
        "contacts": [],
        "measures": [],
        "variables": [],
        "udes_and_friction": [],
        "non_ascii_names": [],
        "unsafe_names": [],
        "stats": defaultdict(int),
    }

    current_model: Optional[str] = None
    current_part: Optional[str] = None
    current_cs: Optional[str] = None
    seen_geom_by_part: Dict[str, Dict[str, Dict[str, str]]] = defaultdict(dict)
    marker_index: Dict[str, Dict[str, Any]] = {}

    def check_name(name: Optional[str]):
        if not name:
            return
        if not is_ascii(name):
            if name not in summary["non_ascii_names"]:
                summary["non_ascii_names"].append(name)
        elif has_unsafe_name_chars(name):
            if name not in summary["unsafe_names"]:
                summary["unsafe_names"].append(name)

    def ensure_part(part_path: str, part_type: str = "rigid_body") -> Dict[str, Any]:
        check_name(part_path)
        if part_path not in summary["parts"]:
            segs = split_db_path(part_path)
            summary["parts"][part_path] = {
                "path": part_path,
                "short_name": segs[-1] if segs else part_path,
                "type": part_type,
                "location": None,
                "orientation": None,
                "mass": None,
                "ixx": None,
                "iyy": None,
                "izz": None,
                "material": None,
                "density": None,
                "cm_marker": None,
                "geometries": [],
                "markers": [],
            }
        elif part_type != "rigid_body":
            summary["parts"][part_path]["type"] = part_type
        return summary["parts"][part_path]

    def register_geometry(geom_path: str, kind: str, authoritative: bool = True):
        check_name(geom_path)
        parent = infer_parent_part(geom_path)
        if not parent:
            return
        p = ensure_part(parent)
        existing = seen_geom_by_part[parent].get(geom_path)
        if existing is None:
            entry = {"path": geom_path, "kind": kind}
            seen_geom_by_part[parent][geom_path] = entry
            p["geometries"].append(entry)
            summary["stats"]["geometries"] += 1
        elif authoritative and "inferred" in existing["kind"]:
            existing["kind"] = kind

    for _, cmd in iter_adams_commands(filepath):
        summary["stats"]["total_commands"] += 1
        verb, params = parse_command(cmd)
        if not verb:
            continue

        # 0. Defaults tracking
        if verb.startswith("defaults model"):
            if "model_name" in params:
                current_model = clean_token(params["model_name"])
            if "part_name" in params:
                current_part = resolve_db_path(params["part_name"], current_model)
        elif verb.startswith("defaults coordinate_system"):
            if "default_coordinate_system" in params:
                current_cs = clean_token(params["default_coordinate_system"])
        elif verb.startswith("defaults units"):
            for k in ("length", "mass", "force", "time", "angle", "frequency"):
                if k in params:
                    summary["units"][k] = clean_token(params[k])

        # 1. Model
        elif verb.startswith("model create"):
            mname = clean_token(params.get("model_name"))
            if mname:
                check_name(mname)
                current_model = mname
                if mname not in summary["models"]:
                    summary["models"].append(mname)

        # 2. Imported CAD / Parasolid files
        elif verb.startswith("file parasolid read") or verb.startswith("file step read") or verb.startswith("file iges read"):
            summary["imported_files"].append({
                "kind": verb,
                "file_name": clean_token(params.get("file_name")),
                "model_name": clean_token(params.get("model_name")) or current_model,
                "part_name": clean_token(params.get("part_name")),
            })

        # 3. Gravity
        elif verb.startswith("force create body gravitational") or verb.startswith("force modify body gravitational"):
            for k in ("gravity_field_name", "x_component_gravity", "y_component_gravity", "z_component_gravity"):
                if k in params:
                    summary["gravity"][k] = params[k]

        # 4. Materials
        elif verb.startswith("material create"):
            mat = resolve_db_path(params.get("material_name"), current_model)
            if mat:
                check_name(mat)
                summary["materials"].append({
                    "name": mat,
                    "density": params.get("density"),
                    "youngs_modulus": params.get("youngs_modulus"),
                    "poissons_ratio": params.get("poissons_ratio"),
                })

        # 5. Parts
        elif verb.startswith("part create rigid_body") or verb.startswith("part modify rigid_body"):
            pname = resolve_db_path(params.get("part_name"), current_model)
            if pname:
                p = ensure_part(pname, "rigid_body")
                current_part = pname
                if "location" in params:
                    p["location"] = params["location"]
                if "orientation" in params:
                    p["orientation"] = params["orientation"]
                if "mass" in params:
                    p["mass"] = params["mass"]
                for ik in ("ixx", "iyy", "izz", "density"):
                    if ik in params:
                        p[ik] = params[ik]
                if "material_type" in params:
                    p["material"] = clean_token(params["material_type"])
                elif "material" in params:
                    p["material"] = clean_token(params["material"])
                if "center_of_mass_marker" in params:
                    p["cm_marker"] = clean_token(params["center_of_mass_marker"])

        elif verb.startswith("part create flexible_body") or verb.startswith("part modify flexible_body"):
            pname = resolve_db_path(params.get("flexible_body_name") or params.get("part_name"), current_model)
            if pname:
                p = ensure_part(pname, "flexible_body")
                current_part = pname
                if "modal_neutral_file_name" in params:
                    p["mnf_file"] = clean_token(params.get("modal_neutral_file_name"))

        # 6. Markers (create & modify)
        elif verb.startswith("marker create"):
            mname = resolve_db_path(params.get("marker_name"), current_model, current_part, expect_part_child=True)
            if mname:
                check_name(mname)
                parent = infer_parent_part(mname)
                short = split_db_path(mname)[-1] if split_db_path(mname) else mname
                if parent:
                    p = ensure_part(parent)
                    rel = clean_token(params.get("relative_to")) or current_cs
                    ori = params.get("orientation")
                    default_angle = summary["units"].get("angle", "deg")
                    z_axis = parse_euler_z_axis(ori, default_angle)
                    m_obj = {
                        "path": mname,
                        "short_name": short,
                        "location": params.get("location"),
                        "orientation": ori,
                        "z_axis": list(z_axis) if z_axis else None,
                        "relative_to": rel,
                        "auto_like": is_auto_geometry_marker(short),
                    }
                    p["markers"].append(m_obj)
                    marker_index[mname] = m_obj
                    summary["stats"]["markers"] += 1

        elif verb.startswith("marker modify"):
            mname = resolve_db_path(params.get("marker_name"), current_model, current_part, expect_part_child=True)
            if mname and mname in marker_index:
                m_obj = marker_index[mname]
                if "location" in params:
                    m_obj["location"] = params["location"]
                if "orientation" in params:
                    m_obj["orientation"] = params["orientation"]
                    default_angle = summary["units"].get("angle", "deg")
                    z_axis = parse_euler_z_axis(params["orientation"], default_angle)
                    m_obj["z_axis"] = list(z_axis) if z_axis else None
                if "relative_to" in params:
                    m_obj["relative_to"] = clean_token(params["relative_to"])

        # 7. Geometries (explicit create + CAD/Parasolid attributes)
        elif verb.startswith("geometry create"):
            geom_name = None
            geom_kind = verb.replace("geometry create", "").strip()
            for key in GEOM_NAME_KEYS:
                if key in params:
                    geom_name = resolve_db_path(params[key], current_model, current_part, expect_part_child=True)
                    break
            if geom_name:
                register_geometry(geom_name, geom_kind, authoritative=True)

        elif verb.startswith("geometry attributes"):
            gname = resolve_db_path(params.get("geometry_name"), current_model, current_part, expect_part_child=True)
            if gname:
                register_geometry(gname, "solid (inferred from geometry attributes)", authoritative=False)

        elif verb.startswith("entity attributes"):
            ename = resolve_db_path(params.get("entity_name"), current_model, current_part, expect_part_child=True)
            if ename:
                segs = split_db_path(ename)
                if len(segs) >= 3 and GEOM_SHORT_PREFIX_RE.match(segs[-1]) and ename not in marker_index:
                    register_geometry(ename, "solid (inferred from entity attributes)", authoritative=False)

        # 8. Constraints (Joints, Primitives, Couplers, Motions)
        elif (
            verb.startswith("constraint create joint")
            or verb.startswith("constraint create primitive_joint")
            or verb.startswith("constraint create complex_joint")
        ):
            jname = resolve_db_path(
                params.get("joint_name") or params.get("jprim_name") or params.get("coupler_name") or params.get("gear_name"),
                current_model,
            )
            check_name(jname)
            summary["joints"].append({
                "name": jname,
                "kind": verb.replace("constraint create", "").strip(),
                "i_marker": clean_token(params.get("i_marker_name")),
                "j_marker": clean_token(params.get("j_marker_name")),
                "joint_names": params.get("joint_name") if "complex_joint" in verb else None,
                "friction_enabled": params.get("friction_enabled"),
            })

        elif verb.startswith("constraint create motion"):
            mname = resolve_db_path(params.get("motion_name"), current_model)
            check_name(mname)
            summary["motions"].append({
                "name": mname,
                "joint": clean_token(params.get("joint_name")),
                "type_of_freedom": clean_token(params.get("type_of_freedom")),
                "time_derivative": clean_token(params.get("time_derivative")),
                "function": normalize_string_expr(params.get("function")),
            })

        # 9. Forces
        elif verb.startswith("force create"):
            fname = None
            for k in FORCE_NAME_KEYS:
                if k in params:
                    fname = resolve_db_path(params[k], current_model)
                    break
            if fname:
                check_name(fname)
                summary["forces"].append({
                    "name": fname,
                    "kind": verb.replace("force create", "").strip(),
                    "i_marker": clean_token(params.get("i_marker_name") or params.get("action_marker")),
                    "j_marker": clean_token(params.get("j_marker_name") or params.get("reaction_marker")),
                    "function": normalize_string_expr(params.get("function")),
                })

        # 10. Contacts
        elif verb.startswith("contact create"):
            cname = resolve_db_path(params.get("contact_name"), current_model)
            check_name(cname)
            i_geom = clean_token(params.get("i_geometry_name"))
            j_geom = clean_token(params.get("j_geometry_name"))
            if i_geom:
                register_geometry(i_geom, "solid (inferred from contact)", authoritative=False)
            if j_geom:
                register_geometry(j_geom, "solid (inferred from contact)", authoritative=False)
            summary["contacts"].append({
                "name": cname,
                "type": clean_token(params.get("type")),
                "i_geometry": i_geom,
                "j_geometry": j_geom,
                "stiffness": params.get("stiffness"),
                "damping": params.get("damping"),
                "exponent": params.get("exponent"),
                "dmax": params.get("dmax"),
                "coulomb_friction": clean_token(params.get("coulomb_friction")),
                "mu_static": params.get("mu_static"),
                "mu_dynamic": params.get("mu_dynamic"),
            })

        # 11. Measures
        elif verb.startswith("measure create"):
            mname = resolve_db_path(params.get("measure_name"), current_model)
            check_name(mname)
            summary["measures"].append({
                "name": mname,
                "kind": verb.replace("measure create", "").strip(),
                "object": clean_token(params.get("object")),
                "characteristic": clean_token(params.get("characteristic")),
                "function": normalize_string_expr(params.get("function")),
            })

        # 12. Design Variables
        elif verb.startswith("variable create") or verb.startswith("variable set"):
            vname = resolve_db_path(params.get("variable_name"), current_model)
            if vname:
                check_name(vname)
                summary["variables"].append({
                    "name": vname,
                    "real_value": params.get("real_value"),
                    "range": params.get("range"),
                })

        # 13. UDE / Friction
        elif verb.startswith("ude create") or verb.startswith("friction create"):
            uname = resolve_db_path(params.get("instance_name") or params.get("friction_name"), current_model)
            check_name(uname)
            summary["udes_and_friction"].append({
                "name": uname,
                "kind": verb,
                "definition": clean_token(params.get("definition_name")),
                "joint": clean_token(params.get("joint_name")),
            })

        # 14. Existing Solver Settings (useful for mirroring version-exact syntax!)
        elif (
            verb.startswith("executive_control")
            or verb.startswith("integrator")
            or verb.startswith("solver_settings")
            or verb.startswith("simulation single_run")
        ):
            summary["solver_settings"].append({"verb": verb, "params": params})

    # Post-pass: compute blockers
    missing_or_zero_mass: List[str] = []
    parts_without_user_markers: List[str] = []
    material_without_geometry: List[str] = []
    for part_path, p in summary["parts"].items():
        is_ground = p["short_name"].lower() == "ground"
        if is_ground:
            continue
        if p["type"] == "rigid_body":
            m_val = parse_float_safe(p["mass"])
            has_valid_mass = m_val is not None and m_val > 0.0
            has_material = bool(p["material"])
            if not has_valid_mass and not has_material:
                missing_or_zero_mass.append(part_path)
            elif m_val is not None and m_val <= 0.0:
                missing_or_zero_mass.append(f"{part_path} (mass={p['mass']})")
            elif has_material and not has_valid_mass and not p["geometries"]:
                material_without_geometry.append(part_path)

        user_markers = [m for m in p["markers"] if not m["auto_like"] and m["short_name"].lower() != "cm"]
        if not user_markers:
            parts_without_user_markers.append(part_path)

    summary["blockers"] = {
        "non_ascii_names": summary["non_ascii_names"],
        "unsafe_names": summary["unsafe_names"],
        "missing_or_zero_mass": missing_or_zero_mass,
        "material_without_geometry": material_without_geometry,
        "parts_without_user_markers": parts_without_user_markers,
    }
    summary["stats"] = dict(summary["stats"])
    return summary


def format_markdown(summary: Dict[str, Any], show_all_markers: bool, max_markers: int) -> str:
    lines: List[str] = []
    lines.append(f"# Adams Model Summary: `{Path(summary['file']).name}`")
    lines.append("")
    models = ", ".join(f"`{m}`" for m in summary["models"]) or "_(none detected)_"
    lines.append(f"- **Model(s)**: {models}")
    if summary["units"]:
        u = ", ".join(f"{k}=`{v}`" for k, v in summary["units"].items())
        lines.append(f"- **Units**: {u}")
    else:
        lines.append("- **Units**: _(not explicit in file — confirm with user, e.g. MMKS)_")
    if summary["gravity"]:
        g = ", ".join(f"{k}=`{v}`" for k, v in summary["gravity"].items())
        lines.append(f"- **Gravity**: {g}")
    else:
        lines.append("- **Gravity**: _(not explicit in file — confirm -Y or -Z with user)_")

    if summary["materials"]:
        mats = ", ".join(f"`{m['name']}`" for m in summary["materials"])
        lines.append(f"- **Materials defined**: {mats}")

    if summary["imported_files"]:
        imps = ", ".join(f"`{f['file_name']}` ({f['kind']})" for f in summary["imported_files"])
        lines.append(f"- **CAD Imports**: {imps}")

    # Actionable blockers upfront
    b = summary["blockers"]
    blocker_lines: List[str] = []
    if b["non_ascii_names"]:
        blocker_lines.append(
            "- **Non-ASCII database names** (high risk of Solver/Insight crash): "
            + ", ".join(f"`{n}`" for n in b["non_ascii_names"][:15])
        )
    if b["unsafe_names"]:
        blocker_lines.append(
            "- **Unsafe identifier characters (spaces/hyphens/leading digits)**: "
            + ", ".join(f"`{n}`" for n in b["unsafe_names"][:15])
        )
    if b["missing_or_zero_mass"]:
        blocker_lines.append(
            f"- **Missing or zero mass ({len(b['missing_or_zero_mass'])} part(s))**: "
            + ", ".join(f"`{x}`" for x in b["missing_or_zero_mass"][:10])
        )
    if b["material_without_geometry"]:
        blocker_lines.append(
            "- **Material assigned but no solid geometry found in `.cmd`** (verify CAD `.xmt_txt` import or assign explicit mass): "
            + ", ".join(f"`{x}`" for x in b["material_without_geometry"][:10])
        )
    if b["parts_without_user_markers"]:
        blocker_lines.append(
            f"- **Moving part(s) with no user-placed Markers ({len(b['parts_without_user_markers'])})**: "
            + ", ".join(f"`{x}`" for x in b["parts_without_user_markers"][:10])
            + " *(OK if mating parts hold reference Markers for `relative_to` cloning)*"
        )
    if blocker_lines:
        lines.append("")
        lines.append("## Pre-Flight Checks & Blockers")
        lines.extend(blocker_lines)

    lines.append("")
    lines.append(f"## Parts ({len(summary['parts'])})")
    for part_path, p in summary["parts"].items():
        m_val = parse_float_safe(p["mass"])
        if p["mass"] is not None:
            mass_str = f"{p['mass']} (ZERO/INVALID!)" if (m_val is not None and m_val <= 0.0) else p["mass"]
            if p["ixx"] or p["iyy"] or p["izz"]:
                mass_str += f" [Ixx={p['ixx']}, Iyy={p['iyy']}, Izz={p['izz']}]"
        elif p["material"]:
            mass_str = f"material={p['material']}"
        else:
            mass_str = "ground" if p["short_name"].lower() == "ground" else "UNSET"

        geoms = ", ".join(f"`{g['path']}` ({g['kind']})" for g in p["geometries"][:6])
        if len(p["geometries"]) > 6:
            geoms += f" ... (+{len(p['geometries']) - 6} more)"
        lines.append(f"- **`{part_path}`** [{p['type']}] | Mass: `{mass_str}`")
        if p["location"] or p["orientation"]:
            lines.append(f"  - Part Pose: loc=`({p['location'] or 'default'})`, ori=`({p['orientation'] or 'default'})`")
        if geoms:
            lines.append(f"  - Geometries: {geoms}")
        markers = p["markers"]
        filtered = markers if show_all_markers else [m for m in markers if not m["auto_like"]]
        hidden_count = len(markers) - len(filtered)
        if filtered:
            lines.append(f"  - Key Markers ({len(filtered)} shown, {hidden_count} auto-markers hidden):")
            for m in filtered[:max_markers]:
                loc = m["location"] or "default"
                ori = m["orientation"] or "default"
                rel = f" | rel=`{m['relative_to']}`" if m["relative_to"] else ""
                z_str = f" | Z-axis=`{m['z_axis']}`" if m["z_axis"] else ""
                lines.append(f"    - `{m['path']}` | loc=`({loc})` | ori=`({ori})`{z_str}{rel}")
            if len(filtered) > max_markers:
                lines.append(f"    - _... (+{len(filtered) - max_markers} more; pass `--max-markers` to view)_")
        elif hidden_count > 0:
            lines.append(f"  - Markers: _{hidden_count} auto-generated markers only (no user-named markers)_")

    def emit_section(title: str, items: List[Dict[str, Any]], fmt):
        if not items:
            return
        lines.append("")
        lines.append(f"## {title} ({len(items)})")
        for it in items:
            lines.append(f"- {fmt(it)}")

    emit_section(
        "Existing Joints",
        summary["joints"],
        lambda x: f"`{x['name']}` ({x['kind']}): I=`{x['i_marker']}`, J=`{x['j_marker']}`"
        + (f", joints=`{x['joint_names']}`" if x.get("joint_names") else "")
        + (f", friction=`{x['friction_enabled']}`" if x.get("friction_enabled") else ""),
    )
    emit_section(
        "Existing Motions",
        summary["motions"],
        lambda x: f"`{x['name']}` on `{x['joint']}` ({x['type_of_freedom']}/{x['time_derivative']}): `{x['function']}`",
    )
    emit_section(
        "Existing Forces",
        summary["forces"],
        lambda x: f"`{x['name']}` ({x['kind']}): I=`{x['i_marker']}`, J=`{x['j_marker']}`"
        + (f", fn=`{x['function']}`" if x.get("function") else ""),
    )
    emit_section(
        "Existing Contacts",
        summary["contacts"],
        lambda x: f"`{x['name']}` ({x['type']}): I=`{x['i_geometry']}` vs J=`{x['j_geometry']}` | K=`{x['stiffness']}`, C=`{x['damping']}`, e=`{x['exponent']}`, dmax=`{x['dmax']}`, fric=`{x['coulomb_friction']}`",
    )
    emit_section(
        "Existing Measures",
        summary["measures"],
        lambda x: f"`{x['name']}` ({x['kind']}): obj=`{x['object']}`, char=`{x['characteristic']}`, fn=`{x['function']}`",
    )
    emit_section(
        "Existing Design Variables",
        summary["variables"],
        lambda x: f"`{x['name']}` = `{x['real_value']}` (range: `{x['range']}`)",
    )
    emit_section(
        "UDEs / Friction Objects",
        summary["udes_and_friction"],
        lambda x: f"`{x['name']}` ({x['kind']}): def=`{x['definition']}`, joint=`{x['joint']}`",
    )
    emit_section(
        "Existing Solver / Simulation Settings",
        summary["solver_settings"],
        lambda x: f"`{x['verb']}`: " + ", ".join(f"{k}=`{v}`" for k, v in list(x["params"].items())[:8]),
    )

    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description="Inspect an exported Adams View .cmd file.")
    parser.add_argument("cmd_file", help="Path to exported Adams View .cmd file")
    parser.add_argument("--json", action="store_true", help="Output raw JSON instead of Markdown")
    parser.add_argument("--all-markers", action="store_true", help="Include auto-generated MARKER_*/PSMAR* markers")
    parser.add_argument("--max-markers", type=int, default=20, help="Max markers displayed per part (default: 20)")
    args = parser.parse_args()

    path = Path(args.cmd_file)
    if not path.is_file():
        print(f"ERROR: File not found: {path}", file=sys.stderr)
        sys.exit(1)

    summary = inspect_cmd_file(path)
    if args.json:
        print(json.dumps(summary, indent=2, ensure_ascii=False))
    else:
        print(format_markdown(summary, show_all_markers=args.all_markers, max_markers=args.max_markers))


if __name__ == "__main__":
    main()
