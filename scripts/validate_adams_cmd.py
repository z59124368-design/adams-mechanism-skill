#!/usr/bin/env python3
"""
Static validator / linter for staged MSC/Hexagon Adams View Command Language (.cmd) scripts.

Validates generated setup scripts (e.g., 01_base_kinematics.cmd, 02_physics_reliability.cmd,
03_worst_case_overrides.cmd) BEFORE handing them to the user for Adams View import:
- ASCII hygiene (flags non-ASCII characters in code/names and warns on comments)
- Line continuation '&' integrity (detects missing '&' or dangling '&' at EOF)
- Balanced quotes, parentheses (...), and braces {...} (including inside function strings)
- Database cross-reference integrity against --base model_base.cmd and prior commands
- Duplicate entity creation detection (prevents accidental overwrite/collision)
- Mechanical/Adams physics sanity checks (same-part joints/contacts, zero mass, MMKS
  density traps, abrupt MOTION laws, FM() misuse in friction torque formulas, contact params)

Zero external dependencies (Python 3.8+ standard library only).
"""

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Set, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from inspect_adams_cmd import (  # noqa: E402
    FORCE_NAME_KEYS,
    GEOM_NAME_KEYS,
    clean_token,
    infer_parent_part,
    inspect_cmd_file,
    is_ascii,
    iter_adams_commands,
    normalize_string_expr,
    parse_command,
    parse_float_safe,
    resolve_db_path,
    split_db_path,
    strip_comment,
)

BUILTIN_MATERIAL_SHORTS = {
    "steel",
    "aluminum",
    "titanium",
    "brass",
    "cast_iron",
    "copper",
    "magnesium",
    "stainless_steel",
    "acrylic",
    "nylon",
    "polycarbonate",
    "rubber",
    "wood",
}

SMOOTH_MOTION_FN_RE = re.compile(
    r"\b(?:STEP|STEP5|HAVSIN|SIN|COS|AKISPL|CUBSPL|CURVE|POLY|SHF|VARVAL|IMPACT|BISTOP)\s*\(",
    re.I,
)

DB_REF_IN_EXPR_RE = re.compile(r"(?<![A-Za-z0-9_])(\.[A-Za-z_][A-Za-z0-9_]*(?:\.[A-Za-z_][A-Za-z0-9_]*)+)")


def check_balanced_delimiters(text: str) -> Optional[str]:
    """Check balanced quotes, (), and {} outside quotes."""
    in_double = False
    in_single = False
    escaped = False
    stack: List[str] = []
    pairs = {")": "(", "}": "{"}

    for ch in text:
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
        elif not in_double and not in_single:
            if ch in ("(", "{"):
                stack.append(ch)
            elif ch in (")", "}"):
                if not stack or stack[-1] != pairs[ch]:
                    return f"Unmatched closing '{ch}'"
                stack.pop()

    if in_double:
        return "Unclosed double quote (\")"
    if in_single:
        return "Unclosed single quote (')"
    if stack:
        return f"Unclosed '{stack[-1]}'"
    return None


def check_balanced_parens_in_expr(expr: str) -> Optional[str]:
    """Check balanced () and {} inside a function expression string."""
    depth_p = 0
    depth_b = 0
    for ch in expr:
        if ch == "(":
            depth_p += 1
        elif ch == ")":
            depth_p -= 1
            if depth_p < 0:
                return "Unmatched ')' inside function expression"
        elif ch == "{":
            depth_b += 1
        elif ch == "}":
            depth_b -= 1
            if depth_b < 0:
                return "Unmatched '}' inside function expression"
    if depth_p != 0:
        return f"Unclosed '(' inside function expression (missing {depth_p} ')')"
    if depth_b != 0:
        return f"Unclosed '{{' inside function expression (missing {depth_b} '}}')"
    return None


class ModelRegistry:
    """Tracks Adams View database entities across base model + staged scripts."""

    def __init__(self, has_base: bool = False):
        self.has_base = has_base
        self.models: Set[str] = set()
        self.parts: Set[str] = set()
        self.markers: Set[str] = set()
        self.geometries: Set[str] = set()
        self.materials: Set[str] = set()
        self.joints: Set[str] = set()
        self.motions: Set[str] = set()
        self.forces: Set[str] = set()
        self.contacts: Set[str] = set()
        self.measures: Set[str] = set()
        self.variables: Set[str] = set()
        self.udes: Set[str] = set()
        self.units: Dict[str, str] = {}

    def load_from_summary(self, summary: Dict[str, Any]):
        self.has_base = True
        self.units.update(summary.get("units", {}))
        for m in summary.get("models", []):
            self.add_model(m)
        for mat in summary.get("materials", []):
            if mat.get("name"):
                self.materials.add(mat["name"].lower())
        for part_path, p in summary.get("parts", {}).items():
            self.add_part(part_path)
            for mk in p.get("markers", []):
                if mk.get("path"):
                    self.markers.add(mk["path"].lower())
            for g in p.get("geometries", []):
                if g.get("path"):
                    self.geometries.add(g["path"].lower())
        for j in summary.get("joints", []):
            if j.get("name"):
                self.joints.add(j["name"].lower())
        for mo in summary.get("motions", []):
            if mo.get("name"):
                self.motions.add(mo["name"].lower())
        for f in summary.get("forces", []):
            if f.get("name"):
                self.forces.add(f["name"].lower())
        for c in summary.get("contacts", []):
            if c.get("name"):
                self.contacts.add(c["name"].lower())
        for me in summary.get("measures", []):
            if me.get("name"):
                self.measures.add(me["name"].lower())
        for v in summary.get("variables", []):
            if v.get("name"):
                self.variables.add(v["name"].lower())
        for u in summary.get("udes_and_friction", []):
            if u.get("name"):
                self.udes.add(u["name"].lower())

    def add_model(self, model_path: str):
        ml = model_path.lower()
        self.models.add(ml)
        self.parts.add(f"{ml}.ground")

    def add_part(self, part_path: str):
        pl = part_path.lower()
        self.parts.add(pl)
        segs = split_db_path(part_path)
        if len(segs) >= 2:
            self.add_model(f".{segs[0]}")
        # Every rigid body has an implicit cm marker once mass properties exist
        if not pl.endswith(".ground"):
            self.markers.add(f"{pl}.cm")

    def all_entities(self) -> Set[str]:
        return (
            self.models
            | self.parts
            | self.markers
            | self.geometries
            | self.materials
            | self.joints
            | self.motions
            | self.forces
            | self.contacts
            | self.measures
            | self.variables
            | self.udes
        )

    def has_material(self, mat_path: str) -> bool:
        ml = mat_path.lower()
        if ml in self.materials:
            return True
        segs = split_db_path(ml)
        if segs and segs[-1] in BUILTIN_MATERIAL_SHORTS:
            if len(segs) == 2 and (segs[0] == "materials" or f".{segs[0]}" in self.models):
                return True
        return False


def validate_scripts(cmd_files: List[Path], base_file: Optional[Path] = None) -> Dict[str, Any]:
    registry = ModelRegistry(has_base=base_file is not None)
    if base_file is not None:
        base_summary = inspect_cmd_file(base_file)
        registry.load_from_summary(base_summary)

    issues: List[Dict[str, Any]] = []
    file_stats: List[Dict[str, Any]] = []

    def add_issue(severity: str, code: str, filepath: Path, line_no: int, message: str):
        issues.append({
            "severity": severity,
            "code": code,
            "file": str(filepath),
            "line": line_no,
            "message": message,
        })

    ref_severity = "ERROR" if registry.has_base else "WARNING"

    for filepath in cmd_files:
        # Pass 1: raw line hygiene (ASCII + '&' continuation)
        prev_ended_amp = False
        last_code_line_no = 0
        non_ascii_comment_warned = False

        with filepath.open("r", encoding="utf-8", errors="replace") as fh:
            for line_no, raw_line in enumerate(fh, 1):
                code_part = strip_comment(raw_line)
                comment_part = raw_line[len(code_part) :]
                stripped_code = code_part.strip()

                if stripped_code and not is_ascii(stripped_code):
                    add_issue(
                        "ERROR",
                        "non_ascii_code",
                        filepath,
                        line_no,
                        f"Non-ASCII character in command/identifier: `{stripped_code[:80]}` (breaks Adams View/Solver).",
                    )
                elif comment_part and not is_ascii(comment_part) and not non_ascii_comment_warned:
                    non_ascii_comment_warned = True
                    add_issue(
                        "WARNING",
                        "non_ascii_comment",
                        filepath,
                        line_no,
                        "Non-ASCII text found in `!` comments (can garble or fail on Windows GBK Adams installs; prefer ASCII English comments).",
                    )

                if not stripped_code:
                    continue

                # Check orphaned parameter line missing '&' on previous command line
                if not prev_ended_amp and re.match(r"^[a-zA-Z_][a-zA-Z0-9_]*\s*=", stripped_code):
                    add_issue(
                        "ERROR",
                        "missing_continuation_ampersand",
                        filepath,
                        line_no,
                        f"Line starts with parameter assignment `{stripped_code[:60]}` but previous command line did not end with `&`.",
                    )

                prev_ended_amp = stripped_code.endswith("&")
                last_code_line_no = line_no

        if prev_ended_amp and last_code_line_no > 0:
            add_issue(
                "ERROR",
                "dangling_continuation_at_eof",
                filepath,
                last_code_line_no,
                "Last command line ends with `&` continuation at end of file.",
            )

        # Pass 2: logical command parsing, cross-reference & physics checks
        cmd_count = 0
        saw_model_verify = False
        current_model: Optional[str] = next(iter(registry.models), None)
        current_part: Optional[str] = None

        for line_no, cmd in iter_adams_commands(filepath):
            cmd_count += 1
            bal_err = check_balanced_delimiters(cmd)
            if bal_err:
                add_issue("ERROR", "unbalanced_syntax", filepath, line_no, f"{bal_err} in command: `{cmd[:90]}`")
                continue

            verb, params = parse_command(cmd)
            if not verb:
                continue

            # Track defaults
            if verb.startswith("defaults model"):
                if "model_name" in params:
                    current_model = clean_token(params["model_name"])
                if "part_name" in params:
                    current_part = resolve_db_path(params["part_name"], current_model)
            elif verb.startswith("defaults units"):
                for k in ("length", "mass", "force", "time", "angle", "frequency"):
                    if k in params:
                        registry.units[k] = clean_token(params[k]).lower()
            elif verb.startswith("model verify"):
                saw_model_verify = True
                mname = clean_token(params.get("model_name"))
                if mname and mname.lower() not in registry.models:
                    add_issue(ref_severity, "unknown_model", filepath, line_no, f"Model `{mname}` not found in base/prior commands.")

            # Model create
            elif verb.startswith("model create"):
                mname = clean_token(params.get("model_name"))
                if mname:
                    if mname.lower() in registry.models:
                        add_issue("ERROR", "duplicate_entity", filepath, line_no, f"Model `{mname}` already exists.")
                    registry.add_model(mname)
                    current_model = mname

            # Material create
            elif verb.startswith("material create"):
                mat = resolve_db_path(params.get("material_name"), current_model)
                if mat:
                    if mat.lower() in registry.materials:
                        add_issue("ERROR", "duplicate_entity", filepath, line_no, f"Material `{mat}` already exists.")
                    registry.materials.add(mat.lower())
                    dens = parse_float_safe(params.get("density"))
                    if dens is not None and dens > 1.0 and registry.units.get("length") == "mm" and registry.units.get("mass") == "kg":
                        add_issue(
                            "WARNING",
                            "mmks_density_unit_mismatch",
                            filepath,
                            line_no,
                            f"Material `{mat}` density={dens} looks like kg/m^3, but model units are MMKS (expected kg/mm^3, e.g. 7.8e-6 for steel).",
                        )

            # Part create / modify
            elif verb.startswith("part create rigid_body") or verb.startswith("part create flexible_body"):
                pname = resolve_db_path(params.get("part_name") or params.get("flexible_body_name"), current_model)
                if pname:
                    registry.add_part(pname)
                    current_part = pname

            elif verb.startswith("part modify rigid_body"):
                pname = resolve_db_path(params.get("part_name"), current_model)
                if pname:
                    if pname.lower() not in registry.parts:
                        add_issue(ref_severity, "unknown_part", filepath, line_no, f"Part `{pname}` not found in base/prior commands.")
                    if "material_type" in params:
                        mat = clean_token(params["material_type"])
                        if mat and not registry.has_material(mat):
                            add_issue(
                                "WARNING",
                                "unknown_material",
                                filepath,
                                line_no,
                                f"Material `{mat}` is not defined in model_base.cmd or standard built-ins; verify it exists in Adams View.",
                            )
                    if "mass" in params:
                        mv = parse_float_safe(params["mass"])
                        if mv is not None and mv <= 0.0:
                            add_issue("ERROR", "non_positive_mass", filepath, line_no, f"Part `{pname}` assigned non-positive mass={params['mass']}.")
                    if "density" in params:
                        dv = parse_float_safe(params["density"])
                        if dv is not None and dv > 1.0 and registry.units.get("length") == "mm" and registry.units.get("mass") == "kg":
                            add_issue(
                                "WARNING",
                                "mmks_density_unit_mismatch",
                                filepath,
                                line_no,
                                f"Part `{pname}` density={dv} looks like kg/m^3 in an MMKS model (expected kg/mm^3, e.g. 2.7e-6 for aluminum).",
                            )

            # Marker create / modify
            elif verb.startswith("marker create"):
                mname = resolve_db_path(params.get("marker_name"), current_model, current_part, expect_part_child=True)
                if mname:
                    ml = mname.lower()
                    if ml in registry.markers:
                        add_issue("ERROR", "duplicate_entity", filepath, line_no, f"Marker `{mname}` already exists; use a unique name or `marker modify`.")
                    parent = infer_parent_part(mname)
                    if parent and parent.lower() not in registry.parts:
                        add_issue(ref_severity, "unknown_part", filepath, line_no, f"Parent part `{parent}` for marker `{mname}` not found.")
                    rel = clean_token(params.get("relative_to"))
                    if rel and rel.lower() not in (registry.markers | registry.parts | registry.models):
                        add_issue(ref_severity, "unknown_relative_to", filepath, line_no, f"`relative_to = {rel}` on marker `{mname}` not found.")
                    registry.markers.add(ml)

            elif verb.startswith("marker modify"):
                mname = resolve_db_path(params.get("marker_name"), current_model, current_part, expect_part_child=True)
                if mname and mname.lower() not in registry.markers:
                    add_issue(ref_severity, "unknown_marker", filepath, line_no, f"Cannot modify unknown marker `{mname}`.")

            # Geometry create
            elif verb.startswith("geometry create"):
                for key in GEOM_NAME_KEYS:
                    if key in params:
                        gname = resolve_db_path(params[key], current_model, current_part, expect_part_child=True)
                        if gname:
                            registry.geometries.add(gname.lower())
                        break

            # Constraints: joints / primitives / couplers
            elif (
                verb.startswith("constraint create joint")
                or verb.startswith("constraint create primitive_joint")
                or verb.startswith("constraint create complex_joint")
            ):
                jname = resolve_db_path(
                    params.get("joint_name") or params.get("jprim_name") or params.get("coupler_name") or params.get("gear_name"),
                    current_model,
                )
                if jname:
                    if jname.lower() in registry.joints:
                        add_issue("ERROR", "duplicate_entity", filepath, line_no, f"Joint `{jname}` already exists.")
                    registry.joints.add(jname.lower())
                if "complex_joint" not in verb:
                    im = clean_token(params.get("i_marker_name"))
                    jm = clean_token(params.get("j_marker_name"))
                    if im and im.lower() not in registry.markers:
                        add_issue(ref_severity, "unknown_marker", filepath, line_no, f"Joint `{jname}` references unknown I-marker `{im}`.")
                    if jm and jm.lower() not in registry.markers:
                        add_issue(ref_severity, "unknown_marker", filepath, line_no, f"Joint `{jname}` references unknown J-marker `{jm}`.")
                    if im and jm:
                        ip = infer_parent_part(im)
                        jp = infer_parent_part(jm)
                        if ip and jp and ip.lower() == jp.lower():
                            add_issue("ERROR", "same_part_joint", filepath, line_no, f"Joint `{jname}` connects two markers on the SAME part `{ip}`.")

            elif verb.startswith("constraint create motion"):
                mname = resolve_db_path(params.get("motion_name"), current_model)
                if mname:
                    if mname.lower() in registry.motions:
                        add_issue("ERROR", "duplicate_entity", filepath, line_no, f"Motion `{mname}` already exists.")
                    registry.motions.add(mname.lower())
                jref = clean_token(params.get("joint_name"))
                if jref and jref.lower() not in registry.joints:
                    add_issue(ref_severity, "unknown_joint", filepath, line_no, f"Motion `{mname}` references unknown joint `{jref}`.")
                fn = normalize_string_expr(params.get("function"))
                if fn:
                    err = check_balanced_parens_in_expr(fn)
                    if err:
                        add_issue("ERROR", "unbalanced_function_expr", filepath, line_no, f"Motion `{mname}`: {err}")
                    if not SMOOTH_MOTION_FN_RE.search(fn):
                        add_issue(
                            "WARNING",
                            "abrupt_motion_function",
                            filepath,
                            line_no,
                            f"Motion `{mname}` function `{fn}` does not use STEP/STEP5/smooth law — verify zero initial velocity discontinuity at t=0.",
                        )

            # Forces
            elif verb.startswith("force create"):
                fname = None
                for k in FORCE_NAME_KEYS:
                    if k in params:
                        fname = resolve_db_path(params[k], current_model)
                        break
                if fname:
                    if fname.lower() in registry.forces:
                        add_issue("ERROR", "duplicate_entity", filepath, line_no, f"Force `{fname}` already exists.")
                    registry.forces.add(fname.lower())
                im = clean_token(params.get("i_marker_name") or params.get("action_marker"))
                jm = clean_token(params.get("j_marker_name") or params.get("reaction_marker"))
                if im and im.lower() not in registry.markers:
                    add_issue(ref_severity, "unknown_marker", filepath, line_no, f"Force `{fname}` references unknown I-marker `{im}`.")
                if jm and jm.lower() not in registry.markers:
                    add_issue(ref_severity, "unknown_marker", filepath, line_no, f"Force `{fname}` references unknown J-marker `{jm}`.")
                fn = normalize_string_expr(params.get("function"))
                if fn:
                    err = check_balanced_parens_in_expr(fn)
                    if err:
                        add_issue("ERROR", "unbalanced_function_expr", filepath, line_no, f"Force `{fname}`: {err}")
                    if clean_token(params.get("type_of_freedom")).lower() == "rotational" and re.search(r"\bFM\s*\(", fn, re.I):
                        add_issue(
                            "WARNING",
                            "fm_used_in_torque_formula",
                            filepath,
                            line_no,
                            f"Force `{fname}` uses `FM(...)` inside a rotational torque expression. Note: `FM(I,J)` returns applied force, NOT joint constraint reaction force — use `JOINT(joint, 0, comp, rm)` or native joint friction instead.",
                        )

            # Contacts
            elif verb.startswith("contact create"):
                cname = resolve_db_path(params.get("contact_name"), current_model)
                if cname:
                    if cname.lower() in registry.contacts:
                        add_issue("ERROR", "duplicate_entity", filepath, line_no, f"Contact `{cname}` already exists.")
                    registry.contacts.add(cname.lower())
                ig = clean_token(params.get("i_geometry_name"))
                jg = clean_token(params.get("j_geometry_name"))
                if ig and ig.lower() not in registry.geometries:
                    add_issue(ref_severity, "unknown_geometry", filepath, line_no, f"Contact `{cname}` references unknown I-geometry `{ig}`.")
                if jg and jg.lower() not in registry.geometries:
                    add_issue(ref_severity, "unknown_geometry", filepath, line_no, f"Contact `{cname}` references unknown J-geometry `{jg}`.")
                if ig and jg:
                    if ig.lower() == jg.lower():
                        add_issue("ERROR", "same_geometry_contact", filepath, line_no, f"Contact `{cname}` has identical I and J geometry `{ig}`.")
                    else:
                        ip = infer_parent_part(ig)
                        jp = infer_parent_part(jg)
                        if ip and jp and ip.lower() == jp.lower():
                            add_issue("ERROR", "same_part_contact", filepath, line_no, f"Contact `{cname}` pairs two geometries on the SAME part `{ip}`.")
                stiff = parse_float_safe(params.get("stiffness"))
                if stiff is not None and stiff <= 0.0:
                    add_issue("ERROR", "invalid_contact_param", filepath, line_no, f"Contact `{cname}` stiffness must be > 0 (got {stiff}).")
                damp = parse_float_safe(params.get("damping"))
                if damp is not None and damp < 0.0:
                    add_issue("ERROR", "invalid_contact_param", filepath, line_no, f"Contact `{cname}` damping must be >= 0 (got {damp}).")
                dmax = parse_float_safe(params.get("dmax"))
                if dmax is not None and dmax <= 0.0:
                    add_issue("ERROR", "invalid_contact_param", filepath, line_no, f"Contact `{cname}` dmax must be > 0 (got {dmax}).")
                exp = parse_float_safe(params.get("exponent"))
                if exp is not None and exp < 1.0:
                    add_issue("WARNING", "invalid_contact_param", filepath, line_no, f"Contact `{cname}` exponent={exp} < 1.0 (typically 1.5–2.2 for Hertzian IMPACT).")

            # Measures
            elif verb.startswith("measure create"):
                mname = resolve_db_path(params.get("measure_name"), current_model)
                if mname:
                    if mname.lower() in registry.measures:
                        add_issue("ERROR", "duplicate_entity", filepath, line_no, f"Measure `{mname}` already exists.")
                    registry.measures.add(mname.lower())
                obj = clean_token(params.get("object"))
                if obj and obj.lower() not in registry.all_entities():
                    add_issue(ref_severity, "unknown_measure_object", filepath, line_no, f"Measure `{mname}` references unknown object `{obj}`.")
                fn = normalize_string_expr(params.get("function"))
                if fn:
                    err = check_balanced_parens_in_expr(fn)
                    if err:
                        add_issue("ERROR", "unbalanced_function_expr", filepath, line_no, f"Measure `{mname}`: {err}")

            # Variables
            elif verb.startswith("variable create"):
                vname = resolve_db_path(params.get("variable_name"), current_model)
                if vname:
                    if vname.lower() in registry.variables:
                        add_issue("ERROR", "duplicate_entity", filepath, line_no, f"Variable `{vname}` already exists; use `variable modify`.")
                    registry.variables.add(vname.lower())

            # Friction / UDE
            elif verb.startswith("friction create") or verb.startswith("ude create"):
                uname = resolve_db_path(params.get("friction_name") or params.get("instance_name"), current_model)
                if uname:
                    registry.udes.add(uname.lower())
                jref = clean_token(params.get("joint_name"))
                if jref and jref.lower() not in registry.joints:
                    add_issue(ref_severity, "unknown_joint", filepath, line_no, f"`{uname}` references unknown joint `{jref}`.")

            # Modify commands: verify target exists
            elif " modify " in f" {verb} ":
                target = None
                for tk in (
                    "contact_name",
                    "joint_name",
                    "jprim_name",
                    "motion_name",
                    "variable_name",
                    "measure_name",
                    "friction_name",
                    *FORCE_NAME_KEYS,
                ):
                    if tk in params:
                        target = clean_token(params[tk])
                        break
                if target and target.startswith(".") and target.lower() not in registry.all_entities():
                    add_issue(ref_severity, "unknown_modify_target", filepath, line_no, f"`{verb}` targets unknown entity `{target}`.")

            # Cross-check dot-paths referenced inside any `function = "..."` expression
            if "function" in params:
                fn_norm = normalize_string_expr(params["function"]) or ""
                known_all = registry.all_entities()
                for m in DB_REF_IN_EXPR_RE.finditer(fn_norm):
                    ref = m.group(1)
                    if ref.lower() not in known_all:
                        add_issue(
                            ref_severity,
                            "unknown_expr_reference",
                            filepath,
                            line_no,
                            f"Function expression references unknown database path `{ref}`.",
                        )

        # Stage 1 heuristic: remind to include `model verify`
        if filepath.name.lower().startswith("01_") and not saw_model_verify:
            add_issue(
                "WARNING",
                "missing_model_verify",
                filepath,
                max(1, last_code_line_no),
                f"Stage 1 script `{filepath.name}` does not end with `model verify model_name = .<MODEL>`.",
            )

        file_stats.append({"file": str(filepath), "commands": cmd_count})

    err_count = sum(1 for i in issues if i["severity"] == "ERROR")
    warn_count = sum(1 for i in issues if i["severity"] == "WARNING")
    return {
        "base_file": str(base_file) if base_file else None,
        "files": file_stats,
        "passed": err_count == 0,
        "error_count": err_count,
        "warning_count": warn_count,
        "issues": issues,
    }


def format_markdown(report: Dict[str, Any]) -> str:
    lines: List[str] = []
    status = "PASS" if report["passed"] else "FAIL"
    lines.append(f"# Adams `.cmd` Validation Report: **{status}**")
    lines.append("")
    if report["base_file"]:
        lines.append(f"- **Base Model**: `{Path(report['base_file']).name}`")
    else:
        lines.append("- **Base Model**: _(none supplied — unresolved external refs reported as WARNING; pass `--base model_base.cmd` for full cross-checking)_")
    checked = ", ".join(f"`{Path(f['file']).name}` ({f['commands']} cmds)" for f in report["files"])
    lines.append(f"- **Scripts Checked**: {checked}")
    lines.append(f"- **Summary**: Errors = **{report['error_count']}**, Warnings = **{report['warning_count']}**")

    if not report["issues"]:
        lines.append("")
        lines.append("All static syntax, ASCII, continuation, reference, and physics checks passed cleanly.")
        return "\n".join(lines)

    errors = [i for i in report["issues"] if i["severity"] == "ERROR"]
    warnings = [i for i in report["issues"] if i["severity"] == "WARNING"]

    if errors:
        lines.append("")
        lines.append(f"## Errors ({len(errors)}) — Fix Before Delivering to User")
        for i in errors:
            lines.append(f"- `{Path(i['file']).name}:{i['line']}` [**{i['code']}**]: {i['message']}")

    if warnings:
        lines.append("")
        lines.append(f"## Warnings ({len(warnings)})")
        for i in warnings:
            lines.append(f"- `{Path(i['file']).name}:{i['line']}` [**{i['code']}**]: {i['message']}")

    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description="Validate generated Adams View .cmd scripts.")
    parser.add_argument("cmd_files", nargs="+", help="Staged .cmd file(s) to validate in import order")
    parser.add_argument("--base", type=str, default=None, help="Baseline exported model_base.cmd for cross-reference checks")
    parser.add_argument("--json", action="store_true", help="Output JSON instead of Markdown")
    parser.add_argument("--strict", action="store_true", help="Exit with code 1 on warnings as well as errors")
    args = parser.parse_args()

    base_path = Path(args.base) if args.base else None
    if base_path is not None and not base_path.is_file():
        print(f"ERROR: Base file not found: {base_path}", file=sys.stderr)
        sys.exit(1)

    cmd_paths: List[Path] = []
    for f in args.cmd_files:
        p = Path(f)
        if not p.is_file():
            print(f"ERROR: File not found: {p}", file=sys.stderr)
            sys.exit(1)
        cmd_paths.append(p)

    report = validate_scripts(cmd_paths, base_file=base_path)
    if args.json:
        print(json.dumps(report, indent=2, ensure_ascii=False))
    else:
        print(format_markdown(report))

    if report["error_count"] > 0 or (args.strict and report["warning_count"] > 0):
        sys.exit(1)


if __name__ == "__main__":
    main()
