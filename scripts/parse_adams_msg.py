#!/usr/bin/env python3
"""
High-speed, zero-dependency parser for MSC/Hexagon Adams Solver (.msg) and Adams View (.log) files.

Extracts:
- Run status (SUCCESS / SUCCESS_WITH_WARNINGS / FAILED / WARNINGS)
- Detected integrator & formulation (HHT vs GSTIFF, I3/SI2, ERROR, HMAX, HMIN)
- Numeric Gruebler DOF & redundant constraint counts
- Referenced Solver entities (JOINT/n, CONTACT/n, MARKER/n, .MODEL.OBJECT)
- Simulation timestamps & exact step-size collapse / crash time
- 12+ automated mechanical-engineering root-cause rules + ready-to-import patch .cmd hints

Zero external dependencies (Python 3.8+ standard library only).
"""

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Set


DIAGNOSTIC_RULES = [
    (
        "redundant_constraints",
        re.compile(r"redundant\s+constraint|over[- ]?constrained|removed\s+from\s+the\s+analysis", re.I),
        "Model has redundant constraints. Adams Solver dropped equations arbitrarily, which corrupts joint reaction forces and friction torques. Replace redundant Revolute joints with Cylindrical/Spherical/Inline joints or Bushings.",
    ),
    (
        "initial_conditions_failure",
        re.compile(r"initial\s+conditions?.*fail|displacement\s+ic.*fail|velocity\s+ic.*fail|failed\s+to\s+assemble", re.I),
        "Initial Conditions (assembly) failed at t=0. Check that mating I/J markers are colocated and Z-aligned (use relative_to cloning), and ensure STEP5/MOTION functions start at the exact initial joint angle/position.",
    ),
    (
        "static_equilibrium_failure",
        re.compile(r"static\s+equilibrium.*fail|statics?\s+failed|failed\s+to\s+find\s+static", re.I),
        "Static equilibrium analysis failed. Free-deploying mechanisms under spring/gravity loads typically have NO static equilibrium prior to hitting a stop — run Dynamic (Transient) directly instead of Static+Dynamic.",
    ),
    (
        "initial_penetration_or_contact",
        re.compile(r"initial\s+(?:overlap|penetration)|penetration\s+depth|depth.*exceed|contact.*(?:failed|error|warning)", re.I),
        "Severe contact penetration or initial geometry overlap detected. Verify >= 0.1 mm clearance in initial CAD state, reduce contact stiffness K (e.g. 2e4-5e4 N/mm^1.5), raise dmax slightly, or shrink Hmax around impact.",
    ),
    (
        "contact_geometry_or_facet",
        re.compile(r"facet|tessellat|parasolid.*contact|solid.*geometry.*contact|invalid\s+geometry", re.I),
        "Contact solid geometry / faceting issue detected. Check that CAD solids are watertight B-rep bodies (not open surface shells), refine contact facet tolerance in Adams View, or use BISTOP SFORCE for early-stage runs.",
    ),
    (
        "friction_chatter_or_stiction",
        re.compile(r"friction.*(?:converg|step|discontin|stiction|chatter)|stiction\s+transition", re.I),
        "Friction stick-slip chatter is stalling the solver. Increase stiction_transition_velocity (e.g. 1.0 -> 5.0 mm/s or 0.05 -> 0.1 rad/s) and friction_transition_velocity, or verify joint reaction forces are free of redundant-constraint spikes.",
    ),
    (
        "corrector_or_integrator_failure",
        re.compile(r"corrector\s+failed|integrator\s+failed|\bhmin\b|minimum\s+step\s+size|failed\s+to\s+converge|maximum\s+number\s+of\s+iterations", re.I),
        "Dynamic integrator failed to converge (hit HMIN or corrector limit). Try: (1) switch Integrator to HHT with Error=1e-4, (2) soften contact stiffness K or increase damping/dmax, (3) verify smooth STEP5 drive laws, (4) check for toggle/dead-point lock-up.",
    ),
    (
        "singular_matrix",
        re.compile(r"singular\s+(?:jacobian|matrix)|zero\s+pivot|lock[- ]?up|dead\s+point|rank\s+deficien", re.I),
        "Singular Jacobian / kinematic lock-up detected. Check for zero-mass moving parts, over-center dead points driven by displacement MOTION (switch to torque/force drive), or conflicting constraints.",
    ),
    (
        "zero_mass_or_inertia",
        re.compile(r"zero\s+mass|zero\s+inertia|mass\s+properties\s+not\s+defined|singular\s+mass|non[- ]?positive\s+definite\s+inertia", re.I),
        "One or more moving parts have zero/undefined mass or invalid inertia tensor. Assign valid material_type (with solid geometry) or explicit positive mass & Ixx/Iyy/Izz about the CM marker.",
    ),
    (
        "expression_or_function_error",
        re.compile(r"function\s+expression|division\s+by\s+zero|invalid\s+marker\s+id|error\s+evaluating\s+function|undefined\s+function", re.I),
        "Error inside a MOTION / SFORCE / MEASURE function expression. Check balanced parentheses, exact marker paths, and division-by-zero guards.",
    ),
    (
        "cmd_syntax_error",
        re.compile(r"unknown\s+command|invalid\s+parameter|syntax\s+error|object\s+not\s+found|does\s+not\s+exist|unrecognized\s+keyword", re.I),
        "Adams View .cmd syntax or database path mismatch. Run validate_adams_cmd.py against model_base.cmd, or click the setting once in GUI and inspect the last 10 lines of aview.log to align with this Adams version.",
    ),
    (
        "file_or_encoding_error",
        re.compile(r"cannot\s+open\s+file|file\s+not\s+found|invalid\s+character|non[- ]?ascii|failed\s+to\s+read\s+parasolid", re.I),
        "File path or encoding error. Ensure Adams working directory, filenames, and companion .xmt_txt/.mnf paths contain pure ASCII English characters with no spaces.",
    ),
]

SOLVER_ENTITY_RE = re.compile(
    r"\b(?:JOINT|JPRIM|CONTACT|MARKER|PART|SFORCE|VFORCE|GFORCE|MOTION|BUSHING|"
    r"SPRINGDAMPER|FRICTION|DIFF|VARIABLE|SENSOR|FLEX_BODY|COUPLER)/\d+\b",
    re.I,
)
DB_PATH_RE = re.compile(r"(?<![A-Za-z0-9_])(\.[A-Za-z_][A-Za-z0-9_]*(?:\.[A-Za-z_][A-Za-z0-9_]*)+)")
ZERO_ERROR_LINE_RE = re.compile(r"\b(?:0|no)\s+errors?\b|\berrors?\s*[:=]\s*0\b", re.I)
INTEGRATOR_RE = re.compile(
    r"\b(?:INTEGRATOR\s*=\s*|Using\s+)(HHT|GSTIFF|WSTIFF|ABAM|RKF45|CONSTANT_BDF|NEWMARK)\b",
    re.I,
)
FORMULATION_RE = re.compile(r"\b(?:FORMULATION\s*=\s*|\()(I3|SI2|SI1)\b", re.I)
SOLVER_PARAM_RE = re.compile(
    r"\b(ERROR|HMAX|HMIN|KMAX|MAXIT)\s*=\s*([+-]?\d+(?:\.\d+)?(?:[Ee][+-]?\d+)?)",
    re.I,
)
TIME_RE = re.compile(
    r"\btime\s*(?:[=:]\s*|\s+(?:is\s+)?)(?=[+-]?\d)([+-]?\d+(?:\.\d+)?(?:[Ee][+-]?\d+)?)",
    re.I,
)
NUMERIC_TABLE_ROW_RE = re.compile(
    r"^\s*([+-]?\d+\.\d+(?:[Ee][+-]?\d+)?)\s+[+-]?\d+\.\d+(?:[Ee][+-]?\d+)?\s+\d+"
)
GRUEBLER_NUM_RE = re.compile(r"(?:gruebler\s+count|degrees\s+of\s+freedom)\s*[:=]\s*([+-]?\d+)", re.I)
COMPLETION_RE = re.compile(r"simulation\s+completed|finished\s+normally|end\s+of\s+adams|completed\s+successfully", re.I)
ABORT_RE = re.compile(r"simulation\s+failed|execution\s+terminated|terminated\s+abnormally|aborting\s+simulation|cannot\s+continue", re.I)
ERROR_START_RE = re.compile(r"^(?:ERROR|FATAL|\*\*\*\s*ERROR|----\s*ERROR)", re.I)
WARNING_START_RE = re.compile(r"^(?:WARNING|\*\*\*\s*WARNING|----\s*WARNING)", re.I)
INLINE_ERROR_RE = re.compile(r"\b(?:ERROR:|Command\s+failed|Syntax\s+error)\b", re.I)
GRUEBLER_LINE_RE = re.compile(r"gruebler|degrees\s+of\s+freedom|number\s+of\s+dof", re.I)
REDUNDANT_LINE_RE = re.compile(r"redundant|removed\s+from\s+the\s+analysis", re.I)


def extract_entities(text: str) -> List[str]:
    found: List[str] = []
    for m in SOLVER_ENTITY_RE.finditer(text):
        tok = m.group(0).upper()
        if tok not in found:
            found.append(tok)
    for m in DB_PATH_RE.finditer(text):
        tok = m.group(1)
        if tok not in found:
            found.append(tok)
    return found


def build_patch_suggestions(res: Dict[str, Any], triggered_rules: Set[str]) -> List[str]:
    """Generate concrete copy-paste AVCL patch hints for offending entities."""
    patches: List[str] = []
    db_entities = [e for e in res["referenced_entities"] if e.startswith(".")]
    contact_paths = [e for e in db_entities if "cnt" in e.lower() or "contact" in e.lower()]
    if (
        {"initial_penetration_or_contact", "corrector_or_integrator_failure"} & triggered_rules
        and contact_paths
    ):
        for cp in contact_paths[:3]:
            patches.append(
                f"! Soften suspect contact `{cp}` (reduce K, widen dmax, raise damping)\n"
                f"contact modify &\n"
                f"   contact_name = {cp} &\n"
                f"   stiffness = 2.0e4 &\n"
                f"   damping = 40.0 &\n"
                f"   dmax = 0.10"
            )
    return patches


def parse_msg_file(filepath: Path, max_items: int = 30) -> Dict[str, Any]:
    result: Dict[str, Any] = {
        "file": str(filepath),
        "status": "UNKNOWN",
        "solver_info": {},
        "gruebler_dof": None,
        "gruebler_lines": [],
        "redundant_lines": [],
        "errors": [],
        "warnings": [],
        "referenced_entities": [],
        "time_progress": [],
        "diagnostics": [],
        "suggested_patches": [],
        "counts": {
            "total_lines": 0,
            "errors": 0,
            "warnings": 0,
            "redundant_mentions": 0,
        },
    }

    triggered_rules: Set[str] = set()
    entities_seen: Set[str] = set()
    saw_completion = False
    saw_abort = False

    block_mode: str = ""
    block_lines: List[str] = []

    def record_time(tval: str):
        if len(result["time_progress"]) < 5:
            result["time_progress"].append(tval)
        else:
            result["time_progress"][-1] = tval

    def record_entities(text: str):
        for ent in extract_entities(text):
            if ent not in entities_seen and len(result["referenced_entities"]) < 40:
                entities_seen.add(ent)
                result["referenced_entities"].append(ent)

    def flush_block():
        nonlocal block_mode, block_lines
        if not block_mode or not block_lines:
            block_mode = ""
            block_lines = []
            return
        text = " ".join(l.strip() for l in block_lines if l.strip())
        record_entities(text)
        if block_mode == "ERROR":
            result["counts"]["errors"] += 1
            if len(result["errors"]) < max_items and text not in result["errors"]:
                result["errors"].append(text)
        elif block_mode == "WARNING":
            result["counts"]["warnings"] += 1
            if len(result["warnings"]) < max_items and text not in result["warnings"]:
                result["warnings"].append(text)
        block_mode = ""
        block_lines = []

    with filepath.open("r", encoding="utf-8", errors="replace") as fh:
        for raw_line in fh:
            result["counts"]["total_lines"] += 1
            line = raw_line.rstrip("\r\n")
            stripped = line.strip()
            if not stripped:
                if block_mode:
                    flush_block()
                continue

            # Fast path for pure numeric Adams solver progress table rows
            if not block_mode and stripped[0].isdigit():
                tm_row = NUMERIC_TABLE_ROW_RE.match(line)
                if tm_row:
                    record_time(tm_row.group(1))
                    continue

            # Solver / integrator config
            im = INTEGRATOR_RE.search(line)
            if im:
                result["solver_info"]["integrator"] = im.group(1).upper()
            fm = FORMULATION_RE.search(line)
            if fm and ("integrator" in result["solver_info"] or "FORMULATION" in line.upper()):
                result["solver_info"]["formulation"] = fm.group(1).upper()
            if "=" in line:
                for sp in SOLVER_PARAM_RE.finditer(line):
                    result["solver_info"][sp.group(1).lower()] = sp.group(2)

            if COMPLETION_RE.search(line):
                saw_completion = True
            if ABORT_RE.search(line):
                saw_abort = True

            # Rules check (guard against "0 errors")
            is_zero_err = bool(ZERO_ERROR_LINE_RE.search(line))
            if not is_zero_err:
                for rule_id, pattern, advice in DIAGNOSTIC_RULES:
                    if rule_id not in triggered_rules and pattern.search(line):
                        triggered_rules.add(rule_id)
                        result["diagnostics"].append({"code": rule_id, "advice": advice})

            # Gruebler / DOF
            if GRUEBLER_LINE_RE.search(line):
                if len(result["gruebler_lines"]) < 15:
                    result["gruebler_lines"].append(stripped)
                gm = GRUEBLER_NUM_RE.search(line)
                if gm and result["gruebler_dof"] is None:
                    result["gruebler_dof"] = int(gm.group(1))

            # Redundant constraints
            if REDUNDANT_LINE_RE.search(line):
                result["counts"]["redundant_mentions"] += 1
                record_entities(stripped)
                if len(result["redundant_lines"]) < max_items and stripped not in result["redundant_lines"]:
                    result["redundant_lines"].append(stripped)

            # Timestamps
            tm = TIME_RE.search(line)
            if tm:
                record_time(tm.group(1))

            # Multi-line ERROR / WARNING blocks
            if ERROR_START_RE.match(stripped):
                flush_block()
                block_mode = "ERROR"
                block_lines = [stripped]
                continue
            elif WARNING_START_RE.match(stripped):
                flush_block()
                block_mode = "WARNING"
                block_lines = [stripped]
                continue
            elif block_mode:
                if (line.startswith(" ") or line.startswith("\t")) and len(block_lines) < 12:
                    block_lines.append(stripped)
                    continue
                else:
                    flush_block()

            if not block_mode and not is_zero_err and INLINE_ERROR_RE.search(line):
                result["counts"]["errors"] += 1
                record_entities(stripped)
                if len(result["errors"]) < max_items and stripped not in result["errors"]:
                    result["errors"].append(stripped)

    flush_block()

    integrator = result["solver_info"].get("integrator", "")
    if (
        integrator == "GSTIFF"
        and ({"corrector_or_integrator_failure", "initial_penetration_or_contact", "friction_chatter_or_stiction"} & triggered_rules)
    ):
        result["diagnostics"].insert(
            0,
            {
                "code": "gstiff_for_impact",
                "advice": "Detected GSTIFF integrator during impact/convergence failure. Switch to HHT (Error=1e-4, Formulation=I3 or SI2) in Settings -> Solver -> Dynamics — HHT is far more stable for impact & contact chatter.",
            },
        )

    result["suggested_patches"] = build_patch_suggestions(result, triggered_rules)

    if saw_abort or result["counts"]["errors"] > 0:
        result["status"] = "FAILED"
    elif saw_completion:
        result["status"] = "SUCCESS_WITH_WARNINGS" if (result["counts"]["warnings"] > 0 or result["counts"]["redundant_mentions"] > 0) else "SUCCESS"
    elif result["counts"]["warnings"] > 0 or result["counts"]["redundant_mentions"] > 0:
        result["status"] = "WARNINGS"

    return result


def format_markdown(res: Dict[str, Any]) -> str:
    lines: List[str] = []
    lines.append(f"# Adams Log Diagnosis: `{Path(res['file']).name}`")
    lines.append("")
    c = res["counts"]
    lines.append(f"- **Run Status**: `{res['status']}`")
    lines.append(
        f"- **Stats**: {c['total_lines']} lines | Errors: **{c['errors']}** | Warnings: **{c['warnings']}** | Redundant mentions: **{c['redundant_mentions']}**"
    )
    if res["gruebler_dof"] is not None:
        lines.append(f"- **Gruebler DOF**: `{res['gruebler_dof']}`")
    if res["solver_info"]:
        si = ", ".join(f"{k}=`{v}`" for k, v in res["solver_info"].items())
        lines.append(f"- **Detected Solver Config**: {si}")
    if res["time_progress"]:
        lines.append(f"- **Simulation Time Reached**: first=`{res['time_progress'][0]}`, latest=`{res['time_progress'][-1]}`")
    if res["referenced_entities"]:
        ents = ", ".join(f"`{e}`" for e in res["referenced_entities"][:20])
        lines.append(f"- **Entities Mentioned in Issues**: {ents}")

    if res["gruebler_lines"]:
        lines.append("")
        lines.append("## DOF / Gruebler Info")
        for g in res["gruebler_lines"]:
            lines.append(f"- `{g}`")

    if res["diagnostics"]:
        lines.append("")
        lines.append("## Automated Root-Cause Hints")
        for d in res["diagnostics"]:
            lines.append(f"- **`{d['code']}`**: {d['advice']}")

    if res["suggested_patches"]:
        lines.append("")
        lines.append("## Ready-to-Import Patch Snippet(s)")
        for p in res["suggested_patches"]:
            lines.append("```cmd")
            lines.append(p)
            lines.append("```")

    if res["redundant_lines"]:
        lines.append("")
        lines.append("## Redundant Constraints Details")
        for r in res["redundant_lines"]:
            lines.append(f"- `{r}`")

    if res["errors"]:
        lines.append("")
        lines.append("## Errors")
        for e in res["errors"]:
            lines.append(f"- `{e}`")

    if res["warnings"]:
        lines.append("")
        lines.append("## Warnings (Top Unique)")
        for w in res["warnings"][:15]:
            lines.append(f"- `{w}`")

    if not res["errors"] and not res["warnings"] and not res["redundant_lines"]:
        lines.append("")
        lines.append("No errors, warnings, or redundant constraints detected in this log.")

    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description="Diagnose an Adams Solver .msg or Adams View .log file.")
    parser.add_argument("log_file", help="Path to .msg or .log file")
    parser.add_argument("--json", action="store_true", help="Output JSON instead of Markdown")
    parser.add_argument("--max-items", type=int, default=30, help="Max errors/warnings to show")
    args = parser.parse_args()

    path = Path(args.log_file)
    if not path.is_file():
        print(f"ERROR: File not found: {path}", file=sys.stderr)
        sys.exit(1)

    res = parse_msg_file(path, max_items=args.max_items)
    if args.json:
        print(json.dumps(res, indent=2, ensure_ascii=False))
    else:
        print(format_markdown(res))


if __name__ == "__main__":
    main()
