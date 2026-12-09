#!/usr/bin/env python3
"""
Quantitative Post-Run Reliability Evaluator for Adams PostProcessor Exported Data (.csv / .tab / .txt).

Eliminates eyeball estimation errors by computing exact engineering metrics in milliseconds:
- Deployment completion time, final steady-state angle, and rebound/overshoot amplitude
- Peak impact force, impact pulse duration, and sample-point count (detects peak aliasing if < 10 pts!)
- Latch pin seating verification (reached lock depth and stayed latched without bounce-out)
- Post-lock steady-state tip positioning error (max, mean, final) & peak shock G-load
- Peak structural load table across all joint/contact force & torque channels (ready for FEA import)
- Automated PASS / FAIL / ALIASING_RISK Reliability Scorecard against user allowables

Zero external dependencies (Python 3.8+ standard library only).
"""

import argparse
import csv
import json
import math
import re
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


def _try_float(s: str) -> Optional[float]:
    try:
        return float(s.strip())
    except ValueError:
        return None


def load_table(filepath: Path) -> Tuple[List[str], List[List[float]]]:
    """
    Parse Adams PostProcessor exported .csv, .tsv, or whitespace-delimited .tab/.txt files.
    Skips non-numeric banner/metadata rows automatically.
    """
    raw_lines = filepath.read_text(encoding="utf-8", errors="replace").splitlines()
    non_empty = [ln.strip() for ln in raw_lines if ln.strip()]
    if not non_empty:
        raise ValueError("Result file is empty.")

    # Detect delimiter from the first clearly numeric row
    delim: Optional[str] = None
    data_start_idx = -1
    for idx, ln in enumerate(non_empty):
        for candidate in (",", "\t", ";", None):
            parts = [p.strip() for p in (ln.split(candidate) if candidate else ln.split()) if p.strip()]
            if len(parts) >= 2 and all(_try_float(p) is not None for p in parts):
                delim = candidate
                data_start_idx = idx
                break
        if data_start_idx != -1:
            break

    if data_start_idx == -1:
        raise ValueError("Could not locate numeric time-series rows in file.")

    # Parse numeric rows
    rows: List[List[float]] = []
    n_cols = 0
    for ln in non_empty[data_start_idx:]:
        if delim:
            parts = next(csv.reader([ln], delimiter=delim))
        else:
            parts = ln.split()
        vals = [_try_float(p) for p in parts if p.strip() != ""]
        if vals and all(v is not None for v in vals):
            if n_cols == 0:
                n_cols = len(vals)
            if len(vals) == n_cols:
                rows.append([float(v) for v in vals])  # type: ignore[arg-type]

    # Look immediately above data_start_idx for header row matching n_cols
    headers: List[str] = [f"col_{i}" for i in range(n_cols)]
    for back in range(data_start_idx - 1, max(-1, data_start_idx - 5), -1):
        cand_line = non_empty[back]
        if delim:
            parts = [p.strip().strip('"').strip("'") for p in next(csv.reader([cand_line], delimiter=delim))]
        else:
            parts = [p.strip() for p in cand_line.split()]
        parts = [p for p in parts if p]
        if len(parts) == n_cols and any(re.search(r"[A-Za-z]", p) for p in parts):
            headers = parts
            break

    return headers, rows


def pick_column(headers: List[str], explicit: Optional[str], patterns: List[str]) -> Optional[int]:
    if explicit:
        for i, h in enumerate(headers):
            if h.lower() == explicit.lower() or explicit.lower() in h.lower():
                return i
        return None
    for pat in patterns:
        rx = re.compile(pat, re.I)
        for i, h in enumerate(headers):
            if rx.search(h):
                return i
    return None


def evaluate_results(
    filepath: Path,
    target_deg: Optional[float] = None,
    angle_tol_deg: float = 2.0,
    max_deploy_time: Optional[float] = None,
    max_impact_force: Optional[float] = None,
    latch_lock_threshold: Optional[float] = None,
    max_tip_err: Optional[float] = None,
    max_g_load: Optional[float] = None,
    col_overrides: Optional[Dict[str, Optional[str]]] = None,
) -> Dict[str, Any]:
    headers, rows = load_table(filepath)
    if len(rows) < 2:
        raise ValueError("At least 2 time-series rows are required.")
    ov = col_overrides or {}

    time_idx = pick_column(headers, ov.get("time"), [r"^time$", r"\btime\b"])
    if time_idx is None:
        time_idx = 0
    times = [r[time_idx] for r in rows]
    n = len(times)
    t_start, t_end = times[0], times[-1]
    dts = [times[i + 1] - times[i] for i in range(n - 1) if times[i + 1] > times[i]]
    dt_min = min(dts) if dts else 0.0
    dt_max = max(dts) if dts else 0.0
    steady_start = max(0, int(n * 0.9))

    angle_idx = pick_column(headers, ov.get("angle"), [r"deploy.*deg", r"angle", r"\baz\b"])
    impact_idx = pick_column(headers, ov.get("impact"), [r"cnt_force", r"contact.*force", r"impact", r"stop.*force"])
    latch_idx = pick_column(headers, ov.get("latch"), [r"latch", r"pin.*disp", r"lock"])
    tip_idx = pick_column(headers, ov.get("tip_err"), [r"tip.*err", r"pos.*err", r"\bdm\b"])
    gload_idx = pick_column(headers, ov.get("g_load"), [r"tip_g", r"g_load", r"accel.*g", r"\bgload\b"])

    metrics: Dict[str, Any] = {}
    scorecard: List[Dict[str, Any]] = []
    sanity_alerts: List[str] = []

    # 1. Deployment kinematics
    if angle_idx is not None:
        vals = [r[angle_idx] for r in rows]
        a_init = vals[0]
        a_max = max(vals)
        max_i = vals.index(a_max)
        a_final = sum(vals[steady_start:]) / max(1, n - steady_start)
        post_max_min = min(vals[max_i:]) if max_i < n else a_max
        rebound_deg = max(0.0, a_max - post_max_min)

        t_deploy = None
        if target_deg is not None:
            thresh = target_deg - angle_tol_deg
            for i, v in enumerate(vals):
                if v >= thresh:
                    t_deploy = times[i]
                    break

        metrics["deployment"] = {
            "column": headers[angle_idx],
            "initial_deg": round(a_init, 4),
            "max_deg": round(a_max, 4),
            "final_steady_deg": round(a_final, 4),
            "rebound_deg": round(rebound_deg, 4),
            "t_deploy_s": round(t_deploy, 5) if t_deploy is not None else None,
        }
        if target_deg is not None:
            reached = a_final >= (target_deg - angle_tol_deg)
            in_time = (max_deploy_time is None) or (t_deploy is not None and t_deploy <= max_deploy_time)
            status = "PASS" if (reached and in_time) else "FAIL"
            scorecard.append({
                "dimension": "Deployment / Anti-Jamming",
                "status": status,
                "measured": f"final={a_final:.2f} deg, t_deploy={t_deploy if t_deploy is not None else 'NEVER'} s, rebound={rebound_deg:.2f} deg",
                "criterion": f"angle >= {target_deg - angle_tol_deg:.1f} deg" + (f" within {max_deploy_time} s" if max_deploy_time else ""),
            })

    # 2. Impact force + aliasing pulse-sample check
    peak_impact_row = None
    if impact_idx is not None:
        vals = [abs(r[impact_idx]) for r in rows]
        f_peak = max(vals)
        p_idx = vals.index(f_peak)
        peak_impact_row = p_idx
        t_peak = times[p_idx]

        # Measure contiguous pulse width around peak (> 5% of peak force)
        pulse_samples = 0
        pulse_dt = 0.0
        if f_peak > 0.0:
            thresh = 0.05 * f_peak
            lo = p_idx
            while lo > 0 and vals[lo - 1] >= thresh:
                lo -= 1
            hi = p_idx
            while hi < n - 1 and vals[hi + 1] >= thresh:
                hi += 1
            pulse_samples = hi - lo + 1
            pulse_dt = times[hi] - times[lo]
            if pulse_samples < 10:
                sanity_alerts.append(
                    f"PEAK ALIASING RISK on `{headers[impact_idx]}`: impact pulse around t={t_peak:.4f}s "
                    f"contains only {pulse_samples} output sample(s) (recommended >= 10). "
                    f"Increase output Steps or shrink Hmax before trusting peak FEA impact load!"
                )

        metrics["impact"] = {
            "column": headers[impact_idx],
            "peak_force": round(f_peak, 4),
            "t_peak_s": round(t_peak, 5),
            "pulse_samples": pulse_samples,
            "pulse_duration_s": round(pulse_dt, 6),
        }
        if max_impact_force is not None:
            status = "PASS" if f_peak <= max_impact_force else "FAIL"
            if status == "PASS" and pulse_samples < 10:
                status = "MARGINAL (ALIASING)"
            scorecard.append({
                "dimension": "Latching Impact Force",
                "status": status,
                "measured": f"peak={f_peak:.2f} at t={t_peak:.4f}s ({pulse_samples} pts in pulse)",
                "criterion": f"<= {max_impact_force}",
            })

    # 3. Latch seating
    if latch_idx is not None:
        vals = [r[latch_idx] for r in rows]
        l_max = max(vals)
        l_final = sum(vals[steady_start:]) / max(1, n - steady_start)
        metrics["latch"] = {
            "column": headers[latch_idx],
            "max_travel": round(l_max, 4),
            "final_steady_travel": round(l_final, 4),
        }
        if latch_lock_threshold is not None:
            locked = l_final >= latch_lock_threshold
            bounced_out = (l_max >= latch_lock_threshold) and not locked
            status = "PASS" if locked else "FAIL"
            note = " (BOUNCED OUT AFTER ENGAGING!)" if bounced_out else ""
            scorecard.append({
                "dimension": "Latch Engagement",
                "status": status,
                "measured": f"final={l_final:.3f}, max={l_max:.3f}{note}",
                "criterion": f"steady-state >= {latch_lock_threshold}",
            })

    # 4. Positioning accuracy
    if tip_idx is not None:
        vals = [abs(r[tip_idx]) for r in rows]
        steady_vals = vals[steady_start:]
        err_final = vals[-1]
        err_steady_max = max(steady_vals)
        err_steady_mean = sum(steady_vals) / max(1, len(steady_vals))
        metrics["positioning"] = {
            "column": headers[tip_idx],
            "steady_max": round(err_steady_max, 5),
            "steady_mean": round(err_steady_mean, 5),
            "final": round(err_final, 5),
        }
        if max_tip_err is not None:
            status = "PASS" if err_steady_max <= max_tip_err else "FAIL"
            scorecard.append({
                "dimension": "Positioning Accuracy",
                "status": status,
                "measured": f"steady_max={err_steady_max:.4f}, final={err_final:.4f}",
                "criterion": f"<= {max_tip_err}",
            })

    # 5. Tip shock G-load
    if gload_idx is not None:
        vals = [abs(r[gload_idx]) for r in rows]
        g_peak = max(vals)
        g_t = times[vals.index(g_peak)]
        metrics["g_load"] = {
            "column": headers[gload_idx],
            "peak_g": round(g_peak, 4),
            "t_peak_s": round(g_t, 5),
        }
        if max_g_load is not None:
            status = "PASS" if g_peak <= max_g_load else "FAIL"
            scorecard.append({
                "dimension": "Payload / Tip Shock G-Load",
                "status": status,
                "measured": f"peak={g_peak:.2f} G at t={g_t:.4f}s",
                "criterion": f"<= {max_g_load} G",
            })

    # 6. Structural FEA peak load table across all force/torque/reaction channels
    load_rx = re.compile(r"(?:force|torque|moment|fx|fy|fz|fm|tx|ty|tz|tm|jnt|cnt|stop|reaction|load)", re.I)
    fea_loads: List[Dict[str, Any]] = []
    for ci, h in enumerate(headers):
        if ci == time_idx:
            continue
        if load_rx.search(h):
            col_vals = [r[ci] for r in rows]
            abs_vals = [abs(v) for v in col_vals]
            pk = max(abs_vals)
            pk_i = abs_vals.index(pk)
            entry = {
                "channel": h,
                "peak_abs": round(pk, 4),
                "signed_at_peak": round(col_vals[pk_i], 4),
                "t_peak_s": round(times[pk_i], 5),
                "min": round(min(col_vals), 4),
                "max": round(max(col_vals), 4),
            }
            if peak_impact_row is not None:
                entry["at_peak_impact"] = round(col_vals[peak_impact_row], 4)
            fea_loads.append(entry)

    return {
        "file": str(filepath),
        "samples": n,
        "time_span_s": [round(t_start, 6), round(t_end, 6)],
        "dt_range_s": [round(dt_min, 6), round(dt_max, 6)],
        "columns": headers,
        "metrics": metrics,
        "sanity_alerts": sanity_alerts,
        "scorecard": scorecard,
        "fea_peak_loads": fea_loads,
    }


def format_markdown(res: Dict[str, Any]) -> str:
    lines: List[str] = [
        f"# Adams Post-Run Quantitative Evaluation: `{Path(res['file']).name}`",
        "",
        f"- **Samples**: `{res['samples']}` rows | **Time**: `{res['time_span_s'][0]} -> {res['time_span_s'][1]} s` "
        f"| **dt**: `{res['dt_range_s'][0]} .. {res['dt_range_s'][1]} s`",
    ]

    if res["sanity_alerts"]:
        lines.append("")
        lines.append("## Numerical Sanity Alerts")
        for a in res["sanity_alerts"]:
            lines.append(f"- **WARNING**: {a}")

    if res["scorecard"]:
        lines.append("")
        lines.append("## Reliability Scorecard")
        lines.append("| Dimension | Status | Measured | Criterion |")
        lines.append("| :--- | :---: | :--- | :--- |")
        for sc in res["scorecard"]:
            lines.append(f"| {sc['dimension']} | **{sc['status']}** | {sc['measured']} | {sc['criterion']} |")

    if res["metrics"]:
        lines.append("")
        lines.append("## Extracted Key Metrics")
        for k, v in res["metrics"].items():
            kv = ", ".join(f"{mk}=`{mv}`" for mk, mv in v.items())
            lines.append(f"- **{k}**: {kv}")

    if res["fea_peak_loads"]:
        lines.append("")
        lines.append("## Structural FEA Peak Load Table (Ready for ANSYS / Abaqus / CATIA / SolidWorks / Creo FEA)")
        has_snap = any("at_peak_impact" in x for x in res["fea_peak_loads"])
        if has_snap:
            lines.append("| Channel | Peak Magnitude | Signed @ Peak | Time (s) | Simultaneous @ Peak Impact |")
            lines.append("| :--- | :---: | :---: | :---: | :---: |")
            for x in res["fea_peak_loads"]:
                lines.append(
                    f"| `{x['channel']}` | **{x['peak_abs']}** | {x['signed_at_peak']} | {x['t_peak_s']} | {x.get('at_peak_impact', '-')} |"
                )
        else:
            lines.append("| Channel | Peak Magnitude | Signed @ Peak | Time (s) | Min / Max |")
            lines.append("| :--- | :---: | :---: | :---: | :---: |")
            for x in res["fea_peak_loads"]:
                lines.append(
                    f"| `{x['channel']}` | **{x['peak_abs']}** | {x['signed_at_peak']} | {x['t_peak_s']} | {x['min']} / {x['max']} |"
                )

    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description="Evaluate Adams PostProcessor exported .csv/.tab results.")
    parser.add_argument("result_file", help="Path to exported .csv, .tab, or .txt table")
    parser.add_argument("--target-deg", type=float, default=None, help="Target deployment angle (deg)")
    parser.add_argument("--angle-tol-deg", type=float, default=2.0, help="Allowed angle tolerance (default: 2.0 deg)")
    parser.add_argument("--max-time", type=float, default=None, help="Max allowable deployment time (s)")
    parser.add_argument("--max-impact", type=float, default=None, help="Max allowable stop contact peak force")
    parser.add_argument("--latch-threshold", type=float, default=None, help="Minimum steady-state latch travel for lock")
    parser.add_argument("--max-tip-err", type=float, default=None, help="Max allowable steady-state tip error")
    parser.add_argument("--max-g", type=float, default=None, help="Max allowable tip shock G-load")
    parser.add_argument("--time-col", type=str, default=None)
    parser.add_argument("--angle-col", type=str, default=None)
    parser.add_argument("--impact-col", type=str, default=None)
    parser.add_argument("--latch-col", type=str, default=None)
    parser.add_argument("--tip-err-col", type=str, default=None)
    parser.add_argument("--gload-col", type=str, default=None)
    parser.add_argument("--json", action="store_true", help="Output JSON instead of Markdown")
    args = parser.parse_args()

    path = Path(args.result_file)
    if not path.is_file():
        print(f"ERROR: File not found: {path}", file=sys.stderr)
        sys.exit(1)

    res = evaluate_results(
        path,
        target_deg=args.target_deg,
        angle_tol_deg=args.angle_tol_deg,
        max_deploy_time=args.max_time,
        max_impact_force=args.max_impact,
        latch_lock_threshold=args.latch_threshold,
        max_tip_err=args.max_tip_err,
        max_g_load=args.max_g,
        col_overrides={
            "time": args.time_col,
            "angle": args.angle_col,
            "impact": args.impact_col,
            "latch": args.latch_col,
            "tip_err": args.tip_err_col,
            "g_load": args.gload_col,
        },
    )
    if args.json:
        print(json.dumps(res, indent=2, ensure_ascii=False))
    else:
        print(format_markdown(res))


if __name__ == "__main__":
    main()
