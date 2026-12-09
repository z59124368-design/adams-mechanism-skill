# Adams Mechanism Setup & Reliability Verification Skill

An Agent Skill (`adams-mechanism-setup`) for **MSC/Hexagon Adams View** mechanism modeling and reliability verification — purpose-built for **CATIA / SolidWorks folding and deployable mechanisms** (solar arrays, deployable booms, folding wings, scissor linkages, spring-driven latching hinges).

## Core Workflow Architecture

```text
CATIA STEP AP214 (.stp)
   └─▶ Adams View (2-min prep: rename parts, place hinge Markers, export model_base.cmd)
         └─▶ Phase 1: inspect_adams_cmd.py  (extract parts, Parasolid solids, markers + Z-axes, blockers)
         └─▶ Phase 2: Engineering confirmation table (3D Gruebler DOF=0 redundancy, drive, contact/BISTOP)
         └─▶ Phase 3: Generate staged .cmd (01_base_kinematics -> 02_physics_reliability -> 03_worst_case)
                      + validate_adams_cmd.py (pre-delivery static syntax, ASCII, cross-ref & physics lint)
         └─▶ User imports staged .cmd in Adams View & clicks Run
         └─▶ Phase 4A: parse_adams_msg.py (.msg/.log diagnosis -> minimal patch_XX.cmd via modify)
         └─▶ Phase 4B: Numerical sanity check & 5-Failure-Mode Reliability Scorecard (+ FEA load summary)
```

### Five Reliability Failure Modes Covered
1. **Jamming / Fail-to-Deploy (卡死 / 打不开)**: Hinge friction, anti-overconstraint (`Redundant Constraints = 0`), cable drag, worst-case torque margin.
2. **Excessive Latching Impact & Rebound (冲击太大 / 弹回锁不住)**: Hertzian `IMPACT` contact / fast `BISTOP` stop, latch pin seating window, `HHT` integrator tuning.
3. **Positioning Inaccuracy (定位不准)**: 6-DOF `Bushing` bearing compliance & explicit shaft-bore clearance modeling.
4. **Structural Overload (零件承受不住)**: Peak joint/contact load extraction for CATIA GPS/GAS & ANSYS FEA, plus Adams Flex (`.mnf`) criteria.
5. **Probabilistic Reliability (综合可靠度)**: Worst-case overrides (cold/hot, 1g opposed/assisted/lateral) + Adams Insight DOE & Monte Carlo.

---

## Repository Structure

```text
.
├── SKILL.md                                   # Main Agent SOP (Phases 0–4B)
├── references/
│   ├── cmd-syntax-cheatsheet.md               # Verified AVCL .cmd templates, MMKS unit table, BISTOP, patch syntax
│   └── deployable-reliability-guide.md        # CATIA export, 3D Gruebler DOF, latch patterns, 5 failure modes, troubleshooting
├── scripts/                                   # Zero-dependency Python 3.8+ CLI tools
│   ├── inspect_adams_cmd.py                   # Parse exported model_base.cmd (incl. Parasolid CAD solids & Euler Z-axes)
│   ├── validate_adams_cmd.py                  # Static linter & cross-reference checker for generated staged .cmd files
│   └── parse_adams_msg.py                     # Diagnose Adams Solver .msg / Adams View .log errors & solver config
├── tests/
│   └── test_scripts.py                        # Automated unittest suite
├── README.md
└── .gitignore
```

**Requirements**: Python 3.8+ only (zero third-party dependencies; cross-platform Windows / macOS / Linux).

---

## Installation

### Windows (PowerShell — e.g., your Adams workstation)
Clone directly into your AI coding agent's global skills directory:

```powershell
# Antigravity
git clone https://github.com/<your-username>/adams-mechanism-setup.git "$env:USERPROFILE\.gemini\config\skills\adams-mechanism-setup"

# Claude Code
git clone https://github.com/<your-username>/adams-mechanism-setup.git "$env:USERPROFILE\.claude\skills\adams-mechanism-setup"

# Cursor
git clone https://github.com/<your-username>/adams-mechanism-setup.git "$env:USERPROFILE\.cursor\skills\adams-mechanism-setup"

# Codex
git clone https://github.com/<your-username>/adams-mechanism-setup.git "$env:USERPROFILE\.agents\skills\adams-mechanism-setup"
```

### macOS / Linux
```bash
git clone https://github.com/<your-username>/adams-mechanism-setup.git ~/.gemini/config/skills/adams-mechanism-setup
```

### Local Development Symlink (macOS)
If you develop this Skill in a local workspace and want Antigravity to load your live edits automatically:

```bash
rm -rf ~/.gemini/config/skills/adams-mechanism-setup
ln -s "/path/to/this/repo" ~/.gemini/config/skills/adams-mechanism-setup
```

---

## Standalone CLI Usage & Tests

All helper scripts can also be run manually from the terminal:

```bash
# 1. Inspect an Adams View exported model_base.cmd
python3 scripts/inspect_adams_cmd.py path/to/model_base.cmd

# 2. Validate generated staged scripts against model_base.cmd before Adams import
python3 scripts/validate_adams_cmd.py --base path/to/model_base.cmd 01_base_kinematics.cmd 02_physics_reliability.cmd

# 3. Diagnose an Adams Solver .msg or Adams View aview.log file
python3 scripts/parse_adams_msg.py path/to/run.msg

# 4. Run automated unit tests
python3 -m unittest discover -s tests -v
```

*(On Windows, replace `python3` with `python` or `py -3`.)*

---

## Quick-Start Prompt (On Your Adams Workstation)

Once installed on your Adams machine, start a new session with:

```text
请使用本地的 adams-mechanism-setup skill 协助我完成 CATIA 折叠展开机构在 Adams View 中的可靠性验证配置。

当前背景：
1. 模型由 CATIA 导出 STEP AP214 后导入 Adams View，需要验证：不卡死/能展开、到位冲击可控且能可靠锁紧、定位精度达标、零件载荷校核。
2. 我已导入模型、改好英文零件名并在关键铰链处放置了 Marker，基准模型路径：`<model_base.cmd 路径>`。
3. 机构信息：
   - Adams 版本：`<例如 Adams 2024.1>`
   - 驱动方式：`<例如 扭簧展开 / 电机驱动>`
   - 锁紧方式：`<例如 弹簧锁销 + 限位挡块 / 过死点连杆>`
   - 目标展开角度与时间：`<例如 180°，<= 2.0 s>`

请先按 Phase 1 运行 inspect_adams_cmd.py 解析 model_base.cmd，汇总模型信息与排查项并列出确认表，和我确认后再生成并静态校验分阶段 .cmd 脚本。
```
