# `adams-mechanism-skill`

> **MSC/Hexagon Adams View 机构多体动力学建模、仿真配置与可靠性验证 AI Agent Skill**
> 面向任意主流 3D CAD（**SolidWorks / Siemens NX / CATIA / PTC Creo / Inventor / Fusion 360**）导入 Adams View 后的全链路自动化配置、预检、诊断与定量评估。

![Python](https://img.shields.io/badge/Python-3.8%2B%20(Zero%20Deps)-blue)
![Adams](https://img.shields.io/badge/MSC%2FHexagon%20Adams-2018%E2%80%932025%2B-orange)
![CAD](https://img.shields.io/badge/CAD-SolidWorks%20%7C%20NX%20%7C%20CATIA%20%7C%20Creo%20%7C%20Inventor-brightgreen)
![Units](https://img.shields.io/badge/Units-MMKS%20%7C%20MKS%20%7C%20IPS-informational)

---

## 为什么这套 Skill 又快又准？

传统让大模型直接手写几百行 Adams `.cmd` 命令，既慢又极易翻车（拼错零件/实体名、漏写 `&` 续行、`MMKS` 密度把 `7.8e-6` 写成 `7800`、`AZ/WZ` 角度弧度混用、过约束导致反力失真、靠肉眼看图估峰值载荷）。

本 Skill 把 **“容易出错的确定性工程计算”全部下沉到了 5 个毫秒级、零依赖 Python 工程引擎** 中，大模型只负责理解意图与决策：

| 痛点 | 传统手写 Prompt | `adams-mechanism-skill` 闭环引擎 |
| :--- | :--- | :--- |
| **大装配体解析速度** | 逐行读几万行 `.cmd`，漏检 Parasolid `SOLID*` 几何 | 动词前缀快速过滤（跳过数千行显示/视角噪声），毫秒级提取 CAD 实体、欧拉角 **Z 轴方向**，并**自动发现共点铰链对与同轴过约束风险** |
| **脚本生成速度与精度** | 手敲 300+ 行 `.cmd`（30–60s，易错单位/语法） | **`generate_adams_cmd.py`** 吃入精简 JSON，**`<10 ms` 确定性编译 3 阶段 `.cmd`**，内置 **3D Gruebler 自由度校验**、`MMKS/MKS/IPS` 单位换算与 `deg -> rad` 精确转换 |
| **导入 Adams 报错率** | 拷到 Windows 机导入才发现少 `&` 或路径写错 | **`validate_adams_cmd.py`** 交付前本地交叉校验全库路径、括号、ASCII 纯净度、同零件接触与物理参数，提前拦截 90%+ 导入报错 |
| **求解器报错定位** | 人工翻几千行 `.msg` 猜原因 | **`parse_adams_msg.py`** 秒级提取 DOF、报错实体（`JOINT/n`, `CONTACT/n`）、`GSTIFF vs HHT` 误配，并**自动给出可直接导入的 `modify` 补丁片段** |
| **仿真结果定量评估** | 肉眼看曲线图估算峰值、忽略欠采样削峰 | **`evaluate_results.py`** 毫秒级解析 PostProcessor `.csv/.tab`，自动计算展开时间、回弹、**冲击脉冲采样点数防混叠检查（`<10 pts` 告警）**、锁销弹脱检测及 **FEA 同步峰值载荷表** |

---

## 闭环工作流架构

```mermaid
flowchart LR
    CAD["任意 3D CAD\nSolidWorks / NX / CATIA\nCreo / Inventor / Fusion"] -->|".x_t / .stp"| AV0["Adams View\n2 分钟基础标注\n导出 model_base.cmd"]
    AV0 --> S1["1. inspect_adams_cmd.py\n模型解析 + 空间铰链识别\n+ 单位/重力/质量排雷"]
    S1 --> Plan["工程确认表\n3D Gruebler 0 冗余\n驱动/限位/接触方案"]
    Plan --> S2["2. generate_adams_cmd.py\n毫秒级编译 01/02/03 .cmd\n+ 3. validate_adams_cmd.py 内联校验"]
    S2 -->|"导入 01 -> 02 -> 03"| Run["Adams View\n点 Run 求解"]
    Run -->|"若报错 (.msg / aview.log)"| S4["4. parse_adams_msg.py\n根因定位 + patch_XX.cmd 补丁"]
    S4 --> Run
    Run -->|"若成功 (.csv / .tab)"| S5["5. evaluate_results.py\n五维可靠性评分卡\n+ 同步 FEA 峰值载荷表"]
```

---

## 支持的 CAD、机构类型与验证维度

### 1. 多 CAD 兼容导出推荐
| 源 CAD 软件 | 首选导出格式 | 备选格式 | 关键避坑点 |
| :--- | :--- | :--- | :--- |
| **SolidWorks** | **Parasolid (`.x_t`)** *(与 Adams 同内核)* | STEP AP214 (`.stp`) | 几何零转换损耗；质量属性可直接设 `kg·mm^2` 核对 |
| **Siemens NX** | **Parasolid (`.x_t`)** *(与 Adams 同内核)* | STEP AP214 (`.stp`) | 原生 B-rep 实体，3D 接触面片最干净 |
| **CATIA V5 / 3DX** | **STEP AP214 (`.stp`)** (`214 iso`) | — | 注意 CATIA *Measure Inertia* 常输出 `kg·m^2`，导入 `MMKS` 需乘 `1e6` |
| **PTC Creo** | **Parasolid (`.x_t`)** | STEP AP214 (`.stp`) | 确认装配坐标系朝向（`+Y` 或 `+Z` 向上） |
| **Inventor / Fusion 360** | **STEP AP214 (`.stp`)** | Parasolid (`.x_t`) | 确保活动子件独立导出，勿合并为单个实体 |

### 2. 适用机构与五大可靠性验证维度
适用于**折叠展开机构**（太阳翼、展开臂、折叠机翼、剪叉/缩放连杆）、**锁紧与卡扣机构**、**机械臂/工业连杆**、**汽车开闭件与铰链机构**等：

1. **卡死 / 打不开**：铰链摩擦、过约束去冗余（`Redundant Constraints = 0`）、线束阻力、最坏工况力矩裕度。
2. **到位冲击与弹回锁不住**：`BISTOP` 快速限位 + 3D `IMPACT` 接触、锁销入槽与防弹脱检查、`HHT` 求解器调优、脉冲防混叠采样检查。
3. **定位精度**：6 自由度 `Bushing` 柔顺度 / 轴孔间隙建模、锁紧稳态末端偏移 `DM(M_Tip, M_Target)`。
4. **结构过载与 FEA 载荷提取**：一键导出全通道峰值及**最大冲击瞬态同步载荷表**，无缝衔接 **ANSYS / Abaqus / Nastran / SolidWorks Simulation / CATIA GPS / Creo Simulate**，并评估是否需要 Adams Flex（`.mnf`）刚柔耦合。
5. **综合概率可靠度**：`03_worst_case_overrides.cmd` 内置冷态卡死、热态冲击与多重力方位（顺/逆/侧向 1g）最坏工况，并天然预留 `Design Variables` 对接 Adams Insight DOE / 蒙特卡洛。

---

## 仓库目录与 5 大零依赖 CLI 工具

```text
.
├── SKILL.md                                # Agent 主工作流 SOP（Phase 0–4B）
├── references/
│   ├── cmd-syntax-cheatsheet.md            # 多单位表(MMKS/MKS/IPS)、AVCL 模板、BISTOP、JOINT()摩擦、modify 补丁
│   └── deployable-reliability-guide.md     # 多 CAD 导出、3D Gruebler 算例、锁紧建模模式、五维判据与排障表
├── scripts/                                # 零第三方依赖 Python 3.8+ 工程工具链
│   ├── inspect_adams_cmd.py                # 1. 高速解析模型 + 空间铰链/同轴告警 + --emit-spec 骨架生成
│   ├── generate_adams_cmd.py               # 2. 确定性三阶段 .cmd 编译器 + 3D Gruebler 分析 + 内联校验
│   ├── validate_adams_cmd.py               # 3. 独立 .cmd 静态语法/跨文件引用/物理规范 Linter
│   ├── parse_adams_msg.py                  # 4. .msg / aview.log 高速根因诊断 + 自动补丁建议
│   └── evaluate_results.py                 # 5. PostProcessor .csv/.tab 定量评分卡 + 防混叠 + FEA 载荷表
├── tests/
│   └── test_scripts.py                     # 覆盖全 5 个工具的端到端自动化单元测试
├── README.md
└── .gitignore
```

---

## 快速部署（跨平台零依赖）

**前置条件**：仅需 **Python 3.8+**（无需 `pip install` 任何包），支持 Windows / macOS / Linux。

### 方式一：一句话让 AI 智能体自动安装（最推荐）

在 **Antigravity / Claude Code / Cursor / Codex** 中直接复制发送下面这段话，让智能体自动完成克隆、校验与自检：

```text
请帮我从 https://github.com/z59124368-design/adams-mechanism-skill.git 安装（若已存在则 git pull 更新）adams-mechanism-skill 到当前 AI 客户端对应的全局 skills 目录（Antigravity: ~/.gemini/config/skills/adams-mechanism-skill；Claude Code: ~/.claude/skills/adams-mechanism-skill；Cursor: ~/.cursor/skills/adams-mechanism-skill；Codex: ~/.agents/skills/adams-mechanism-skill），然后运行 `python -m unittest discover -s tests -v`（macOS/Linux 用 python3）验证全部测试通过并告诉我是否就绪。
```

**English prompt:**
```text
Install (or update via `git pull`) `adams-mechanism-skill` from https://github.com/z59124368-design/adams-mechanism-skill.git into your global skills directory (`~/.gemini/config/skills/adams-mechanism-skill`, `~/.claude/skills/adams-mechanism-skill`, `~/.cursor/skills/adams-mechanism-skill`, or `~/.agents/skills/adams-mechanism-skill`), then run `python -m unittest discover -s tests -v` (or `python3`) inside it to verify the installation.
```

### 方式二：使用 `npx skills` 一键安装（如已安装 Node.js）
```bash
npx skills add https://github.com/z59124368-design/adams-mechanism-skill
```

### 方式三：手动终端克隆

#### Windows（PowerShell — 常见于 Adams 工作站）
```powershell
# Antigravity
git clone https://github.com/z59124368-design/adams-mechanism-skill.git "$env:USERPROFILE\.gemini\config\skills\adams-mechanism-skill"

# Claude Code
git clone https://github.com/z59124368-design/adams-mechanism-skill.git "$env:USERPROFILE\.claude\skills\adams-mechanism-skill"

# Cursor
git clone https://github.com/z59124368-design/adams-mechanism-skill.git "$env:USERPROFILE\.cursor\skills\adams-mechanism-skill"

# Codex
git clone https://github.com/z59124368-design/adams-mechanism-skill.git "$env:USERPROFILE\.agents\skills\adams-mechanism-skill"
```
*(若目标电脑未安装 Git，可在 GitHub 点 `Code -> Download ZIP` 解压后重命名为 `adams-mechanism-skill`，放入上述 `skills\` 目录使 `SKILL.md` 位于其根目录即可。)*

#### macOS / Linux
```bash
git clone https://github.com/z59124368-design/adams-mechanism-skill.git ~/.gemini/config/skills/adams-mechanism-skill
```

#### 验证安装 & 拉取后续更新
```powershell
cd "$env:USERPROFILE\.gemini\config\skills\adams-mechanism-skill"
python -m unittest discover -s tests -v    # 应看到 Ran 9 tests ... OK
git pull                                   # 日常一键同步最新升级
```

---

## 独立 CLI 工具用法速查

即使不通过 AI 对话，工程师也可以直接在终端调用全套工具（Windows 将 `python3` 替换为 `python` 或 `py -3`）：

```bash
# 1. 解析 Adams View 导出的基准模型，并可选生成 JSON 配置骨架
python3 scripts/inspect_adams_cmd.py model_base.cmd
python3 scripts/inspect_adams_cmd.py model_base.cmd --emit-spec > setup_spec.json

# 2. 一键编译并自动校验三阶段脚本（01_base_kinematics / 02_physics_reliability / 03_worst_case_overrides）
python3 scripts/generate_adams_cmd.py setup_spec.json --base model_base.cmd --out-dir ./adams_scripts

# 3. 单独静态校验手工修改的 .cmd 或补丁脚本
python3 scripts/validate_adams_cmd.py --base model_base.cmd 01_base_kinematics.cmd 02_physics_reliability.cmd

# 4. 自动诊断 Adams Solver .msg 或 aview.log 报错并输出补丁建议
python3 scripts/parse_adams_msg.py run.msg

# 5. 定量评估 Adams PostProcessor 导出的 .csv / .tab 结果并输出 FEA 峰值载荷表
python3 scripts/evaluate_results.py results.csv \
  --target-deg 180 --max-time 2.0 --max-impact 1500 --latch-threshold 5.0 --max-tip-err 0.2 --max-g 25
```

---

## 开场交接提示词（适用于任意 CAD 机构）

在新电脑部署完成后，新开 AI 会话直接粘贴下面模板即可开始：

```text
请使用本地的 adams-mechanism-skill 协助我完成该机构在 Adams View 中的建模配置与可靠性验证。

项目信息：
1. 源 CAD 与单位制：<例如 SolidWorks (.x_t) / NX (.x_t) / CATIA (.stp) / Creo，Adams 单位 MMKS>
2. Adams 版本：<例如 Adams 2024.1>
3. 基准模型路径：<已导入 CAD、改好英文零件名并放好关键铰链 Marker 后导出的 model_base.cmd 路径>
4. 机构与验证目标：
   - 驱动方式：<例如 扭簧展开 / 电机平滑驱动 / 气弹簧>
   - 限位与锁紧：<例如 机械硬限位 + 弹簧锁销 / 过死点连杆 / 无锁紧仅限位>
   - 目标指标：<例如 展开 180° <= 2.0 s，冲击力 <= 1500 N，末端定位误差 <= 0.2 mm>

请先运行 inspect_adams_cmd.py 解析 model_base.cmd，给出排查项、空间铰链提示和 3D Gruebler 确认表，和我确认后用 generate_adams_cmd.py 编译并校验分阶段 .cmd 脚本。
```
