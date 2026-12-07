---
name: nav-trial-triage
description: >-
  对真机导航试次包做离线分层审计：脚本算确定性指标，AI 只写 judgment.json，
  再生成给人看的单页 HTML（结论图卡 + 逐腿轨迹 + 总表 + 口径/边界）。
  用在用户说分层审计、试次归因、打圈/到达分析、看某个试次包、
  nav_triage、judgment.json、审计页 时。
---

# 导航试次分层审计（nav_triage）

工具在 `navigation/tools/triage/`（`hmj` 线；本文件随工具同目录）：

| 文件 | 作用 |
|---|---|
| `triage_core.py` | 读包 → 指标 → 分类（`classify()` 冻结，勿改） |
| `triage_template.py` | HTML 骨架 + 命名插槽 + 固定四包近目标表 |
| `nav_triage.py` | 试次发现、judgment 契约、图表组件、渲染、CLI |
| `judgment.md` | judgment 字段规范 |
| `AUDIT_TEMPLATE.md` | 审计归档目录模板 |

依赖上一级 `tools/bag_analyze.py` v2（`dec_odom` 10 元组、含 GT）。旧 7 元组
版本会读错 yaw。

## 0. 红线

1. **数由脚本算，判断由 AI 写。** AI 不改 `metrics.json`，脚本不改
   `judgment.json` 的叙述。页面里的数字必须能在 `metrics.json` 找到。
2. **包目录只读。** 不写 bag、不改 navigation/F1 运行代码、不起 nav2/81/机器人。
3. **`classify()` 不动。** 历史页面（11-18 批）的分类口径必须可比。
4. **缺证据就写进 `cannot`。** 「本页能说到哪 / 补证据的时机」是页面的一部分。
5. **归因到层即达标**（12-04 验收线）：L0 位姿/传感 → L1 规划 → L2 决策 →
   L3 执行 → L4 环境/接触。层内细分属优化项，不阻塞收口。

## 1. 两遍流程

**两遍都由 AI 执行，人只需点名要审计哪几条腿**（例如「审计 160608 和 171816」）。
下面的命令是给执行者（AI 或接手的人）照做的，不是要求用户手工跑。

```bash
cd <repo>/F1            # 默认 root = F1/reports/nav_test_record
python3 tools/triage/nav_triage.py --list

# ① 第一遍：算指标，出骨架页 + 空 judgment.json
python3 tools/triage/nav_triage.py --only 160608,171816 --out /tmp/triage_demo

# ② AI 读 metrics.json，写 /tmp/triage_demo/judgment.json（字段见 judgment.md）

# ③ 第二遍：同命令再跑，自动拾取 <out>/judgment.json
python3 tools/triage/nav_triage.py --only 160608,171816 --out /tmp/triage_demo
```

judgment 优先级：`--judgment <path>` > `<out>/judgment.json` > `{}`。
每次都会把**实际生效**的那份写回 `<out>/judgment.json`。

只算指标不出页：`--no-render`。换包根目录：`--root`（或 `NAV_TRIAGE_ROOT`）；
换底图：`--map-pgm`（yaml 默认同名）。

## 2. judgment.json 契约

完整字段与默认值见同目录 [judgment.md](judgment.md)。摘要：

```json
{
  "title": "浏览器标题",
  "headline": "页首一句话（H1）",
  "lede": "副标题：这份页子回答什么问题",
  "meta": "数据/日期/只读路径/腿的新旧",
  "layer": {"level": "L2", "label": "决策/控制器", "why": "为什么落在这一层"},
  "conclusions_note": "可选：结论段前的总注（可含 <strong>）",
  "conclusions": [
    {"title": "结论标题", "body": "2–4 句，引用指标", "metric": "stall 0% · 路程 6.3 m"}
  ],
  "cannot": [
    {"tag": "缺 local costmap", "text": "为什么本页答不了", "when": "什么证据到位能答"}
  ],
  "include_near_goal_block": false
}
```

- `conclusions` 建议 3–6 条，每条一个判断 + 一个量；`metric` 会显示在卡片右上。
- `cannot` 每条一个缺口，`when` 写补证时机（批次、工具、实验）。
- 允许引用**跨批证据**（如固定四包表、HANDOFF §4.5），但必须在文中标明来源，
  且不得把它写成这几条腿自己算出的数。
- `layer` 省略 = 页面明确写「未指定归因层」，不要默认填。
- `include_near_goal_block: true` 才插入固定四包（160608/171816/155444/174851）
  近目标命令-执行表；它不随 `--only` 重算。

## 3. 写判断前先读什么

1. `<out>/metrics.json`：每条腿的 `cat_label`、`goal_err_xy`、`net_m`、`path_m`、
   `path_ratio`、`cmd_turns`、`body_turns`、`wz_sat_frac`、`stall_frac`、
   `plan_*`、`exec_*`。
2. 页面「逐次证据」卡片：命令 vs 实际、规划叠加、脱环窗。
3. 需要跨批对照时才查 `<workspace>/docs/audit/2026-12-02_trial_triage/index.html`
   与 `HANDOFF-2026-12-04.md` §4.5。

判读顺序（对应 L0–L4）：

- 蓝线 vs TF 是否同向同量级 → L0；
- `/plan` 是否直线、终点是否贴目标 → L1；
- 命令侧圈数/饱和 vs 回放是否复现 → L2；
- 命令 vs 雷达实际响应（增益、方向选择性、stall）→ L3；
- 是否有 local costmap / 接触证据可排除环境 → L4。

## 4. 必记口径

- **蓝线** = `/odom2map ∘ /Odometry`（FastLIO），图与累计路程用 1.2 s 平滑；
  分类/到达细分仍用 0.4 s 含晃动口径。**不是 TF 位姿**。
- nav2 位姿 = TF `map→odom→base_footprint`；11-18 包 `body_to_footprint_z ≈ −1.25 m`，
  当前 launch `+1.287`，2D xy/yaw 不受影响，别混用 z。
- 地图系是现场 y 镜像；原始 map yaw 正 = 现场右；`/cmd_vel +wz = 现场右`；
  `/cmd_vel_limiter +wz = 现场左`。
- 到达判据：位置 <0.35 m **且** 朝向 <0.35 rad 同一控制拍；
  成功腿也可能是绕圈后擦进容差。
- 杆臂端点 ≠ 物理脚；近目标 TF 滞后雷达 0.2–0.4 m。

## 5. 验收与归档

生成后检查：

```bash
python3 - <<'PY'
from pathlib import Path
s = Path('/tmp/triage_demo/index.html').read_text()
assert '@@' not in s
assert s.count('<section') == s.count('</section>')
print('ok', len(s.encode()))
PY
```

页面应含：结论图卡、归因台阶、三张量化图（圈数 / 路程 / 容差）、逐腿卡片、
总表、判据流程图、坐标系/杆臂图、缺口表。不要有孤立长文段。

要留下可复核证据，按 [AUDIT_TEMPLATE.md](AUDIT_TEMPLATE.md) 建归档目录：

```bash
OUT=/path/to/audit/2026-12-07_<topic>
python3 tools/triage/nav_triage.py --only <legs> --out "$OUT"
# 再补 params/、runs 清单、README.md；原始 bag 不入仓，只记路径与采样命令
```

## 6. 已知坑

- `--only` 找不到 → 用 `--list` 对短号 / 完整 label / 目录名。
- `缺 goal` → `trial_log.csv` 该行没有可解析 `goal_args`，先补日志或换包。
- `bag_analyze` API 不匹配 → 确认是 `hmj` 线 v2；旧工具目录的同名文件是 7 元组。
- 包根不对 → 默认先找 `F1/reports/nav_test_record`；机器上只有旧整理副本时退回
  `~/bags/minipc_nav_test_record`，也可显式 `--root` 或 `NAV_TRIAGE_ROOT`。
- 固定四包表只对 11-18 门点成立，别的批次不要照抄数值。