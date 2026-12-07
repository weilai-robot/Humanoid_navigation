# triage/ — 真机导航试次分层审计

> 一句话：把**已录下的试次包**读成确定性指标，再由 AI 写 `judgment.json`，
> 渲染成一张自包含的审计页（结论图卡 + 逐腿轨迹 + 总表 + 口径/边界）。
> 数由脚本算，判断由人/AI 写；包目录只读。

## 为什么单独一个目录

三件套（`nav_triage.py` / `triage_core.py` / `triage_template.py`）互相引用、
不与 `tools/` 其它脚本共享代码，且现在承载 skill、judgment 契约与审计模板，
达到 [tools/README.md](../README.md) 的子目录触发条件（同一族 ≥3 个只互相引用的
文件）。`bag_analyze.py` 仍是顶层共享库（triage 与其它离线分析共用），不搬。

## 文件

| 文件 | 作用 |
|---|---|
| `nav_triage.py` | 试次发现、judgment 契约、图表组件、渲染、CLI（入口） |
| `triage_core.py` | 读包 → 指标 → 分类（`classify()` 冻结，勿改） |
| `triage_template.py` | HTML 骨架 + 命名插槽 + 固定四包近目标表 |
| `SKILL.md` | agent skill（Claude/Cursor 的触发与执行规程） |
| `judgment.md` | `judgment.json` 字段规范与写作边界 |
| `AUDIT_TEMPLATE.md` | 新建实验审计归档的目录模板与约定 |

依赖：`Pillow`（`triage_core` 读 pgm）；`bag_analyze.py` v2 必须在上一级
`tools/`（`triage_core` 自己把它加入 `sys.path`）。`--list` / 指标提取零 ROS 依赖；
`nav_replay.py` 是另一条需要 rclpy/nav2 的回放线，仍在 `tools/` 顶层。

## 两遍流程

```bash
cd <repo>/F1            # 有真机录制产物时（默认 root = F1/reports/nav_test_record）
# 或 cd <repo>/navigation

python3 tools/triage/nav_triage.py --list

# ① 第一遍：算指标，出骨架页 + 空 judgment.json
python3 tools/triage/nav_triage.py --only 160608,171816 --out /tmp/triage_demo

# ② 读 <out>/metrics.json，写 <out>/judgment.json（字段见 judgment.md）

# ③ 第二遍：同命令再跑，自动拾取 <out>/judgment.json
python3 tools/triage/nav_triage.py --only 160608,171816 --out /tmp/triage_demo
```

- judgment 优先级：`--judgment <path>` > `<out>/judgment.json` > `{}`；
  每次都会把实际生效的那份写回 `<out>/judgment.json`。
- 只算指标：`--no-render`；换包根：`--root` 或 `NAV_TRIAGE_ROOT`；
  换底图：`--map-pgm`（yaml 默认同名）。
- 默认底图在仓内：`navigation/planning/humanoid_sim/maps/robot_lab_20261030.pgm`。
- 默认包根按顺序探测：`F1/reports/nav_test_record`（真机录制落点）→
  `~/bags/minipc_nav_test_record`（旧批次整理副本）→ `./reports/nav_test_record`。

## 输出

`<out>/` 下三个文件：

- `index.html` — 自包含单页（可直接浏览器打开，也可放进文档站）；
- `metrics.json` — 每条腿的确定性指标，页面数字的出处；
- `judgment.json` — 实际生效的判断，第二轮原样回写。

要归档成实验证据（进 `docs/audit/` 或别处），按 [AUDIT_TEMPLATE.md](AUDIT_TEMPLATE.md)
建目录：`index.html` + `metrics.json` + `judgment.json` + 参数/包清单，原始 bag
不留仓（体积大，只记路径与采样命令）。

## 验收

```bash
python3 - <<'PY'
from pathlib import Path
s = Path('/tmp/triage_demo/index.html').read_text()
assert '@@' not in s
assert s.count('<section') == s.count('</section>')
print('ok', len(s.encode()))
PY
```

页面应含结论图卡、归因台阶、三张量化图、逐腿卡片、总表、判据流程图与缺口表。

## 历史

这两个归档页最初由一次性 `gen_triage.py` 生成，现存于
`<workspace>/docs/audit/2026-12-02_trial_triage/`；现行生成器是
`triage_core.py` + `triage_template.py` + `nav_triage.py`，分类口径未变。