# tools/ — 导航通用工具（栈的客户端与离线分析）

## 归属判据（与 F1 集成仓 scripts/ 的分工）

- **本目录**：对 nav2 栈的客户端/诊断/离线分析——不组装、不驱动整套栈（现场用还是离线用均可）。
- **F1/scripts/**：组装编排——launch/tmux/session/env、跨子仓接线、写死 F1 运行拓扑假设的（run_*/record_*/archive_*/nav_test_runner/r2s_chain）。

## 现役

### 离线分析（只读包/日志，零 ROS 依赖）

| 工具 | 用途 | 用法 |
|---|---|---|
| bag_analyze.py | rosbag2 离线导航指标 + 命令-响应对照（零 ROS 依赖，WSL/81/minipc 均可跑；也是 `triage_core.py` 的依赖库） | `python3 tools/bag_analyze.py BAG [BAG ...] [--goal X Y YAW] [--csv\|--json\|--dump-timeline]` |
| d1_judge.py | 七维度 D1 判定（命令-响应批判别，吃 S1/S2/... 场景采集目录） | `python3 tools/d1_judge.py RUNS... [-o OUT]` |
| goals_from_trials.py | 真机试次 notes.md → r2s_chain goal JSON（T1，聚类去重，stdout 纯 JSON 可 `$()` 直喂） | `python3 tools/goals_from_trials.py TRIALS_ROOT [-o g.json] [--trial LABEL]` → `r2s_chain.py goals "$GOALS"` |
| loc_health_replay.py | 定位健康状态机离线回放与 Δ1 阈值标定（stdlib，只读 navsim report；D7 回放底座） | `python3 tools/loc_health_replay.py --reports DIR [--calibrate\|--trial ID] [--json OUT]` |
| [triage/](triage/) | 试次包分层审计（`nav_triage.py` + `triage_core.py` + `triage_template.py`；AI 写 `judgment.json`，两遍渲染）；含 skill、judgment 字段规范与审计归档模板 | `python3 tools/triage/nav_triage.py --list` / `--only 160608,171816 --out DIR`（再跑一遍拾取 judgment），详见 [triage/README.md](triage/README.md) |

### 在线 / 回放（需 rclpy 或盘上 nav2）

| 工具 | 用途 | 用法 |
|---|---|---|
| drift_check.py | 发 NavigateToPose 目标并现场监 odom drift（需栈活着） | `python3 tools/drift_check.py [X Y] [timeout] [--no-goal]` |
| nav_replay.py | T3 决策层回放：真机 bag 轨迹喂盘上 nav2，对比 `/cmd_vel` 是否复现打圈签名；`--params` 换参数源做同轨迹 A/B | `python3 tools/nav_replay.py replay <trial> [--goal ...] [--params <yaml>]`；`run` 批量；`compare` 对照 |
| loc_e2e_replay.py | 定位健康/恢复（R1）端到端回放：真节点 + 真 bag + `/loc/debug/corrupt_pose` 注入，验 A1 时延与 A2 恢复误差，产出 status.tsv/summary.json | `source install/setup.bash && python3 tools/loc_e2e_replay.py --bag BAG --start-offset S --inject 1.5,0,0 --inject=-1.2,0.8,15 --out DIR` |

三机可得：本仓 dual remote（origin github + gitlab），81/minipc `git pull` 即用；真机侧离线分析无需 F1 集成仓同步。

## 分组约定

不按“看起来整齐”搬目录，按引用成本算。子目录触发条件（满足任一）：

- 某一族 ≥3 个只互相引用的文件；
- 本目录 `.py` 超过 ~15 个。

**2026-12-07：`triage/` 已触发**——三件套只互相引用，并承载 agent skill、
judgment 字段规范与审计归档模板，整体移入 `triage/`。`bag_analyze.py` 留顶层
作共享库（triage 与其它离线分析共用），`nav_replay.py` 等暂留顶层。

其余仍保持扁平。后续候选布局：`replay/`、`live/`、`legacy/`。再搬动时同步更新
`docs/`（含 `docs/audit/`）与 `F1/scripts/` 的现行引用；历史归档页与交接档里
的旧路径不追改，作为当时运行记录保留。

## 遗留（冻结，勿删）

`sim2sim_test.sh` + `nav_test_runner.py`：sim2sim 测试配对单元（yumx 开发），2026-08 起冻结；nav_test_runner **现役版在 F1/scripts/**（尾录5s+锁终帧），本份仅供 sim2sim_test.sh 内部调用。
