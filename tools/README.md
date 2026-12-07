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
| nav_triage.py | 试次包分层审计单页（`triage_core.py` 算指标 + `triage_template.py` 骨架；AI 写 `judgment.json`，两遍渲染） | `python3 tools/nav_triage.py --list` / `--only 160608,171816 --out DIR`（再跑一遍拾取 judgment），详见 skill `nav-trial-triage` |

### 在线 / 回放（需 rclpy 或盘上 nav2）

| 工具 | 用途 | 用法 |
|---|---|---|
| drift_check.py | 发 NavigateToPose 目标并现场监 odom drift（需栈活着） | `python3 tools/drift_check.py [X Y] [timeout] [--no-goal]` |
| nav_replay.py | T3 决策层回放：真机 bag 轨迹喂盘上 nav2，对比 `/cmd_vel` 是否复现打圈签名；`--params` 换参数源做同轨迹 A/B | `python3 tools/nav_replay.py replay <trial> [--goal ...] [--params <yaml>]`；`run` 批量；`compare` 对照 |

三机可得：本仓 dual remote（origin github + gitlab），81/minipc `git pull` 即用；真机侧离线分析无需 F1 集成仓同步。

## 分组约定（暂不建子目录）

不按“看起来整齐”搬目录，按引用成本算。触发条件（满足任一）再起子目录：

- 某一族 ≥3 个只互相引用的文件（现在 triage 三件套是唯一候选）；
- 本目录 `.py` 超过 ~15 个。

在此之前保持扁平：`docs/`、`audit/`、`F1/scripts/` 里约 30 处引用这些路径，搬目录会让历史页面与交接档失真。届时建议布局：`triage/`（三件套）、`replay/`、`live/`、`legacy/`，`bag_analyze.py` 留顶层作共享库。

## 遗留（冻结，勿删）

`sim2sim_test.sh` + `nav_test_runner.py`：sim2sim 测试配对单元（yumx 开发），2026-08 起冻结；nav_test_runner **现役版在 F1/scripts/**（尾录5s+锁终帧），本份仅供 sim2sim_test.sh 内部调用。
