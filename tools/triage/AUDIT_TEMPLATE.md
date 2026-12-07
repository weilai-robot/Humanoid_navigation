# 实验审计归档模板

一次审计要能回答「这个结论当时怎么跑出来、能不能重跑」。按下面的目录建，
**只放证据、参数副本与复现材料，结论写给主档**。

## 目录形状

```
<audit-root>/YYYY-MM-DD_<topic>/
├── README.md              # 必填：问题、结论指向、复现命令、数据来源
├── index.html             # nav_triage 生成的可浏览审阅页
├── metrics.json           # 每腿确定性指标（页面数字的出处）
├── judgment.json          # 实际生效的判断（AI/人写的解释）
├── params/                # 参数与 launch 副本（yaml、bt xml、commit sha）
├── runs/                  # 每腿一份：包路径、md5、大小、录制时间
└── *.py / *.sh            # 可选的换批重跑脚本（历史一次性脚本可留档）
```

`audit-root` 在本工作区是 `<workspace>/docs/audit/`；别人 clone 后可用
`F1/reports/audit/` 或任意目录，但保持同样的目录形状与 README 内容。

## README 骨架

```markdown
# YYYY-MM-DD <topic>

> 一句话：这批审计回答什么问题。<结论主档链接>

## 数据来源

- 录制：<F1>/reports/nav_test_record/<ts>_<label>/（bag 不入仓）
- 采样/回放命令：`...`
- 代码版本：navigation <sha>，motion_control <sha>，F1 <sha>
- 地图：robot_lab_20261030.pgm（md5 <...>）

## 试次

| 短号 | 目标 | rc | 分类 | 末距 | 备注 |
|---|---|---|---|---|---|

## 复现

```bash
python3 tools/triage/nav_triage.py --only <legs> --root <bags> --out .
# 第一遍后改 judgment.json，再跑同命令
```

## 结论指向

- <主档相对路径> §...
- 本页未回答的缺口：见 index.html `cannot` 段。
```

## 生成

```bash
OUT=<audit-root>/2026-12-07_<topic>
mkdir -p "$OUT"
python3 tools/triage/nav_triage.py --only <legs> --out "$OUT"
# 第一遍：补 "$OUT/judgment.json"
python3 tools/triage/nav_triage.py --only <legs> --out "$OUT"
```

`metrics.json` / `judgment.json` 会随页面一起留在 `$OUT`，确保页面上的数字
可追溯。参数副本用 `cp`，不要写死绝对路径到脚本里。

## 约定

1. 目录名必须带日期前缀：`YYYY-MM-DD_<topic>/`。
2. 必须有一个能直接打开的 `index.html`；没有审阅页就明确写「只存档」。
3. 原始 bag / pcd / 大日志**不入仓**：在 `runs/` 记路径、md5、大小、录制时间；
   需要跨机交接时另拉共享盘并在 README 写位置。
4. 参数、BT、launch 副本与代码 commit 必须能定位到当次运行；改过的参数不要只
   留在现场机器上。
5. 结论写回主档（`docs/sim2real/`、`docs/nav/` 等），归档 README 只做指针；
   不要在证据目录里另起一套结论。
6. 归档里被站点构建收录的重数据要排除（体积大、非阅读内容）；`index.html`
   本身可以进站点。