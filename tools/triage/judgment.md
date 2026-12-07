# judgment.json 字段规范

`judgment.json` 是审计页里**唯一由判断产生**的输入。脚本只负责合并默认值、
校验类型并渲染；缺字段用默认，未知字段忽略。页面上的数字必须能在
`metrics.json` 找到，`judgment.json` 只写解释、分层与缺口。

## 字段

| 字段 | 类型 | 默认 | 说明 |
|---|---|---|---|
| `title` | string | `"试次分层审计"` | 浏览器标签/页面标题 |
| `headline` | string | `"已按指标分类，未写判断。"` | 页首 H1，一句话结论 |
| `lede` | string | `"本页只列确定性指标；结论段需要 judgment.json。"` | 副标题：本页回答什么问题 |
| `meta` | string | `""` | 数据日期、只读路径、腿的批次/新旧等 |
| `layer` | object \| string \| null | `null` | 归因层；string 视为只给 `level` |
| `layer.level` | string | — | `L0`/`L1`/`L2`/`L3`/`L4`（大小写不敏感） |
| `layer.label` | string | `""` | 层名，如 `"决策/控制器"` |
| `layer.why` | string | `""` | 为什么落在这一层（引用指标） |
| `conclusions_note` | string | `"（未注入 judgment.json，以下仅列分类结果。）"` | 结论段前的总注；可含 HTML（如 `<strong>`） |
| `conclusions` | list[object] | `[]` | 3–6 条判断卡片 |
| `conclusions[].title` | string | — | 判断标题 |
| `conclusions[].body` | string | — | 2–4 句，引用 `metrics.json` 的量 |
| `conclusions[].metric` | string | — | 卡片右上角短指标，如 `"stall 0% · 路程 6.3 m"` |
| `cannot` | list[object] | 一条“未注入”占位 | 本页答不了的缺口 |
| `cannot[].tag` | string | — | 缺口名，如 `"缺 local costmap"` |
| `cannot[].text` | string | — | 为什么本页答不了 |
| `cannot[].when` | string | — | 什么证据/批次/实验到位能答 |
| `include_near_goal_block` | bool | `false` | 插入固定四包（160608/171816/155444/174851）近目标命令-执行表 |

归因台阶固定为：

| 层 | 名称 | 判据 |
|---|---|---|
| L0 | 位姿/传感 | 蓝线 vs TF 同向同量级 |
| L1 | 规划 | `/plan` 形状、终点贴目标 |
| L2 | 决策/控制器 | 回放复现、命令侧圈数 |
| L3 | 执行 | 命令 vs 实测响应 |
| L4 | 环境/接触 | local costmap / 接触证据 |

## 最小示例

```json
{
  "title": "160608 / 171816 分层审计",
  "headline": "两腿都能绕圈擦进容差，问题不在规划。",
  "lede": "回答：为什么门点附近打圈、命令与执行差在哪一层。",
  "meta": "11-18 门点批次；包只读；旧腿（换下半身前）",
  "layer": {"level": "L3", "label": "执行", "why": "命令侧右转持续，实测几乎不转"},
  "conclusions_note": "以下数字均来自本页 metrics.json。",
  "conclusions": [
    {"title": "规划侧无圈", "body": "/plan 逐帧近直、终点贴目标 0–1cm。", "metric": "plan 圈数 0.00"}
  ],
  "cannot": [
    {"tag": "缺 local costmap", "text": "无法排除门框/墙顶住。", "when": "补录 costmap 话题后同批复核。"}
  ],
  "include_near_goal_block": false
}
```

## 写作边界

1. **不发明数字。** `body`/`metric` 里的量必须能在 `metrics.json` 或页面已有表格
   找到；跨批证据（固定四包表、HANDOFF）要在文中写明来源，不能写成这几条腿
   自己算出的数。
2. **`layer` 不是必填。** 没把握就省略，页面会明确写“未指定归因层”，不要默认填。
3. **`cannot` 是页面的一部分。** 每条一个缺口，写清补证时机；不要把“不知道”
   藏进结论。
4. **`include_near_goal_block` 只对 11-18 门点批次成立。** 别的批次打开会引入
   不相干的表，别照抄数值。
5. **口径不变。** 蓝线 = `/odom2map ∘ /Odometry`（1.2 s 平滑），分类/到达细分仍
   用 0.4 s 含晃动口径；到达 = 位置 <0.35 m 且朝向 <0.35 rad 同一控制拍。