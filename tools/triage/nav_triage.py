#!/usr/bin/env python3
"""nav_triage.py — 指定若干试次 → 真机导航分层审计页。

两遍流程：脚本算确定性指标 → 生成页骨架 + judgment.json → AI 改判断 →
再跑一次，页面拾取 judgment.json。脚本不改写判断，AI 不改写数字。

用法:
  python3 tools/triage/nav_triage.py --list
  python3 tools/triage/nav_triage.py --only 160608,171816 --out /tmp/triage_demo
  python3 tools/triage/nav_triage.py --only 160608,171816 --out /tmp/triage_demo --judgment j.json
  python3 tools/triage/nav_triage.py --only 160608 --no-render      # 只算指标
  python3 tools/triage/nav_triage.py --only 160608 --root /path/to/bags --map-pgm /path/map.pgm

约定:
  --only 接受短号（160608）、完整 label（auto_160608）或目录名。
  judgment 优先级：--judgment > <out>/judgment.json > {}；字段缺失用默认。
  输出目录写 index.html / metrics.json / judgment.json（实际生效的那份）。
  包目录只读；不启动导航、不起 81、不动机器人。
  两遍流程、judgment 字段与审计归档约定见同目录 README.md / SKILL.md /
  judgment.md / AUDIT_TEMPLATE.md。
"""
import argparse
import csv
import json
import re
from pathlib import Path

import triage_core as g     # noqa: E402
import triage_template as tpl  # noqa: E402


# ── 试次发现 ────────────────────────────────────────────────────────────

def index_log(root):
    """trial_log.csv → {短号: {rc, goal_args}}；同短号取最后一行。"""
    out = {}
    p = root / "trial_log.csv"
    if not p.exists():
        return out
    with p.open(newline="") as f:
        for row in csv.DictReader(f):
            label = (row.get("label") or "").strip()
            if not label:
                continue
            out[label.split("_")[-1]] = {
                "rc": row.get("rc") or "",
                "goal_args": (row.get("goal_args") or "").strip(),
                "label": label,
            }
    return out


def discover(root):
    """扫描 <stamp>_<label>/bag，返回按目录名排序的试次元数据。"""
    log = index_log(root)
    out = []
    for d in sorted(root.iterdir()):
        if not d.is_dir() or not (d / "bag").is_dir():
            continue
        parts = d.name.split("_", 2)
        if len(parts) < 3:
            continue
        stamp, clock, full_label = parts
        if len(stamp) != 8 or len(clock) != 6:
            continue
        short = full_label[5:] if full_label.startswith("auto_") else full_label
        row = log.get(short, {})
        ga = row.get("goal_args", "").split()
        try:
            goal = (float(ga[0]), float(ga[1]), float(ga[2]) if len(ga) > 2 else 0.0)
        except (IndexError, ValueError):
            goal = None
        out.append({
            "name": d.name,
            "label": short,
            "full_label": full_label,
            "date": f"{stamp[4:6]}-{stamp[6:8]} {clock[:2]}:{clock[2:4]}",
            "goal": goal,
            "rc": row.get("rc", ""),
            "manual": "",
        })
    return out


def pick(trials, only):
    if not only:
        return trials
    wanted = [s.strip() for s in only.split(",") if s.strip()]
    got, missing = [], []
    for w in wanted:
        hit = next((t for t in trials
                    if w in (t["label"], t["full_label"], t["name"])), None)
        if hit is None:
            missing.append(w)
        elif hit not in got:
            got.append(hit)
    if missing:
        raise SystemExit(f"[nav_triage] 找不到试次: {', '.join(missing)}")
    return got


# ── 判断注入 ────────────────────────────────────────────────────────────

DEFAULT_JUDGMENT = {
    "title": "试次分层审计",
    "headline": "已按指标分类，未写判断。",
    "lede": "本页只列确定性指标；结论段需要 judgment.json。",
    "meta": "",
    "layer": None,
    "conclusions_note": "（未注入 judgment.json，以下仅列分类结果。）",
    "conclusions": [],
    "cannot": ["（未注入 judgment.json，本页不给出边界说明。）"],
    "include_near_goal_block": False,
}


def auto_conclusions(trials):
    """无 judgment 时的兜底：只复述分类与关键指标，不越过证据。"""
    items = []
    for t in trials:
        m = t["metrics"]
        items.append(
            f"<li><b>{t['id']}</b>：{t['cat_label']}；末距 {m['goal_err_xy']:.2f}m，"
            f"路程/规划 {m['path_ratio']}，命令圈 {m['cmd_turns']:.2f}，"
            f"实测圈 {m['body_turns']:.2f}。</li>")
    return items


# ── 视觉组件：结论段与口径/边界段 ─────────────────────────────────────

LAYER_STEPS = [
    ("L0", "位姿/传感", "蓝线 vs TF 一致"),
    ("L1", "规划", "/plan 形状、终点贴目标"),
    ("L2", "决策/控制器", "回放复现、命令侧圈数"),
    ("L3", "执行", "命令 vs 实测响应"),
    ("L4", "环境/接触", "local costmap / 接触证据"),
]


def _num(v, nd=2):
    return "—" if v is None else f"{v:.{nd}f}"


def _pct(part, whole):
    if not whole:
        return 0.0
    return max(0.0, min(100.0, 100.0 * part / whole))


def _layer(j):
    layer = j.get("layer") or {}
    if isinstance(layer, str):
        return {"level": layer, "label": "", "why": ""}
    if not isinstance(layer, dict):
        return {}
    return layer


def layer_ladder(j):
    layer = _layer(j)
    active = (layer.get("level") or "").upper()
    steps = []
    for lv, name, hint in LAYER_STEPS:
        cls = " active" if lv == active else ""
        steps.append(
            f'<div class="ladder-step{cls}"><span class="lv">{lv}</span>'
            f"<b>{name}</b><small>{hint}</small></div>")
    if active:
        label = layer.get("label") or ""
        why = layer.get("why") or ""
        verdict = (f'<p class="ladder-verdict">本页归因落在 <b>{active}'
                   f'{(" " + label) if label else ""}</b>'
                   f'{("：" + why) if why else ""}</p>')
        cap = (f"<b>归因台阶</b>：从 L0 位姿/传感逐层往下排查，本页结论落在 "
               f"<b>{active} {label}</b>。")
    else:
        verdict = ('<p class="ladder-verdict muted">'
                   "未注入 judgment.layer，本页不指定归因层。</p>")
        cap = "<b>归因台阶</b>：L0 位姿/传感 → L4 环境/接触；本页未指定归因层。"
    return f"""<figure class="fig">
  <figcaption class="fig-cap">{cap}</figcaption>
  <div class="ladder-wrap"><div class="ladder">{''.join(steps)}</div></div>
  {verdict}
</figure>"""


def conclusion_cards(concl):
    """结论条目可以是 {title, body, metric}，也可以是旧版 HTML 字符串。"""
    if not concl:
        return ""
    cards = []
    for item in concl:
        metric = ""
        if isinstance(item, dict):
            title = item.get("title") or ""
            body = item.get("body") or ""
            metric = item.get("metric") or ""
        else:
            s = str(item).strip()
            m = re.match(r"\s*<b>(.*?)</b>\s*[：:]\s*(.*)", s, re.S)
            if m:
                title, body = m.group(1), m.group(2)
            else:
                title, body = "", s
        head = ""
        if title or metric:
            head = '<div class="vcard-head">'
            if title:
                head += f"<b>{title}</b>"
            if metric:
                head += f'<span class="vmetric">{metric}</span>'
            head += "</div>"
        cards.append(f'<div class="vcard">{head}<p>{body}</p></div>')
    return "".join(cards)


def conclusion_original(concl):
    if not concl:
        return ""
    lines = []
    for item in concl:
        if isinstance(item, dict):
            title = item.get("title") or ""
            body = item.get("body") or ""
            metric = item.get("metric") or ""
            line = f"<li><b>{title}</b>：{body}" if title else f"<li>{body}"
            if metric:
                line += f' <span class="muted">（{metric}）</span>'
            line += "</li>"
        else:
            line = f"<li>{item}</li>"
        lines.append(line)
    return "<ul>" + "".join(lines) + "</ul>"


def turns_figure(trials):
    vals = []
    for t in trials:
        m = t["metrics"]
        vals += [m.get("cmd_turns") or 0, m.get("body_turns") or 0]
    maxv = max(vals + [0.001])
    rows, ratios = [], []
    for t in trials:
        m = t["metrics"]
        for label, val, cls in (("命令", m.get("cmd_turns") or 0, "cmd"),
                                ("实测", m.get("body_turns") or 0, "act")):
            rows.append(
                f'<div class="pb-row"><span class="pb-label">{t["id"]} {label}</span>'
                f'<div class="pb-track"><div class="pb-fill {cls}" '
                f'style="width:{_pct(val, maxv):.1f}%"></div></div>'
                f'<span class="pb-val">{val:.2f} 圈</span></div>')
        c = m.get("cmd_turns") or 0
        b = m.get("body_turns") or 0
        if c:
            ratios.append(f'{t["id"]} {100*b/c:.0f}%')
    summary = (" / ".join(ratios)) if ratios else "—"
    return f"""<figure class="fig">
  <figcaption class="fig-cap"><b>圈数：命令发了多少，车身跟了多少。</b>实测/命令 = {summary}。</figcaption>
  <div class="mini-legend">
    <span class="lg"><span class="sw cmd"></span>命令圈数（∫|wz|dt/2π）</span>
    <span class="lg"><span class="sw act"></span>实测圈数（Σ|Δyaw|/2π）</span>
  </div>
  <div class="pair-bars">{''.join(rows)}</div>
</figure>"""


def path_figure(trials):
    vals = []
    for t in trials:
        m = t["metrics"]
        vals += [m.get("plan_m") or 0, m.get("net_m") or 0, m.get("path_m") or 0]
    maxv = max(vals + [0.001])
    rows, ratios = [], []
    for t in trials:
        m = t["metrics"]
        for label, val, cls in (("规划", m.get("plan_m") or 0, "plan"),
                                ("净位移", m.get("net_m") or 0, "net"),
                                ("路程", m.get("path_m") or 0, "path")):
            rows.append(
                f'<div class="pb-row"><span class="pb-label">{t["id"]} {label}</span>'
                f'<div class="pb-track"><div class="pb-fill {cls}" '
                f'style="width:{_pct(val, maxv):.1f}%"></div></div>'
                f'<span class="pb-val">{val:.1f} m</span></div>')
        p = m.get("path_m") or 0
        pl = m.get("plan_m") or 0
        if pl:
            ratios.append(f'{t["id"]} {p/pl:.2f}×')
    summary = (" / ".join(ratios)) if ratios else "—"
    return f"""<figure class="fig">
  <figcaption class="fig-cap"><b>路程不是净位移。</b>路程/规划 = {summary}；净位移只算首末质心，路程把每一拍都算进去。</figcaption>
  <div class="mini-legend">
    <span class="lg"><span class="sw plan"></span>初始规划</span>
    <span class="lg"><span class="sw net"></span>首末净位移</span>
    <span class="lg"><span class="sw path"></span>累计位姿路程（1.2s）</span>
  </div>
  <div class="pair-bars">{''.join(rows)}</div>
</figure>"""


def tolerance_figure(trials):
    rows, yaws = [], []
    for t in trials:
        m = t["metrics"]
        err = m.get("goal_err_xy")
        yaw = m.get("goal_err_yaw_deg")
        if err is not None:
            inside = err <= 0.35
            rows.append(
                f'<div class="tol-row"><span class="tol-label">{t["id"]} 位置</span>'
                f'<div class="tol-track"><div class="tol-zone" style="width:70%"></div>'
                f'<span class="tol-dot {"pos" if inside else "crit"}" '
                f'style="left:{_pct(err, 0.5):.1f}%" title="末距 {err:.2f} m"></span></div>'
                f'<span class="tol-val">{err:.2f} m / 0.35</span></div>')
        if yaw is not None:
            yaws.append(yaw)
            inside = yaw <= 20.05
            rows.append(
                f'<div class="tol-row"><span class="tol-label">{t["id"]} 朝向</span>'
                f'<div class="tol-track"><div class="tol-zone" style="width:11.1%"></div>'
                f'<span class="tol-dot {"pos" if inside else "crit"}" '
                f'style="left:{_pct(yaw, 180):.1f}%" title="朝向差 {yaw:.0f}°"></span></div>'
                f'<span class="tol-val">{yaw:.0f}° / 20°</span></div>')
    if not rows:
        return ""
    if yaws and max(yaws) > 20.05:
        cap = (f"<b>到达是“擦进”。</b>位置进了 0.35m 容差，朝向仍差 "
               f"{max(yaws):.0f}°；成功判定由位置（和速度）达标给出，不是朝向对齐后的干净到达。")
    else:
        cap = "<b>位置和朝向都进了容差。</b>这组腿没有出现“位置擦进、朝向未对齐”的形态。"
    return f"""<figure class="fig">
  <figcaption class="fig-cap">{cap}</figcaption>
  <div class="tol-grid">{''.join(rows)}</div>
  <p class="tol-note">绿色带 = 容差范围（位置 0.35m / 朝向 20°）；圆点 = 窗口末误差。</p>
</figure>"""


def conclusions_section(trials, j):
    concl = j.get("conclusions") or auto_conclusions(trials)
    note = j.get("conclusions_note") or ""
    cards = conclusion_cards(concl)
    orig = conclusion_original(concl)
    details = (f'<details class="concl-details"><summary>展开：结论原文（逐条文字）'
               f"</summary>{orig}</details>") if orig else ""
    return f"""<section>
  <h2>先看结论</h2>
  <div class="verdict-lead">{note}</div>
  {layer_ladder(j)}
  <div class="verdict-grid">{cards}</div>
  <div class="evidence-grid">
    {turns_figure(trials)}
    {path_figure(trials)}
    {tolerance_figure(trials)}
  </div>
  {details}
</section>"""


def gap_table(cannot):
    if not cannot:
        return '<p class="section-lead">未注入 judgment.cannot，本页不列边界。</p>'
    rows = []
    for item in cannot:
        if isinstance(item, dict):
            tag = item.get("tag") or "边界"
            text = item.get("text") or item.get("body") or ""
            when = item.get("when") or "—"
        else:
            tag, text, when = "边界", str(item), "—"
        rows.append(f'<tr><td><span class="gap-tag">{tag}</span></td>'
                    f'<td>{text}</td><td class="why">{when}</td></tr>')
    return ('<table class="gap-table"><thead><tr><th>缺口</th>'
            '<th>本页能说到哪 / 为什么答不了</th><th>补证据的时机</th></tr></thead>'
            f'<tbody>{"".join(rows)}</tbody></table>')


def near_goal_block():
    """固定四包（160608/171816/155444/174851）的近目标对照表，不随 --only 重算。"""
    return tpl.NEAR_GOAL_BLOCK


def frame_svg():
    return """<svg viewBox="0 0 720 250" role="img" aria-label="地图系、机身系与现场俯视的轴向和符号">
  <defs>
    <marker id="arr-frame-axis" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" class="dg-arrow"/></marker>
    <marker id="arr-frame-acc" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" class="dg-arrow-acc"/></marker>
    <marker id="arr-frame-warn" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" class="dg-arrow-warn"/></marker>
  </defs>
  <rect x="8" y="8" width="224" height="234" rx="10" class="dg-panel"/>
  <text x="20" y="30" class="dg-title">① 地图系 map</text>
  <text x="20" y="48" class="dg-sub">建图坐标；y 向上</text>
  <line x1="80" y1="175" x2="190" y2="175" class="dg-axis" marker-end="url(#arr-frame-axis)"/>
  <line x1="80" y1="175" x2="80" y2="75" class="dg-axis" marker-end="url(#arr-frame-axis)"/>
  <text x="196" y="179" class="dg-sub">x</text>
  <text x="72" y="70" class="dg-sub">y</text>
  <path d="M 150 175 A 70 70 0 0 0 80 105" class="dg-accent" marker-end="url(#arr-frame-acc)"/>
  <text x="112" y="112" class="dg-label">+yaw</text>
  <text x="112" y="128" class="dg-sub">逆时针</text>
  <text x="20" y="205" class="dg-sub">map +yaw ⇒ 现场右转</text>
  <text x="20" y="224" class="dg-sub">（地图 y 与现场相反）</text>

  <rect x="248" y="8" width="224" height="234" rx="10" class="dg-panel"/>
  <text x="260" y="30" class="dg-title">② 机身 body（俯视）</text>
  <rect x="330" y="78" width="60" height="112" rx="12" class="dg-box"/>
  <circle cx="360" cy="94" r="4" class="dg-dot"/>
  <text x="398" y="98" class="dg-sub">雷达/IMU</text>
  <line x1="360" y1="135" x2="360" y2="50" class="dg-accent" marker-end="url(#arr-frame-acc)"/>
  <text x="368" y="60" class="dg-label">前进 = body y</text>
  <line x1="360" y1="135" x2="450" y2="135" class="dg-warn" marker-end="url(#arr-frame-warn)"/>
  <text x="455" y="139" class="dg-label-warn">body x</text>
  <text x="260" y="212" class="dg-sub">mount yaw −90°</text>
  <text x="260" y="230" class="dg-sub">前进是 body y，不是 body x</text>

  <rect x="488" y="8" width="224" height="234" rx="10" class="dg-panel"/>
  <text x="500" y="30" class="dg-title">③ 现场俯视（页面默认）</text>
  <line x1="560" y1="115" x2="680" y2="115" class="dg-axis" marker-end="url(#arr-frame-axis)"/>
  <line x1="560" y1="115" x2="560" y2="205" class="dg-axis" marker-end="url(#arr-frame-axis)"/>
  <text x="686" y="119" class="dg-sub">x</text>
  <text x="552" y="214" class="dg-sub">y</text>
  <path d="M 560 45 A 70 70 0 0 1 630 115" class="dg-accent" marker-end="url(#arr-frame-acc)"/>
  <text x="590" y="72" class="dg-label">图上顺时针</text>
  <text x="590" y="88" class="dg-sub">= 现场顺时针</text>
  <text x="500" y="225" class="dg-sub">页面把 map y 翻转；可切 RViz 视角</text>
</svg>"""


def lever_svg():
    return """<svg viewBox="0 0 720 160" role="img" aria-label="杆臂投影：躯干倾角越大，端点水平偏移越大">
  <defs>
    <marker id="arr-lever" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" class="dg-arrow"/></marker>
    <marker id="arr-lever-warn" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" class="dg-arrow-warn"/></marker>
  </defs>
  <rect x="40" y="14" width="104" height="26" rx="6" class="dg-box"/>
  <text x="92" y="32" text-anchor="middle" class="dg-sub">雷达 / IMU</text>
  <line x1="92" y1="40" x2="92" y2="118" class="dg-axis dg-dash"/>
  <circle cx="92" cy="118" r="5" class="dg-dot"/>
  <text x="86" y="82" text-anchor="end" class="dg-sub">1.25 m 杆臂</text>
  <line x1="92" y1="40" x2="162" y2="118" class="dg-warn dg-dash" marker-end="url(#arr-lever-warn)"/>
  <text x="128" y="72" class="dg-label-warn">躯干倾 θ</text>
  <text x="92" y="132" text-anchor="middle" class="dg-sub">base_footprint 端点</text>
  <line x1="92" y1="146" x2="162" y2="146" class="dg-axis" marker-start="url(#arr-lever)" marker-end="url(#arr-lever)"/>
  <text x="127" y="158" text-anchor="middle" class="dg-label">|z|·sinθ</text>
  <text x="260" y="38" class="dg-title">倾角 → 端点水平偏移（|z| = 1.25 m）</text>
  <text x="260" y="66" class="dg-sub">1° = 2.2 cm</text>
  <text x="260" y="88" class="dg-sub">5° = 10.9 cm</text>
  <text x="260" y="110" class="dg-sub">10° = 21.7 cm</text>
  <text x="260" y="132" class="dg-label-warn">16.3° = 35 cm = 整个位置容差</text>
  <text x="260" y="152" class="dg-sub">端点 ≠ 物理脚；需关节 / 腿里程计才能验</text>
</svg>"""


CRITERIA_DETAIL = """<ul>
  <li><b>审计窗口</b>：首个 <code>/walk_mode</code> 起，到 <code>anchor+120s</code>、最后一条 <code>/cmd_vel</code>、包尾三者中最早者。成功试次在 stand 后停止命令，窗口随之截断，避免把站定后的 TF 噪声算进轨迹。</li>
  <li><b>到达（审计口径）</b>：窗口末雷达位姿距目标 ≤ 0.35m，与卡片绿色虚线圈（nav2 <code>xy_goal_tolerance</code>）一致。审计只按位置判；导航还要求朝向 0.35rad（20.05°）同时成立，审计不查朝向。</li>
  <li><b>绿圈是导航判定位姿的圈，不是蓝线的圈</b>：nav2 用 TF <code>odom→base_footprint</code> 判 0.35m，卡片蓝线是雷达 <code>/Odometry</code>；两者近目标通常差 0.2–0.4m（1.25m 杆臂投影），车体倾斜时更大。蓝线穿过绿圈，不等于导航认为进圈。</li>
  <li><b>圈数</b>：命令侧 <code>∫|wz|dt / 2π</code>，dt 取相邻命令的真实间隔；实际侧累计相邻位姿的 <code>Σ|Δyaw| / 2π</code>（丢弃 &gt;3 rad/s 的跳变）。两者都按绝对值累计，正反转都算。实际侧不先算 wz 再乘 dt，避免重复时间戳放大圈数。</li>
  <li><b>累计位姿路程 <code>path_m</code></b>：雷达 map 位姿先做 1.2s 中心滑动平均（与图中蓝线同口径），再对相邻点逐段求距离和。它是“位姿累计运动量”，不是净位移；原地静止时也会缓慢增长（抖动底噪）。metrics.json 另存 0.4s 口径的 <code>path_raw_m</code> 备查。</li>
  <li><b>为什么用 1.2s</b>：在 0.4s 路径上做保转角的空间化简（Douglas–Peucker，ε=3cm）可当作“真实走过的几何”参照。1.2s 与它偏差最小（0.02–0.26m）；0.4s 因逐拍抖动高估 0.5–1.2m，2s 又把急转弯角切短、低估 0.1–0.6m。本页要让表里的路程等于图上蓝线的长度，所以统一按 1.2s；分类阈值仍按 0.4s 含晃动口径，换报数窗不改写既有归类。</li>
  <li><b>初始规划 <code>plan_m</code></b>：窗口内第一条 <code>/plan</code> 的位姿序列。规划只有位置几何；首点=规划触发时的机器人位姿（可能比锚点晚 1–5s），除终点外各点朝向字段都是单位四元数。紫线不必从起点标记出发，也不含起步朝向。</li>
  <li><b>净位移 <code>net_m</code></b>：首 3s 位姿质心与末 3s 位姿质心的直线距离。另附“离起点最远距离”<code>span_m</code> 与包络 <code>bbox_m</code>（见 metrics.json），用来识别“出去又回来”。</li>
  <li><b>P3 收录门禁</b>：分类前先查原始 <code>/cmd_vel</code> 帧数；为 0 的腿直接标“收录无效”，不参与任何 <code>path_m</code> 阈值分类。录制端 DDS 可能没订上 <code>/cmd_vel</code>，这种包的命令侧不可用。</li>
  <li><b>分类阈值（0.4s 含晃动口径）</b>：腿没跟上 = 累计路程 &lt;1m 且脱节窗占比 ≥85%；导航自转 = 累计路程 ≥8m，或末距 &gt;2m 且命令圈数 ≥1；到达腿细分 = 末距 ≤0.35m，path/plan ≥2.0 记“绕圈到达”，否则“直接到达”。</li>
</ul>"""


FRAME_DETAIL = """<ul>
  <li>轨迹位姿取激光雷达 <code>/Odometry</code>（odom 系），用 <code>/odom2map</code> 合成到 map 系；这些包里 <code>/odom2map</code> 平移 &lt;2cm，相当于静态。</li>
  <li><b>不用 TF <code>odom→base</code> 画轨迹</b>：它同样是雷达里程计（odom_bridge 把 <code>/Odometry</code> 转成 <code>odom→base_footprint</code>），但位姿是“传感器位置 + body 系 −z 方向 1.25m 杆臂随躯干姿态旋转后的端点”。躯干倾 15° 时端点离雷达 xy 约 0.33m；摆动 10–20° 时端点横向摆 0.2–0.4m，累计路程在 0.4s 口径下被放大到约 1.8 倍，1.2s 平滑后仍差约 1.37 倍。两者对旋转的读数一致，转向方向不受换源影响。</li>
  <li><b>“脚底”的实测口径（11-18 旧包）</b>：<code>body_to_footprint_z = −1.2500m</code>（原始四元数拟合，残差中位 0.0mm）；当前 launch 是 <code>+1.287</code>，方向相反、差 0.6–0.8m。11-18 的 TF z 还带旧 cancel-hack（z 在传感器高度，不在地面），2D 分析不受影响。TF 由同一组 <code>/Odometry</code> 算出，不能当独立证据。</li>
  <li><b>倾斜方向的符号</b>：投影是 <code>雷达位置 + R_body·[0,0,−1.25]</code>，body +z 往前倒时端点落在后面。四包里倾角 &gt;8° 且 z 轴前向分量 &gt;0.05 的 1901 个样本，1900 个是“上端前倾、端点在后”。若把 −1.25 换成 +1.25，端点会到传感器上方（map 系 z 中位约 +1.30m），物理上不成立。核符号时注意：−90° 安装下机器人前进方向是 body <b>y</b>，拿 body x 当车头会看起来差 90°。</li>
  <li><b>底图</b>=<code>maps/robot_lab_20261030.pgm</code>（0.05m/格，origin −4.85/−1.75），按 map_server 约定叠加（图片第 0 行 = 地图最大 y）。每张轨迹图视野至少 10m×10m；地图本身 8.1m×9.35m，所以实际每张都是全图。</li>
  <li><b>地图系是实地的 y 镜像</b>（建图时扫描坐标系倒装）。页面默认把 y 翻转成现场俯视，所以图上顺时针 = 现场顺时针；按钮可切回地图系（RViz 屏幕视角，左右镜像）。</li>
</ul>"""


def method_section(j, trials):
    gap = gap_table(j.get("cannot"))
    near = near_goal_block() if j.get("include_near_goal_block") else ""
    return f"""<section class="method">
  <h2>口径与边界</h2>
  <p class="section-lead">数字由脚本从包内重算，判断由 judgment.json 注入。下面先给判据与符号的图，长解释折叠在后面。</p>

  <h3>判据：四个量决定分类</h3>
  <figure class="fig">
    <figcaption class="fig-cap"><b>先截窗、再取位姿、再算指标，最后才分类。</b>窗口之外的命令和 TF 噪声不进入指标。</figcaption>
    <div class="flow-row">
      <div class="flow-step"><span class="n">01 截窗</span><b>首个 /walk_mode → 最早截断</b><small>anchor+120s、最后一条 /cmd_vel、包尾三者取最早；stand 后停止命令即截断。</small></div>
      <div class="flow-arrow">→</div>
      <div class="flow-step"><span class="n">02 取位姿</span><b>雷达 /Odometry ∘ /odom2map</b><small>蓝线 = 现场轨迹；TF odom→base 只作对照，不进主指标。</small></div>
      <div class="flow-arrow">→</div>
      <div class="flow-step"><span class="n">03 算指标</span><b>末距 / 净位移 / 路程 / 圈数 / 脱节</b><small>每个量独立计算；圈数按 ∫|wz|dt 与 Σ|Δyaw| 两条路径互核。</small></div>
      <div class="flow-arrow">→</div>
      <div class="flow-step"><span class="n">04 分类</span><b>到达 / 绕圈到达 / 导航自转 / 腿没跟上</b><small>先过 /cmd_vel 帧数门禁；0 帧直接标“收录无效”。</small></div>
    </div>
  </figure>
  <div class="spec-grid">
    <div class="spec"><b>0.35 m</b><span>到达位置容差</span><small>绿圈 = nav2 xy_goal_tolerance；审计只按位置判，朝向另算。</small></div>
    <div class="spec"><b>1.2 s</b><span>路程平滑窗</span><small>表内 path_m 与图上蓝线同口径；分类阈值仍按 0.4s 含晃动。</small></div>
    <div class="spec"><b>∫|wz|dt / 2π</b><span>命令圈数</span><small>正反转都算；实测圈数按 Σ|Δyaw|/2π，不用 wz×dt。</small></div>
    <div class="spec"><b>&lt; 0.3×</b><span>脱节判据</span><small>主导轴响应不足命令 30% 的窗，才记“腿没跟上”。</small></div>
    <div class="spec"><b>0.4 s</b><span>分类口径</span><small>绕圈/直接到达的 path/plan 阈值仍按 0.4s，避免换报数窗改写归类。</small></div>
  </div>
  <details><summary>展开：判据全文（窗口、圈数、路程、分类阈值）</summary>{CRITERIA_DETAIL}</details>

  <h3>坐标系与符号：三套方向别混</h3>
  <figure class="fig">
    <figcaption class="fig-cap"><b>地图系是实地的 y 镜像；页面默认翻成现场俯视。</b>两个话题的 +wz 方向相反，body 前进方向是 y，不是 x。</figcaption>
    {frame_svg()}
  </figure>
  <div class="sign-grid">
    <span class="sign-chip"><b>/cmd_vel</b> +angular.z = 现场右</span>
    <span class="sign-chip warn"><b>/cmd_vel_limiter</b> +wz = 现场左</span>
    <span class="sign-chip"><b>body</b> 前进 = body y（mount yaw −90°）</span>
    <span class="sign-chip"><b>页面</b> 默认现场俯视（y 翻转），可切 RViz 视角</span>
  </div>
  <figure class="fig">
    <figcaption class="fig-cap"><b>杆臂端点 ≠ 物理脚。</b>躯干倾 16.3° 时端点水平偏移 35cm，正好是整个位置容差。</figcaption>
    {lever_svg()}
  </figure>
  <details><summary>展开：坐标系全文（位姿来源、杆臂、底图、符号）</summary>{FRAME_DETAIL}</details>

  {near}

  <h3>这份页子回答不了什么</h3>
  <div class="answer-split">
    <div class="answer-col win"><h4>本页能回答</h4><ul>
      <li>圈在命令侧还是执行侧（L2 vs L3）。</li>
      <li>执行侧跟没跟：命令圈数 vs 实测圈数、脱节窗占比。</li>
      <li>到达方式：直接走到，还是绕圈后擦进位置容差。</li>
    </ul></div>
    <div class="answer-col"><h4>本页回答不了</h4><ul>
      <li>为什么总往同一方向绕：缺 local costmap 与点云。</li>
      <li>门框/接触是否顶住：缺接触、关节、电流证据。</li>
      <li>新腿偏置的幅值与符号：11-18 是旧下半身。</li>
    </ul></div>
  </div>
  <div class="table-wrap">{gap}</div>
</section>"""


VISUAL_CSS = """
/* ── 结论/口径 视觉组件 ───────────────────────────── */
.section-lead{font-size:14px;color:var(--ink2);max-width:920px;margin:0 0 14px}
.muted{color:var(--muted)}
.fig{margin:18px 0}
.fig-cap{font-size:12.5px;color:var(--muted);margin:0 0 8px;line-height:1.6}
.fig-cap b{color:var(--ink2);font-weight:600}
.verdict-lead{background:var(--surface);border:1px solid var(--border);border-left:3px solid var(--series-1);
  border-radius:8px;padding:12px 14px;font-size:13.5px;color:var(--ink2);margin:14px 0}
.verdict-lead strong{color:var(--ink)}
.ladder-wrap{overflow-x:auto;padding-bottom:4px}
.ladder{display:flex;min-width:720px;align-items:stretch}
.ladder-step{flex:1;background:var(--surface);border:1px solid var(--border);border-radius:8px;
  padding:10px 12px;position:relative}
.ladder-step + .ladder-step{margin-left:10px}
.ladder-step::after{content:"→";position:absolute;right:-13px;top:50%;transform:translateY(-50%);
  color:var(--muted);font-size:14px;z-index:1}
.ladder-step:last-child::after{display:none}
.ladder-step.active{border-color:var(--series-1);box-shadow:inset 0 0 0 1px var(--series-1);
  background:color-mix(in srgb,var(--series-1) 8%,var(--surface))}
.ladder-step .lv{font-size:11px;font-weight:700;letter-spacing:.04em;color:var(--muted)}
.ladder-step.active .lv{color:var(--series-1)}
.ladder-step b{display:block;font-size:13.5px;margin:3px 0 2px}
.ladder-step small{display:block;font-size:11.5px;color:var(--muted);line-height:1.45}
.ladder-verdict{margin:10px 0 0;font-size:13px;color:var(--ink2)}
.ladder-verdict b{color:var(--series-1)}
.verdict-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:12px;margin:14px 0}
.vcard{background:var(--surface);border:1px solid var(--border);border-radius:10px;padding:12px 14px}
.vcard-head{display:flex;align-items:baseline;gap:8px;flex-wrap:wrap;margin-bottom:4px}
.vcard-head b{font-size:14px}
.vmetric{font-size:11.5px;color:var(--series-1);background:color-mix(in srgb,var(--series-1) 10%,transparent);
  border-radius:5px;padding:1px 7px;font-variant-numeric:tabular-nums;white-space:nowrap}
.vcard p{font-size:12.5px;color:var(--ink2);margin:0}
.evidence-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:18px;margin-top:8px}
.pair-bars{display:flex;flex-direction:column;gap:6px}
.pb-row{display:flex;align-items:center;gap:8px;font-size:12px}
.pb-label{flex:0 0 7.8em;color:var(--ink2);white-space:nowrap}
.pb-track{flex:1;height:16px;background:var(--page);border:1px solid var(--border);border-radius:4px;overflow:hidden}
.pb-fill{height:100%;border-radius:3px}
.pb-fill.cmd{background:var(--series-1)}
.pb-fill.act{background:var(--series-2)}
.pb-fill.plan{background:var(--plan)}
.pb-fill.net{background:var(--series-3)}
.pb-fill.path{background:var(--series-1)}
.pb-val{flex:0 0 5.6em;text-align:right;color:var(--muted);font-variant-numeric:tabular-nums}
.mini-legend{display:flex;gap:14px;flex-wrap:wrap;font-size:11.5px;color:var(--muted);margin:0 0 8px}
.sw.net{background:var(--series-3)}
.tol-grid{display:flex;flex-direction:column;gap:9px}
.tol-row{display:grid;grid-template-columns:7.8em 1fr 7em;gap:8px;align-items:center;font-size:12px}
.tol-label{color:var(--ink2);white-space:nowrap}
.tol-track{position:relative;height:18px;background:var(--page);border:1px solid var(--border);border-radius:4px}
.tol-zone{position:absolute;left:0;top:0;bottom:0;background:color-mix(in srgb,var(--good) 16%,transparent);
  border-right:1px solid var(--good);border-radius:4px 0 0 4px}
.tol-dot{position:absolute;top:50%;width:10px;height:10px;border:2px solid var(--surface);border-radius:50%;
  transform:translate(-50%,-50%);background:var(--series-2);box-shadow:0 0 0 1px var(--series-2)}
.tol-dot.pos{background:var(--good);box-shadow:0 0 0 1px var(--good)}
.tol-dot.crit{background:var(--crit);box-shadow:0 0 0 1px var(--crit)}
.tol-val{text-align:right;color:var(--muted);font-variant-numeric:tabular-nums;white-space:nowrap}
.tol-note{font-size:11.5px;color:var(--muted);margin:6px 0 0}
.flow-row{display:flex;gap:8px;flex-wrap:wrap;align-items:stretch;margin:10px 0}
.flow-step{flex:1 1 170px;background:var(--surface);border:1px solid var(--border);border-radius:9px;padding:10px 12px}
.flow-step .n{font-size:11px;color:var(--series-1);font-weight:700;letter-spacing:.03em}
.flow-step b{display:block;font-size:13px;margin:2px 0}
.flow-step small{display:block;font-size:11.5px;color:var(--muted);line-height:1.5}
.flow-arrow{display:flex;align-items:center;color:var(--muted);font-size:14px}
.spec-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(190px,1fr));gap:10px;margin:12px 0}
.spec{background:var(--surface);border:1px solid var(--border);border-radius:9px;padding:11px 13px}
.spec b{display:block;font-size:19px;color:var(--ink);line-height:1.3;font-variant-numeric:tabular-nums}
.spec span{display:block;font-size:12.5px;color:var(--ink2);margin-top:2px}
.spec small{display:block;font-size:11.5px;color:var(--muted);margin-top:4px;line-height:1.5}
.sign-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));gap:10px;margin:10px 0}
.sign-chip{background:var(--surface);border:1px solid var(--border);border-left:3px solid var(--series-1);
  border-radius:8px;padding:9px 12px;font-size:12.5px;color:var(--ink2)}
.sign-chip.warn{border-left-color:var(--series-2)}
.sign-chip b{color:var(--ink)}
.answer-split{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin:10px 0 14px}
.answer-col{background:var(--surface);border:1px solid var(--border);border-radius:9px;padding:10px 13px}
.answer-col.win{border-color:color-mix(in srgb,var(--good) 55%,var(--border))}
.answer-col h4{margin:0 0 6px;font-size:13px}
.answer-col ul{margin:0;padding-left:1.1em;font-size:12px;color:var(--ink2)}
.answer-col li{margin:3px 0}
.gap-table{min-width:640px}
.gap-tag{display:inline-block;font-size:11px;font-weight:600;color:var(--warn);
  background:color-mix(in srgb,var(--warn) 12%,transparent);border-radius:5px;padding:1px 6px;white-space:nowrap}
details{margin:10px 0}
details summary{cursor:pointer;color:var(--series-1);font-size:12.5px}
details ul{font-size:12.5px;color:var(--ink2)}
details li{margin:6px 0}
.dg-panel{fill:var(--surface);stroke:var(--border)}
.dg-box{fill:var(--page);stroke:var(--border)}
.dg-title{fill:var(--ink);font-size:13px;font-weight:600}
.dg-sub{fill:var(--muted);font-size:11.5px}
.dg-axis{stroke:var(--ink2);stroke-width:1.5;fill:none}
.dg-accent{stroke:var(--series-1);stroke-width:1.8;fill:none}
.dg-warn{stroke:var(--series-2);stroke-width:1.8;fill:none}
.dg-dash{stroke-dasharray:4 3}
.dg-dot{fill:var(--ink2)}
.dg-label{fill:var(--series-1);font-size:11.5px;font-weight:600}
.dg-label-warn{fill:var(--series-2);font-size:11.5px;font-weight:600}
.dg-arrow{fill:var(--ink2)}
.dg-arrow-acc{fill:var(--series-1)}
.dg-arrow-warn{fill:var(--series-2)}
@media (max-width:820px){
  .evidence-grid{grid-template-columns:1fr}
  .answer-split{grid-template-columns:1fr}
  .flow-arrow{display:none}
  .tol-row{grid-template-columns:6.5em 1fr 6.5em}
}
"""


def kpis_subset(trials):
    n = len(trials)
    cats = [t["category"] for t in trials]
    arrive = cats.count("arrive_orbit") + cats.count("arrive_direct")
    orbit = cats.count("arrive_orbit")
    nav = cats.count("nav")
    legs = cats.count("legs")
    other = n - arrive - nav - legs
    return f"""
<div class="kpi hero-tile">
  <div class="kpi-num">{n}</div>
  <div class="kpi-label">本次分析的试次</div>
  <div class="kpi-note">按 --only 指定</div>
</div>
<div class="kpi">
  <div class="kpi-num">{arrive}<span class="kpi-den">/{n}</span></div>
  <div class="kpi-label">到达</div>
  <div class="kpi-note">其中螺旋绕进 {orbit} 次</div>
</div>
<div class="kpi">
  <div class="kpi-num">{nav}<span class="kpi-den"> 次</span></div>
  <div class="kpi-label">导航自己在转</div>
  <div class="kpi-note">未到达且绕行</div>
</div>
<div class="kpi">
  <div class="kpi-num">{legs}<span class="kpi-den"> 次</span></div>
  <div class="kpi-label">腿没跟上（原地不动）</div>
  <div class="kpi-note">命令在流、车几乎不位移</div>
</div>
<div class="kpi">
  <div class="kpi-num">{other}<span class="kpi-den"> 次</span></div>
  <div class="kpi-label">启动 / 收录无效 / 无法判断</div>
  <div class="kpi-note">需看单腿卡片</div>
</div>
"""


def render(trials, mp, judgment, root):
    j = {**DEFAULT_JUDGMENT, **judgment}
    lede = j["lede"] or DEFAULT_JUDGMENT["lede"]

    data_json = json.dumps(trials, ensure_ascii=False, separators=(",", ":"))
    page = (tpl.TEMPLATE
            .replace("@@TITLE@@", j["title"])
            .replace("@@HEADLINE@@", j["headline"])
            .replace("@@LEDE@@", lede)
            .replace("@@META@@", j["meta"])
            .replace("@@KPIS@@", kpis_subset(trials))
            .replace("@@TABLE@@", g.summary_table(trials))
            .replace("@@CONCLUSIONS@@", conclusions_section(trials, j))
            .replace("@@METHOD@@", method_section(j, trials))
            .replace("@@MAP@@", json.dumps(mp, ensure_ascii=False))
            .replace("@@DATA@@", data_json)
            .replace("@@ROOT@@", str(root)))

    page = page.replace("</style>", VISUAL_CSS + "\n</style>", 1)
    if not page.endswith("\n"):
        page += "\n"
    return page, j


# ── main ────────────────────────────────────────────────────────────────

def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default=str(g.DEFAULT_ROOT),
                    help="试次包根目录（默认取 F1/reports/nav_test_record，"
                         "不存在则退回 ~/bags/minipc_nav_test_record；可用 "
                         "NAV_TRIAGE_ROOT 覆盖）")
    ap.add_argument("--only", default="", help="逗号分隔：短号 / 完整 label / 目录名")
    ap.add_argument("--out", default="", help="输出目录（默认 ./triage_<labels>）")
    ap.add_argument("--judgment", default="", help="judgment.json 路径")
    ap.add_argument("--map-pgm", default=str(g.DEFAULT_MAP_PGM),
                    help="静态地图 pgm（默认仓内 navigation/planning/"
                         "humanoid_sim/maps/robot_lab_20261030.pgm）")
    ap.add_argument("--map-yaml", default="",
                    help="静态地图 yaml（默认与 pgm 同名）")
    ap.add_argument("--list", action="store_true", help="列出可用试次后退出")
    ap.add_argument("--no-render", action="store_true", help="只算指标，不出页")
    args = ap.parse_args()

    root = Path(args.root)
    if not root.is_dir():
        raise SystemExit(f"[nav_triage] 包根目录不存在: {root}")
    all_trials = discover(root)
    if args.list:
        for t in all_trials:
            gtxt = "?" if t["goal"] is None else \
                f'{t["goal"][0]:.2f},{t["goal"][1]:.2f},{t["goal"][2]:.0f}'
            print(f'{t["label"]:<8} {t["date"]:<12} goal={gtxt:<18} {t["name"]}')
        return
    if not all_trials:
        raise SystemExit(f"[nav_triage] {root} 下没有可分析的试次目录")

    chosen = pick(all_trials, args.only)
    missing_goal = [t["label"] for t in chosen if t["goal"] is None]
    if missing_goal:
        raise SystemExit(f"[nav_triage] 缺 goal（trial_log.csv 无可解析 goal_args）: "
                         f"{', '.join(missing_goal)}")

    trials = []
    for t in chosen:
        print(f"[nav_triage] {t['label']} ...", flush=True)
        tr = g.extract(root, t["name"], t["label"], t["date"], t["goal"],
                       t["manual"], t["rc"])
        trials.append(tr)
        m = tr["metrics"]
        print(f"  {tr['cat_label']:<12} 末距 {m['goal_err_xy']:.2f}m  "
              f"净位移 {m['net_m']:.2f}m  路程 {m['path_m']:.1f}m  "
              f"路程/规划 {m['path_ratio']}  "
              f"cmd圈 {m['cmd_turns']:.2f} 实圈 {m['body_turns']:.2f}  "
              f"stall {m['stall_frac']:.2f}", flush=True)

    np_ = len(trials)
    out = Path(args.out) if args.out else Path(
        "triage_" + "_".join(t["label"] for t in chosen))
    out.mkdir(parents=True, exist_ok=True)

    metrics = [{k: v for k, v in t.items()
                if k not in ("t", "cmd_wz", "act_wz", "cmd_vx", "act_v",
                             "path", "plan", "stalls")}
               for t in trials]
    (out / "metrics.json").write_text(
        json.dumps(metrics, ensure_ascii=False, indent=1), encoding="utf-8")

    judgment = {}
    if args.judgment:
        src = Path(args.judgment)
    elif (out / "judgment.json").exists():
        src = out / "judgment.json"   # 第二轮：直接拾取 AI 改过的判断
    else:
        src = None
    if src is not None:
        judgment = json.loads(src.read_text(encoding="utf-8"))
    (out / "judgment.json").write_text(
        json.dumps(judgment, ensure_ascii=False, indent=1), encoding="utf-8")

    if args.no_render:
        print(f"[nav_triage] 指标写好在 {out}/metrics.json")
        return

    map_yaml = Path(args.map_yaml) if args.map_yaml else Path(args.map_pgm).with_suffix(".yaml")
    mp = g.load_map(Path(args.map_pgm), map_yaml)
    page, j = render(trials, mp, judgment, root)
    (out / "index.html").write_text(page, encoding="utf-8")
    print(f"[nav_triage] 写好 {out/'index.html'} "
          f"({(out/'index.html').stat().st_size} bytes)，{np_} 腿")


if __name__ == "__main__":
    main()