#!/usr/bin/env python3
# ============================================================
# goals_from_trials.py — 真机试次记录 → r2s_chain goal JSON（T1，零 ROS 依赖）
#
# 数据源 = nav_test_runner 试次目录的 notes.md。goal 不录进 bag
# （2026-11-30 探针：20261118_171816 bag 16 个话题无 /goal_pose），
# `**goal args**: x y yaw [timeout]` 行是唯一权威出处。
#
# 输出逐字段对齐 r2s_chain.py goals 模式，管道直喂：
#   GOALS=$(python3 goals_from_trials.py ~/bags/minipc_nav_test_record/)
#   python3 r2s_chain.py goals "$GOALS" --boot --kill-session
#
# 约定:
#   摘要/警告 → stderr；纯 JSON 数组 → stdout（可 $() 捕获或 -o 落盘）
#   聚类   = 贪心成簇（按首见顺序）：xy 距 ≤ --tol 且 |Δyaw| ≤ --yaw-tol 归同簇；
#            代表点 = 簇内最高频精确 (x,y,yaw)，平手取首见
#            （门点A 族 -3.22/-3.24 批次漂移归一不误分）
#   命名   = goalA/goalB/... 按簇首见顺序；--trial 过滤后重聚类重命名
#
# 用法:
#   python3 goals_from_trials.py TRIALS_ROOT [TRIAL_DIR ...] [-o goals.json]
#       [--tol 0.1] [--yaw-tol 5] [--trial LABEL] [--detail d.json] [--strict]
#   TRIALS_ROOT = 含试次子目录的根（如 ~/bags/minipc_nav_test_record/，
#                 自动展开子目录）；也可直接给单个试次目录。
#   --trial LABEL = 只取 label 含该子串的试次（回放特定失败试次用）。
#
# 纪律: notes.md 缺失/goal args 缺失或畸形 → [WARN] 大声列出，绝不静默丢弃；
#       零 goal 解析 → 退出码 1；--strict 时任一试次解析失败 → 退出码 2。
# ============================================================
import argparse
import json
import math
import re
import sys
from pathlib import Path

GOAL_RE = re.compile(r"goal args\**\s*[:：]\s*(.+)")
LABEL_RE = re.compile(r"label\**\s*[:：]\s*(\S+)")
RC_RE = re.compile(r"结束\s*rc\**\s*[:：]\s*(-?\d+)")
FALL_RE = re.compile(r"摔\**\s*[:：]\s*(.+)")


def parse_trial(notes_path):
    """notes.md → 试次 dict。goal args 缺失/畸形抛 ValueError。"""
    text = notes_path.read_text(encoding="utf-8", errors="replace")
    m = GOAL_RE.search(text)
    if not m:
        raise ValueError("无 goal args 行")
    toks = m.group(1).split()
    if len(toks) not in (3, 4):
        raise ValueError("goal args token 数=%d（需 3 或 4: x y yaw [timeout]）"
                         % len(toks))
    try:
        vals = [float(t) for t in toks]
    except ValueError:
        raise ValueError("goal args 非数字: %r" % m.group(1).strip())
    label_m = LABEL_RE.search(text)
    rc_m = RC_RE.search(text)
    fall_m = FALL_RE.search(text)
    return {
        "label": label_m.group(1) if label_m else notes_path.parent.name,
        "dir": notes_path.parent.name,
        "x": vals[0], "y": vals[1], "yaw_deg": vals[2],
        "timeout": vals[3] if len(vals) == 4 else None,
        "rc": int(rc_m.group(1)) if rc_m else None,
        "fall": fall_m.group(1).strip() if fall_m else None,
        "notes": str(notes_path),
    }


def expand_trial_dirs(roots):
    """根目录展开为试次子目录（排序稳定）；本身含 notes.md 则原样收。"""
    out = []
    for r in roots:
        p = Path(r).expanduser()
        if (p / "notes.md").is_file():
            out.append(p)
        elif p.is_dir():
            subs = sorted(d for d in p.iterdir()
                          if d.is_dir() and not d.name.startswith("."))
            if not subs:
                sys.exit("[FATAL] %s 下没有试次子目录" % p)
            out.extend(subs)
        else:
            sys.exit("[FATAL] 路径不存在: %s" % p)
    return out


def cluster(trials, tol, yaw_tol):
    """贪心成簇 + 代表点=最高频精确值（平手取首见）。"""
    clusters = []
    for t in trials:
        for c in clusters:
            rx, ry, ryaw = c["rep"]
            if (math.hypot(t["x"] - rx, t["y"] - ry) <= tol
                    and abs(t["yaw_deg"] - ryaw) <= yaw_tol):
                c["members"].append(t)
                break
        else:
            clusters.append({"rep": (t["x"], t["y"], t["yaw_deg"]),
                             "members": [t]})
    for c in clusters:
        counts, order = {}, {}
        for t in c["members"]:
            k = (t["x"], t["y"], t["yaw_deg"])
            counts[k] = counts.get(k, 0) + 1
            order.setdefault(k, len(order))
        c["rep"] = max(counts, key=lambda k: (counts[k], -order[k]))
    for i, c in enumerate(clusters):
        c["name"] = "goal" + (chr(ord("A") + i) if i < 26 else str(i))
    return clusters


def main():
    ap = argparse.ArgumentParser(
        description="真机试次 notes.md → r2s_chain goal JSON（T1）")
    ap.add_argument("roots", nargs="+",
                    help="试次根目录（自动展开子目录）或单个试次目录")
    ap.add_argument("-o", "--out", default=None,
                    help="goals JSON 落盘路径（缺省只打印到 stdout）")
    ap.add_argument("--tol", type=float, default=0.1,
                    help="xy 聚类容差 m（默认 0.1）")
    ap.add_argument("--yaw-tol", type=float, default=5.0,
                    help="yaw 聚类容差 度（默认 5）")
    ap.add_argument("--trial", default=None,
                    help="只取 label 含该子串的试次")
    ap.add_argument("--detail", default=None,
                    help="聚类明细 JSON（簇成员/跳过原因）输出路径")
    ap.add_argument("--strict", action="store_true",
                    help="任一试次解析失败即退出码 2")
    a = ap.parse_args()

    dirs = expand_trial_dirs(a.roots)
    trials, skipped = [], []
    for d in dirs:
        notes = d / "notes.md"
        if not notes.is_file():
            skipped.append({"dir": d.name, "reason": "无 notes.md"})
            print("[WARN] %s: 无 notes.md（跳过）" % d.name, file=sys.stderr)
            continue
        try:
            trials.append(parse_trial(notes))
        except ValueError as e:
            skipped.append({"dir": d.name, "reason": str(e)})
            print("[WARN] %s: %s（跳过）" % (d.name, e), file=sys.stderr)

    if a.trial:
        hit = [t for t in trials if a.trial in t["label"]]
        if not hit:
            sys.exit("[FATAL] --trial %r 无匹配试次（候选: %s）"
                     % (a.trial, ", ".join(sorted(t["label"] for t in trials))))
        trials = hit

    clusters = cluster(trials, a.tol, a.yaw_tol)
    goals = [{"name": c["name"], "x": c["rep"][0], "y": c["rep"][1],
              "yaw_deg": c["rep"][2]} for c in clusters]

    # 摘要 → stderr（stdout 留给纯 JSON）
    print("== %d 试次 → %d 簇" % (len(trials), len(clusters)),
          file=sys.stderr)
    for c in clusters:
        mem = ", ".join("%s(rc=%s)" % (t["label"], t["rc"])
                        for t in c["members"])
        print("  %s  rep=(%.2f, %.2f, %.0f°)  %d 试次: %s"
              % (c["name"], c["rep"][0], c["rep"][1], c["rep"][2],
                 len(c["members"]), mem), file=sys.stderr)
    if skipped:
        print("== 跳过 %d: %s" % (len(skipped),
              ", ".join("%s(%s)" % (s["dir"], s["reason"])
                        for s in skipped)), file=sys.stderr)

    if not goals:
        sys.exit("[FATAL] 零 goal 解析（全部试次跳过？）")

    js = json.dumps(goals, ensure_ascii=False)
    if a.out:
        Path(a.out).write_text(js + "\n", encoding="utf-8")
        print("goals → %s" % a.out, file=sys.stderr)
    if a.detail:
        Path(a.detail).write_text(json.dumps({
            "clusters": [{"name": c["name"],
                          "rep": {"x": c["rep"][0], "y": c["rep"][1],
                                  "yaw_deg": c["rep"][2]},
                          "members": c["members"]} for c in clusters],
            "skipped": skipped}, ensure_ascii=False, indent=1) + "\n",
            encoding="utf-8")
        print("detail → %s" % a.detail, file=sys.stderr)

    print(js)  # 纯 JSON → stdout，r2s_chain goals 模式直喂
    if a.strict and skipped:
        sys.exit(2)


if __name__ == "__main__":
    main()
