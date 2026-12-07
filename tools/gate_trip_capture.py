#!/usr/bin/env python3
# ============================================================
# gate_trip_capture.py — 「门控停车」vs「过门/转弯自身减速」自动判别
# （P7 动障振荡稳态等待 前置取证工具，2026-12-02）
#
# 问题：真机去地图5 0点，门后减速看不出来源——是过门/转弯自身减速
#       （MPPI 几何降速），还是 P5 门控触发（障碍压线 → 取消 FollowPath）？
#
# 判别指纹（二值、机器可读，无需目视）：
#   门控触发：FollowPath 被取消 → controller_server 停发 /cmd_vel
#     （🟢 P6 已验证机制，p5_ff 树头注释；odom_bridge P6b ramp 承接归零）
#     → 活动窗内 cmd_vel 消息流出现 ≥gap_min 的静默间隙，随后恢复发令。
#   自身减速：MPPI 连续发令，流无间隙（数值变小、以 wz 为主）→ 无 gap。
#   原因佐证（可选，录制了 /global_costmap/costmap 时）：
#     gap 前 ≤trip_window s，箱子位置新增 lethal(100)/inscribed(99) 格簇，
#     且距当时路径线 <line_dist m（use_radius 0.25 的 trip 判据，
#     planner_server.cpp:615-618 只认 254/253；OccupancyGrid 代价表
#     254→100、253→99、unknown(-1)→字节255）。
#   ⚠ gap 另一可能来源=测试中途发新 goal 抢占（GoalUpdated）——
#     对照发 goal 时刻即可排除；本工具会在输出里提示。
#
# 用法：
#   录制（真机测试时另开终端，与正常发 goal 并行；-o 目录不能预建）：
#     ros2 bag record -o /tmp/nav_trip_$(date +%m%d_%H%M%S) \
#       /cmd_vel /cmd_vel_limiter /plan /tf /global_costmap/costmap \
#       /navigate_to_pose/_action/status
#     （status topic 用于多 goal 分窗；单 goal 一包不录也能判）
#   分析（零 ROS 依赖，WSL/81/minipc 均可跑；复用 bag_analyze 解码器）：
#     python3 gate_trip_capture.py <bag目录或.db3> [--gap-min 0.5]
#       [--trip-window 3.0] [--line-dist 0.25]
# ============================================================
import argparse
import glob
import os
import sqlite3
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_analyze import CDR, dec_path, dec_status, dec_twist, read_bag

LETHAL, INSCRIBED = 100, 99   # OccupancyGrid 代价表（见头注释）
CV_PREFER = ("/cmd_vel", "/cmd_vel_limiter")


# ---------------- costmap 单 topic 读取 + 解码 ----------------

def read_topic(path, topic):
    """bag_analyze.read_bag 不收集的 topic（costmap）单独读，返回 [(t, blob)]。"""
    dbs = sorted(glob.glob(os.path.join(path, "*.db3"))) if os.path.isdir(path) else [path]
    if not dbs:
        sys.exit(f"[gate_trip] {path} 里没有 .db3")
    out = []
    for db in dbs:
        con = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
        tids = [tid for tid, name, _ in con.execute("select id,name,type from topics")
                if name == topic]
        if tids:
            q = ",".join(map(str, tids))
            for tid, ts, blob in con.execute(
                    f"select topic_id,timestamp,data from messages "
                    f"where topic_id in ({q}) order by timestamp"):
                out.append((ts * 1e-9, blob))
        con.close()
    out.sort(key=lambda x: x[0])
    return out


def dec_costmap(data):
    """nav_msgs/OccupancyGrid → (ox, oy, res, w, h, bytes)；unknown=-1 序列化为字节 255。"""
    c = CDR(data)
    c.u32(); c.u32()       # header stamp（用 bag 录制时钟，不取）
    c.s()                  # frame_id
    c.u32(); c.u32()       # map_load_time
    res = c.f64()
    w, h = c.u32(), c.u32()
    ox, oy = c.f64(), c.f64()
    c.f64()                # origin z
    c.skip_doubles(4)      # origin orientation
    n = c.u32()
    return ox, oy, res, w, h, c.d[c.pos:c.pos + n]


def costmap_clusters(cm_seq):
    """相邻帧 diff：新进入 [INSCRIBED, LETHAL] 的格 → 8 连通簇。
    返回 [(t, (wx, wy), n_cells, kind)]，kind= 'lethal'|'inscribed'。"""
    evts, prev = [], None
    for t, blob in cm_seq:
        try:
            ox, oy, res, w, h, data = dec_costmap(blob)
        except Exception:
            prev = None
            continue
        if prev is not None and len(data) == len(prev) and len(data) > 0:
            def lethal(b):
                return INSCRIBED <= b <= LETHAL
            new = [i for i in range(len(data))
                   if lethal(data[i]) and not lethal(prev[i])]
            if new:
                new_set = set(new)
                seen = set()
                for i0 in new:
                    if i0 in seen:
                        continue
                    stack, cl = [i0], []
                    seen.add(i0)
                    while stack:
                        i = stack.pop()
                        cl.append(i)
                        r, cc = divmod(i, w)
                        for dr in (-1, 0, 1):
                            for dc in (-1, 0, 1):
                                rr, ccx = r + dr, cc + dc
                                if 0 <= rr < h and 0 <= ccx < w:
                                    j = rr * w + ccx
                                    if j in new_set and j not in seen:
                                        seen.add(j)
                                        stack.append(j)
                    xs = [ox + ((i % w) + 0.5) * res for i in cl]
                    ys = [oy + ((i // w) + 0.5) * res for i in cl]
                    kind = "lethal" if any(data[i] == LETHAL for i in cl) else "inscribed"
                    evts.append((t, (sum(xs) / len(xs), sum(ys) / len(ys)),
                                 len(cl), kind))
        prev = data
    return evts


# ---------------- 活动窗 / 静默间隙 ----------------

def active_spans(msgs):
    """NavigateToPose action status → [(t_start, t_end_or_None)]。
    无 status topic 时返回 [(None, None)]（整个 bag 当一个窗）。"""
    seq = msgs.get("/navigate_to_pose/_action/status", ([], []))[1]
    if not seq:
        return [(None, None)]
    spans, cur = [], None
    for t, blob in seq:
        st = dec_status(blob)
        if st in (1, 2, 3):
            if cur is None:
                cur = [t, None]
        elif st in (4, 5, 6) and cur is not None:
            cur[1] = t
            spans.append(tuple(cur))
            cur = None
    if cur is not None:
        spans.append((cur[0], None))
    return spans


def find_gaps(cv_seq, gap_min):
    """活动窗内 cmd_vel 消息流静默间隙：相邻消息间隔 ≥ gap_min。
    返回 [(t_prev, t_next, dur)]。窗=首个 |vx|>0.05 或 |wz|>0.05 的消息到末条。"""
    i0 = next((i for i, (_, v) in enumerate(cv_seq)
               if abs(v[0]) > 0.05 or abs(v[2]) > 0.05), None)
    if i0 is None:
        return [], None
    start = cv_seq[i0][0]
    gaps = [(ta, tb, tb - ta)
            for (ta, _), (tb, _) in zip(cv_seq[i0:], cv_seq[i0 + 1:])
            if tb - ta >= gap_min]
    return gaps, start


def mean_speed_before(cv_seq, t, win=2.0):
    vs = [v for tt, v in cv_seq if t - win <= tt < t]
    if not vs:
        return None
    return sum(abs(v[0]) for v in vs) / len(vs)


# ---------------- 主分析 ----------------

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--gap-min", type=float, default=0.5)
    ap.add_argument("--trip-window", type=float, default=3.0)
    ap.add_argument("--line-dist", type=float, default=0.25)
    args = ap.parse_args()

    msgs = read_bag(args.bag)
    cv_name = next((n for n in CV_PREFER if n in msgs and msgs[n][1]), None)
    if cv_name is None:
        sys.exit("[gate_trip] bag 里没有 /cmd_vel 或 /cmd_vel_limiter")
    cv_seq = [(t, dec_twist(b, False)) for t, b in msgs[cv_name][1]]

    cm_seq = read_topic(args.bag, "/global_costmap/costmap")
    clusters = costmap_clusters(cm_seq) if cm_seq else []

    plans = [(t, dec_path(b)) for t, b in msgs.get("/plan", ([], []))[1]]

    print(f"bag={args.bag}")
    print(f"cmd_vel 流={cv_name}  n={len(cv_seq)}  录制时长="
          f"{cv_seq[-1][0] - cv_seq[0][0]:.1f}s" if cv_seq else "")
    print(f"costmap={'已录 ' + str(len(cm_seq)) + ' 帧' if cm_seq else '未录（原因佐证缺，只有 trip/非trip 判别）'}"
          f"  plan={len(plans)} 条")
    print()

    spans = active_spans(msgs)
    n_trip, n_unexpl, n_hitline, n_span = 0, 0, 0, 0
    t_base = cv_seq[0][0]
    for si, (s0, s1) in enumerate(spans):
        seg = [(t, v) for t, v in cv_seq
               if (s0 is None or t >= s0 - 0.5) and (s1 is None or t <= s1 + 0.5)]
        if len(seg) < 10:
            continue
        n_span += 1
        label = f"goal#{si + 1}" if s0 is not None else "全bag"
        gaps, start = find_gaps(seg, args.gap_min)
        end = seg[-1][0]
        t0 = start or seg[0][0]
        print(f"[{label}] 活动窗 +{t0 - t_base:.1f}s→+{end - t_base:.1f}s"
              f"  时长 {end - t0:.1f}s")
        if not gaps:
            mx = max((b - a for (a, _), (b, _) in zip(seg, seg[1:])), default=0.0)
            print(f"  ✅ 无 ≥{args.gap_min}s cmd_vel 静默间隙（窗内最大消息间隔 {mx:.2f}s）"
                  f" → 全程无门控触发；门后减速=过门/转弯自身减速")
            print()
            continue
        for ta, tb, dur in gaps:
            rel = ta - t0
            mv = mean_speed_before(seg, ta)
            mv_s = f"{mv:.2f}m/s" if mv is not None else "?"
            hits = [(t, pos, n, k) for t, pos, n, k in clusters
                    if ta - args.trip_window <= t <= ta + 0.5]
            if hits:
                t_ev, (cx, cy), ncells, kind = min(
                    hits, key=lambda h: abs(h[0] - ta))
                pd = plans_before(plans, ta)
                d_line = dist_to_path(cx, cy, pd) if pd else None
                d_s = f"{d_line:.2f}m" if d_line is not None else "?"
                in_line = d_line is not None and d_line <= args.line_dist
                tag = "障碍压线" if in_line else "障碍在线旁(未达压线判据)"
                n_trip += 1
                n_hitline += in_line
                print(f"  🛑 [TRIP·门控触发] t=+{rel:.1f}s 静默 {dur:.1f}s | "
                      f"gap前2s均速 {mv_s} | gap前{abs(t_ev - ta):.1f}s 新增{kind}簇"
                      f"@({cx:.2f},{cy:.2f}) {ncells}格 | 距当时路径线 {d_s} → {tag}")
            else:
                n_unexpl += 1
                print(f"  ❓ [TRIP·原因未录证] t=+{rel:.1f}s 静默 {dur:.1f}s | "
                      f"gap前2s均速 {mv_s} | 无对应 costmap 新簇"
                      f"（{'未录costmap' if not cm_seq else '有costmap但窗口内无新簇'}）"
                      f" — 核对你此刻是否发过新 goal 抢占")
        if gaps:
            resumed = gaps[-1][1]
            print(f"  → 共 {len(gaps)} 次 trip；末次 trip 后恢复发令 +{resumed - t_base:.1f}s")
        print()

    print(f"== 判定汇总：goal 窗 {n_span} 个 | 门控触发(trip) {n_trip} 次"
          f"（障碍压线证据 {n_hitline}）| 原因未录证 {n_unexpl} 次")


def plans_before(plans, t):
    for pt, pts in reversed(plans):
        if pt <= t:
            return pts
    return None


def dist_to_path(x, y, pts):
    return min(((px - x) ** 2 + (py - y) ** 2) ** 0.5 for px, py in pts) if pts else None


if __name__ == "__main__":
    main()
