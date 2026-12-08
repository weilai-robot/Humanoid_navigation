#!/usr/bin/env python3
"""确定性提取层：读包 → 指标 → 分类。不做判断、不写页面。

从 docs/audit/2026-12-02_trial_triage/gen_triage.py 原样搬出（L73–L655），只改了
三件事：路径改为参数（root / map_pgm / map_yaml）、去掉 11 腿硬编码清单、
import 上一级目录的 bag_analyze。**classify() 保持原样**——历史页面分类口径不变。

只读：不写 bag 目录、不改 navigation/F1、不起仿真/真机。
"""
import base64
import html
import io
import math
import os
import sys
from pathlib import Path

from PIL import Image

TOOLS_DIR = Path(__file__).resolve().parent.parent   # tools/
sys.path.insert(0, str(TOOLS_DIR))
import bag_analyze as ba  # noqa: E402

# 本文件在 <repo>/tools/triage/，repo 根 = TOOLS_DIR.parent
NAV_ROOT = TOOLS_DIR.parent
DEFAULT_MAP_PGM = NAV_ROOT / "planning/humanoid_sim/maps/robot_lab_20261030.pgm"
DEFAULT_MAP_YAML = DEFAULT_MAP_PGM.with_suffix(".yaml")


def _default_root():
    """试次包根目录，按“离录制落点最近”的顺序取第一个存在的。

    真机 `record_nav_trial.sh` 写在 <F1>/reports/nav_test_record/；navigation
    作为 F1 子模块时 NAV_ROOT.parent 就是 F1。独立 clone navigation 时退回
    ~/bags/minipc_nav_test_record 或当前目录下的 reports/。环境变量优先。
    """
    env = os.environ.get("NAV_TRIAGE_ROOT")
    if env:
        return Path(env)
    for cand in (NAV_ROOT.parent / "reports/nav_test_record",
                 Path.home() / "bags/minipc_nav_test_record",
                 Path.cwd() / "reports/nav_test_record"):
        if cand.is_dir():
            return cand
    return NAV_ROOT.parent / "reports/nav_test_record"


DEFAULT_ROOT = _default_root()

CAT = {
    "arrive_orbit": ("绕圈到达", "cat-arrive"),
    "arrive_direct": ("直达到达", "cat-arrive"),
    "nav": ("导航自己在转", "cat-nav"),
    "legs": ("腿没跟上", "cat-legs"),
    "startup": ("启动 / 通信", "cat-start"),
    "invalid": ("收录无效", "cat-unknown"),
    "unknown": ("无法判断", "cat-unknown"),
}

BIN_S = 0.5
ARRIVE_TOL = 0.35
# 累计路程/绘制蓝线的平滑窗：1.2s。对 0.4s 原始路径做保转角的空间化简（DP ε=3cm）
# 是最接近“真实走过几何”的参照，1.2s 与它偏差最小（0.02–0.26m），0.4s 高估 0.5–1.2m、
# 2s 低估 0.1–0.6m。分类仍按 0.4s 含晃动口径，见 extract() 末尾的 m_cat。
PATH_WIN = 1.2


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))




def pick_cmd(msgs):
    cands = [n for n in ("/cmd_vel_limiter", "/cmd_vel") if n in msgs and msgs[n][1]]
    if not cands:
        return None, [], []
    name = max(cands, key=lambda n: (len(msgs[n][1]), n == "/cmd_vel_limiter"))
    stamped = "TwistStamped" in msgs[name][0]
    seq = [(t, *ba.dec_twist(b, stamped)) for t, b in msgs[name][1]]
    return name, stamped, seq


def detect_stalls(cv, vel, ratio=0.3, min_dur=1.5):
    """与 bag_analyze.stall_windows 同判据，但返回绝对时间窗，便于画图。"""
    m = ba.match_seqs(cv, vel)
    if len(m) < 20:
        return [], 0.0
    events = []
    for s in m:
        t, cvx, cvy, cwz, rvx, rvy, rwz = s
        cmax, rmax = max((abs(cvx), abs(rvx)), (abs(cvy), abs(rvy)),
                         (abs(cwz), abs(rwz)))
        if cmax < 0.1:
            continue
        events.append((t, rmax < ratio * cmax))
    wins, cur = [], None
    for t, stall in events:
        if stall:
            if cur and t - cur[1] <= 0.3:
                cur[1] = t
                continue
            if cur and cur[1] - cur[0] >= min_dur:
                wins.append((cur[0], cur[1]))
            cur = [t, t]
        elif cur and cur[1] - cur[0] >= min_dur:
            wins.append((cur[0], cur[1]))
            cur = None
        else:
            cur = None
    if cur and cur[1] - cur[0] >= min_dur:
        wins.append((cur[0], cur[1]))
    span = events[-1][0] - events[0][0] if events else 0.0
    stalled = sum(b - a for a, b in wins)
    return wins, (stalled / span if span > 0 else 0.0)


def polyline_len(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def centroid(pts):
    """位姿列表 (t,x,y,yaw) 的 xy 质心；下标 1/2，别拿时间戳当 x。"""
    return (sum(p[1] for p in pts) / len(pts), sum(p[2] for p in pts) / len(pts))


def seg_centroid(tl, t0, t1):
    """时间窗 [t0,t1] 内位姿的质心。质心比单帧端点稳：端点可能还在动或带抖动。"""
    w = [e for e in tl if t0 <= e[0] <= t1]
    if not w:
        w = [min(tl, key=lambda e: abs(e[0] - t0))]
    return centroid(w)


def plan_projection(tl, plan_pts):
    """每个实际点 → 初始规划折线：返回 [(t, 沿规划里程 s, 带符号横向距离 d)]。

    规划是折线，按“所有线段里最近点”投影；横向距离符号按线段方向叉积，
    只用于中位/最大偏离，页面上画绝对值。
    """
    segs = []
    acc = 0.0
    for a, b in zip(plan_pts, plan_pts[1:]):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        if L < 1e-6:
            continue
        segs.append((a, b, L, acc))
        acc += L
    if not segs:
        return []
    out = []
    for t, x, y, *_ in tl:   # tl 是 (t,x,y,yaw)
        best = None
        for a, b, L, s0 in segs:
            ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
            vx, vy = x - a[0], y - a[1]
            proj = max(0.0, min(L, vx * ux + vy * uy))
            px, py = a[0] + ux * proj, a[1] + uy * proj
            d = math.hypot(x - px, y - py)
            if best is None or d < best[0]:
                cross = ux * vy - uy * vx
                sgn = 1.0 if cross > 0 else (-1.0 if cross < 0 else 0.0)
                best = (d, s0 + proj, sgn * d)
        out.append((t, best[1], best[2]))
    return out


def turns(seq):
    """命令侧角位移：∫|wz|dt，dt 用相邻命令的真实时间差（截到 0.5s）。"""
    tot = 0.0
    for a, b in zip(seq, seq[1:]):
        dt = min(max(b[0] - a[0], 0.0), 0.5)
        tot += abs(b[-1]) * dt
    return tot / (2 * math.pi)


def yaw_turns(tl):
    """车身侧角位移：直接累计相邻位姿的 |Δyaw|。

    不能把 timeline_vel 的 wz 再乘时间差：wz 是用它自己那对样本的 dt 算的，
    遇到时间戳几乎重复的样本（dt≈5ms）或丢弃跳变后的空档，dt 与积分间隔对不上，
    会把圈数放大（实测 160608 3.34 vs 真值 1.98）。直接累计 Δyaw 没有这个问题。
    """
    tot = 0.0
    for a, b in zip(tl, tl[1:]):
        dt = b[0] - a[0]
        if dt <= 1e-3:
            continue
        dy = ba.wrap(b[3] - a[3])
        if abs(dy / dt) > 3.0:
            continue
        tot += abs(dy)
    return tot / (2 * math.pi)


def lidar_window(msgs, a0, end):
    """用激光里程计合成 map 系位姿：map = /odom2map ∘ /Odometry。

    轨迹和累计位姿路程用雷达位姿。
    对照用的 TF odom→base_footprint 也是雷达来的（odom_bridge 输出），但它在
    雷达位姿上加了 1.25m 垂直杆臂（body_to_footprint_z），杆臂随躯干姿态旋转：
    躯干摆动 10–20° 时杆臂端点横向甩出 0.2–0.4m，累计位姿路程被放大到约 1.8 倍
    （同一条 160608：TF 14.1m vs 雷达 7.7m）。这不是腿打滑，是杆臂投影。
    旋转读数两者一致（2.04 vs 1.98 圈），可互相印证。
    这些包里 /odom2map 几乎不动（平移 <2cm），合成后不会再引入额外漂移。
    缺话题或样本太少时返回 None，调用方退回 TF。
    """
    lid = []
    for t, b in msgs.get("/Odometry", (None, []))[1]:
        if a0 - 0.1 <= t <= end:
            _, x, y, _, yaw = ba.dec_odom(b)[:5]
            lid.append((t, x, y, yaw))
    mo = []
    for t, b in msgs.get("/odom2map", (None, []))[1]:
        if a0 - 0.1 <= t <= end:
            _, x, y, _, yaw = ba.dec_odom(b)[:5]
            mo.append((t, x, y, yaw))
    if len(lid) < 20 or len(mo) < 3:
        return None
    out, j = [], 0
    for t, bx, by, byaw in lid:
        while j + 1 < len(mo) and abs(mo[j + 1][0] - t) <= abs(mo[j][0] - t):
            j += 1
        if abs(mo[j][0] - t) > 0.5:
            continue
        _, mx, my, myaw = mo[j]
        c, s = math.cos(myaw), math.sin(myaw)
        out.append((t, mx + c * bx - s * by, my + s * bx + c * by,
                    ba.wrap(myaw + byaw)))
    return out if len(out) >= 20 else None


def bin_series(pairs, t0, dur, key_abs=True):
    """按 0.5s 分箱取均值；空箱为 None。pairs=[(t,val)]。"""
    n = max(1, int(math.ceil(dur / BIN_S)))
    acc = [[] for _ in range(n)]
    for t, v in pairs:
        if t < t0 or t > t0 + dur:
            continue
        i = min(n - 1, int((t - t0) / BIN_S))
        acc[i].append(v)
    out = []
    for a in acc:
        if not a:
            out.append(None)
            continue
        m = sum(a) / len(a)
        out.append(round(abs(m) if key_abs else m, 3))
    return out


def downsample(pts, cap=220):
    if len(pts) <= cap:
        return pts
    stride = max(1, len(pts) // cap)
    out = pts[::stride]
    if out[-1] != pts[-1]:
        out.append(pts[-1])
    return out


def load_map(map_pgm=DEFAULT_MAP_PGM, map_yaml=DEFAULT_MAP_YAML):
    """静态地图 → RGBA PNG data URI。

    map_server 约定：图片第 0 行 = 地图最大 y。这里原样保留，
    前端按 world 坐标画图，由 SITE_VIEW 决定是否整体 y 翻转。
    自由格透明、未知格浅灰、障碍格深灰。
    """
    res = ox = oy = None
    for line in map_yaml.read_text().splitlines():
        if line.startswith("resolution:"):
            res = float(line.split(":", 1)[1])
        elif line.startswith("origin:"):
            vals = line.split(":", 1)[1].strip().strip("[]").split(",")
            ox, oy = float(vals[0]), float(vals[1])
    if res is None or ox is None:
        raise SystemExit(f"[triage] 读不到 {map_yaml} 的 resolution/origin")

    im = Image.open(map_pgm).convert("L")
    w, h = im.size
    rgba = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    src, dst = im.load(), rgba.load()
    for yy in range(h):
        for xx in range(w):
            v = src[xx, yy]
            if v < 100:          # occupied
                dst[xx, yy] = (92, 91, 84, 200)
            elif v < 230:        # unknown
                dst[xx, yy] = (130, 128, 118, 50)

    buf = io.BytesIO()
    rgba.save(buf, format="PNG", optimize=True)
    uri = "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode("ascii")
    return {
        "uri": uri, "x0": ox, "y0": oy,
        "x1": ox + w * res, "y1": oy + h * res,
        "w": w, "h": h, "res": res,
        "src": map_pgm.name,
    }


def map_check(trials, mp, map_pgm=DEFAULT_MAP_PGM):
    """按 map_server 约定统计轨迹落点所在格，作为底图对位抽查。"""
    im = Image.open(map_pgm).convert("L")
    w, h = im.size
    px = im.load()
    res, ox, oy = mp["res"], mp["x0"], mp["y0"]
    n = occ = unk = out = 0
    for t in trials:
        for x, y in t["path"]:
            c = math.floor((x - ox) / res)
            r = h - 1 - math.floor((y - oy) / res)
            n += 1
            if not (0 <= c < w and 0 <= r < h):
                out += 1
                continue
            v = px[c, r]
            if v < 100:
                occ += 1
            elif v < 230:
                unk += 1
    free = n - occ - unk - out
    return (f"全部 {n} 个轨迹采样点中，自由格 {free}、障碍格 {occ}、"
            f"未知格 {unk}、图外 {out}")


def classify(m):
    if not m.get("has_cmd") or m.get("cmdvel_n", 0) == 0:
        return "invalid"
    if m["goal_err_xy"] is not None and m["goal_err_xy"] <= ARRIVE_TOL:
        return "arrive_orbit" if (m["path_ratio"] or 0) >= 2.0 else "arrive_direct"
    if m["path_m"] < 1.0 and (m["stall_frac"] or 0) >= 0.85:
        return "legs"
    if (m["stall_frac"] or 0) >= 0.60 and (m["goal_err_xy"] or 0) > 1.0:
        return "startup"
    if m["path_m"] >= 8.0:
        return "nav"
    if (m["goal_err_xy"] or 0) > 2.0 and (m["cmd_turns"] or 0) >= 0.5:
        return "nav"
    return "unknown"


def reason(t, m, cat):
    g = m["goal_err_xy"]
    pr = m["path_ratio"]
    pm = m["path_m"]
    net = m.get("net_m")
    if cat == "invalid":
        return (f"包内 /cmd_vel 帧数 0（录制端没订上，非导航无令）：累计位姿路程"
                f"{pm:.2f}m、首末净位移 {fmt(net, 2)}m、末距目标 {g:.2f}m；"
                f"按 P3 门禁不参与位姿阈值分类，轨迹仅供参考。")
    if cat == "arrive_direct":
        ratio = f"（1.2s 口径路径比 {pr:.1f}× < 2.0）" if pr is not None else ""
        return (f"末距目标 {g:.2f}m；累计位姿路程 {pm:.1f}m、首末净位移 "
                f"{fmt(net, 1)}m{ratio}。"
                f"直线到达目标，属正常到达；除非指标异常，无需归因。")
    if cat == "arrive_orbit":
        prr = m.get("path_ratio_raw") or pr
        return (f"末距目标 {g:.2f}m；累计位姿路程 {pm:.1f}m、首末净位移 {net:.1f}m / "
                f"初始规划 {m['plan_m']:.1f}m（1.2s 口径 {pr:.1f}×；含晃动口径 {prr:.1f}×，"
                f"到达细分按此判）。命令和车身都在转、腿跟得上——"
                f"导航螺旋绕进，最后擦进目标，不是直线走到的。")
    if cat == "nav":
        if m["path_m"] >= 8.0:
            return (f"末距目标 {g:.2f}m；累计位姿路程 {pm:.1f}m（净位移 {net:.1f}m）/ "
                    f"初始规划 {m['plan_m']:.1f}m（{pr:.1f}×），命令转 {m['cmd_turns']:.1f} 圈、"
                    f"实际也转 {m['body_turns']:.1f} 圈，腿跟得上。导航自己在绕，不是腿不走。")
        return (f"末距目标 {g:.2f}m；几乎没向目标推进（累计位姿路程 {pm:.1f}m、"
                f"净位移 {net:.1f}m），但命令转 {m['cmd_turns']:.1f} 圈、"
                f"实际转 {m['body_turns']:.1f} 圈，腿跟得上。属于远场原地转向，导航侧。")
    if cat == "legs":
        return (f"累计位姿路程只有 {pm:.2f}m（净位移 {net:.2f}m）、"
                f"命令转 {m['cmd_turns']:.1f} 圈，长停占比 {100 * (m['stall_frac'] or 0):.0f}%，"
                f"前进命令无响应 {100 * (m['exec_vx_noresp'] or 0):.0f}%。"
                f"命令在流、车几乎不动——腿没跟上。")
    if cat == "startup":
        return (f"前段命令持续、车身钉住（长停 {100 * (m['stall_frac'] or 0):.0f}%），"
                f"人工补发 walk_mode 后才产生位移；末距目标 {g:.2f}m。启动链路 + 腿未跟随。")
    return (f"命令与响应都有，但形状对不上任何一类（累计位姿路程 {pm:.1f}m、"
            f"净位移 {net:.1f}m、末距目标 {g:.2f}m）；按位姿无法归因。"
            + (f" 包内还命中摔倒签名（{t['fall_note']}）。" if t.get("fall_note") else ""))


def extract(base, name, label, date, goal, manual, rc):
    bag = base / name / "bag"
    msgs = ba.read_bag(str(bag))
    tl, frame = ba.build_timeline(msgs)
    if not tl:
        raise RuntimeError(f"{name}: 无位姿时间线")
    bag_t0 = tl[0][0]

    cmd_name, cmd_stamped, cmd_all = pick_cmd(msgs)
    walk = msgs.get("/walk_mode", (None, []))[1]
    anchor = walk[0][0] if walk else (cmd_all[0][0] if cmd_all else bag_t0)
    last_cmd = cmd_all[-1][0] if cmd_all else tl[-1][0]
    end = min(anchor + 120.0, last_cmd, tl[-1][0])
    if end - anchor < 1.0:
        end = tl[-1][0]

    w_tl_tf = [e for e in tl if anchor - 0.05 <= e[0] <= end]
    if len(w_tl_tf) < 5:
        raise RuntimeError(f"{name}: 窗口内时间线太短")
    path_leg_m = ba.path_len(ba.smooth_xy(w_tl_tf, 0.4))

    w_tl = lidar_window(msgs, anchor, end)
    if w_tl:
        frame = "map（激光雷达里程计）"
    else:
        w_tl = w_tl_tf
        frame = "map（TF odom→base，雷达+杆臂）"
    s_tl = ba.smooth_xy(w_tl, 0.4)
    # 累计路程/蓝线用 1.2s 平滑：压掉厘米级抖动，又保留急转弯角（见 PATH_WIN 注释）。
    # s_tl（0.4s）仍供速度、净位移质心、朝相等其他指标使用。
    s_disp = ba.smooth_xy(w_tl, PATH_WIN)
    path_m = ba.path_len(s_disp)
    path_raw_m = ba.path_len(s_tl)
    dur = w_tl[-1][0] - w_tl[0][0]

    # 初始规划（窗口内第一条；没有就退全包第一条）
    plan_pts = []
    plans = [(t, b) for t, b in msgs.get("/plan", (None, []))[1]
             if anchor <= t <= end] or msgs.get("/plan", (None, []))[1]
    if plans:
        plan_pts = ba.dec_path(plans[0][1])
    plan_m = polyline_len(plan_pts) if len(plan_pts) > 1 else None

    cv = [(t, *ba.dec_twist(b, cmd_stamped)) for t, b in msgs[cmd_name][1]
          if anchor <= t <= end] if cmd_name else []
    cmd_turns = turns(cv) if len(cv) > 1 else 0.0
    wz = [abs(w) for _, _, _, w in cv]
    wz_sat = sum(w > 0.35 for w in wz) / len(wz) if wz else 0.0
    v_max_cmd = max((math.hypot(vx, vy) for _, vx, vy, _ in cv), default=0.0)

    vel = [e for e in ba.timeline_vel(w_tl, s_tl) if anchor <= e[0] <= end]
    body_turns = yaw_turns(w_tl) if len(w_tl) > 1 else 0.0

    r = {}
    ba.cmd_exec_analysis(cv, vel, r)
    stalls, stall_frac = detect_stalls(cv, vel)

    _, ex, ey, eyaw = w_tl[-1]
    gx, gy, gyaw_deg = goal
    gerr_xy = math.hypot(gx - ex, gy - ey)
    gerr_yaw = abs(wrap(math.radians(gyaw_deg) - eyaw))

    # ── 真实位移三件（不看累计位姿路程，看位置本身）──
    # 质心取首/末 3s：端点可能还在动、或带单帧抖动；质心把窗口内抖动平均掉。
    t0, t1 = s_tl[0][0], s_tl[-1][0]
    c_start = seg_centroid(s_tl, t0, t0 + 3.0)
    c_end = seg_centroid(s_tl, t1 - 3.0, t1)
    net_m = math.hypot(c_end[0] - c_start[0], c_end[1] - c_start[1])
    span_m = max(math.hypot(e[1] - c_start[0], e[2] - c_start[1]) for e in s_tl)
    xs = [e[1] for e in s_tl]
    ys = [e[2] for e in s_tl]
    bbox_m = max(max(xs) - min(xs), max(ys) - min(ys))
    d_start_goal = math.hypot(gx - c_start[0], gy - c_start[1])
    d_end_goal = math.hypot(gx - c_end[0], gy - c_end[1])
    progress_m = d_start_goal - d_end_goal   # 正=朝目标净推进

    # ── 实际执行 vs 初始规划 ──
    # 逐点投影到初始规划折线：横向偏离看“走偏多少”，沿线里程看“走到哪了”。
    proj = plan_projection(s_tl, plan_pts) if len(plan_pts) > 1 else []
    plan_dev_med = plan_dev_max = plan_prog_end = None
    plan_prog_frac = None
    if proj:
        dev_abs = [abs(d) for _, _, d in proj]
        plan_dev_med = float(sorted(dev_abs)[len(dev_abs) // 2])
        plan_dev_max = max(dev_abs)
        tail = [s for t, s, _ in proj if t >= t1 - 3.0]
        plan_prog_end = float(sorted(tail)[len(tail) // 2]) if tail else proj[-1][1]
        if plan_m and plan_m > 0.1:
            plan_prog_frac = plan_prog_end / plan_m

    # 最近点：只标“进到目标附近又开走”的试次。成功到达的最近点就是终点，标了多余。
    near_d, near_t, near_x, near_y = min(
        ((math.hypot(gx - e[1], gy - e[2]), e[0], e[1], e[2]) for e in s_tl),
        key=lambda e: e[0])
    nearest = None
    if near_d < 1.0 and gerr_xy - near_d > 0.8:
        nearest = [round(near_x, 3), round(near_y, 3), round(near_d, 2),
                   round(near_t - anchor, 1)]

    m = {
        "has_cmd": bool(cv),
        "cmd_topic": cmd_name,
        "cmd_n": len(cv),
        "cmdvel_n": len(msgs.get("/cmd_vel", (None, []))[1]),
        "dur_s": round(dur, 1),
        "path_m": round(path_m, 2),
        "path_raw_m": round(path_raw_m, 2),
        "path_leg_m": round(path_leg_m, 2),
        "net_m": round(net_m, 2),
        "span_m": round(span_m, 2),
        "bbox_m": round(bbox_m, 2),
        "progress_m": round(progress_m, 2),
        "d_start_goal": round(d_start_goal, 2),
        "d_end_goal": round(d_end_goal, 2),
        "plan_m": round(plan_m, 2) if plan_m else None,
        "path_ratio": round(path_m / plan_m, 2) if plan_m and plan_m > 0.1 else None,
        "path_ratio_raw": round(path_raw_m / plan_m, 2) if plan_m and plan_m > 0.1 else None,
        "plan_dev_med": round(plan_dev_med, 2) if plan_dev_med is not None else None,
        "plan_dev_max": round(plan_dev_max, 2) if plan_dev_max is not None else None,
        "plan_prog_end": round(plan_prog_end, 2) if plan_prog_end is not None else None,
        "plan_prog_frac": round(plan_prog_frac, 3) if plan_prog_frac is not None else None,
        "goal_err_xy": round(gerr_xy, 2),
        "goal_err_yaw_deg": round(math.degrees(gerr_yaw), 1),
        "v_avg": round(path_m / dur, 3) if dur > 0 else 0,
        "v_max_cmd": round(v_max_cmd, 3),
        "wz_sat_frac": round(wz_sat, 3),
        "cmd_turns": round(cmd_turns, 2),
        "body_turns": round(body_turns, 2),
        "stall_frac": round(stall_frac, 3),
        "stall_n": len(stalls),
        "stall_total_s": round(sum(b - a for a, b in stalls), 1),
        "exec_vx_slope": r.get("exec_vx_slope"),
        "exec_vx_noresp": r.get("exec_vx_noresp"),
        "exec_wz_slope": r.get("exec_wz_slope"),
        "exec_wz_noresp": r.get("exec_wz_noresp"),
        "rc": rc,
    }
    # 分类阈值继续按 0.4s 含晃动口径（与既有归类一致）。换 1.2s 报数窗后，
    # 到达腿的 path/plan 会落到 2.0× 以下（160608 1.65×、171816 1.80×），但车身实际
    # 转了约 2 圈，是螺旋绕进；若用 1.2s 判会误降成“直接到达”。报告数用 1.2s，分类用 0.4s。
    m_cat = dict(m)
    m_cat["path_m"] = m["path_raw_m"]
    m_cat["path_ratio"] = m["path_ratio_raw"]
    cat = classify(m_cat)

    # 序列（相对 anchor）
    n_bin = max(1, int(math.ceil(dur / BIN_S)))
    t_axis = [round(i * BIN_S, 2) for i in range(n_bin)]
    cmd_wz = bin_series([(t, w) for t, _, _, w in cv], anchor, dur)
    cmd_vx = bin_series([(t, vx) for t, vx, _, _ in cv], anchor, dur)
    act_wz = bin_series([(t, w) for t, _, _, w in vel], anchor, dur)
    act_v = bin_series([(t, math.hypot(vx, vy)) for t, vx, vy, _ in vel], anchor, dur)

    path_xy = downsample([[round(e[1], 3), round(e[2], 3)] for e in s_disp])
    plan_xy = downsample([[round(x, 3), round(y, 3)] for x, y in plan_pts], 120)

    stall_rel = [[round(a - anchor, 1), round(b - anchor, 1)] for a, b in stalls]
    # 起点箭头用机器人朝向（TF odom→base_footprint），不是雷达 body 朝向：
    # /Odometry 的 yaw 带着 mount 的 90° 偏移（实测 yaw_odom = yaw_lidar + 90°）。
    ref = min(w_tl_tf, key=lambda e: abs(e[0] - w_tl[0][0]))
    start = [round(w_tl[0][1], 3), round(w_tl[0][2], 3), round(ref[3], 3)]
    # 终点箭头：位置取画出来的轨迹末端（雷达里程计），朝向取同一时刻的
    # TF odom→base_footprint yaw。不要直接用 /Odometry 的 yaw：它带 mount 的 90° 偏移。
    ref_end = min(w_tl_tf, key=lambda e: abs(e[0] - w_tl[-1][0]))
    final = [round(s_tl[-1][1], 3), round(s_tl[-1][2], 3), round(ref_end[3], 3)]

    return {
        "id": label,
        "name": name,
        "date": date,
        "goal": [gx, gy, gyaw_deg],
        "manual": manual,
        "frame": frame,
        "anchor_rel": round(anchor - bag_t0, 1),
        "category": cat,
        "cat_label": CAT.get(cat, ("无法判断", "cat-unknown"))[0],
        "cat_class": CAT.get(cat, ("无法判断", "cat-unknown"))[1],
        "reason": reason({"fall_note": ""}, m, cat),
        "metrics": m,
        "t": t_axis,
        "cmd_wz": cmd_wz,
        "act_wz": act_wz,
        "cmd_vx": cmd_vx,
        "act_v": act_v,
        "path": path_xy,
        "plan": plan_xy,
        "nearest": nearest,
        "stalls": stall_rel,
        "start": start,
        "final": final,
    }


def fmt(v, nd=2, suffix=""):
    if v is None:
        return "—"
    if isinstance(v, float):
        return f"{v:.{nd}f}{suffix}"
    return f"{v}{suffix}"


def summary_table(trials):
    rows = []
    for t in trials:
        m = t["metrics"]
        rows.append(
            "<tr>"
            f'<td class="mono">{html.escape(t["id"])}</td>'
            f'<td>{html.escape(t["date"])}</td>'
            f'<td><span class="chip {t["cat_class"]}">{t["cat_label"]}</span></td>'
            f'<td class="num">{m["rc"]}</td>'
            f'<td class="num">{fmt(m["goal_err_xy"], 2)}</td>'
            f'<td class="num">{fmt(m["net_m"], 2)}</td>'
            f'<td class="num">{fmt(m["path_m"], 1)} / {fmt(m["plan_m"], 1)}</td>'
            f'<td class="num">{fmt(m["cmd_turns"], 1)}</td>'
            f'<td class="num">{fmt(m["body_turns"], 1)}</td>'
            f'<td class="num">{fmt(100 * (m["wz_sat_frac"] or 0), 0, "%")}</td>'
            f'<td class="num">{fmt(100 * (m["stall_frac"] or 0), 0, "%")}</td>'
            f'<td class="why">{html.escape(t["reason"].split("。")[0])}。</td>'
            "</tr>")
    return "\n".join(rows)



__all__ = [
    "CAT", "BIN_S", "ARRIVE_TOL", "PATH_WIN",
    "DEFAULT_ROOT", "DEFAULT_MAP_PGM", "DEFAULT_MAP_YAML",
    "pick_cmd", "detect_stalls", "polyline_len", "centroid", "seg_centroid",
    "plan_projection", "turns", "yaw_turns", "lidar_window", "bin_series",
    "downsample", "load_map", "map_check", "classify", "reason", "extract",
    "fmt", "summary_table",
]
