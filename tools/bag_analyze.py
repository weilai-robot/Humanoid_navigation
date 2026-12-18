#!/usr/bin/env python3
# ============================================================
# bag_analyze.py — rosbag2 离线导航指标提取（v1，零 ROS 依赖）
#
# 直接读 .db3（sqlite3）+ 手解 CDR，不需要 ros2 环境——
# WSL（desk 开发）/ 81（sim bag）/ minipc（real bag）三处均可跑。
#
# v0 指标（用户最小集，2026-11-05 定）：
#   时长 / 路径长度 / 平均+最大速度 / 终点差距(xy+yaw) / 成功状态
#   路径长度比（有 /plan 时）/ cmd_vel 统计（含 wz 饱和占比，尾段旋转归因用）
#   /stand_mode /walk_mode 事件时间线（P0 验收用）
#
# v1 指标（2026-11-06，11-03 Run2 停步窗口问题的直接判别器）：
#   exec_vx/vy/wz — 命令-响应对照：最小二乘增益 slope + 反号/无响应占比
#     （gain≈1 健康；≈0 = 小脑执行塌缩；负 = 符号链问题——invert 验证旁证）
#   stall_* — 停走/脱节窗口：主导轴 |响应| < 0.3×|命令| 持续 ≥1.5s 的窗口
#     （回答「nav2 发近零命令 vs 小脑收非零不执行」二选一）
#
# v2 指纹（2026-11-30，T2：按指纹自动认故障，sim/real 同口径）：
#   silent_* — 零令窗：活跃段（首/末有效命令间）内断供 ≥1s 的窗口
#     （no-start 签名=全程无有效命令 active_span_s=0；P6 家族①起火点=停后零令窗）
#   path_odom_m/path_ref_m/worm_* — 双源蠕漂：odom 路径 vs 参照路径背离
#     （no-start 实测 GT 0.13m vs odom 2.2m；P6 慢性蠕倒同族；real 无 GT 退化
#     为 map(amcl) vs odom 对照）
#   z_drop/tilt/fall_flag/post_stop_surge — 摔倒签名：z 落差+倾角偏差
#     （GT 优先，无 GT 用 /Odometry；家族① lunge=停后无令前冲 1.79m/s；
#     老 record 配置缺 /tf//Odometry 时主时间线退化为 GT）
#   tf_*_age_ms — TF 时戳滞后（bag 收到时刻−header 时戳；时钟域不一致标 suspect）
#   execution_quality — EQ-1..EQ-10（2026-12-18，规范 v0.5）：
#     cmd_vel(原始意图) vs cmd_vel_limiter(实际下发) 双录统一选择 +
#     转弯半径/曲率跟踪/直线偏移/速度跟踪/停稳残余/振荡/方向一致性；
#     GT/IMU/事件帧输入，窗口明细 --exec-windows 输出
#   金标准回归（2026-11-30，34 包全分得开，零调参）：
#     21 到达 worm_ratio 0.93–1.07 silent_n=0；3 no-start worm 17–19 + 全程零令；
#     4 摔倒 z_drop 0.54 tilt 99–107°（fall_v3/4/5 + crash1，急/慢熔断都中）；
#     5 站立/未摔干净不误报；真机打圈包 path 15.7m wz_sat 46% 指纹可见
#
# 用法:
#   python3 bag_analyze.py BAG [BAG ...] [--goal X Y YAW]
#       [--xy-tol 0.5] [--yaw-tol 0.5] [--wz-sat 0.35]
#       [--exec-ratio 0.3] [--stall-min-dur 1.5]
#       [--silent-min-dur 1.0] [--z-drop 0.15] [--tilt-deg 25]
#       [--surge-min-v 0.5] [--surge-window 1.5]
#       [--csv out.csv] [--json out.json] [--exec-windows out.csv]
#       [--dump-timeline out_dir]
#   BAG = .db3 文件，或 rosbag2 目录（含 .db3，支持多分片）
#   --dump-timeline 接目录名，每个 bag 写 <bag名>_timeline.csv 进去
# ============================================================
import argparse
import csv
import glob
import json
import math
import os
import sqlite3
import struct
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)
try:
    import exec_quality  # EQ-1..EQ-10 执行质量（numpy 依赖，纯离线）
except Exception:  # 缺 numpy 等：只影响 execution_quality 块，其余指标照旧
    exec_quality = None


class CDR:
    """最小 CDR（XCDR1 LE）读取器。对齐基准 = 封装头(4B)之后。"""

    __slots__ = ("d", "pos")

    def __init__(self, data):
        if data[:2] not in (b"\x00\x01", b"\x00\x03"):
            raise ValueError("非 CDR 封装头: %r" % (data[:4],))
        self.d = data
        self.pos = 4

    def _align(self, n):
        r = (self.pos - 4) % n
        if r:
            self.pos += n - r

    def u32(self):
        self._align(4)
        v = struct.unpack_from("<I", self.d, self.pos)[0]
        self.pos += 4
        return v

    def i8(self):
        v = struct.unpack_from("<b", self.d, self.pos)[0]
        self.pos += 1
        return v

    def f64(self):
        self._align(8)
        v = struct.unpack_from("<d", self.d, self.pos)[0]
        self.pos += 8
        return v

    def s(self):
        n = self.u32()
        b = self.d[self.pos:self.pos + n]
        self.pos += n
        return b.split(b"\x00")[0].decode("utf-8", "replace")

    def skip_doubles(self, n):
        self._align(8)
        self.pos += 8 * n

    def skip_bytes(self, n):
        self.pos += n


def yaw_from_q(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---------------- 消息解码（按需） ----------------

def dec_tf(data):
    c = CDR(data)
    out = []
    for _ in range(c.u32()):
        sec, nsec = c.u32(), c.u32()  # header.stamp（时间线用 bag 时钟；v2 TF 滞后用时戳）
        parent = c.s()
        child = c.s()
        tx, ty, tz = c.f64(), c.f64(), c.f64()
        qx, qy, qz, qw = c.f64(), c.f64(), c.f64(), c.f64()
        out.append((parent, child, tx, ty, yaw_from_q(qx, qy, qz, qw),
                    sec + nsec * 1e-9))
    return out


def dec_odom(data):
    c = CDR(data)
    c.u32(); c.u32()  # stamp
    frame = c.s()
    c.s()  # child_frame_id
    px, py, pz = c.f64(), c.f64(), c.f64()
    qx, qy, qz, qw = c.f64(), c.f64(), c.f64(), c.f64()
    c.skip_doubles(36)  # pose covariance
    lvx, lvy = c.f64(), c.f64()
    c.f64()
    avz = c.f64()
    c.f64(); c.f64()
    roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx))))
    return (frame, px, py, pz, yaw_from_q(qx, qy, qz, qw), roll, pitch, lvx, lvy, avz)


def dec_twist(data, stamped):
    c = CDR(data)
    if stamped:
        c.u32(); c.u32()  # stamp
        c.s()             # frame_id
    vx, vy, vz = c.f64(), c.f64(), c.f64()
    wx, wy, wz = c.f64(), c.f64(), c.f64()
    return (vx, vy, wz)


def dec_path(data):
    c = CDR(data)
    c.u32(); c.u32()  # stamp
    c.s()             # frame_id
    pts = []
    for _ in range(c.u32()):
        c.u32(); c.u32()  # pose stamp
        c.s()             # pose frame_id
        pts.append((c.f64(), c.f64()))
        c.f64()  # z
        c.skip_doubles(4)  # orientation
    return pts


def dec_status(data):
    c = CDR(data)
    last = None
    for _ in range(c.u32()):
        c.skip_bytes(16)      # goal_id uuid（align 1）
        c.u32(); c.u32()      # stamp
        last = c.i8()
    return last


STATUS_NAME = {0: "UNKNOWN", 1: "ACCEPTED", 2: "EXECUTING", 3: "CANCEL_REQ",
               4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}


def dec_std(data, typ):
    """std_msgs 简单类型（mode 事件载荷），失败返回 None。"""
    try:
        c = CDR(data)
        if "Bool" in typ:
            return bool(c.d[c.pos])
        if "Int32" in typ or "UInt32" in typ:
            return c.u32()
        if "Float64" in typ:
            return c.f64()
        if "Float32" in typ:
            c._align(4)
            return struct.unpack_from("<f", c.d, c.pos)[0]
        if "String" in typ:
            return c.s()
        return None  # Empty 等：只有事件时刻有意义
    except Exception:
        return None


def dec_gt(data):
    """std_msgs/Float64MultiArray（sim GT：[simt,x,y,z,roll,pitch,yaw,...]）
    → (x, y, z, yaw, roll, pitch) 或 None。布局同 r2s_chain.parse_gt_text。"""
    try:
        c = CDR(data)
        for _ in range(c.u32()):  # layout.dim
            c.s()
            c.u32(); c.u32()
        c.u32()  # layout.data_offset
        n = c.u32()
        if n < 7:
            return None
        c._align(8)
        v = struct.unpack_from("<%dd" % n, c.d, c.pos)
        return (v[1], v[2], v[3], v[6], v[4], v[5])
    except Exception:
        return None


def dec_imu(data):
    """sensor_msgs/Imu → (wx, wy, wz, roll_deg, pitch_deg) 或 None。
    header(8B+str) / orientation 4×f64 / cov 9×f64 / ang_vel 3×f64；
    协方差块只用 skip，不参与指标。"""
    try:
        c = CDR(data)
        c.u32(); c.u32()   # header stamp（sec, nanosec）
        c.s()              # frame_id
        qx, qy, qz, qw = c.f64(), c.f64(), c.f64(), c.f64()
        c.skip_doubles(9)  # orientation_covariance
        wx, wy, wz = c.f64(), c.f64(), c.f64()
        roll = math.atan2(2.0 * (qw * qx + qy * qz),
                          1.0 - 2.0 * (qx * qx + qy * qy))
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx))))
        return (wx, wy, wz, math.degrees(roll), math.degrees(pitch))
    except Exception:
        return None


# ---------------- bag 读取 ----------------

WANTED = ("/tf", "/tf_static", "/cmd_vel", "/cmd_vel_limiter", "/plan",
          "/navigate_to_pose/_action/status", "/stand_mode", "/walk_mode",
          "/imu/data", "/livox/imu")


def is_wanted(name, typ):
    if name in WANTED:
        return True
    if "ground_truth" in name:
        return True  # sim GT（Float64MultiArray）或任何 GT 话题
    if typ.endswith("msg/Odometry") or typ.endswith("/Odometry"):
        return True
    if name.endswith("/_action/status"):
        return True
    return False


def read_bag(path):
    dbs = sorted(glob.glob(os.path.join(path, "*.db3"))) if os.path.isdir(path) else [path]
    if not dbs:
        sys.exit(f"[bag_analyze] {path} 里没有 .db3")
    topics, msgs = {}, {}
    for db in dbs:
        con = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
        tid_map = {}
        for tid, name, typ in con.execute("select id,name,type from topics"):
            tid_map[tid] = name
            if is_wanted(name, typ) and name not in msgs:
                msgs[name] = (typ, [])
        q = ",".join(str(t) for t in tid_map if tid_map[t] in msgs) or "NULL"
        for tid, ts, blob in con.execute(
                f"select topic_id,timestamp,data from messages where topic_id in ({q}) order by timestamp"):
            msgs[tid_map[tid]][1].append((ts * 1e-9, blob))  # 统一用录制时钟（秒）
        con.close()
    for name in msgs:
        msgs[name][1].sort(key=lambda x: x[0])
    return msgs


# ---------------- 位姿时间线 ----------------

def build_timeline(msgs):
    """优先 /tf 组合 map→base；无 map→odom 则退 /odom 或 odom→base（odom 系）。"""
    tfs = [(t, dec_tf(b)) for t, b in msgs.get("/tf", ([], []))[1]]
    mo = [(t, x, y, yaw) for t, trs in tfs
          for p, c, x, y, yaw, _st in trs if p == "map" and c == "odom"]
    ob = [(t, x, y, yaw) for t, trs in tfs
          for p, c, x, y, yaw, _st in trs
          if p == "odom" and c in ("base_footprint", "base_link")]

    if mo and ob:
        out, j = [], 0
        for t, bx, by, byaw in ob:
            while j + 1 < len(mo) and abs(mo[j + 1][0] - t) <= abs(mo[j][0] - t):
                j += 1
            if abs(mo[j][0] - t) > 0.5:
                continue
            _, mx, my, myaw = mo[j]
            cy, sy = math.cos(myaw), math.sin(myaw)
            out.append((t, mx + cy * bx - sy * by, my + sy * bx + cy * by,
                        wrap(myaw + byaw)))
        if out:
            return out, "map"

    for name in ("/odom", "/Odometry"):
        if name in msgs and msgs[name][1]:
            return [(t, p[1], p[2], p[4]) for t, p in
                    ((t, dec_odom(b)) for t, b in msgs[name][1])], "odom"
    if ob:
        return [(t, x, y, yaw) for t, x, y, yaw in ob], "odom(tf)"
    # fastlio 裸包：camera_init→body 也是一条可用轨迹（建图/录包验证用）
    fb = [(t, x, y, yaw) for t, trs in tfs
          for p, c, x, y, yaw, _st in trs if p == "camera_init" and c == "body"]
    if fb:
        return fb, "camera_init(fastlio)"
    return [], None


def build_odom_timeline(msgs):
    """纯 odom 源时间线（v2 蠕漂对照）：odom→base tf 优先，退 /odom /Odometry，
    再退 camera_init→body（fastlio 裸包）。"""
    tfs = [(t, dec_tf(b)) for t, b in msgs.get("/tf", ([], []))[1]]
    ob = [(t, x, y, yaw) for t, trs in tfs
          for p, c, x, y, yaw, _st in trs
          if p == "odom" and c in ("base_footprint", "base_link")]
    if ob:
        return ob, "odom(tf)"
    for name in ("/odom", "/Odometry"):
        if name in msgs and msgs[name][1]:
            return [(t, p[1], p[2], p[4]) for t, p in
                    ((t, dec_odom(b)) for t, b in msgs[name][1])], "odom"
    fb = [(t, x, y, yaw) for t, trs in tfs
          for p, c, x, y, yaw, _st in trs if p == "camera_init" and c == "body"]
    if fb:
        return fb, "camera_init(fastlio)"
    return [], None


def build_gt_timeline(msgs):
    """GT 时间线（v2 蠕漂/摔倒真值）：任意 *ground_truth* 话题。
    sim /mujoco/ground_truth=Float64MultiArray [simt,x,y,z,roll,pitch,yaw,...]，
    也兼容 Odometry 型 GT。~1kHz 高频，均匀抽稀到 ~3000 点。
    条目 (t, x, y, yaw, z, roll, pitch)。"""
    for name, (typ, arr) in msgs.items():
        if "ground_truth" not in name or not arr:
            continue
        sub = arr[::max(1, len(arr) // 3000)]
        if "Float64MultiArray" in typ:
            tl = []
            for t, b in sub:
                g = dec_gt(b)
                if g:
                    tl.append((t, g[0], g[1], g[3], g[2], g[4], g[5]))
            if tl:
                return tl, name
            continue
        if typ.endswith("msg/Odometry") or typ.endswith("/Odometry"):
            return [(t, p[1], p[2], p[4], p[3], p[5], p[6]) for t, p in
                    ((t, dec_odom(b)) for t, b in sub)], name
    return [], None


def build_imu_timeline(msgs):
    """IMU 时间线：/imu/data 优先，退 /livox/imu。
    条目 (t, wx, wy, wz, roll_deg, pitch_deg)。真机 tilt 门控靠它（无 GT）。"""
    for name in ("/imu/data", "/livox/imu"):
        if name in msgs and msgs[name][1]:
            out = []
            for t, b in msgs[name][1]:
                v = dec_imu(b)
                if v:
                    out.append((t,) + v)
            if out:
                return out, name
    return [], None


def path_len(tl):
    tot = 0.0
    for a, b in zip(tl, tl[1:]):
        dt = min(max(b[0] - a[0], 1e-3), 0.5)
        d = math.hypot(b[1] - a[1], b[2] - a[2])
        if d / dt < 5.0:  # 跳变（重定位/漂移）不计入路径
            tot += d
    return tot


def smooth_xy(tl, win_s):
    """x/y 中心滑动平均（时间窗 win_s 秒）。

    足式里程计在步频附近有侧摆噪声（10Hz 采样下路径虚高 ~1.5×，
    sim GT 对照实测：15.02m→9.41m @0.4s，GT=9.56m），积分路径前先滤。
    yaw 不滤（终点朝向要原始值）。win_s<=0 原样返回。
    """
    if win_s <= 0 or len(tl) < 3:
        return tl
    ts = [e[0] for e in tl]
    half = win_s / 2.0
    out = []
    for i, e in enumerate(tl):
        t, yaw = e[0], e[3]
        j = i
        while j > 0 and t - ts[j] < half:
            j -= 1
        k = i
        while k + 1 < len(ts) and ts[k] - t < half:
            k += 1
        seg = tl[j:k + 1]
        n = len(seg)
        out.append((t, sum(s[1] for s in seg) / n,
                    sum(s[2] for s in seg) / n, yaw))
    return out


# ---------------- v1：命令-响应对照 / 停走窗口 ----------------

def timeline_vel(tl, s_tl):
    """时间线速度（base 系）：xy 用平滑轨迹压步频噪声，yaw 用原始值。
    返回 [(t_mid, vbx, vby, wz)]；跳变点（>5m/s 或 |wz|>3rad/s）丢弃。"""
    out = []
    for i in range(1, len(s_tl)):
        ta, _, _, ya = tl[i - 1]
        tb, _, _, yb = tl[i]
        dt = min(max(tb - ta, 1e-3), 0.5)
        dx = (s_tl[i][1] - s_tl[i - 1][1]) / dt
        dy = (s_tl[i][2] - s_tl[i - 1][2]) / dt
        wz = wrap(tl[i][3] - tl[i - 1][3]) / dt
        if math.hypot(dx, dy) > 5.0 or abs(wz) > 3.0:
            continue
        ym = ya + wrap(yb - ya) / 2.0
        cy, sy = math.cos(ym), math.sin(ym)
        out.append(((ta + tb) / 2.0, cy * dx + sy * dy, -sy * dx + cy * dy, wz))
    return out


def match_seqs(a_seq, b_seq, max_gap=0.15):
    """最近邻时间匹配：a_seq 每项配 b_seq 最近项（|Δt|<=max_gap）。
    返回 (t, *a_vals, *b_vals)。"""
    if not b_seq:
        return []
    out, j = [], 0
    for row in a_seq:
        t = row[0]
        while j + 1 < len(b_seq) and abs(b_seq[j + 1][0] - t) <= abs(b_seq[j][0] - t):
            j += 1
        if abs(b_seq[j][0] - t) <= max_gap:
            out.append((t, *row[1:], *b_seq[j][1:]))
    return out


def cmd_exec_analysis(cv_seq, vel_seq, r):
    """逐轴命令-响应：slope（响应=斜率×命令 的最小二乘增益）、
    反号占比、无响应占比（|resp|<=0.02）。样本按 |cmd|>0.05 过滤。"""
    m = match_seqs(cv_seq, vel_seq)
    if len(m) < 20:
        return
    for ax, ci in (("vx", 1), ("vy", 2), ("wz", 3)):
        xs = [(s[ci], s[ci + 3]) for s in m if abs(s[ci]) > 0.05]
        if len(xs) < 20:
            continue
        n = len(xs)
        mc = sum(c for c, _ in xs) / n
        mr = sum(p for _, p in xs) / n
        var = sum((c - mc) ** 2 for c, _ in xs)
        slope = (sum((c - mc) * (p - mr) for c, p in xs) / var) if var > 1e-6 else None
        flip = sum(1 for c, p in xs if c * p < -0.02) / n
        no_r = sum(1 for c, p in xs if abs(p) <= 0.02) / n
        r[f"exec_{ax}_slope"] = round(slope, 2) if slope is not None else "n/a"
        r[f"exec_{ax}_flip"] = round(flip, 3)
        r[f"exec_{ax}_noresp"] = round(no_r, 3)


def stall_windows(cv_seq, vel_seq, r, args):
    """脱节窗口：主导轴（|命令|最大者）|响应| < exec_ratio×|命令| 的连续段。
    回答 11-03 Run2 二选一：nav2 发近零（无此窗口、cmd 也小）vs 小脑不执行
    （窗口内 |cmd| 显著而 |resp|≈0）。"""
    m = match_seqs(cv_seq, vel_seq)
    if len(m) < 20:
        return
    events = []
    for s in m:
        t, cvx, cvy, cwz, rvx, rvy, rwz = s[0], s[1], s[2], s[3], s[4], s[5], s[6]
        cmax, rmax = max((abs(cvx), abs(rvx)), (abs(cvy), abs(rvy)),
                         (abs(cwz), abs(rwz)))
        if cmax < 0.1:
            continue
        events.append((t, rmax < args.exec_ratio * cmax, cmax, rmax))
    if not events:
        r["stall_n"] = 0
        return
    wins, cur = [], None
    for t, stall, cmax, rmax in events:
        if stall:
            if cur and t - cur[1] <= 0.3:
                cur[1], cur[2], cur[3] = t, cur[2] + [cmax], cur[3] + [rmax]
                continue
            if cur and cur[1] - cur[0] >= args.stall_min_dur:
                wins.append(cur)
            cur = [t, t, [cmax], [rmax]]
        elif cur and cur[1] - cur[0] >= args.stall_min_dur:
            wins.append(cur)
            cur = None
        else:
            cur = None
    if cur and cur[1] - cur[0] >= args.stall_min_dur:
        wins.append(cur)
    stall_s = sum(w[1] - w[0] for w in wins)
    span = events[-1][0] - events[0][0]
    r["stall_n"] = len(wins)
    r["stall_total_s"] = round(stall_s, 1)
    r["stall_frac"] = round(stall_s / span, 3) if span > 0 else None
    r["stall_windows"] = [
        {"t0_rel": round(w[0] - m[0][0], 1), "dur_s": round(w[1] - w[0], 1),
         "cmd_max": round(max(w[2]), 2), "resp_max": round(max(w[3]), 2)}
        for w in wins[:8]]


# ---------------- v2：指纹（T2，2026-11-30，sim/real 同口径） ----------------

V2_EPS = 0.05       # 有效命令阈值：|分量|>此值算「动令」（滤零抖动）
SURGE_SKIP_S = 0.3  # 停令后跳过段：减速尾不算前冲；P6 lunge 峰值在停后 +0.6s


def _median(v):
    s = sorted(v)
    n = len(s)
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def cmd_silence(cv_seq, t0, t_end, r, args, cmd_topic_seen):
    """零令窗：活跃段（首/末有效命令间）断供 ≥silent_min_dur 的窗口。
    no-start 签名=全程无有效命令（active_span_s=0）；P6 家族①起火点=停后零令窗
    （尾段静默单列 tail_silent_s，不算窗）。"""
    act = [s for s in cv_seq
           if max(abs(s[1]), abs(s[2]), abs(s[3])) > V2_EPS]
    if not act:
        if cmd_topic_seen:
            r["active_span_s"] = 0.0
            r["zero_cmd_whole"] = True
            r["notes"].append("全程无有效命令（active_span_s=0）——no-start/零令形态")
        else:
            r["notes"].append("bag 未录 cmd_vel 话题，零令指纹不可判（宁缺勿错）")
        return
    t_first, t_last = act[0][0], act[-1][0]
    span = t_last - t_first
    r["active_span_s"] = round(span, 1)
    r["pre_active_s"] = round(max(t_first - t0, 0.0), 1)
    r["tail_silent_s"] = round(max(t_end - t_last, 0.0), 1)
    wins = [(a[0], b[0] - a[0]) for a, b in zip(act, act[1:])
            if b[0] - a[0] >= args.silent_min_dur]
    silent_s = sum(w[1] for w in wins)
    r["silent_n"] = len(wins)
    r["silent_total_s"] = round(silent_s, 1)
    r["silent_frac"] = round(silent_s / span, 3) if span > 0 else None
    r["silent_max_s"] = round(max((w[1] for w in wins), default=0.0), 1)
    r["silent_windows"] = [
        {"t_rel_s": round(w[0] - t0, 1), "dur_s": round(w[1], 1)}
        for w in wins[:8]]


def worm_drift(tl_odom, tl_ref, r):
    """双源蠕漂：odom 路径 vs 参照路径（GT；real 无 GT 时=map/amcl，caller 标注）。
    no-start 实测 GT 0.13m vs odom 2.2m（ratio≈17）；到达试次 ratio≈1。"""
    if not tl_odom or not tl_ref:
        return
    po = path_len(smooth_xy(tl_odom, 0.4))
    pr = path_len(smooth_xy(tl_ref, 0.4))
    r["path_odom_m"] = round(po, 2)
    r["path_ref_m"] = round(pr, 2)
    r["worm_extra_m"] = round(po - pr, 2)
    r["worm_ratio"] = round(po / max(pr, 0.10), 2)


def fall_signature(tl_gt, msgs, vel_seq, cv_seq, r, args):
    """摔倒签名：z 落差 + 倾角偏差（GT 优先，无 GT 用 /Odometry）；
    家族① lunge=停后无令前冲（P6 实测停后 0.6s 峰 1.79m/s）→ post_stop_surge_*。"""
    src, src_name = tl_gt, "gt"
    if not src:
        for name in ("/Odometry", "/odom"):
            if name in msgs and msgs[name][1]:
                sub = msgs[name][1][::max(1, len(msgs[name][1]) // 3000)]
                src = [(t, p[1], p[2], p[4], p[3], p[5], p[6]) for t, p in
                       ((t, dec_odom(b)) for t, b in sub)]
                src_name = name
                break
    if src:
        r["fall_src"] = src_name
    if src and len(src) >= 10:
        t0s = src[0][0]
        head = [e for e in src if e[0] - t0s <= 5.0] or src[:3]
        bz = _median([e[4] for e in head])
        br = _median([e[5] for e in head])
        bp = _median([e[6] for e in head])
        z_drop, z_t, tilt = 0.0, None, 0.0
        for e in src:
            if bz - e[4] > z_drop:
                z_drop, z_t = bz - e[4], e[0]
            tilt = max(tilt, math.hypot(wrap(e[5] - br), wrap(e[6] - bp)))
        r["z_drop_m"] = round(z_drop, 3)
        if z_t is not None and z_drop > args.z_drop:
            r["z_drop_t_rel_s"] = round(z_t - t0s, 1)
        r["tilt_max_deg"] = round(math.degrees(tilt), 1)
        if z_drop > args.z_drop or math.degrees(tilt) > args.tilt_deg:
            r["fall_flag"] = True
            r["notes"].append(
                f"摔倒签名命中：z_drop={z_drop:.2f}m tilt={math.degrees(tilt):.0f}°")
    act = [s[0] for s in cv_seq
           if max(abs(s[1]), abs(s[2]), abs(s[3])) > V2_EPS]
    if act and vel_seq:
        t_stop = act[-1]
        tail = [v for v in vel_seq
                if t_stop + SURGE_SKIP_S <= v[0] <= t_stop + args.surge_window]
        if tail:
            vpk, vt = max((math.hypot(v[1], v[2]), v[0]) for v in tail)
            if vpk >= args.surge_min_v:
                r["post_stop_surge_v"] = round(vpk, 2)
                r["surge_delay_s"] = round(vt - t_stop, 1)


def tf_lag(msgs, r):
    """TF 时戳滞后：bag 收到时刻 − header 时戳（ms）。正常几 ms~几百 ms；
    大负/大正=时钟域不一致（sim time 混录），仅旁证不判死。"""
    ages = {}
    for t, b in msgs.get("/tf", ([], []))[1]:
        for p, c, _x, _y, _yaw, st in dec_tf(b):
            if p == "map" and c == "odom":
                tag = "map_odom"
            elif p == "odom" and c.startswith("base"):
                tag = "odom_base"
            else:
                continue
            ages.setdefault(tag, []).append((t - st) * 1000.0)
    for tag, a in sorted(ages.items()):
        if len(a) < 10:
            continue
        a.sort()
        p50 = a[len(a) // 2]
        p95 = a[min(len(a) - 1, int(len(a) * 0.95))]
        r[f"tf_{tag}_age_ms_p50"] = round(p50, 1)
        r[f"tf_{tag}_age_ms_p95"] = round(p95, 1)
        if p50 < -500.0 or p50 > 5000.0:
            r["notes"].append(
                f"TF {tag} 时戳滞后异常（p50={p50:.0f}ms）——时钟域不一致（sim time？），仅旁证")


# ---------------- 执行质量（EQ-1..EQ-10，纯增量） ----------------

def _abs_times(msgs, name):
    """话题消息绝对时间（mode 事件只取时刻：载荷值语义不可靠）。"""
    arr = msgs.get(name, (None, []))[1]
    return [t for t, _b in arr]


def execution_quality(msgs, r, tl, frame, tl_gt, tl_odom, args):
    """把双录命令流 + 位姿/IMU/事件交给 exec_quality，结果挂 r['execution_quality']。
    位姿源：GT → gt（仿真），否则 odom（真机），再否则 map；窗口明细进 r['_eq_windows']。"""
    if exec_quality is None:
        r["notes"].append("exec_quality 未加载（缺 numpy？），执行质量指标跳过")
        return
    try:
        if tl_gt:
            pose_tl = [(e[0], e[1], e[2], e[3]) for e in tl_gt]
            pose_source = "gt"
            tilt_tl = [(e[0], e[5], e[6]) for e in tl_gt]
            z_tl = [(e[0], e[4]) for e in tl_gt]
        elif tl_odom:
            pose_tl, pose_source, tilt_tl, z_tl = tl_odom, "odom", None, None
        else:
            pose_tl, pose_source, tilt_tl, z_tl = tl, "map", None, None

        imu_tl, imu_name = build_imu_timeline(msgs)
        if imu_name:
            r["imu_topic"] = imu_name
        if tilt_tl is None and imu_tl:
            tilt_tl = [(e[0], e[4], e[5]) for e in imu_tl]

        def frames(name):
            """None=未录制；[]=录制但 0 帧（exec_quality 用这个区分死/缺）。"""
            if name not in msgs:
                return None
            stamped = "TwistStamped" in msgs[name][0]
            return [(t, *dec_twist(b, stamped)) for t, b in msgs[name][1]]

        goal_xy = (args.goal[0], args.goal[1]) if getattr(args, "goal", None) else None
        x = exec_quality.analyze_execution_quality(
            raw_frames=frames("/cmd_vel"),
            lim_frames=frames("/cmd_vel_limiter"),
            pose_tl=pose_tl, pose_source=pose_source,
            map_pose_tl=tl if frame == "map" else None,
            imu_frames=imu_tl or None,
            tilt_tl=tilt_tl, z_tl=z_tl,
            stand_times=_abs_times(msgs, "/stand_mode"),
            walk_times=_abs_times(msgs, "/walk_mode"),
            goal_xy=goal_xy,
        )
        win = x.pop("_windows", [])
        for n in x.pop("_notes", []):
            r["notes"].append("EQ: " + n)
        r["execution_quality"] = x
        base = os.path.basename(r["bag"].rstrip("/"))
        for row in win:
            row["bag"] = base
            r.setdefault("_eq_windows", []).append(row)
    except Exception as e:  # 怪 bag 不拖垮既有指标
        r["notes"].append(f"执行质量指标异常，已跳过：{type(e).__name__}: {e}")


# ---------------- 主分析 ----------------

def analyze(bag, args):
    msgs = read_bag(bag)
    r = {"bag": bag, "frame": None, "notes": []}
    tl, frame = build_timeline(msgs)
    r["frame"] = frame
    r["_tl"] = tl
    if not tl:
        # 主时间线兜底：老 record 配置没录 /tf、/Odometry，但录了 GT（p6_ab_post 族）
        tl_gt0, gt_name0 = build_gt_timeline(msgs)
        if tl_gt0:
            tl = [(e[0], e[1], e[2], e[3]) for e in tl_gt0]
            frame = "gt"
            r["frame"] = frame
            r["gt_topic"] = gt_name0
            r["notes"].append("无 /tf//Odometry，主时间线退化为 GT（%s）" % gt_name0)
        else:
            r["notes"].append("无可用位姿时间线（/tf 或 /odom 或 GT）")
            return r

    t0 = tl[0][0]
    r["_t0"] = t0
    dur = tl[-1][0] - t0
    s_tl = smooth_xy(tl, getattr(args, "smooth_s", 0.4))
    r["smooth_s"] = getattr(args, "smooth_s", 0.4)
    plen = path_len(s_tl)
    speeds = []
    for a, b in zip(s_tl, s_tl[1:]):
        dt = min(max(b[0] - a[0], 1e-3), 0.5)
        d = math.hypot(b[1] - a[1], b[2] - a[2])
        if d / dt < 5.0:
            speeds.append(d / dt)
    r.update(dur_s=round(dur, 1), path_m=round(plen, 2),
             v_avg=round(plen / dur, 3) if dur > 0 else None,
             v_max=round(max(speeds), 3) if speeds else None)

    # 终点差距
    if args.goal:
        gx, gy, gyaw = args.goal
        _, ex, ey, eyaw = tl[-1]
        r["goal_err_xy"] = round(math.hypot(gx - ex, gy - ey), 3)
        r["goal_err_yaw"] = round(abs(wrap(gyaw - eyaw)), 3)
        ok = r["goal_err_xy"] <= args.xy_tol and r["goal_err_yaw"] <= args.yaw_tol
        r["success_heuristic"] = bool(ok) if dur <= args.timeout else False
        if dur > args.timeout:
            r["notes"].append(f"超时（{dur:.0f}s > {args.timeout}s）")

    # action status（真值优先）
    for name, (typ, arr) in msgs.items():
        if name.endswith("/_action/status") and arr:
            st = dec_status(arr[-1][1])
            r["action_status"] = STATUS_NAME.get(st, st)
            r["action_topic"] = name
            if arr:
                r["status_t_rel_s"] = round(arr[-1][0] - t0, 1)

    # 路径长度比
    if "/plan" in msgs and msgs["/plan"][1]:
        pts = dec_path(msgs["/plan"][1][0][1])
        pl = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
        r["plan_m"] = round(pl, 2)
        if pl > 0.1:
            r["path_ratio"] = round(plen / pl, 2)

    # 统一命令源选择（规范 §1.1）：EQ 块 / v2 指纹 / stall / silent 共用一条主时间轴，
    # 禁止各块各取一条流。旧口径"消息多者、平手 limiter"只做差异留证，不参与计算。
    def _cmd_frames(name):
        """None=话题未录制；[]=录制但 0 帧；否则 [(t,vx,vy,wz)]。"""
        if name not in msgs:
            return None
        typ, arr = msgs[name]
        stamped = "TwistStamped" in typ
        return [(t, *dec_twist(b, stamped)) for t, b in arr]

    raw_frames = _cmd_frames("/cmd_vel")
    lim_frames = _cmd_frames("/cmd_vel_limiter")
    cmd_topic_seen = raw_frames is not None or lim_frames is not None
    sel = (exec_quality.select_cmd_frames(raw_frames, lim_frames, t0)
           if exec_quality is not None else None)
    source = None
    applied, intent = [], []
    if sel is not None:
        source = sel["source"]
        r["cmd_selection_version"] = 1
        r["cmd_source"] = source            # 与 execution_quality.meta 同源同口径
        applied = sel["frames"] if source in ("limiter", "raw_fallback") else []
        intent = sel["frames"] if source == "limiter_died" else []
        chosen = {"limiter": "/cmd_vel_limiter", "raw_fallback": "/cmd_vel",
                  "limiter_died": "/cmd_vel", "not_available": None}[source]
        if chosen:
            r["cmd_vel_topic"] = chosen
        # 旧口径差异留证：切换前后的指纹不可直接跨版本比较
        legacy_cands = [n for n in ("/cmd_vel_limiter", "/cmd_vel")
                        if msgs.get(n, (None, []))[1]]
        legacy = (max(legacy_cands, key=lambda n: (len(msgs[n][1]),
                                                   n == "/cmd_vel_limiter"))
                  if legacy_cands else None)
        if legacy and chosen and legacy != chosen:
            r["cmd_selection_legacy"] = legacy
            r["notes"].append("命令源切换：legacy=%s → unified=%s（cmd_source=%s，"
                              "cmd_selection_version=1，前后指纹不可直接比较）"
                              % (legacy, chosen, source))
        if source == "raw_fallback":
            r["cmd_applied_proxy"] = True
            r["notes"].append("包内无 /cmd_vel_limiter，命令-响应用 /cmd_vel 代理"
                              "（cmd_applied_proxy，勿与有 limiter 的试次混算）")
        elif source == "limiter_died":
            r["notes"].append("limiter 录制但不过密度/覆盖门（cmd_source=limiter_died）——"
                              "下发通道断，本次判 INFRA_FAIL；响应类指标不计算，"
                              "不拿 raw 冒充 applied")
        elif source == "not_available":
            r["notes"].append("命令流过不了密度/覆盖门（cmd_source=not_available），"
                              "命令统计与 v2 指纹未计算")
            # 但「全程无有效命令」对任何一条流都成立（并集里也没有 |cmd|>V2_EPS 帧），
            # 保留 no-start 签名，别把 no-start 试次静默成「没数据」；
            # 有稀疏有效帧时只记 note，不做零填充。
            union = (raw_frames or []) + (lim_frames or [])
            if cmd_topic_seen and not any(
                    max(abs(vx), abs(vy), abs(w)) > V2_EPS
                    for _, vx, vy, w in union):
                r["active_span_s"] = 0.0
                r["zero_cmd_whole"] = True
                r["notes"].append("全程无有效命令（active_span_s=0）——"
                                  "no-start/零令形态（命令流不过密度门，仅留零令签名）")
    else:
        # 兜底：exec_quality 不可用（缺 numpy）时保持旧口径，避免整块指标凭空消失
        legacy_cands = [n for n in ("/cmd_vel_limiter", "/cmd_vel")
                        if msgs.get(n, (None, []))[1]]
        if legacy_cands:
            name = max(legacy_cands, key=lambda n: (len(msgs[n][1]),
                                                    n == "/cmd_vel_limiter"))
            applied = _cmd_frames(name)
            r["cmd_vel_topic"] = name

    if applied:
        wz = [abs(w) for _, _, _, w in applied]
        r["cmd_n"] = len(applied)
        r["v_max_cmd"] = round(max(math.hypot(vx, vy)
                                   for _, vx, vy, _ in applied), 3)
        r["wz_max_cmd"] = round(max(wz), 3)
        r["wz_sat_frac"] = round(sum(w > args.wz_sat for w in wz) / len(wz), 3)

    # v1：命令-响应对照 + 停走窗口（只吃 applied；limiter_died 时意外死亡不冒充指令）
    cv_seq, vel_seq = [], []
    if applied:
        cv_seq = applied
        vel_seq = timeline_vel(tl, s_tl)
        if len(vel_seq) >= 20:
            cmd_exec_analysis(cv_seq, vel_seq, r)
            stall_windows(cv_seq, vel_seq, r, args)
        else:
            r["notes"].append("时间线太短，命令-响应对照跳过")

    # v2 指纹（T2）：零令窗 / 双源蠕漂 / 摔倒签名 / TF 滞后，无条件吃（零令包也出指纹）
    if source == "limiter_died":
        # 下发通道断时 applied 为空；零令窗改按 raw 意图算（意图指纹），并标明基准
        cmd_silence(intent, t0, tl[-1][0], r, args, cmd_topic_seen)
        r["silent_basis"] = "raw(intent)"
    elif source in (None, "limiter", "raw_fallback"):
        cmd_silence(applied, t0, tl[-1][0], r, args, cmd_topic_seen)
    # not_available：命令流不可用，零令窗不计算（上面已记 note，不写零填充）
    tl_odom, _odom_tag = build_odom_timeline(msgs)
    tl_gt, gt_name = build_gt_timeline(msgs)
    if gt_name:
        r["gt_topic"] = gt_name
    if tl_gt:
        worm_drift(tl_odom, tl_gt, r)
    elif r.get("frame") == "map" and tl_odom:
        worm_drift(tl_odom, tl, r)
        r["worm_ref"] = "map(amcl)"
        r["notes"].append("无 GT，蠕漂参照退化 map(amcl) vs odom")
    fall_signature(tl_gt, msgs, vel_seq, cv_seq, r, args)
    tf_lag(msgs, r)

    # mode 事件（P0：stand 先于 cmd_vel 归零）
    for name in ("/stand_mode", "/walk_mode"):
        if name in msgs and msgs[name][1]:
            ev = []
            for t, b in msgs[name][1]:
                v = dec_std(b, msgs[name][0])
                ev.append((round(t - t0, 1), v if v is not None else ""))
            r[name.strip("/").replace("/", "_") + "_events"] = ev[:10]

    # EQ-1..EQ-10（纯增量：异常只记 note，不动上面任何既有指标）
    execution_quality(msgs, r, tl, frame, tl_gt, tl_odom, args)

    return r


def main():
    ap = argparse.ArgumentParser(description="rosbag2 离线导航指标提取（零 ROS 依赖）")
    ap.add_argument("bags", nargs="+")
    ap.add_argument("--goal", nargs=3, type=float, metavar=("X", "Y", "YAW"))
    ap.add_argument("--xy-tol", type=float, default=0.5)
    ap.add_argument("--yaw-tol", type=float, default=0.5)
    ap.add_argument("--timeout", type=float, default=120.0)
    ap.add_argument("--wz-sat", type=float, default=0.35)
    ap.add_argument("--exec-ratio", type=float, default=0.3,
                    help="脱节判定阈值：主导轴 |响应|/|命令| 低于它计脱节")
    ap.add_argument("--stall-min-dur", type=float, default=1.5,
                    help="脱节窗口最短时长（秒），滤瞬时抖动")
    ap.add_argument("--silent-min-dur", type=float, default=1.0,
                    help="零令窗最短断供时长（秒）")
    ap.add_argument("--z-drop", type=float, default=0.15,
                    help="摔倒签名 z 落差阈值（米）")
    ap.add_argument("--tilt-deg", type=float, default=25.0,
                    help="摔倒签名倾角偏差阈值（度）")
    ap.add_argument("--surge-min-v", type=float, default=0.5,
                    help="停后前冲速度阈值（m/s）")
    ap.add_argument("--surge-window", type=float, default=1.5,
                    help="停后前冲观测窗（秒）")
    ap.add_argument("--smooth-s", type=float, default=0.4,
                    help="路径低通时间窗（秒，步频侧摆滤除）；0=关闭")
    ap.add_argument("--csv")
    ap.add_argument("--json")
    ap.add_argument("--exec-windows", metavar="CSV",
                    help="执行质量窗口明细（每窗口一行，含 bag 列）")
    ap.add_argument("--dump-timeline")
    args = ap.parse_args()
    results = [analyze(b, args) for b in args.bags]

    if args.dump_timeline:  # PlotJuggler/复盘用：t_rel_s,x,y,yaw
        os.makedirs(args.dump_timeline, exist_ok=True)
        for r in results:
            base = os.path.basename(r["bag"].rstrip("/"))
            with open(os.path.join(args.dump_timeline, base + "_timeline.csv"), "w") as f:
                f.write("t_rel_s,x,y,yaw\n")
                for t, x, y, yaw in r.get("_tl", []):
                    f.write(f"{t - r['_t0']:.3f},{x:.4f},{y:.4f},{yaw:.4f}\n")
        print(f"时间线已写: {args.dump_timeline}/*_timeline.csv")

    for r in results:
        print("=" * 60)
        print(r["bag"], f"[{r['frame']}]")
        for k, v in r.items():
            if k in ("bag", "frame", "notes") or k.startswith("_"):
                continue
            if k == "execution_quality":
                m = v.get("meta", {})
                cov = {kk: vv for kk, vv in m.get("coverage", {}).items() if vv}
                print(f"  {k:18} source={m.get('cmd_source')} "
                      f"pose={m.get('pose_source')} wins={m.get('n_windows')} "
                      f"cov={cov} flags={v.get('flags')}")
                continue
            print(f"  {k:18} {v}")
        for n in r.get("notes", []):
            print(f"  ! {n}")
    if args.exec_windows:
        rows = [row for r in results for row in r.get("_eq_windows", [])]
        cols = ["bag"] + sorted({k for row in rows for k in row if k != "bag"})
        with open(args.exec_windows, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(cols)
            for row in rows:
                w.writerow([row.get(k, "") for k in cols])
        print(f"\n执行质量窗口已写: {args.exec_windows}（{len(rows)} 行）")
    if args.csv or args.json:
        keys = sorted({k for r in results for k in r if not k.startswith("_")})
        if args.csv:
            with open(args.csv, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(keys)
                for r in results:
                    w.writerow([r.get(k, "") for k in keys])
        if args.json:
            with open(args.json, "w") as f:
                json.dump(results, f, ensure_ascii=False, indent=1, default=str)
        print(f"\n已写: {args.csv or ''}{args.json or ''}")


if __name__ == "__main__":
    main()
