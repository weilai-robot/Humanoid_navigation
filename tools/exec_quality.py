#!/usr/bin/env python3
# ============================================================
# exec_quality.py — 执行质量指标（EQ-1..EQ-10），纯 numpy、零 ROS。
#
# 由 bag_analyze.py 调用（也可单独 import 回归）。
# 规范：docs/nav/执行质量指标规范-20261218.md（v0.3，评审 PASS）。
#
# 纪律（用户 2026-12-18：「不要误判」）：
#   - 数据不足一律省略/None，不填零凑数；
#   - 命令源按规范 §1.1 统一选择；limiter 死后绝不拿 raw 冒充 applied；
#   - v0 只有 EQ-6 的「仿真 GT + 绑定 stand 事件 + 3s 残余 > 0.055 m/s」判 FAIL，
#     其余只出数字 + 覆盖率 + 旗标，阈值待基线标定。
#
# 输入全部是绝对录制时间（秒），内部统一转成相对 trial t0 的时间轴。
# ============================================================
import math

import numpy as np

# ---- 规范常量（与 执行质量指标规范-20261218.md 对齐） ----
V2_EPS = 0.05          # 有效命令阈值，与 bag_analyze v2 同口径
CMD_HOLD_S = 0.5       # 零阶保持上限 = odom_bridge cmd_silence_timeout_s
GRID_DT = 0.1          # 公共栅格
STABLE_V_MIN = 0.08
STABLE_W_MIN = 0.10
KAPPA_TURN = 0.05      # 1/m，直行/转弯的报告口径分界（不参与分段）
# 分段用「动作段」而非「指令恒定窗」：MPPI 的 vy/wz 天然持续变化（实测直行段
# wz 在 ±0.08 内抖动、转弯段 w 极差 0.2–0.8），按极差 ≤0.05 切窗会让全库直行/
# 转弯窗恒为 0（12-18 全库扫描 159 个 limiter 包全中）。改为平滑 + 回差分段，
# 窗内指标取中位数，并把指令极差作为观测量随窗输出。
SEG_SMOOTH_N = 5       # 0.5 s 滑动平均（栅格 0.1 s）
W_TURN_ON = STABLE_W_MIN   # 进入转弯：|ω_s| ≥ 0.10
W_TURN_OFF = 0.06      # 退出转弯：|ω_s| < 0.06（回差，防 0.06–0.10 抖动切碎）
MIN_STRAIGHT_S = 2.0
MIN_TURN_S = 3.0
MIN_INPLACE_S = 1.0
MIN_REVERSE_S = 1.0
FIT_SKIP_S = 0.3       # 窗内指令阶跃后不参与拟合的前段
TRIM_ARC_M = 0.5       # trial 首末各剔弧长
TRIM_EDGE_S = 6.0      # 弧长边界距时间轴两端 >此值则不做该端裁剪（长包/原地收尾）
SHORT_TRIAL_M = 1.5
RANGE_TOL = 0.05       # 仅停止/settle 判据用；不再用于窗切分
STOP_V_EPS = 0.02      # EQ-6 t_zero：|v|、|ω| 同用 0.02
STOP_SUSTAIN_S = 0.3
SILENCE_S = 0.5        # raw 无帧 > 0.5 s 记 t_silence
STOP_LAT_V = 0.05      # 停止时延判据 |v_act| < 0.05 持续 0.5 s
SURGE_SKIP_S = 0.5     # 停后前冲观测起点（规范 0.5/1.5）
SURGE_WIN_S = 1.5
GT_STOP_FAIL_V = 0.055  # P6 定值：仿真 GT 风险边缘
DEAD_W = 0.02          # EQ-7 过零死区
BINS = ((0.08, 0.10), (0.10, 0.20), (0.20, 0.30), (0.30, 0.40))
# 指令饱和打旗门槛：饱和本身是这套栈的正常形态（0.4 rad/s 既是 MPPI wz_max 也是
# RotationShim 巡航角速度，任何原地转向命令都贴上限），单看占比会把 p6 八个
# turn 试次全打上。只有「持续贴上限 ≥10 s」（0.4 rad/s 转 229°，远超一次大角度
# 航向修正）才说明反馈没收住，才打旗。
SAT_FLAG_RUN_S = 10.0

# 命令 ω 与位姿航向的整体反号检测。真机栈在 /cmd_vel 入口做 invert_cmd_vel_yz
# （odom_bridge relay），所以 /cmd_vel_limiter 是底盘口径（+ωz=物理左），而
# /odom、TF 反馈走 nav z-down 口径（+yaw=物理右）——command 与 pose 反号是
# 构造性的，不是执行缺陷。按包自检后把位姿侧角量取反统一到「物理左为正」，
# 否则真机每个转弯窗都会被判 curvature_sign_mismatch（12-18 扫描：14 包假阳）。
# 只在压倒性多数时翻转；方向混合的包不动，留给窗级符号检查暴露真问题。
FLIP_MIN_SAMPLES = 15      # ≥1.5 s 的有效采样
FLIP_W_CMD_MIN = 0.15      # 只看有明确转向意图的采样
FLIP_W_ACT_MIN = 0.05
# 位姿几乎没动却测出大 Δψ：静止时的定位航向跳变（11-18 155444 实测：62.6–72.5 s
# 窗 |v_act|≈0、|w_act|≈0，x/y 不动，yaw 在末段一次性跳 ~40°）。这不是执行转错，
# 不能报曲率反号，只能把该窗剔除并计入 invalid_reasons。
POSE_JUMP_ACT_MIN = 0.03

# 窗被剔除的原因必须逐项计数（规范：不得静默丢弃）。几何类原因在窗级判定，
# 其余在窗级/整包级判定；键顺序即报表顺序。
_INVALID_KEYS = ("tf_gap", "mode_not_walk", "low_confidence", "low_speed_turn",
                 "tilt_gate", "short_trial", "trim",
                 "dpsi_gt_15", "dpsi_lt_15", "sign_mismatch",
                 "sign_unverified", "pose_jump")

DEFAULT_OPTS = {
    "grid_dt": GRID_DT,
    "vel_win_s": None,        # None → 仿真 0.4 / 真机 0.6
    "gap_sim_s": 0.10,
    "gap_real_s": 0.15,
    "tilt_gate_deg": 3.0,
    "imu_diff_deg": 2.0,
    "wz_sat_radps": 0.395,
    "max_decel_cfg": None,    # None → 仿真 0.25（P6），真机 null
}


# ============================ 小工具 ============================

def _f(v, nd=3):
    """有限数才有值，否则 None（不填零）。"""
    if v is None:
        return None
    try:
        v = float(v)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(v):
        return None
    return round(v, nd)


def _med(a):
    a = np.asarray([x for x in a if x is not None and np.isfinite(x)], dtype=float)
    return float(np.median(a)) if a.size else None


def _pct(a, q):
    a = np.asarray([x for x in a if x is not None and np.isfinite(x)], dtype=float)
    return float(np.percentile(a, q)) if a.size else None


def _bin_label(v):
    av = abs(v)
    if not (BINS[0][0] - 1e-9 <= av <= BINS[-1][1] + 1e-9):
        return None
    for lo, hi in BINS[:-1]:
        if lo <= av < hi:
            return "[%g,%g)" % (lo, hi)
    return "[0.3,0.4]"


def _is_active(vx, vy, wz):
    return (abs(vx) > V2_EPS) or (abs(vy) > V2_EPS) or (abs(wz) > V2_EPS)


def _moving_avg(a, k):
    """中心滑动平均；边缘用端点值填充（k 为奇数）。"""
    if len(a) == 0 or k <= 1:
        return a
    k = int(k) | 1
    half = k // 2
    p = np.pad(a, (half, half), mode="edge")
    c = np.cumsum(np.insert(p, 0, 0.0))
    return (c[k:] - c[:-k]) / k


def _step_lag_ms(vg, vbx, i, dt, step_min=0.1, min_level=None):
    """响应起动时延：从原始指令越过起动阈值，到实际量首次持续两拍达到

    「本段实际中位数的 50%」的时长。窗起点前 1 s 与窗内 1 s 的指令中位数
    变化不足 step_min 时不是一次动作起始 → None。

    不用「实际达指令 90%」：稳态增益常 ≈0.7（12-18 全库 limiter 包 g_v
    0.66–0.85），90% 往往只是暂态尖峰、不能持续达到；指令斜坡还会把该口径
    虚增到 1.1–1.4 s（p5_base_a 实测）。以实际量自身 50% 为起点，避免把
    指令形状和增益差算进响应时延。
    """
    if i is None:
        return None
    lvl = STABLE_V_MIN if min_level is None else min_level
    k = int(round(1.0 / dt))
    lo = max(0, i - k)
    if i - lo < 3 or i + k > len(vg):
        return None
    prev = float(np.median(vg[lo:i]))
    new = float(np.median(vg[i:i + k]))
    if abs(new - prev) < step_min or abs(new) < lvl:
        return None
    seg = vbx[i:min(len(vbx), i + int(round(2.0 / dt)))]
    if len(seg) < 3:
        return None
    med = float(np.median(seg))
    if abs(med) < lvl:
        return None
    s = 1.0 if med > 0 else -1.0
    thr = 0.5 * abs(med)
    for j in range(len(seg) - 1):
        if seg[j] * s >= thr and seg[j + 1] * s >= thr:
            return j * dt * 1000.0
    return None


def _raw_onset(g, i0, level):
    """从平滑后的分类起点回退到原始信号的首次越阈点。

    分段在 0.5 s 平滑序列上做，平滑会把动作起点整体后移 ~0.1–0.2 s；时延
    若从平滑起点算会系统性虚增。这里沿原始序列向前走，返回首次 |g|≥level
    的下标；若窗起点前一直高于阈值（中途接续的动作、无阶跃），_step_lag_ms
    会因前后落差不足自动返回 None，不会误报。
    """
    k = i0
    while k > 0 and abs(g[k - 1]) >= level:
        k -= 1
    return k


def _nearest_gap(t, tq):
    """tq 每点到最近 t 样本的时间距离（t 升序）。"""
    t = np.asarray(t, dtype=float)
    tq = np.asarray(tq, dtype=float)
    gap = np.full(len(tq), np.inf)
    if len(t) == 0:
        return gap
    idx = np.searchsorted(t, tq)
    left = idx - 1
    m = left >= 0
    gap[m] = tq[m] - t[left[m]]
    m2 = idx < len(t)
    gap[m2] = np.minimum(gap[m2], t[idx[m2]] - tq[m2])
    return gap


def _circle_fit(x, y):
    """Kasa 代数圆拟合 → (R, rms) 或 None。"""
    if len(x) < 5:
        return None
    A = np.column_stack([x, y, np.ones(len(x))])
    b = x * x + y * y
    try:
        sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    except np.linalg.LinAlgError:
        return None
    cx, cy = sol[0] / 2.0, sol[1] / 2.0
    r2 = sol[2] + cx * cx + cy * cy
    if not np.isfinite(r2) or r2 <= 1e-9:
        return None
    r = math.sqrt(r2)
    rms = float(np.sqrt(np.mean((np.hypot(x - cx, y - cy) - r) ** 2)))
    return r, rms


def _interp_val(tq, ts, vs, max_gap=0.5):
    """tq 处最近样本值（|Δt|<=max_gap 且有效），否则 None。"""
    ts = np.asarray(ts, dtype=float)
    vs = np.asarray(vs, dtype=float)
    if len(ts) == 0:
        return None
    i = int(np.searchsorted(ts, tq))
    best, bd = None, np.inf
    for j in (i - 1, i):
        if 0 <= j < len(ts):
            d = abs(ts[j] - tq)
            if d < bd:
                bd, best = d, j
    if best is None or bd > max_gap:
        return None
    v = vs[best]
    return float(v) if np.isfinite(v) else None


# ============================ 命令源选择 ============================

def _frames_array(frames):
    """frames: None(未录制) 或 [(t,vx,vy,wz), ...] → Nx4 数组（升序）。"""
    if frames is None:
        return None
    a = np.asarray(frames, dtype=float).reshape(-1, 4) if len(frames) else np.zeros((0, 4))
    if len(a):
        a = a[np.argsort(a[:, 0], kind="stable")]
    return a


def _cover_s(arr):
    """流覆盖时长：相邻帧间 ≤CMD_HOLD_S 的间隔之和。

    与 active_cmd_s 同口径（剔除断供），只作密度门分母；不参与覆盖度统计。
    """
    if arr is None or len(arr) < 2:
        return 0.0
    d = np.diff(arr[:, 0])
    return float(np.sum(d[(d > 0) & (d <= CMD_HOLD_S)]))


def select_cmd(raw, lim, t0):
    """规范 §1.1 统一选择。raw/lim 为 Nx4 绝对时间数组或 None。

    返回 dict：source / active_span_s / streams（已转相对时间）。
    """
    streams = {}
    for key, arr in (("raw", raw), ("limiter", lim)):
        st = {"recorded": arr is not None, "n": 0 if arr is None else int(len(arr))}
        if arr is not None and len(arr):
            st["first_t_rel_s"] = _f(arr[0, 0] - t0, 2)
            st["last_t_rel_s"] = _f(arr[-1, 0] - t0, 2)
        streams[key] = st

    # 合并帧集上的活跃跨度
    parts = [a for a in (raw, lim) if a is not None and len(a)]
    active_span = 0.0
    if parts:
        merged = np.concatenate(parts, axis=0)
        merged = merged[np.argsort(merged[:, 0], kind="stable")]
        act = merged[[_is_active(*r[1:4]) for r in merged]] if len(merged) else merged
        if len(act):
            active_span = max(float(act[-1, 0] - act[0, 0]), 0.0)

    def gates(arr):
        # 密度门分母用本流覆盖时长（剔除断供），不用首末跨度：
        # 录制中断/试次间空闲会把 active_span 拉大，20 Hz 健康流会被误判为稀疏。
        if arr is None or len(arr) == 0:
            return False, False
        n_req = max(20, 2.5 * _cover_s(arr))
        density = len(arr) >= n_req
        if not density:
            return False, False
        if raw is None or len(raw) == 0 or len(arr) == 0:
            return True, True  # 只有单流时覆盖判据不适用
        cover = (arr[0, 0] <= raw[0, 0] + 1.0) and (arr[-1, 0] >= raw[-1, 0] - 1.0)
        return True, cover

    lim_density, lim_ok = gates(lim)
    raw_density, _ = gates(raw)

    if lim is not None and lim_ok:
        source = "limiter"
    elif lim is None and raw_density:
        source = "raw_fallback"
    elif lim is not None and raw_density:
        source = "limiter_died"   # 录制过但不过门（含 0 帧），raw 过门
    elif lim is None and raw is not None and len(raw):
        source = "not_available"
    else:
        source = "not_available"

    return {"source": source, "active_span_s": round(active_span, 2),
            "streams": streams, "lim_density_ok": lim_density,
            "lim_cover_ok": lim_ok, "raw_density_ok": raw_density}


def select_cmd_frames(raw_frames, lim_frames, t0):
    """bag_analyze 既有消费者（stall/silent/cmd-exec/v2 指纹）用的统一入口。

    与 analyze_execution_quality 内部同一套门（规范 §1.1），保证同一包里所有
    指标块取同一条主时间轴。`frames` 按 source 给出：
      limiter / raw_fallback → 选中的帧；limiter_died → raw（仅作意图指纹用，
      不得当 applied 算响应）；not_available → []。
    """
    raw = _frames_array(raw_frames)
    lim = _frames_array(lim_frames)
    sel = select_cmd(raw, lim, t0)
    arr = {"limiter": lim, "raw_fallback": raw,
           "limiter_died": raw}.get(sel["source"])
    sel["frames"] = [] if arr is None else [
        (float(r[0]), float(r[1]), float(r[2]), float(r[3])) for r in arr]
    return sel


# ============================ 位姿 / 速度 ============================

def _pose_grid(tl, tq, t0, max_gap):
    """位姿栅格化。tl=[(t,x,y,yaw)...] 绝对时间。返回 xg,yg,yawg,ok,gap_max。"""
    t = np.asarray([e[0] for e in tl], dtype=float)
    x = np.asarray([e[1] for e in tl], dtype=float)
    y = np.asarray([e[2] for e in tl], dtype=float)
    yaw = np.unwrap(np.asarray([e[3] for e in tl], dtype=float))
    tr = t - t0
    gap = _nearest_gap(tr, tq)
    ok = np.isfinite(gap) & (gap <= max_gap) & (tq >= tr[0] - 1e-9) & (tq <= tr[-1] + 1e-9)
    xg = np.interp(tq, tr, x)
    yg = np.interp(tq, tr, y)
    yawg = np.interp(tq, tr, yaw)
    return xg, yg, yawg, ok, (float(np.max(gap)) if len(gap) else None)


def _vel_body(xg, yg, yawg, dt, half_steps):
    """中心差分 → 本体系线速度 + 航向角速度。half_steps 为单侧格数。"""
    n = len(xg)
    i = np.arange(n)
    lo = np.clip(i - half_steps, 0, n - 1)
    hi = np.clip(i + half_steps, 0, n - 1)
    dte = np.maximum((hi - lo) * dt, 1e-6)
    vxw = (xg[hi] - xg[lo]) / dte
    vyw = (yg[hi] - yg[lo]) / dte
    wz = (yawg[hi] - yawg[lo]) / dte
    cy, sy = np.cos(yawg), np.sin(yawg)
    vbx = cy * vxw + sy * vyw
    vby = -sy * vxw + cy * vyw
    return vbx, vby, wz


def _detect_cmd_pose_flip(wg, wz_act):
    """命令 ω 与位姿航向是否整体反号（真机 z-down + invert_cmd_vel_yz 的构造性差异）。

    只看两侧都有明确转向量的采样点：|ω_cmd|≥0.15 且 |ω_pose|≥0.05。
    ≥FLIP_MIN_SAMPLES 个点、反号点占 2/3 以上才判反号；方向混合则不翻转。
    返回 {"flip", "n", "n_neg"}：n 为有效点数，n_neg 为反号点数。
    """
    m = (np.abs(wg) >= FLIP_W_CMD_MIN) & (np.abs(wz_act) >= FLIP_W_ACT_MIN)
    n = int(np.count_nonzero(m))
    if n == 0:
        return {"flip": False, "n": 0, "n_neg": 0}
    n_neg = int(np.count_nonzero(wg[m] * wz_act[m] < 0))
    flip = n >= FLIP_MIN_SAMPLES and n_neg >= (2.0 / 3.0) * n
    return {"flip": bool(flip), "n": n, "n_neg": n_neg}


def _arc_len(x, y):
    if len(x) < 2:
        return 0.0
    return float(np.sum(np.hypot(np.diff(x), np.diff(y))))


# ============================ 窗口 ============================

def _classify_seq(vs, ws):
    """逐样本动作分类（输入为平滑后的 v/ω）。

    直行/转弯之间用回差（Schmitt）：进入转弯要 |ω|≥0.10，退出要 <0.06，
    避免 MPPI 在阈值附近抖动把一段转弯切成几十段。原地/后退先判，不参与回差。
    """
    n = len(vs)
    cls = ["other"] * n
    mode = "straight"
    for k in range(n):
        v, w = vs[k], ws[k]
        av, aw = abs(v), abs(w)
        if v <= -STABLE_V_MIN:
            cls[k] = "reverse"
            mode = "straight"
            continue
        if av < 0.05:
            cls[k] = "inplace" if aw >= STABLE_W_MIN else "other"
            mode = "straight"
            continue
        if av < STABLE_V_MIN:
            cls[k] = "low_speed_turn" if aw >= STABLE_W_MIN else "other"
            mode = "straight"
            continue
        if mode == "straight" and aw >= W_TURN_ON:
            mode = "turn"
        elif mode == "turn" and aw < W_TURN_OFF:
            mode = "straight"
        cls[k] = mode
    return cls


def _segment_windows(vg, wg, dt):
    """平滑 → 回差分类 → 连续段即动作窗。返回 (windows, low_speed_runs, seg_stats)。

    窗内不再要求指令恒定：指标取窗内中位数，指令极差另作观测量随窗输出
    （v_span/w_span），用于判读「这个窗的指令本身有多稳」。

    seg_stats 记录「为什么没成窗」：不足最短时长的段数/总时长、判为 other
    （死区抖动/无效命令）的总时长。全库扫描里存在命令流可用、几何却为零窗的
    包（p6_ab_post_crash3：106 s 活跃跨度、只有 4.9 s 有效命令），没有这组
    计数就只能靠 notes 解释，机器不可判读。
    """
    vs = _moving_avg(vg, SEG_SMOOTH_N)
    ws = _moving_avg(wg, SEG_SMOOTH_N)
    cls = _classify_seq(vs, ws)
    min_dur = {"straight": MIN_STRAIGHT_S, "turn": MIN_TURN_S,
               "inplace": MIN_INPLACE_S, "reverse": MIN_REVERSE_S}
    wins, low_runs = [], 0
    short_runs, short_s = 0, 0.0
    n = len(cls)
    i = 0
    while i < n:
        c = cls[i]
        j = i
        while j + 1 < n and cls[j + 1] == c:
            j += 1
        dur = (j - i + 1) * dt
        if c in min_dur:
            if dur >= min_dur[c] - 1e-9:
                wins.append({"cls": c, "i0": i, "i1": j})
            else:
                short_runs += 1
                short_s += dur
        elif c == "low_speed_turn" and dur >= 0.5:
            low_runs += 1
        i = j + 1
    seg = {"short_runs": short_runs,
           "short_run_s": _f(short_s, 2),
           "other_s": _f(sum(1 for c in cls if c == "other") * dt, 2)}
    return wins, low_runs, seg


# ============================ 单窗指标 ============================

def _window_metrics(w, ctx):
    """计算一个窗的指标；返回行 dict（valid/drop 由几何门槛决定）。
    ctx 提供栅格数组、时间、阈值选项。"""
    i0, i1 = w["i0"], w["i1"]
    dt = ctx["dt"]
    tq = ctx["tq"]
    ifit = i0 + int(round(FIT_SKIP_S / dt))
    if ifit >= i1:
        return None
    xg, yg, yawg = ctx["xg"], ctx["yg"], ctx["yawg"]
    vg, wg = ctx["vg"], ctx["wg"]
    vbx, vby, wz_act = ctx["vbx"], ctx["vby"], ctx["wz_act"]
    imu_wz = ctx["imu_wz"]

    xf, yf = xg[ifit:i1 + 1], yg[ifit:i1 + 1]
    yawf = yawg[ifit:i1 + 1]
    vf, wf = vg[ifit:i1 + 1], wg[ifit:i1 + 1]
    vbf, waf = vbx[ifit:i1 + 1], wz_act[ifit:i1 + 1]
    # 极差观测量去掉尾部半个平滑窗：回差分类会让窗尾多包 ~0.2 s，那几拍指令
    # 已切到下一动作（如 0.8→0），会把 w_span 虚增成整段落差。
    ie = max(ifit + 2, i1 + 1 - (SEG_SMOOTH_N // 2))
    vspan = float(np.ptp(vg[ifit:ie])) if ie > ifit else float(np.ptp(vf))
    wspan = float(np.ptp(wg[ifit:ie])) if ie > ifit else float(np.ptp(wf))

    row = {
        "t0_rel_s": _f(tq[i0], 2), "t1_rel_s": _f(tq[i1], 2),
        "class": w["cls"], "side": None, "bin": None,
        "v_cmd": _f(float(np.median(vf)), 3),
        "w_cmd": _f(float(np.median(wf)), 3),
        "v_span": _f(vspan, 3),
        "w_span": _f(wspan, 3),
        "v_act": _f(float(np.median(vbf)), 3),
        "w_act": _f(float(np.median(waf)), 3),
        "kappa_cmd": None, "kappa_act": None, "kappa_vw": None, "R_m": None,
        "fit_rms_m": None,
        "delta_psi_all_deg": _f(math.degrees(yawg[i1] - yawg[i0]), 2),
        "delta_psi_fit_deg": _f(math.degrees(yawf[-1] - yawf[0]), 2),
        "lateral_rms_m": None, "drift_psi_deg_per_m": None,
        "vy_rms_mps": None, "lag_ms": None, "g_v": None, "g_w": None,
        "delta_psi_imu_deg": None, "valid": True, "drop": None,
    }
    vcmd = float(np.median(vf))
    wcmd = float(np.median(wf))
    vamp = float(np.median(vf))
    # 曲率只在直行/转弯且前进速度过闸时有定义；原地转/后退的 v≈0 不得产生巨值
    if w["cls"] in ("straight", "turn") and abs(vamp) >= STABLE_V_MIN:
        row["kappa_cmd"] = _f(wcmd / vamp, 3)
    row["bin"] = _bin_label(vcmd)
    if w["cls"] == "turn":
        row["side"] = "left" if wcmd > 0 else "right"
    if abs(vcmd) > STABLE_V_MIN and w["cls"] in ("turn", "straight"):
        row["g_v"] = _f(float(np.median(vbf)) / vcmd, 3)
    # g_ω 只在转弯/原地转向有定义：直行窗 ω_cmd 中值≈0，比值无意义（会炸量级）
    if w["cls"] in ("turn", "inplace") and abs(wcmd) > 1e-9:
        row["g_w"] = _f(float(np.median(waf)) / wcmd, 3)
    i0r = w.get("i0_raw", i0)
    if w["cls"] in ("turn", "inplace"):
        i0r = _raw_onset(wg, i0, STABLE_W_MIN)
        row["lag_ms"] = _f(_step_lag_ms(wg, wz_act, i0r, dt, 0.1, STABLE_W_MIN), 0)
    else:
        i0r = _raw_onset(vg, i0, STABLE_V_MIN)
        row["lag_ms"] = _f(_step_lag_ms(vg, vbx, i0r, dt), 0)
    if imu_wz is not None and w["cls"] in ("turn", "straight"):
        row["delta_psi_imu_deg"] = ctx["imu_integrate"](tq[ifit], tq[i1])

    cls = w["cls"]
    dpsi_fit = math.degrees(yawf[-1] - yawf[0])
    arc_fit = _arc_len(xf, yf)

    if cls == "straight":
        if abs(dpsi_fit) > 15.0:
            row["valid"], row["drop"] = False, "dpsi_gt_15"
            return row
        if arc_fit > 0.2:
            row["drift_psi_deg_per_m"] = _f(dpsi_fit / arc_fit, 3)
        if len(xf) >= 4:
            p0 = np.array([xf[0], yf[0]])
            p1 = np.array([xf[-1], yf[-1]])
            chord = p1 - p0
            cn = float(np.hypot(*chord))
            if cn > 1e-6:
                th = math.atan2(chord[1], chord[0])
                nx, ny = -math.sin(th), math.cos(th)
                ey = (xf - p0[0]) * nx + (yf - p0[1]) * ny
                row["lateral_rms_m"] = _f(float(np.sqrt(np.mean(ey ** 2))), 4)
                row["_lat_max"] = float(np.max(np.abs(ey)))
                row["lat_rate_m_per_10m"] = (
                    _f(row["_lat_max"] / arc_fit * 10.0, 3) if arc_fit >= 2.0 else None)
        if abs(vcmd) > 0.1:
            row["vy_rms_mps"] = _f(float(np.sqrt(np.mean(vby[ifit:i1 + 1] ** 2))), 4)
    elif cls == "turn":
        if abs(dpsi_fit) < 15.0:
            row["valid"], row["drop"] = False, "dpsi_lt_15"
            return row
        # 位姿零运动却出现大 Δψ = 定位航向跳变，不是执行转错。必须在符号判定
        # 之前拦：否则跳变方向错了就会被记成 curvature_sign_mismatch（假阳）。
        if max(abs(float(np.median(vbf))), abs(float(np.median(waf)))) < POSE_JUMP_ACT_MIN:
            row["valid"], row["drop"] = False, "pose_jump"
            return row
        # 符号先判：拟合失败（fit_rms）与符号反了的成因不同，先拦 fit 会把
        # 「转反了」误记成「轨迹不像圆」（160608 实测 3 个长转窗全被这样掩盖）。
        if np.sign(dpsi_fit) != np.sign(wcmd) and abs(wcmd) > 1e-9:
            # 整包命令/位姿符号关系本身混杂（mixed/unknown）时，窗级反号判定
            # 没有可靠口径（174226 实测：raw 口径看是反的，按物理口径其实同向，
            # 且该包摔倒使 yaw 反馈剧烈抖动）。剔除该窗并计数，不动用反号旗。
            if ctx.get("sign_relation") in ("mixed", "unknown"):
                row["valid"], row["drop"] = False, "sign_unverified"
                return row
            row["valid"], row["drop"] = False, "sign_mismatch"
            row["_sign_mismatch"] = True
            return row
        kc = row["kappa_cmd"]
        if kc is not None and abs(kc) > 1e-9 and abs(dpsi_fit) >= 15.0:
            fit = _circle_fit(xf, yf)
            if fit is None or fit[1] > 0.05:
                # 不整窗丢弃：Δψ、lag、g_w 仍然有效，只是半径不可信。
                # 半径留空并明示 RMS，由聚合侧跳过；丢掉整窗会把实测转量也一起藏起来。
                row["fit_rms_m"] = None if fit is None else _f(fit[1], 4)
                row["drop"] = "fit_rms"
                return row
            r, _rms = fit
            row["fit_rms_m"] = _f(_rms, 4)
            sign = 1.0 if dpsi_fit > 0 else -1.0
            k_act = sign / r
            row["kappa_act"] = _f(k_act, 4)
            row["R_m"] = _f(r, 3)
            # κ_vw 对照（滑移代理）
            m = np.abs(vbf) > STABLE_V_MIN
            if m.sum() >= 3:
                kvw = float(np.median(waf[m] / vbf[m]))
                row["kappa_vw"] = _f(kvw, 4)
    return row


# ============================ 聚合辅助 ============================

def _agg(rows, key, nd=3):
    return _f(_med([r.get(key) for r in rows]), nd)


def _reversals(tq, cmd, act, dt, min_hold_s, dead):
    """符号翻转事件（新指令稳定 ≥min_hold_s）。返回事件 dict 列表。"""
    n = len(cmd)
    hold = int(round(min_hold_s / dt))
    ev = []
    prev_sign = 0
    i = 0
    while i < n:
        if abs(cmd[i]) < dead:
            i += 1
            continue
        s = 1 if cmd[i] > 0 else -1
        seg_end = i
        while seg_end + 1 < n and (abs(cmd[seg_end + 1]) < dead or
                                   (cmd[seg_end + 1] > 0) == (s > 0)):
            seg_end += 1
        if (seg_end - i + 1) * dt >= min_hold_s and prev_sign != 0 and s != prev_sign:
            t0 = tq[i]
            j1 = min(n - 1, i + int(round(1.0 / dt)))
            target = float(np.median(cmd[i:j1 + 1]))
            if abs(target) > dead:
                lat = None
                for j in range(i, min(n, i + int(round(2.0 / dt)))):
                    if act[j] * s >= 0.9 * abs(target):
                        lat = (tq[j] - t0) * 1000.0
                        break
                j2 = min(n - 1, i + int(round(1.5 / dt)))
                seg = act[i:j2 + 1]
                opp = seg[seg * s < 0]
                opp_peak = float(np.max(np.abs(opp))) if opp.size else 0.0
                opp_dur = float(np.sum(seg * s < -0.02)) * dt
                j3 = min(n - 1, i + int(round(2.0 / dt)))
                over = float(np.max(act[i:j3 + 1] * s))
                ev.append({"latency_ms": lat, "opposite_residual": opp_peak,
                           "opposite_residual_dur_s": opp_dur,
                           "overshoot_pct": (over / abs(target) - 1.0) * 100.0
                           if abs(target) > dead else None})
        prev_sign = s
        i = seg_end + 1
    return ev


def _schmitt_cross_rate(a, dt, dead):
    """死区过零次数 / 时长(s) * 10。"""
    state = 0
    cnt = 0
    for x in a:
        if x > dead and state <= 0:
            cnt += 1
            state = 1
        elif x < -dead and state >= 0:
            cnt += 1
            state = -1
    dur = max(len(a) * dt, 1e-9)
    return cnt / dur * 10.0


# ============================ 主入口 ============================

def analyze_execution_quality(raw_frames, lim_frames, pose_tl, pose_source,
                              t_trial=None, map_pose_tl=None, imu_frames=None,
                              tilt_tl=None, z_tl=None, stand_times=(),
                              walk_times=(), goal_xy=None,
                              raw_goal_coords=False, opts=None):
    """执行质量指标。

    raw_frames / lim_frames : None=话题未录制；[]=录制但 0 帧；[(t,vx,vy,wz)]=绝对时间
    pose_tl      : [(t,x,y,yaw)]，仿真 GT / 真机 odom；用于短窗几何与速度
    pose_source  : "gt" | "odom" | "map"
    map_pose_tl  : map 系位姿（approach / goal loop）；None=不可用
    imu_frames   : [(t,wx,wy,wz,roll_deg,pitch_deg)]（/imu/data 优先）
    tilt_tl      : [(t,roll_deg,pitch_deg)]（GT 或 IMU 姿态）
    z_tl         : [(t,z)]（仿真 GT）
    stand_times / walk_times : 绝对时间事件（walk 值语义不可靠，不参与判定）
    goal_xy      : (x,y) map 系目标
    raw_goal_coords : 预留；False
    opts         : dict 覆盖 DEFAULT_OPTS

    返回 dict：schema 块 + `_windows`（CSV 行）+ `_notes`。
    """
    o = dict(DEFAULT_OPTS)
    o.update(opts or {})
    dt = float(o["grid_dt"])
    raw = _frames_array(raw_frames)
    lim = _frames_array(lim_frames)

    if not pose_tl:
        meta = {
            "cmd_source": "not_available", "cmd_selection_version": 1,
            "streams": {
                "raw": {"recorded": raw is not None, "n": 0 if raw is None else len(raw)},
                "limiter": {"recorded": lim is not None, "n": 0 if lim is None else len(lim)},
            },
            "pose_source": pose_source, "active_span_s": 0.0, "active_cmd_s": 0.0,
            "cmd_hz": None, "pose_hz": None, "imu_available": bool(imu_frames or tilt_tl),
            "coverage": {k: 0.0 for k in ("straight", "turn_left", "turn_right", "inplace", "reverse")},
            "n_windows": {k: 0 for k in ("straight", "turn_left", "turn_right", "inplace", "reverse")},
            "invalid_reasons": {k: 0 for k in _INVALID_KEYS},
        }
        return {"meta": meta, "flags": [], "_windows": [], "_notes": ["执行质量：无位姿时间线，跳过"]}

    t0 = float(t_trial if t_trial is not None else pose_tl[0][0])
    pose_end = float(pose_tl[-1][0] - t0)

    sel = select_cmd(raw, lim, t0)
    source = sel["source"]
    streams = sel["streams"]
    active_span = sel["active_span_s"]

    # 合并帧集上的 active_cmd_s（剔除 >0.5s 断供）
    act_s = 0.0
    parts = [a for a in (raw, lim) if a is not None and len(a)]
    if parts:
        merged = np.concatenate(parts, axis=0)
        merged = merged[np.argsort(merged[:, 0], kind="stable")]
        tr = merged[:, 0] - t0
        am = np.array([_is_active(*r[1:4]) for r in merged])
        ids = np.where(am)[0]
        if len(ids):
            a0, a1 = ids[0], ids[-1]
            for k in range(a0, a1):
                g = tr[k + 1] - tr[k]
                if g <= CMD_HOLD_S:
                    act_s += g

    pose_hz = None
    if len(pose_tl) >= 3:
        dts = np.diff([e[0] for e in pose_tl])
        dts = dts[dts > 1e-6]
        if dts.size:
            pose_hz = _f(1.0 / float(np.median(dts)), 1)

    meta = {
        "cmd_source": source,
        "cmd_selection_version": 1,
        "streams": streams,
        "pose_source": pose_source,
        "active_span_s": round(float(active_span), 2),
        "active_cmd_s": round(float(act_s), 2),
        "cmd_hz": None,
        "pose_hz": pose_hz,
        "imu_available": bool(imu_frames),
        "coverage": {k: 0.0 for k in ("straight", "turn_left", "turn_right", "inplace", "reverse")},
        "n_windows": {k: 0 for k in ("straight", "turn_left", "turn_right", "inplace", "reverse")},
        "invalid_reasons": {k: 0 for k in _INVALID_KEYS},
    }
    flags, notes = [], []

    if source == "limiter_died":
        ld = {"n": int(len(lim)) if lim is not None else 0}
        if lim is not None and len(lim):
            ld["first_t_rel_s"] = _f(lim[0, 0] - t0, 2)
            ld["last_t_rel_s"] = _f(lim[-1, 0] - t0, 2)
        ld["raw_n"] = 0 if raw is None else int(len(raw))
        if raw is not None and len(raw):
            ld["raw_last_t_rel_s"] = _f(raw[-1, 0] - t0, 2)
            act = raw[[_is_active(*r[1:4]) for r in raw]]
            ld["raw_active_span_s"] = _f(act[-1, 0] - act[0, 0], 2) if len(act) else 0.0
            ld["raw_v_max_mps"] = _f(float(np.max(np.hypot(raw[:, 1], raw[:, 2]))), 3)
            ld["raw_wz_max_radps"] = _f(float(np.max(np.abs(raw[:, 3]))), 3)
        notes.append("limiter 录制但不过门、raw 仍活 → 下发通道断（INFRA_FAIL，不算质量样本）")
        return {"meta": meta, "limiter_death": ld, "flags": flags,
                "_windows": [], "_notes": notes}

    if source == "not_available":
        notes.append("无可用命令流（raw/limiter 均未过门）——command 不可用，不算执行问题")
        return {"meta": meta, "flags": flags, "_windows": [], "_notes": notes}

    if source == "raw_fallback":
        flags.append("cmd_applied_proxy")
        notes.append("未录 /cmd_vel_limiter，响应指标以 raw 代理（不与 limiter 试次混算）")

    cmd_arr = lim if source == "limiter" else raw
    tq = np.arange(0.0, max(pose_end, 0.0) + dt * 0.5, dt)
    n = len(tq)

    # 选定流栅格（ZOH ≤0.5s，超时归零）
    idx = np.searchsorted(cmd_arr[:, 0] - t0, tq, side="right") - 1
    vg = np.zeros(n)
    wg = np.zeros(n)
    okc = idx >= 0
    iok = idx[okc]
    keep = (tq[okc] - (cmd_arr[iok, 0] - t0)) <= CMD_HOLD_S
    # 只保留「最近帧存在且未超保持时长」的格点；其余归零
    good = np.zeros(n, dtype=bool)
    good[okc] = keep
    src = idx[good]
    vg[good] = cmd_arr[src, 1]
    wg[good] = cmd_arr[src, 3]
    # raw 独立栅格（t_silence / limiter_delta 用）
    if raw is not None and len(raw):
        dts = np.diff(raw[:, 0])
        dts = dts[dts > 1e-6]
        meta["cmd_hz"] = _f(1.0 / float(np.median(dts)), 1) if dts.size else None
        if source == "limiter" and len(lim):
            dl = np.diff(lim[:, 0])
            dl = dl[dl > 1e-6]
            meta["cmd_hz"] = _f(1.0 / float(np.median(dl)), 1) if dl.size else None

    # 位姿栅格 + 速度。缺帧门随本包实际位姿频率自适应：部分试次 GT 录制被降频
    # （实测 21 包 1.9–8.9 Hz），固定 0.1 s 会把整窗判成 tf_gap（假 None）。
    max_gap = float(o["gap_sim_s"] if pose_source == "gt" else o["gap_real_s"])
    if pose_hz and pose_hz > 0.5:
        max_gap = max(max_gap, 2.2 / float(pose_hz))
    xg, yg, yawg, pok, pmaxgap = _pose_grid(pose_tl, tq, t0, max_gap)
    half = max(1, int(round((o["vel_win_s"] if o["vel_win_s"] else
                             (0.4 if pose_source == "gt" else 0.6)) / 2.0 / dt)))
    vbx, vby, wz_act = _vel_body(xg, yg, yawg, dt, half)
    # 命令/位姿符号口径对齐（见 FLIP_* 注释）。vbx/vby 由原始 yaw 算出（世界系与
    # 本体系同帧，前向/侧向分量本来就对）；被取反的只有航向增量与角速度。
    flip = _detect_cmd_pose_flip(wg, wz_act)
    if flip["flip"]:
        yawg = -yawg
        wz_act = -wz_act
        notes.append("命令 ω 与位姿航向整体反号（%d/%d 采样）：/cmd_vel_limiter 已由 "
                     "relay 取负（底盘口径），位姿为 nav z-down 口径，属真机栈构造性差异；"
                     "角量已统一为物理左为正" % (flip["n_neg"], flip["n"]))
    if flip["flip"]:
        rel = "opposite_normalized"
    elif flip["n"] < FLIP_MIN_SAMPLES:
        rel = "unknown"
    elif flip["n_neg"] <= (1.0 / 3.0) * flip["n"]:
        rel = "same"
    else:
        rel = "mixed"
    meta["cmd_pose_sign"] = {"relation": rel, "n_pairs": flip["n"],
                             "n_opposite": flip["n_neg"]}
    valid_pose = pok.copy()

    # IMU（可选）：Δψ 积分 + 倾角 + (真机) ω 交叉
    imu_dt = 1.0
    imu_integrate = lambda a, b: None  # noqa: E731
    imu_wz = None
    if imu_frames:
        at = np.asarray([e[0] for e in imu_frames], dtype=float) - t0
        gz = np.asarray([e[3] for e in imu_frames], dtype=float)
        imu_wz = gz
        dd = np.diff(at)
        dd = dd[dd > 1e-6]
        imu_dt = float(np.median(dd)) if dd.size else 1.0

        def imu_integrate(a, b):  # noqa: F811
            m = (at >= a) & (at <= b)
            if m.sum() < 2:
                return None
            return _f(math.degrees(float(np.trapz(gz[m], at[m]))), 2)

    # 倾角时间线（GT 或 IMU 姿态）
    tilt_t = tilt_v = None
    if tilt_tl:
        tilt_t = np.asarray([e[0] for e in tilt_tl], dtype=float) - t0
        tilt_v = np.asarray([math.hypot(e[1], e[2]) for e in tilt_tl], dtype=float)

    # trial 弧长 / 首末 0.5 m 剔除
    s_cum = np.zeros(n)
    for i in range(1, n):
        s_cum[i] = s_cum[i - 1] + math.hypot(xg[i] - xg[i - 1], yg[i] - yg[i - 1])
    total_arc = float(s_cum[-1])
    trim = total_arc >= SHORT_TRIAL_M
    if not trim:
        meta["invalid_reasons"]["short_trial"] = 1
    # 首末 0.5 m 只在该边界确实落在时间轴两端附近时才生效。长包里机器人常以
    # 长时间原地转向/蠕行收尾（p5_base_a：640 s 轨迹弧长仅 34.8 m，最后 0.5 m
    # 弧长对应 270 s），按弧长一刀切会把尾部所有窗判成 trim——静默丢指标。
    k0 = k1 = None
    trim_lead = trim_tail = False
    if trim:
        k0 = int(np.searchsorted(s_cum, TRIM_ARC_M, side="left"))
        k1 = int(np.searchsorted(s_cum, total_arc - TRIM_ARC_M, side="right")) - 1
        trim_lead = (tq[k0] - tq[0]) <= TRIM_EDGE_S
        trim_tail = (tq[-1] - tq[k1]) <= TRIM_EDGE_S
        if not (trim_lead or trim_tail):
            notes.append("首末 0.5 m 与 trial 两端时间相差过大（多腿长包/原地收尾），不做弧长裁剪")

    # 窗口
    wins, low_runs, seg = _segment_windows(vg, wg, dt)
    meta["invalid_reasons"]["low_speed_turn"] = int(low_runs)
    meta["segmentation"] = seg

    ctx = {"dt": dt, "tq": tq, "xg": xg, "yg": yg, "yawg": yawg,
           "vg": vg, "wg": wg, "vbx": vbx, "vby": vby, "wz_act": wz_act,
           "imu_wz": imu_wz, "imu_dt": imu_dt, "imu_integrate": imu_integrate,
           "sign_relation": rel}

    stand_rel = [t - t0 for t in stand_times]
    rows, csv_rows = [], []

    def _row_out(row):
        d = {k: v for k, v in row.items() if not k.startswith("_")}
        d = {k: v for k, v in d.items() if k != "lat_rate_m_per_10m"}
        return d

    for w in wins:
        i0, i1 = w["i0"], w["i1"]
        w["i0_raw"] = i0          # 未裁剪的段起点：阶跃时延要用它
        # 首末各剔 0.5 m 弧长（窗跨裁剪区时缩窗，不整窗丢弃）
        if trim_lead or trim_tail:
            if (trim_lead and i1 < k0) or (trim_tail and i0 > k1):
                meta["invalid_reasons"]["trim"] += 1
                continue
            if trim_lead:
                i0 = max(i0, min(k0, i1))
            if trim_tail:
                i1 = min(i1, max(k1, i0))
            min_keep = {"straight": 1.5, "turn": 2.0,
                        "inplace": 0.7, "reverse": 0.7}[w["cls"]]
            if (i1 - i0) * dt < min_keep - 1e-9:
                meta["invalid_reasons"]["trim"] += 1
                continue
            w = dict(w, i0=i0, i1=i1)
        # 位置有效性
        if not np.all(valid_pose[i0:i1 + 1]):
            meta["invalid_reasons"]["tf_gap"] += 1
            continue
        # stand 事件落在窗内：walk 无效
        if any(tq[i0] <= st <= tq[i1] for st in stand_rel):
            meta["invalid_reasons"]["mode_not_walk"] += 1
            continue
        # 真机倾角门
        if pose_source != "gt" and tilt_t is not None:
            m = (tilt_t >= tq[i0]) & (tilt_t <= tq[i1])
            if m.sum() >= 3 and float(np.median(tilt_v[m])) > float(o["tilt_gate_deg"]):
                meta["invalid_reasons"]["tilt_gate"] += 1
                continue
        row = _window_metrics(w, ctx)
        if row is None:
            continue
        drop = row.get("drop")
        if drop:
            drop_key = "sign_mismatch" if drop == "sign_mismatch" else drop
            if drop_key in meta["invalid_reasons"]:
                meta["invalid_reasons"][drop_key] += 1
            if drop == "sign_mismatch":
                flags.append("curvature_sign_mismatch")
            if not row.get("valid", True):
                continue
            # fit_rms：整窗保留（Δψ/lag/g_ω 仍有效），只是半径不可信；
            # 计数在 turn_radius.n_radius_unfit，不进 invalid_reasons（那专指剔窗）。
        # 速度箱（后退单列，不按正向箱）
        if w["cls"] == "reverse":
            row["bin"] = None
        rows.append(row)
        csv_rows.append(row)

    # 覆盖 / 窗数（按类别；turn 分左右）
    dur_of = lambda r: (r["t1_rel_s"] or 0.0) - (r["t0_rel_s"] or 0.0)  # noqa: E731
    cls_key = {"straight": "straight", "inplace": "inplace", "reverse": "reverse",
               "turn": None}
    cov_acc = {k: 0.0 for k in meta["coverage"]}
    n_acc = {k: 0 for k in meta["n_windows"]}
    for r in rows:
        if r["class"] == "turn":
            key = "turn_left" if r.get("side") == "left" else "turn_right"
        else:
            key = r["class"]
        if key in cov_acc:
            cov_acc[key] += dur_of(r)
            n_acc[key] += 1
    den = meta["active_cmd_s"]
    meta["coverage"] = {k: _f(v / den, 3) if den > 1e-9 else 0.0 for k, v in cov_acc.items()}
    meta["n_windows"] = n_acc

    if meta["invalid_reasons"].get("sign_unverified"):
        notes.append("命令/位姿符号关系整包为 %s，%d 个转窗反号无法核实，已剔除且不报曲率反号"
                     "（不确认方向就不下结论）"
                     % (rel, meta["invalid_reasons"]["sign_unverified"]))
    if meta["invalid_reasons"].get("pose_jump"):
        notes.append("%d 个转窗内位姿近乎零运动却出现大 Δψ，按定位航向跳变剔除（非执行转错）"
                     % meta["invalid_reasons"]["pose_jump"])

    # 零窗可解释性：有可用流、无任何剔除原因、也无反号剔除时，说明是判据本身没过
    if (not rows and source in ("limiter", "raw_fallback")
            and not any(meta["invalid_reasons"].values())
            and "curvature_sign_mismatch" not in flags):
        notes.append("有可用命令流但未检出稳定窗口（命令持续变化/未达最短稳定时长）"
                     f"——本试次不出几何指标，非计算失败"
                     f"（不足时长段 {seg['short_runs']} 个共 {seg['short_run_s']} s，"
                     f"死区/无效命令 {seg['other_s']} s）")

    # 真机 /imu/data 的 ωz 可能与位姿航向反号（MID360 倒装后经中继二次取反，
    # 12-18 实测 7 个 minipc 包 pose-vs-/imu/data 相关 −0.66…−0.97、/livox/imu +0.9…+1.0）。
    # 先按窗判整体符号关系：多数相反即视为该包 IMU 与位姿反号，交叉校验时取 +，
    # 否则会把纯硬件符号差误报成「定位可疑」。
    imu_pairs = [(r["delta_psi_imu_deg"], r.get("delta_psi_fit_deg"))
                 for r in rows
                 if r.get("delta_psi_imu_deg") is not None
                 and r.get("delta_psi_fit_deg") is not None
                 and abs(r["delta_psi_imu_deg"]) >= 2.0
                 and abs(r["delta_psi_fit_deg"]) >= 2.0]
    imu_flip = False
    if len(imu_pairs) >= 3:
        neg = sum(1 for a, b in imu_pairs if a * b < 0)
        if neg > 2 * (len(imu_pairs) - neg):
            imu_flip = True
            flags.append("imu_pose_sign_mismatch")
            notes.append("IMU ωz 与位姿航向反号（%d/%d 窗）：交叉校验改比同向差，"
                         "不据此报定位可疑" % (neg, len(imu_pairs)))

    # ---------- EQ-1 曲率 ----------
    cur_rows = [r for r in rows if r["class"] == "turn" and
                r.get("kappa_cmd") is not None and r.get("kappa_act") is not None]
    curvature = {}
    if cur_rows:
        errs = [r["kappa_act"] - r["kappa_cmd"] for r in cur_rows]
        curvature["by_bin"] = {}
        for lo, hi in BINS:
            lab = "[%g,%g)" % (lo, hi) if hi != 0.40 else "[0.3,0.4]"
            sel = [r for r in cur_rows if r.get("bin") == lab]
            if not sel:
                continue
            d = {}
            for sd in ("left", "right"):
                s2 = [r for r in sel if r.get("side") == sd]
                if s2:
                    e = [r["kappa_act"] - r["kappa_cmd"] for r in s2]
                    d[sd] = {"median_err_per_m": _f(float(np.median(e)), 4),
                             "p95_abs_err_per_m": _f(float(np.percentile(np.abs(e), 95)), 4),
                             "n": len(s2)}
            if d:
                curvature["by_bin"][lab] = d
        if not curvature["by_bin"]:
            del curvature["by_bin"]
        curvature["median_err_per_m"] = _f(float(np.median(errs)), 4)
        curvature["p95_abs_err_per_m"] = _f(float(np.percentile(np.abs(errs), 95)), 4)
        slip = [r["kappa_act"] - r["kappa_vw"] for r in cur_rows
                if r.get("kappa_vw") is not None]
        if slip:
            curvature["slip_proxy_per_m"] = _f(float(np.median(slip)), 4)

    # ---------- EQ-2 转弯半径 / 原地 / 弧线增益 ----------
    turn_rows = [r for r in rows if r["class"] == "turn"]
    turn_radius = {}
    unfit = [r for r in turn_rows if r.get("R_m") is None and r.get("fit_rms_m") is not None]
    if unfit:
        # 半径不可信的转窗：Δψ/g_ω/lag 仍计入 arc_gain，但半径统计跳过；
        # 显式报数目与 RMS，避免 KPI-2 悄悄少算还看不出原因。
        turn_radius["n_radius_unfit"] = len(unfit)
        turn_radius["unfit_fit_rms_m"] = _f(_med([r["fit_rms_m"] for r in unfit]), 4)
    rad = [r for r in turn_rows if r.get("R_m") is not None
           and r.get("kappa_cmd") is not None and abs(r["kappa_cmd"]) >= 0.3
           and abs(r.get("delta_psi_fit_deg") or 0.0) >= 30.0]
    if rad:
        by_bin = {}
        for lo, hi in BINS:
            lab = "[%g,%g)" % (lo, hi) if hi != 0.40 else "[0.3,0.4]"
            sel = [r for r in rad if r.get("bin") == lab]
            if not sel:
                continue
            d = {}
            for sd in ("left", "right"):
                s2 = [r for r in sel if r.get("side") == sd]
                if s2:
                    rs = [r["R_m"] for r in s2]
                    d[sd] = {"median_m": _f(float(np.median(rs)), 3),
                             "p05_m": _f(float(np.percentile(rs, 5)), 3),
                             "p95_m": _f(float(np.percentile(rs, 95)), 3),
                             "n": len(s2)}
            if d:
                by_bin[lab] = d
        if by_bin:
            turn_radius["by_bin"] = by_bin
        # 最小稳定半径：同箱 n≥3 才出
        best = None
        for lab in by_bin:
            rs = [r["R_m"] for r in rad if r.get("bin") == lab]
            if len(rs) < 3:
                continue
            cand = (min(rs), len(rs), float(np.percentile(rs, 5)), lab)
            if best is None or cand[0] < best[0]:
                best = cand
        if best is not None:
            turn_radius["min_observed_m"] = _f(best[0], 3)
            turn_radius["min_observed_n"] = best[1]
            turn_radius["min_observed_p05_m"] = _f(best[2], 3)
            turn_radius["min_observed_bin"] = best[3]
    ip = [r for r in rows if r["class"] == "inplace"]
    if ip:
        resid = []
        for r in ip:
            tend = r["t1_rel_s"] or 0.0
            m = (tq >= tend) & (tq <= tend + 1.0)
            if m.any():
                resid.append(float(np.median(np.abs(wz_act[m]))))
        turn_radius["inplace"] = {
            "gain": _agg([r for r in ip if r.get("g_w") is not None], "g_w"),
            "lag_ms": _agg([r for r in ip if r.get("lag_ms") is not None], "lag_ms", 0),
            "residual_wz_1s": _f(_med(resid), 4) if resid else None,
            "n": len(ip),
        }
    if turn_rows:
        g = turn_radius.setdefault("arc_gain", {})
        g["g_v"] = _agg([r for r in turn_rows if r.get("g_v") is not None], "g_v")
        g["g_w"] = _agg([r for r in turn_rows if r.get("g_w") is not None], "g_w")
        g["lag_ms"] = _agg([r for r in turn_rows if r.get("lag_ms") is not None], "lag_ms", 0)
        g["n"] = len(turn_rows)
    if not turn_radius:
        turn_radius = None

    # ---------- EQ-3 / EQ-4 直线 ----------
    st_rows = [r for r in rows if r["class"] == "straight"]
    straight = {}
    if st_rows:
        dr = [r for r in st_rows if r.get("drift_psi_deg_per_m") is not None]
        if dr:
            straight["by_bin"] = {}
            for lo, hi in BINS:
                lab = "[%g,%g)" % (lo, hi) if hi != 0.40 else "[0.3,0.4]"
                sel = [r for r in dr if r.get("bin") == lab]
                if not sel:
                    continue
                straight["by_bin"][lab] = {
                    "heading_drift_deg_per_m":
                        _f(_med([r["drift_psi_deg_per_m"] for r in sel]), 3),
                    "n": len(sel),
                }
            if not straight["by_bin"]:
                del straight["by_bin"]
            straight["heading_drift_deg_per_m"] = _f(
                float(np.median([r["drift_psi_deg_per_m"] for r in dr])), 3)
        sgn = 1.0 if imu_flip else -1.0
        imu_d = [r["delta_psi_imu_deg"] + sgn * (r.get("delta_psi_fit_deg") or 0.0)
                 for r in st_rows if r.get("delta_psi_imu_deg") is not None]
        if imu_d:
            straight["imu_heading_diff_max_deg"] = _f(max(abs(x) for x in imu_d), 2)
            if max(abs(x) for x in imu_d) > float(o["imu_diff_deg"]):
                flags.append("localization_suspect")
        lat = [r["lateral_rms_m"] for r in st_rows if r.get("lateral_rms_m") is not None]
        if lat:
            straight["lateral_rms_m"] = _f(float(np.median(lat)), 4)
            straight["lateral_rms_n"] = len(lat)
        lr = [r["lat_rate_m_per_10m"] for r in st_rows if r.get("lat_rate_m_per_10m") is not None]
        if lr:
            straight["lat_rate_m_per_10m"] = _f(float(np.median(lr)), 3)
            straight["lat_rate_n"] = len(lr)
        vy = [r["vy_rms_mps"] for r in st_rows if r.get("vy_rms_mps") is not None]
        if vy:
            straight["slip_vy_rms_mps"] = _f(float(np.median(vy)), 4)

    # ---------- EQ-5 速度跟踪 ----------
    speed = {}
    fwd = [r for r in rows if r["class"] in ("straight", "turn") and
           r.get("v_cmd") is not None and r["v_cmd"] > STABLE_V_MIN and
           r.get("v_act") is not None]
    if fwd:
        by_bin = {}
        for lo, hi in BINS:
            lab = "[%g,%g)" % (lo, hi) if hi != 0.40 else "[0.3,0.4]"
            sel = [r for r in fwd if r.get("bin") == lab]
            if not sel:
                continue
            e = [(r["v_act"] / r["v_cmd"] - 1.0) * 100.0 for r in sel]
            by_bin[lab] = {"err_pct": _f(float(np.median(e)), 1), "n": len(sel)}
        if by_bin:
            speed["by_bin"] = by_bin
    # 后退单列
    rev_rows = [r for r in rows if r["class"] == "reverse" and
                r.get("v_cmd") is not None and r.get("v_act") is not None]
    if rev_rows:
        e = [(r["v_act"] / r["v_cmd"] - 1.0) * 100.0 for r in rev_rows]
        speed["reverse"] = {"err_pct": _f(float(np.median(e)), 1), "n": len(rev_rows)}
    # 阶跃上升时间（10%→90%），按目标速度箱
    rise = {}
    if n > 10:
        dv = np.diff(vg)
        for i in np.where(np.abs(dv) >= 0.1)[0]:
            if i < 2 or i + int(round(1.5 / dt)) >= n:
                continue
            if np.sign(vg[i + 1]) != np.sign(vg[i]):
                continue
            newlev = float(np.median(vg[i + 1:i + 1 + int(round(1.0 / dt))]))
            if abs(newlev) < STABLE_V_MIN:
                continue
            if float(np.ptp(vg[i + 1:i + 1 + int(round(1.0 / dt))])) > RANGE_TOL:
                continue
            base = float(np.median(vbx[max(0, i - int(round(1.0 / dt))):i]))
            j0 = i + 1
            seg = vbx[j0:j0 + int(round(3.0 / dt))]
            if len(seg) < 5:
                continue
            lo_th = base + 0.1 * (newlev - base)
            hi_th = base + 0.9 * (newlev - base)

            def cross(th):
                for k, x in enumerate(seg):
                    if (newlev > base and x >= th) or (newlev < base and x <= th):
                        return k
                return None
            a, b = cross(lo_th), cross(hi_th)
            if a is not None and b is not None and b >= a:
                lab = _bin_label(newlev)
                if lab:
                    rise.setdefault(lab, []).append((b - a) * dt * 1000.0)
    for lab, v in rise.items():
        speed.setdefault("by_bin", {}).setdefault(lab, {})["rise_ms"] = _f(float(np.median(v)), 0)
        speed["by_bin"][lab]["rise_n"] = len(v)

    # ---------- EQ-8 方向一致性 ----------
    direction = {}
    if fwd:
        by_bin = {}
        for lo, hi in BINS:
            lab = "[%g,%g)" % (lo, hi) if hi != 0.40 else "[0.3,0.4]"
            d = {}
            for cname, ckey in (("straight", "straight"),
                                ("turn_left", "turn"), ("turn_right", "turn")):
                sel = [r for r in fwd if r.get("bin") == lab and
                       r["class"] == ckey and
                       (cname == "straight" or r.get("side") == cname.split("_")[1])]
                if not sel:
                    continue
                d[cname] = {
                    "exec_vx_slope": _f(_med([r["v_act"] / r["v_cmd"] for r in sel]), 2),
                    "exec_wz_slope": _f(_med([r["w_act"] / r["w_cmd"] for r in sel
                                              if r.get("w_cmd") and abs(r["w_cmd"]) > 0.02]), 2),
                    "lag_ms": _f(_med([r["lag_ms"] for r in sel if r.get("lag_ms") is not None]), 0),
                    "n": len(sel),
                }
            if d:
                by_bin[lab] = d
        if by_bin:
            direction["by_bin"] = by_bin
    nr = 0
    for r in fwd:
        if r.get("v_cmd") and abs(r["v_cmd"]) > 0.1 and r.get("v_act") is not None \
                and abs(r["v_act"]) <= 0.02:
            nr += 1
        elif r["class"] == "turn" and r.get("w_cmd") and abs(r["w_cmd"]) > 0.1 \
                and r.get("w_act") is not None and abs(r["w_act"]) <= 0.02:
            nr += 1
    direction["no_response_windows"] = nr

    # 接口反号：系统性 v_act/v_cmd < -0.5（≥3 窗）
    ratios = [r["v_act"] / r["v_cmd"] for r in fwd if r.get("v_cmd")]
    if len(ratios) >= 3 and float(np.median(ratios)) < -0.5:
        flags.append("interface_sign")

    # ---------- EQ-7 摆动 ----------
    oscillation = {}
    if st_rows:
        # 中心差分速度在窗首尾会“看到”相邻机动 → 过零检测按半窗内缩，避免边界伪穿越
        hv = max(1, int(round((o["vel_win_s"] if o["vel_win_s"] else
                               (0.4 if pose_source == "gt" else 0.6)) / 2.0 / dt)))
        rates_a, rates_c, p95a = [], [], []
        for r in st_rows:
            a0 = int(round(r["t0_rel_s"] / dt)) + hv
            a1 = int(round(r["t1_rel_s"] / dt)) - hv
            if a1 - a0 < 5:
                a0 = int(round(r["t0_rel_s"] / dt))
                a1 = int(round(r["t1_rel_s"] / dt))
            wa = _moving_avg(wz_act[a0:a1 + 1], 5)
            wc = _moving_avg(wg[a0:a1 + 1], 5)
            rates_a.append(_schmitt_cross_rate(wa, dt, DEAD_W))
            rates_c.append(_schmitt_cross_rate(wc, dt, DEAD_W))
            p95a.append(float(np.percentile(np.abs(wa), 95)))
        oscillation["wz_zero_cross_per_10s"] = _f(float(np.median(rates_a)), 2)
        oscillation["wz_zero_cross_cmd_per_10s"] = _f(float(np.median(rates_c)), 2)
        oscillation["wz_p95_radps"] = _f(float(np.median(p95a)), 3)
        cmd_p95 = []
        for r in st_rows:
            a0 = int(round(r["t0_rel_s"] / dt))
            a1 = int(round(r["t1_rel_s"] / dt))
            cmd_p95.append(float(np.percentile(np.abs(wg[a0:a1 + 1]), 95)))
        oscillation["wz_cmd_p95_radps"] = _f(float(np.median(cmd_p95)), 3)
        if tilt_t is not None:
            vals = []
            for r in st_rows:
                m = (tilt_t >= r["t0_rel_s"]) & (tilt_t <= r["t1_rel_s"])
                vals.extend(tilt_v[m].tolist())
            if len(vals) >= 5:
                vals = np.asarray(vals)
                oscillation["tilt_rms_deg"] = _f(float(np.sqrt(np.mean(vals ** 2))), 2)
                oscillation["tilt_p95_deg"] = _f(float(np.percentile(vals, 95)), 2)
    if z_tl:
        zt = np.asarray([e[0] for e in z_tl], dtype=float) - t0
        zv = np.asarray([e[1] for e in z_tl], dtype=float)
        m = (zt >= 0) & (zt <= pose_end)
        if m.sum() >= 2:
            oscillation["z_peak_peak_m"] = _f(float(np.ptp(zv[m])), 3)
    if goal_xy is not None and map_pose_tl:
        gx, gy = goal_xy
        mt = np.asarray([e[0] for e in map_pose_tl], dtype=float) - t0
        mx = np.asarray([e[1] for e in map_pose_tl], dtype=float)
        my = np.asarray([e[2] for e in map_pose_tl], dtype=float)
        myaw = np.unwrap(np.asarray([e[3] for e in map_pose_tl], dtype=float))
        d = np.hypot(mx - gx, my - gy)
        near = d < 1.5
        if near.sum() >= 2:
            turns = float(np.sum(np.abs(np.diff(myaw[near]))))
            oscillation["goal_loop_flag"] = bool(math.degrees(turns) > 360.0)

    # ---------- EQ-9 换向 ----------
    reversal = {}
    for ax, cmd_series, act_series, unit in (
            ("v", vg, vbx, "mps"), ("wz", wg, wz_act, "radps")):
        ev = _reversals(tq, cmd_series, act_series, dt, 0.5, 0.05)
        if not ev:
            reversal[ax] = None
            continue
        reversal[ax] = {
            "latency_ms": _f(_med([e["latency_ms"] for e in ev]), 0),
            "opposite_residual_" + unit: _f(_med([e["opposite_residual"] for e in ev]), 3),
            "opposite_residual_dur_s": _f(_med([e["opposite_residual_dur_s"] for e in ev]), 2),
            "overshoot_pct": _f(_med([e["overshoot_pct"] for e in ev]), 1),
            "n": len(ev),
        }

    # ---------- EQ-10 进站减速 ----------
    approach = None
    if goal_xy is not None and map_pose_tl:
        gx, gy = goal_xy
        mt = np.asarray([e[0] for e in map_pose_tl], dtype=float) - t0
        mx = np.asarray([e[1] for e in map_pose_tl], dtype=float)
        my = np.asarray([e[2] for e in map_pose_tl], dtype=float)
        md = np.hypot(mx - gx, my - gy)
        # 距目标 ≤2 m 的最后一连续段
        near = md <= 2.0
        runs = []
        k = 0
        while k < len(near):
            if not near[k]:
                k += 1
                continue
            k2 = k
            while k2 + 1 < len(near) and near[k2 + 1]:
                k2 += 1
            runs.append((k, k2))
            k = k2 + 1
        if runs:
            segs = []
            for k0, k1 in runs:
                if (mt[k1] - mt[k0]) < 1.0:
                    continue
                # 该段映射到栅格上的 v_act
                dseg = md[k0:k1 + 1]
                tseg = mt[k0:k1 + 1]
                vq = np.array([_interp_val(t, tq, np.where(np.isfinite(vbx), vbx, 0.0), 0.5)
                               or 0.0 for t in tseg])
                if not vq.any():
                    continue
                vmax = float(np.max(np.abs(vq)))
                if vmax < 0.05:
                    continue
                pk = int(np.argmax(np.abs(vq)))
                # 峰值后首次跌破 0.9×峰值 → 减速起点
                ds = None
                for j in range(pk, len(vq)):
                    if abs(vq[j]) < 0.9 * vmax:
                        ds = j
                        break
                if ds is None:
                    continue
                dec = np.abs(vq[ds:])
                tw = max(1, int(round(1.0 / (np.median(np.diff(tseg)) if len(tseg) > 1 else 0.1))))
                pdec = 0.0
                for j in range(0, len(vq) - tw, max(1, tw // 2)):
                    dvdt = (vq[j] - vq[j + tw]) / (tseg[j + tw] - tseg[j])
                    pdec = max(pdec, dvdt)
                segs.append({
                    "dist": float(dseg[ds]),
                    "decel": float(pdec),
                    "t0": float(tseg[ds]),
                    "t": tseg[ds:] - tseg[ds],
                    "v": dec,
                })
            if segs:
                # 统一重采样到 0.1 s 网格（map 时间线可能 50 Hz），止于停稳后 0.5 s
                grids = []
                for s in segs:
                    tstop = None
                    for j in range(len(s["v"])):
                        if abs(s["v"][j]) < STOP_V_EPS:
                            tstop = s["t"][j]
                            break
                    tmax = (tstop + 0.5) if tstop is not None else s["t"][-1]
                    grids.append((np.arange(0.0, tmax + 1e-9, 0.1), s))
                L = max(len(g) for g, _s in grids)
                prof = []
                for idx in range(L):
                    vals = []
                    for g, s in grids:
                        if idx < len(g):
                            vals.append(float(np.interp(g[idx], s["t"], s["v"])))
                    if vals:
                        prof.append([round(idx * 0.1, 1), _f(float(np.median(vals)), 3)])
                approach = {
                    "decel_start_dist_m": _f(_med([s["dist"] for s in segs]), 2),
                    "peak_decel_mps2": _f(_med([s["decel"] for s in segs]), 3),
                    "max_decel_cfg": _f(o["max_decel_cfg"], 3) if o["max_decel_cfg"] is not None
                    else (_f(0.25, 3) if pose_source == "gt" else None),
                    "max_decel_source": "param_snapshot" if o["max_decel_cfg"] is not None
                    else ("default" if pose_source == "gt" else "default"),
                    "v_profile": prof,
                    "n_windows": len(segs),
                }

    # ---------- EQ-6 停止事件 ----------
    stop = _stop_block(tq, vg, wg, vbx, raw, t0, pose_end, stand_times, pose_source, o)

    # ---------- limiter_delta ----------
    limiter_delta = {"clip_frac": None, "silence_zero_events": 0, "invert_applied": None}
    if source == "limiter" and raw is not None and len(raw) and len(lim):
        j = 0
        diffs = 0
        m = 0
        for t, vx, vy, wz in lim:
            while j + 1 < len(raw) and abs(raw[j + 1, 0] - t) <= abs(raw[j, 0] - t):
                j += 1
            if abs(raw[j, 0] - t) <= 0.1:
                m += 1
                if max(abs(vx - raw[j, 1]), abs(vy - raw[j, 2]), abs(wz - raw[j, 3])) > 1e-3:
                    diffs += 1
        limiter_delta["clip_frac"] = _f(diffs / m, 3) if m else None
        # raw 沉默（>0.5s 无帧）时 limiter 是否补零帧
        rt = raw[:, 0]
        gaps = np.where(np.diff(rt) > SILENCE_S)[0]
        cnt = 0
        for g in gaps:
            a, b = rt[g], rt[g + 1]
            m2 = (lim[:, 0] >= a) & (lim[:, 0] <= b)
            if m2.any():
                sub = lim[m2]
                if np.any(np.max(np.abs(sub[:, 1:4]), axis=1) < STOP_V_EPS):
                    cnt += 1
        # 尾部沉默：最后一条 raw 之后 limiter 补零帧
        if len(lim) and rt[-1] + SILENCE_S < lim[-1, 0]:
            sub = lim[lim[:, 0] > rt[-1]]
            if np.any(np.max(np.abs(sub[:, 1:4]), axis=1) < STOP_V_EPS):
                cnt += 1
        limiter_delta["silence_zero_events"] = int(cnt)

    # 指令饱和（wz 贴上限）——只作强度输出，不按「碰一下上限」打旗。
    # 0.4 rad/s 既是 MPPI wz_max 也是 RotationShim 巡航角速度，只要该试次需要
    # 转向，命令就必然贴上限（12-18 全库按 ≥5% 帧判定时 157/159 命中，旗标失去
    # 区分度）。改为在活跃帧上算占比与最长连续段，只有饱和主导（>50%）才打旗；
    # 104719 那类尾段旋转（46%、3.3 s）留在 cmd_saturation 块里，归因时可直接引。
    cmd_sat = None
    if source in ("limiter", "raw_fallback") and len(cmd_arr):
        w_abs = np.abs(cmd_arr[:, 3])
        v_abs = np.max(np.abs(cmd_arr[:, 1:3]), axis=1)
        act_cmd = (v_abs > V2_EPS) | (w_abs > V2_EPS)   # 原地转向只有 ω，不能只看 v
        if act_cmd.any():
            sat = w_abs >= float(o["wz_sat_radps"])
            frac = float((sat & act_cmd).sum()) / float(act_cmd.sum())
            dts = np.diff(cmd_arr[:, 0])
            med = float(np.median(dts[dts > 1e-6])) if (dts > 1e-6).any() else 0.1
            best = cur = 0.0
            for k in range(len(w_abs)):
                if not sat[k]:
                    cur = 0.0
                elif k and dts[k - 1] <= CMD_HOLD_S:
                    cur += float(dts[k - 1])              # 连续段累加
                else:
                    cur = med                             # 新段（含首帧/断供后）
                best = max(best, cur)
            lvl = ("dominant" if frac >= 0.5 else
                   "partial" if (frac >= 0.2 or best >= 3.0) else "none")
            cmd_sat = {"frac_active": _f(frac, 3),
                       "longest_run_s": _f(best, 2),
                       "cap_radps": float(o["wz_sat_radps"]),
                       "level": lvl}
            # 打旗只认「长时贴上限」：p6 turn1-8 这类原地转向试次命令本来就一直在
            # 0.4 巡航值上，占比必然 dominant，占比打旗等于给正常动作打旗。
            if lvl == "dominant" and best >= SAT_FLAG_RUN_S:
                flags.append("cmd_saturation")
    # stand 与命令活跃重叠（观测量，非违规判定）：只有「stand 时刻命令仍非零」这一事实，
    # 无法从包里区分本试次终态停止 / 手动打断 / 并发试次 burst，故不叫 violation。
    if stand_times:
        for st in stand_times:
            vv = _interp_val(st - t0, tq, vg, max_gap=0.3)
            ww = _interp_val(st - t0, tq, wg, max_gap=0.3)
            if vv is not None and ww is not None and (abs(vv) > V2_EPS or abs(ww) > V2_EPS):
                flags.append("stand_during_motion")
                break

    out = {"meta": meta}
    if limiter_delta["clip_frac"] is not None or limiter_delta["silence_zero_events"]:
        out["limiter_delta"] = limiter_delta
    if cmd_sat is not None and cmd_sat["level"] != "none":
        out["cmd_saturation"] = cmd_sat
    if curvature:
        out["curvature"] = curvature
    if turn_radius:
        out["turn_radius"] = turn_radius
    if straight:
        out["straight"] = straight
    if speed:
        out["speed"] = speed
    out["direction"] = direction
    if stop:
        out["stop"] = stop
    if oscillation:
        out["oscillation"] = oscillation
    if reversal:
        out["reversal"] = reversal
    if approach:
        out["approach"] = approach
    out["flags"] = sorted(set(flags))
    out["_windows"] = csv_rows
    out["_notes"] = notes
    return out


# ============================ EQ-6 ============================

def _stop_block(tq, vg, wg, vbx, raw, t0, pose_end, stand_times, pose_source, o):
    dt = float(tq[1] - tq[0]) if len(tq) > 1 else GRID_DT
    n = len(tq)
    zero = (np.abs(vg) < STOP_V_EPS) & (np.abs(wg) < STOP_V_EPS)
    # 首个有效命令起点之后的零段才算停止事件
    first_act = None
    for i in range(n):
        if _is_active(vg[i], 0.0, wg[i]):
            first_act = i
            break
    if first_act is None:
        return None

    cands = []
    i = first_act
    while i < n:
        if not zero[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and zero[j + 1]:
            j += 1
        if (j - i) * dt >= STOP_SUSTAIN_S - 1e-9:
            cands.append((float(tq[i]), "zero_cmd"))
        i = j + 1

    # raw 沉默事件（含尾静默）
    if raw is not None and len(raw):
        rt = raw[:, 0] - t0
        for a, b in zip(rt, rt[1:]):
            if b - a > SILENCE_S:
                cands.append((float(a), "silence"))
        if pose_end - rt[-1] > SILENCE_S:
            cands.append((float(rt[-1]), "silence"))

    if not cands:
        return None
    cands.sort()
    # 0.5 s 内聚类（zero_cmd 与 silence 同一次停车 → both）
    events = []
    for t, typ in cands:
        if events and t - events[-1]["t0"] <= 0.5:
            e = events[-1]
            e["types"].add(typ)
            e["t0"] = min(e["t0"], t)
        else:
            events.append({"t0": t, "types": {typ}})

    stand_rel = [s - t0 for s in stand_times]
    vact = np.where(np.isfinite(vbx), vbx, 0.0)
    out_events = []
    for e in events:
        t0e = e["t0"]
        typ = "both" if len(e["types"]) == 2 else next(iter(e["types"]))
        with_stand = any(t0e - 0.5 <= st <= t0e + 5.0 for st in stand_rel)
        res = {}
        for k in (0, 1, 2, 3):
            res["residual_%ds" % k] = _interp_val(t0e + k, tq, vact, max_gap=0.5)
        # 停止时延：|v|<0.05 持续 0.5 s
        lat = None
        need2 = max(1, int(round(0.5 / dt)))
        for i in range(max(0, int(round(t0e / dt))), n - need2):
            if np.all(np.abs(vact[i:i + need2 + 1]) < STOP_LAT_V):
                lat = (tq[i] - t0e) * 1000.0
                break
        surge = None
        m = (tq >= t0e + SURGE_SKIP_S) & (tq <= t0e + SURGE_WIN_S)
        if m.any():
            surge = _f(float(np.max(np.abs(vact[m]))), 3)
        rec = {"t0_type": typ, "with_stand_mode": bool(with_stand)}
        rec.update({k: _f(v, 3) for k, v in res.items()})
        rec["latency_ms"] = _f(lat, 0)
        rec["post_stop_surge_v"] = surge
        out_events.append(rec)

    # 绑定：最后一个带 stand 的事件；没有则最后一个
    bind = None
    for idx in range(len(out_events) - 1, -1, -1):
        if out_events[idx]["with_stand_mode"]:
            bind = idx
            break
    if bind is None:
        bind = len(out_events) - 1

    blk = {"bound_event_index": bind, "events": out_events}
    r3 = out_events[bind].get("residual_3s")
    if r3 is None:
        blk["verdict"] = "INSUFFICIENT"
        blk["verdict_reason"] = "bound 事件 +3s 无可测速度（超出位姿/栅格覆盖）"
    elif pose_source == "gt":
        if r3 > GT_STOP_FAIL_V:
            blk["verdict"] = "FAIL"
            blk["verdict_reason"] = ("仿真 GT +3s 残余 %.3f > %.3f m/s（P6 硬口径）"
                                     % (r3, GT_STOP_FAIL_V))
        else:
            blk["verdict"] = "PASS"
            blk["verdict_reason"] = "仿真 GT +3s 残余 ≤ 0.055 m/s"
    else:
        if r3 > GT_STOP_FAIL_V:
            blk["verdict"] = "WARN"
            blk["verdict_reason"] = "真机 +3s 残余 > 0.055 m/s（待基线标定，先降级 WARN）"
        else:
            blk["verdict"] = "PASS"
            blk["verdict_reason"] = "估计位姿 +3s 残余 ≤ 0.055 m/s（真机口径未标定）"
    return blk
