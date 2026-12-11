#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""loc_health_replay.py — 定位健康状态机（P0 / Δ3 / Δ4）离线回放与阈值标定。

科学问题（Δ1）：不接 ROS、不启 sim，仅用 2026-12-10 百点耐久批的 navsim report
目录，能否离线复现 plan v4 §4.1–§4.4 的状态机，并给出 Δ3 两个检测器与 Δ4 静止
判据的阈值？工具本身同时是 D7 回放测试的底座（同一套判据跑历史数据）。

用法（双用：单条命令、help 即文档）：
  python3 tools/loc_health_replay.py \
      --reports F1/tools/navsim/state/loop/exp_20261210_113514/server_reports
  python3 tools/loc_health_replay.py --reports <dir> --calibrate    # 只打印阈值分布
  python3 tools/loc_health_replay.py --reports <dir> --trial 130551 --verbose
  python3 tools/loc_health_replay.py --reports <dir> --no-init-ok   # 复现 v4 原文 UNKNOWN 缺口
  python3 tools/loc_health_replay.py --reports <dir> --json /tmp/d1.json

回放口径（只读；不改数据、不写产品代码）：
  - 时钟：confidence/cmd_vel 是 wall_t，odometry 是 sim_t。两段 sim 会话（13:12
    重启 sim 前后）各自一个常量 C，由「odom 台阶时刻 ↔ confidence 变化时刻」匹配
    标定：C1=1796627.72、C2=1802452.74。排查档 §8.2 的 1796628.71 比实测高 1.0 s
    （首行/发点锚定偏差），本工具用实测值；1.0 s 平移不改变任何机制结论。
  - attempt：confidence.csv 的 fitness「值变化」行即一次 ICP 尝试（10 Hz 采样，
    尝试节拍 ~2.45 s ⇒ 0.42 次/s）。G1 target-empty 拒收不产生 fitness 变化
    （本仓 :1079 提前 return），G2 void 不产生新扫描——离线不可见，见局限。
  - Δ3(a) 物理不可能：任意 0.6 s 窗内 /Odometry 净位移 > v_max·W + margin
    （默认 0.5·0.6+0.10=0.40 m）。
  - Δ3(b) 幽灵运动：cmd 静默 ≥2.5 s 后，1.0 s 窗内 /Odometry 净位移 > 0.20 m。
    整条序列无任何有令行 ⇒ 按「未知」处理（不判幽灵、不判 cmd-still）：8 个零
    cmd 行试次全是失败试次（nav2 未发令），但日志缺失与真无令离线不可分。
  - Δ4 静止：still_odom（v4 原判据，1 s 窗净 ≤0.05 / 路径 ≤0.10 / ≥8 样本 /
    新鲜 ≤0.5 s）OR still_cmd（cmd 静默 ≥2.5 s + odom 新鲜）。单用 odom 会被
    幽灵运动卡死（130732 仅 10% 可用），单用 cmd 会被「nav2 发令但车被门卡住」
    （125333）卡死；OR 两者都覆盖。cmd 否决保持默认关闭（125333 若开否决反而
    永远不恢复）。

输出：逐试次状态迁移表（DEGRADED/LOST 时刻、首个拒收→DEGRADED 时延、恢复窗是否
可用），成功试次误报计数，失败试次覆盖表，检测器阈值余量，DEGRADED/LOST 后耐心窗
内 debounced still 的可用率（odom/cmd/either，Δ4 选型依据）；`--json` 落盘全量。

局限（诚实声明，写进 Δ1 报告）：
  - 健康逻辑全程不使用 GT；GT 只在本工具外的人工对照里出现。
  - 无姿态通道：Δ4 的「倾倒保护」（roll/pitch ≤30° 才允许恢复）无法离线验证，
    只能留作运行时旁路，需 sim 冒烟覆盖。
  - cmd_vel 只有「有令」行，无 20 Hz 零速串；整条序列缺失按未知处理（见上），
    个别时刻缺失按「最近一次有令 + 2.5 s」判静默。真机若持续发零速串，行为不变。
  - 130732 等冻结态里，1 s still_odom 窗可能瞬时为真（幽灵运动中 LIO 短暂停顿），
    故恢复前建议 still 连续保持 1 s（--still-debounce），本工具按此计算恢复窗。
"""

import argparse
import bisect
import glob
import json
import math
import os
import sys

# 两段 sim 会话的 wall→sim 常量（由 odom 台阶与 confidence 变化联合标定，见头注）
CLOCK_SESSION1 = 1796627.72
CLOCK_SESSION2 = 1802452.74

CMD_V_ACTIVE = 0.05     # m/s：|vx|/|vy| 超过视为有令
CMD_W_ACTIVE = 0.10     # rad/s：|wz| 超过视为有令


class Series:
    """等间隔时间序列 (t, x, y)，按时间升序。"""

    def __init__(self, rows):
        self.t = [r[0] for r in rows]
        self.x = [r[1] for r in rows]
        self.y = [r[2] for r in rows]

    def __len__(self):
        return len(self.t)

    def span(self, t0, t1):
        # 闭区间 [t0, t1]：上界用 bisect_right，把端点样本 t1 计入。原先用
        # bisect_left 会漏掉 t1 这一拍（10 Hz 下等于窗口少 0.1 s），与标定口径不符。
        lo = bisect.bisect_left(self.t, t0)
        hi = bisect.bisect_right(self.t, t1)
        return lo, hi

    def net(self, t0, t1):
        lo, hi = self.span(t0, t1)
        if hi - lo < 2:
            return 0.0
        return math.hypot(self.x[hi - 1] - self.x[lo], self.y[hi - 1] - self.y[lo])

    def path(self, t0, t1):
        lo, hi = self.span(t0, t1)
        s = 0.0
        for i in range(lo + 1, hi):
            s += math.hypot(self.x[i] - self.x[i - 1], self.y[i] - self.y[i - 1])
        return s

    def last_sample(self, t):
        i = bisect.bisect_right(self.t, t) - 1
        if i < 0:
            return None
        return self.t[i]

    def max_window_net(self, window):
        """max over samples t of net(t-window, t)；返回 (value, t)。性能 O(n log n)。"""
        best, bt = 0.0, None
        for i in range(1, len(self.t)):
            t = self.t[i]
            lo, hi = self.span(t - window, t)
            if hi - lo < 2:
                continue
            v = math.hypot(self.x[hi - 1] - self.x[lo], self.y[hi - 1] - self.y[lo])
            if v > best:
                best, bt = v, t
        return best, bt


class Trial:
    def __init__(self, path, threshold_fitness, clock_override=None):
        self.path = path
        self.tag = os.path.basename(path.rstrip('/'))[-6:]
        with open(os.path.join(path, 'result.json')) as f:
            self.result = json.load(f)
        self.success = bool(self.result.get('metrics', {}).get('success'))
        with open(os.path.join(path, 'timeseries.json')) as f:
            ts = json.load(f)
        od_rows = [(r[0], r[1], r[2]) for r in ts['odometry']['rows']]
        if len(od_rows) < 2:
            raise ValueError('empty odometry')
        cf = ts['confidence']['rows']
        if not cf:
            raise ValueError('empty confidence')
        # sim_t 在 13:12 重启后从 0 重计，不能用 odom 幅度分辨会话；用 confidence
        # 的绝对 wall_t：会话 1 尾 131009=1802392.96、会话 2 首 131140=1802485.47，
        # 重启 downtime ~90 s，取两者之间 1802440 为界（不是 1.8e6：会话 1 跨到
        # 180.24 万，早期误用 1.8e6 会把 12:50 之后的试次全判进会话 2）。
        session = 1 if cf[0][0] < 1802440.0 else 2
        self.clock = clock_override or (CLOCK_SESSION1 if session == 1 else CLOCK_SESSION2)
        self.odom = Series(od_rows)
        self.cmd = [(r[0] - self.clock, r[1], r[2], r[3]) for r in ts['cmd_vel']['rows']]
        self._active = sorted(r[0] for r in self.cmd
                              if abs(r[1]) > CMD_V_ACTIVE or abs(r[2]) > CMD_V_ACTIVE
                              or abs(r[3]) > CMD_W_ACTIVE)
        self.attempts = [(cf[i][0] - self.clock, cf[i][1]) for i in range(1, len(cf))
                         if cf[i][1] != cf[i - 1][1]]
        self.threshold = threshold_fitness
        self.t_start = min(self.odom.t[0], self.attempts[0][0] if self.attempts else self.odom.t[0])
        self.t_end = max(self.odom.t[-1], self.attempts[-1][0] if self.attempts else 0.0)

    # ── 静止判据 ──
    def last_active(self, t):
        i = bisect.bisect_right(self._active, t) - 1
        return self._active[i] if i >= 0 else None

    def cmd_quiet(self, t, quiet_s):
        """cmd 静默。整条序列无任何有令行时返回 False（未知，不下"静默"结论）。

        实测：8 个零 cmd 行试次全是失败试次（nav2 未发令），但日志缺失与"真无令"
        离线不可分；按未知处理，只让 odom-still 兜底，避免把真实行走误判为幽灵。
        """
        if not self._active:
            return False
        la = self.last_active(t)
        return la is None or t - la >= quiet_s

    def still_odom(self, t, cfg):
        lo, hi = self.odom.span(t - cfg.still_window, t)
        n = hi - lo
        if n < cfg.still_min_samples:
            return False
        tlast = self.odom.t[hi - 1]
        if t - tlast > cfg.still_age:
            return False
        if self.odom.net(t - cfg.still_window, t) > cfg.still_net:
            return False
        return self.odom.path(t - cfg.still_window, t) <= cfg.still_path

    def still_cmd(self, t, cfg):
        if not self.cmd_quiet(t, cfg.still_cmd_quiet):
            return False
        tlast = self.odom.last_sample(t)
        return tlast is not None and (t - tlast) <= cfg.still_age

    def still(self, t, cfg):
        return self.still_odom(t, cfg) or self.still_cmd(t, cfg)

    def still_debounced(self, t, cfg):
        if not self.still(t, cfg):
            return False
        if t - cfg.still_debounce < self.t_start:
            return True
        return self.still(t - cfg.still_debounce, cfg)

    # ── Δ3 检测器 ──
    def detect_physical(self, cfg):
        thr = cfg.phys_vmax * cfg.phys_window + cfg.phys_margin
        peak, peak_t = self.odom.max_window_net(cfg.phys_window)
        ev = []
        if peak > 0.0:
            for i in range(1, len(self.odom.t)):
                t = self.odom.t[i]
                v = self.odom.net(t - cfg.phys_window, t)
                if v > thr:
                    ev.append((t, v))
        return _collapse(ev, cfg.detector_gap), peak

    def detect_phantom(self, cfg):
        ev = []
        peak = 0.0
        for i in range(1, len(self.odom.t)):
            t = self.odom.t[i]
            if not self.cmd_quiet(t, cfg.cmd_quiet):
                continue
            v = self.odom.net(t - cfg.phantom_window, t)
            peak = max(peak, v)
            if v > cfg.phantom_disp:
                ev.append((t, v))
        return _collapse(ev, cfg.detector_gap), peak

    # ── 状态机（plan v4 §4.1，含 Δ1 的 UNKNOWN 修正） ──
    def replay(self, cfg):
        timed = [(t, 0, 'attempt', fit) for t, fit in self.attempts]
        phys, peak_phys = self.detect_physical(cfg)
        phan, peak_phan = self.detect_phantom(cfg)
        timed += [(t, 1, 'physical', v) for t, v in phys]
        timed += [(t, 2, 'phantom', v) for t, v in phan]
        timed.sort(key=lambda e: (e[0], e[1]))

        state = 'OK' if cfg.init_ok else 'UNKNOWN'
        rej = acc = 0
        streak_start = None
        last_accept = None
        degraded_since = None
        hist = []
        trans = []
        first_reject = None

        def enter(t, to, reason, detail):
            nonlocal state, degraded_since
            trans.append(dict(t=t, frm=state, to=to, reason=reason,
                              detail=detail, state=state))
            state = to
            if to == 'DEGRADED':
                degraded_since = t
            if to == 'OK':
                degraded_since = None

        def timer(t):
            nonlocal state, degraded_since
            if state != 'DEGRADED':
                return
            if last_accept is not None and t - last_accept >= cfg.last_accept_age:
                enter(t, 'LOST', 'last_accept_age', '%.1fs' % (t - last_accept))
            elif degraded_since is not None and t - degraded_since >= cfg.degraded_hold:
                enter(t, 'LOST', 'degraded_hold', '%.1fs' % (t - degraded_since))

        last_evt = None
        for t, _, kind, val in timed:
            if last_evt is not None:
                g = last_evt + cfg.timer_period
                while g <= t:
                    timer(g)
                    g += cfg.timer_period
            last_evt = t
            if kind in ('physical', 'phantom'):
                if state == 'OK':
                    enter(t, 'DEGRADED', kind, '%.2fm' % val)
                continue
            fit = val
            accepted = fit > self.threshold
            if accepted:
                acc += 1
                rej = 0
                streak_start = None
                last_accept = t
            else:
                if rej == 0:
                    streak_start = t
                    if first_reject is None:
                        first_reject = t
                rej += 1
                acc = 0
            hist.append((t, accepted))
            hist = [h for h in hist if t - h[0] <= cfg.rate_window]
            rate = sum(1 for h in hist if h[1]) / len(hist)
            if accepted:
                if state in ('DEGRADED', 'LOST') and acc >= cfg.ok_streak \
                        and fit > self.threshold + cfg.ok_margin:
                    enter(t, 'OK', 'accept_streak', '%d accepts > %.2f' %
                          (acc, self.threshold + cfg.ok_margin))
                continue
            if state == 'UNKNOWN':
                # v4 原文：只有 accept 能进 OK；--no-init-ok 复现该缺口
                continue
            dt0 = None if streak_start is None else t - streak_start
            if state == 'OK':
                if rej >= cfg.reject_lost:
                    enter(t, 'LOST', 'reject_streak', '%d (%.1fs)' % (rej, dt0))
                elif rej >= cfg.reject_degraded:
                    enter(t, 'DEGRADED', 'reject_streak', '%d (%.1fs)' % (rej, dt0))
                elif len(hist) >= cfg.rate_min_samples and rate < cfg.rate_degraded:
                    enter(t, 'DEGRADED', 'accept_rate', '%.2f over %.0fs' %
                          (rate, cfg.rate_window))
            elif state == 'DEGRADED':
                if rej >= cfg.reject_lost:
                    enter(t, 'LOST', 'reject_streak', '%d (%.1fs)' % (rej, dt0))

        if last_evt is not None:
            g = last_evt + cfg.timer_period
            while g <= self.t_end:
                timer(g)
                g += cfg.timer_period

        # 首个拒收→DEGRADED 时延（A1 口径）
        for tr in trans:
            if tr['to'] in ('DEGRADED', 'LOST') and first_reject is not None:
                tr['since_first_reject'] = tr['t'] - first_reject
            else:
                tr['since_first_reject'] = None

        # 恢复窗可用性（Δ4）：迁移后 patience 内首个 debounced still
        for tr in trans:
            if tr['to'] not in ('DEGRADED', 'LOST'):
                tr['recovery'] = None
                continue
            tr['recovery'] = self._first_still(tr['t'], cfg)

        return dict(trans=trans, phys=phys, phantom=phan,
                    peak_phys=peak_phys, peak_phantom=peak_phan,
                    first_reject=first_reject)

    def _first_still(self, t0, cfg):
        """迁移后 patience 窗内首个 debounced still + 可用率。

        可用率 = 窗内 0.1 s 网格上 debounced 判据为真的比例。单用 odom（v4 原文）
        会在幽灵运动里几乎不可用；cmd 通道在 nav2 持续发令时不可用；OR 覆盖两者。
        """
        t = t0
        lim = min(t0 + cfg.patience, self.t_end)
        odom = cmd = both = None
        n = n_odom = n_cmd = n_both = 0
        while t <= lim + 1e-9:
            o = _deb(self.still_odom, t, cfg, self)
            c = _deb(self.still_cmd, t, cfg, self)
            b = self.still_debounced(t, cfg)
            n += 1
            if o:
                n_odom += 1
                if odom is None:
                    odom = t - t0
            if c:
                n_cmd += 1
                if cmd is None:
                    cmd = t - t0
            if b:
                n_both += 1
                if both is None:
                    both = t - t0
            t += 0.1
        return dict(odom=odom, cmd=cmd, either=both, patience=cfg.patience,
                    window=lim - t0, n=n,
                    odom_frac=n_odom / n if n else None,
                    cmd_frac=n_cmd / n if n else None,
                    either_frac=n_both / n if n else None)


def _deb(fn, t, cfg, trial):
    if not fn(t, cfg):
        return False
    if t - cfg.still_debounce < trial.t_start:
        return True
    return fn(t - cfg.still_debounce, cfg)


def _collapse(events, gap):
    """把 gap 内的连续触发压成一条（保留首时刻与期间峰值）。"""
    out = []
    for t, v in events:
        if out and t - out[-1][0] < gap:
            nt, nv = out[-1]
            out[-1] = (nt, max(nv, v))
        else:
            out.append((t, v))
    return out


class Cfg:
    pass


def build_cfg(args):
    c = Cfg()
    c.threshold_fitness = args.threshold_fitness
    c.clock_override = args.clock
    c.init_ok = not args.no_init_ok
    # P0 状态机
    c.reject_degraded = args.reject_degraded
    c.reject_lost = args.reject_lost
    c.last_accept_age = args.last_accept_age
    c.degraded_hold = args.degraded_hold
    c.rate_window = args.rate_window
    c.rate_min_samples = args.rate_min_samples
    c.rate_degraded = args.rate_degraded
    c.ok_streak = args.ok_streak
    c.ok_margin = args.ok_margin
    c.timer_period = args.timer_period
    # Δ3
    c.phys_window = args.phys_window
    c.phys_vmax = args.phys_vmax
    c.phys_margin = args.phys_margin
    c.phantom_window = args.phantom_window
    c.phantom_disp = args.phantom_disp
    c.cmd_quiet = args.cmd_quiet
    c.detector_gap = args.detector_gap
    # Δ4
    c.still_window = args.still_window
    c.still_net = args.still_net
    c.still_path = args.still_path
    c.still_min_samples = args.still_min_samples
    c.still_age = args.still_age
    c.still_cmd_quiet = args.still_cmd_quiet
    c.still_debounce = args.still_debounce
    c.patience = args.patience
    return c


def load_all(args, cfg, warn):
    paths = sorted(glob.glob(os.path.join(args.reports, 'custom_*')))
    trials = []
    for p in paths:
        try:
            trials.append(Trial(p, cfg.threshold_fitness, cfg.clock_override))
        except Exception as e:
            warn.append('%s: %s' % (os.path.basename(p), e))
    return trials


def fmt(v, nd=1):
    return '—' if v is None else ('%.*f' % (nd, v))


def fmt_rec(rec, ch):
    """首个 still 时刻 + 窗内可用率，如 0.0(100%) / —。"""
    t = rec.get(ch)
    if t is None:
        return '—'
    f = rec.get(ch + '_frac')
    return '%s(%s)' % (fmt(t), '—' if f is None else '%d%%' % round(100 * f))


def run(args, cfg):
    warn = []
    trials = load_all(args, cfg, warn)
    if not trials:
        print('no trials under', args.reports, file=sys.stderr)
        return 2
    if args.trial:
        trials = [t for t in trials if t.tag == args.trial]

    rows = []
    for tr in trials:
        rr = tr.replay(cfg)
        rows.append((tr, rr))

    # ── 汇总 ──
    succ = [x for x in rows if x[0].success]
    fail = [x for x in rows if not x[0].success]
    fp = [x for x in succ if x[1]['trans']]
    fp_det = [x for x in succ if x[1]['phys'] or x[1]['phantom']]
    cov = [x for x in fail if x[1]['trans']]
    miss = [x for x in fail if not x[1]['trans']]

    print('=' * 78)
    print('Δ1 定位健康回放  reports=%s' % args.reports)
    print('  trials=%d (success=%d fail=%d)  init_ok=%s  threshold_fitness=%.2f'
          % (len(rows), len(succ), len(fail), cfg.init_ok, cfg.threshold_fitness))
    cl = sorted({round(t.clock, 2) for t, _ in rows})
    print('  clock constants: %s' % cl)
    if warn:
        for w in warn:
            print('  [warn]', w)
    print('=' * 78)

    print('\n-- A1 误报（成功试次出现任何迁移即误报） --')
    print('  success with transitions: %d / %d' % (len(fp), len(succ)))
    print('  success with detector triggers: %d / %d' % (len(fp_det), len(succ)))
    for tr, rr in fp:
        print('   FP', tr.tag, [(round(x['t'], 1), x['frm'] + '->' + x['to'], x['reason'])
                                for x in rr['trans']])

    print('\n-- 失败覆盖（非 success 试次是否触发） --')
    print('  triggered: %d / %d, missed: %d' % (len(cov), len(fail), len(miss)))
    for tr, rr in cov:
        print('   ✓', tr.tag, [(round(x['t'], 1), x['to'], x['reason']) for x in rr['trans']])
    for tr, rr in miss:
        print('   ✗', tr.tag, 'peak_phys=%.2f peak_phantom=%.2f first_reject=%s'
              % (rr['peak_phys'], rr['peak_phantom'],
                 fmt(rr['first_reject'], 1)))

    print('\n-- 状态迁移明细（有事件试次） --')
    print('  tag    ok  t_rej0  →DEGRADED  Δrej  →LOST   Δrej  reason          recover(odom/cmd/either)')
    for tr, rr in rows:
        if not rr['trans']:
            continue
        dg = next((x for x in rr['trans'] if x['to'] == 'DEGRADED'), None)
        ls = next((x for x in rr['trans'] if x['to'] == 'LOST'), None)
        rec = dg['recovery'] if dg else (ls['recovery'] if ls else None)

        def drej(tr_):
            """距首次拒收的秒数；物理/幽灵入口可能先于拒收，此时不适用（打 —）。"""
            if not tr_:
                return '-'
            dt = tr_.get('since_first_reject')
            return '-' if dt is None or dt < 0 else fmt(dt, 1)

        print('  %-6s %-3s %-7s %-10s %-5s %-7s %-5s %-15s %s' % (
            tr.tag, 'Y' if tr.success else 'n',
            fmt(rr['first_reject'], 1),
            '-' if not dg else '%s(%s)' % (fmt(dg['t'], 1), dg['reason']),
            drej(dg),
            '-' if not ls else '%s(%s)' % (fmt(ls['t'], 1), ls['reason']),
            drej(ls),
            '-' if not dg else dg['detail'],
            '-' if not rec else '%s/%s/%s' % (fmt_rec(rec, 'odom'), fmt_rec(rec, 'cmd'),
                           fmt_rec(rec, 'either'))))

    # ── 阈值余量 ──
    hp = max((x[1]['peak_phys'] for x in succ), default=0.0)
    hph = max((x[1]['peak_phantom'] for x in succ), default=0.0)
    fph = [(x[0].tag, round(x[1]['peak_phys'], 3)) for x in fail]
    fph.sort(key=lambda z: -z[1])
    thr_p = cfg.phys_vmax * cfg.phys_window + cfg.phys_margin
    print('\n-- 阈值余量（成功批 = 误报风险上界） --')
    print('  Δ3(a) phys   thr=%.2f  healthy_max=%.3f  headroom=%.3f' % (thr_p, hp, thr_p - hp))
    print('  Δ3(b) phant  thr=%.2f  healthy_max=%.3f  headroom=%.3f' % (cfg.phantom_disp, hph, cfg.phantom_disp - hph))
    print('  fail phys top5   :', fph[:5])
    print('  fail phantom top5:', sorted([(x[0].tag, round(x[1]['peak_phantom'], 3))
                                         for x in fail], key=lambda z: -z[1])[:5])

    if args.verbose:
        print('\n-- verbose: detector triggers --')
        for tr, rr in rows:
            if rr['phys'] or rr['phantom']:
                print('  %s phys=%s phantom=%s' % (
                    tr.tag, [(round(t, 1), round(v, 2)) for t, v in rr['phys']],
                    [(round(t, 1), round(v, 2)) for t, v in rr['phantom']]))

    if args.json:
        out = dict(
            reports=args.reports, params=vars(cfg) | {'threshold_fitness': cfg.threshold_fitness},
            summary=dict(trials=len(rows), success=len(succ), fail=len(fail),
                         fp=len(fp), fp_det=len(fp_det), covered=len(cov), missed=len(miss)),
            trials=[dict(tag=tr.tag, success=tr.success, clock=tr.clock,
                         t_start=tr.t_start, t_end=tr.t_end, attempts=len(tr.attempts),
                         transitions=rr['trans'], phys=rr['phys'], phantom=rr['phantom'],
                         peak_phys=rr['peak_phys'], peak_phantom=rr['peak_phantom'])
                    for tr, rr in rows]
        )
        with open(args.json, 'w') as f:
            json.dump(out, f, ensure_ascii=False, indent=2)
        print('\n  json →', args.json)
    return 0


def calibrate(args, cfg):
    """打印健康/失败两组的检测器峰值分布，供阈值复核（不跑状态机）。"""
    warn = []
    trials = load_all(args, cfg, warn)
    succ = [t for t in trials if t.success]
    fail = [t for t in trials if not t.success]

    def stats(vals):
        vals = sorted(vals)
        if not vals:
            return (0, 0, 0, 0)
        q = lambda p: vals[min(len(vals) - 1, int(p * len(vals)))]
        return (vals[0], q(0.5), q(0.95), vals[-1])

    def peaks(t):
        return (t.odom.max_window_net(cfg.phys_window)[0],
                t.detect_phantom(cfg)[1])

    hp, fp = zip(*(peaks(t) for t in succ)) if succ else ((), ())
    hf, ff = zip(*(peaks(t) for t in fail)) if fail else ((), ())
    print('healthy phys  max-window-net  min/med/p95/max = %.3f/%.3f/%.3f/%.3f'
          % stats(list(hp)))
    print('healthy phant max-quiet-net   min/med/p95/max = %.3f/%.3f/%.3f/%.3f'
          % stats(list(fp)))
    print('fail    phys  max-window-net  min/med/p95/max = %.3f/%.3f/%.3f/%.3f'
          % stats(list(hf)))
    print('fail    phant max-quiet-net   min/med/p95/max = %.3f/%.3f/%.3f/%.3f'
          % stats(list(ff)))
    thr_p = cfg.phys_vmax * cfg.phys_window + cfg.phys_margin
    print('current thr: phys=%.2f (healthy max %.3f, fail max %.3f)  '
          'phantom=%.2f (healthy max %.3f, fail max %.3f)'
          % (thr_p, max(hp), max(hf), cfg.phantom_disp, max(fp), max(ff)))
    return 0


def main():
    ap = argparse.ArgumentParser(description='定位健康状态机离线回放/标定（只读）')
    ap.add_argument('--reports', required=True, help='navsim server_reports 目录')
    ap.add_argument('--trial', default=None, help='只跑一个 tag，如 130551')
    ap.add_argument('--calibrate', action='store_true', help='只打印阈值分布')
    ap.add_argument('--json', default=None, help='全量结果 json 输出路径')
    ap.add_argument('--verbose', action='store_true')
    ap.add_argument('--no-init-ok', action='store_true',
                    help='复现 plan v4 原文 UNKNOWN：首次 attempt 前不进 OK')
    ap.add_argument('--clock', type=float, default=None, help='覆盖 wall→sim 常量')
    ap.add_argument('--threshold-fitness', type=float, default=0.75)
    # P0
    ap.add_argument('--reject-degraded', type=int, default=2)
    ap.add_argument('--reject-lost', type=int, default=4)
    ap.add_argument('--last-accept-age', type=float, default=10.0)
    ap.add_argument('--degraded-hold', type=float, default=10.0)
    ap.add_argument('--rate-window', type=float, default=20.0)
    ap.add_argument('--rate-min-samples', type=int, default=6)
    ap.add_argument('--rate-degraded', type=float, default=0.5)
    ap.add_argument('--ok-streak', type=int, default=3)
    ap.add_argument('--ok-margin', type=float, default=0.05)
    ap.add_argument('--timer-period', type=float, default=0.5)
    # Δ3
    ap.add_argument('--phys-window', type=float, default=0.6)
    ap.add_argument('--phys-vmax', type=float, default=0.5)
    ap.add_argument('--phys-margin', type=float, default=0.10)
    ap.add_argument('--phantom-window', type=float, default=1.0)
    ap.add_argument('--phantom-disp', type=float, default=0.20)
    ap.add_argument('--cmd-quiet', type=float, default=2.5)
    ap.add_argument('--detector-gap', type=float, default=2.0)
    # Δ4
    ap.add_argument('--still-window', type=float, default=1.0)
    ap.add_argument('--still-net', type=float, default=0.05)
    ap.add_argument('--still-path', type=float, default=0.10)
    ap.add_argument('--still-min-samples', type=int, default=8)
    ap.add_argument('--still-age', type=float, default=0.5)
    ap.add_argument('--still-cmd-quiet', type=float, default=2.5)
    ap.add_argument('--still-debounce', type=float, default=1.0)
    ap.add_argument('--patience', type=float, default=30.0)
    args = ap.parse_args()
    cfg = build_cfg(args)
    sys.exit(calibrate(args, cfg) if args.calibrate else run(args, cfg))


if __name__ == '__main__':
    main()