#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""loc_e2e_replay.py — 定位健康/恢复（R1）端到端回放验收。

科学问题：离线单测只覆盖状态机本身；本工具把**真实节点 + 真实 bag + 真实话题**
串起来，验证三个闭环问题：
  1. 位姿被推偏后，健康状态机能否在 A1 时限内进入 DEGRADED（≤5 s）/回到 OK（≤15 s）；
  2. R1 恢复提交后 map→base 是否回到推偏前的位姿（A2：误差 ≤0.20 m）；
  3. 全程是否需要重启节点、/loc_status 的恢复字段是否自洽
     （recovering / r1_attempts / last_good_valid / still / pose_version）。

注入方式：调试话题 `/loc/debug/corrupt_pose`（Float64MultiArray `[dx, m; dy, m;
dyaw, deg]`），只移动 map 侧位姿、不 bump pose_version，等价于「ICP 自信错锁/
里程计漂移导致的位姿跳变」。恢复走产品路径 `CommitRecoveryPose`（与真机一致）。

用法（先在已 source 的工作区 shell 里跑）：
  source /opt/ros/humble/setup.bash && source install/setup.bash
  python3 tools/loc_e2e_replay.py --bag ~/bags/stand_diag_20261107_stress \\
      --start-offset 100 --inject 1.5,0,0 --inject=-1.2,0.8,15 --out /tmp/loc_e2e
  # R2 梯子回归：关掉 R1 逼 DEGRADED→LOST，验候选提交 + 确认窗 + 恢复误差
  python3 tools/loc_e2e_replay.py --bag ~/bags/stand_diag_20261107_stress \\
      --start-offset 100 --inject 1.5,0,0 --require-r2 \\
      --param loc_recovery_r1_max_attempts:=0 --out /tmp/loc_e2e_r2
  python3 tools/loc_e2e_replay.py --help

默认值对准当前 x1 launch：threshold_fitness=0.75 / threshold_fitness_init=0.85，
静态地图 robot_lab_20261030.pcd，初始位姿全零。节点必须加
`loc_health_enable:=true loc_recovery_enable:=true loc_debug_enable:=true`，本工具
代为传参。

产物（--out 目录）：
  node.log      节点 stdout/stderr（含 `R1 commit` 与状态迁移行）
  status.tsv    /loc_status 全字段时间序列（2 Hz，wall 时间戳）
  summary.json  每轮注入：DEGRADED/OK 时延、恢复前后位姿与误差、R1 提交链；
                --require-r2 时额外记 R2 档位/预算/确认窗/阻塞原因
  marks.txt     注入/恢复的 wall 时间锚

局限（诚实声明）：
  - bag 是静止 stress 包，只覆盖「静止 + 位姿跳变」；移动中退化（Δ3(b) 幽灵运动）
    需另录带 cmd_vel 的运动 bag。
  - 注入是 map 侧平移/旋转，等价于「错误位姿」而非真实点云污染；真实 ICP 错锁
    由初始化/配准链产生，本工具验证的是检测→恢复的闭环而非错锁成因。
  - 恢复成功判据用 /loc_status 的 state=OK；恢复位姿误差用 map_T_base（2 Hz 采样，
    时间对齐精度 ±0.5 s）。误差的参照是**注入前位姿**，前提是该位姿本身正确；
    若启动全局锁给出的位姿与真实位姿不符（本次 stress 回放中可复现，独立锚点判别
    见 docs/evidence/loc-robustness/start_anchor_20261212/），R2 找到更优解会被
    误判成“恢复失败”。判读时须结合 map 侧独立证据（如
    tools/loc_map_ambiguity_check.py 的墙带重叠），不要只看向 pre 的误差。
  - 确认窗只持续到主 ICP 首次接受，可能短于 2 Hz 状态采样；confirm_seen 同时接受
    `recovery_stage=r2_confirm` 与 `r2_block_reason=confirmed` 两种证据。
  - --require-r2 用 `loc_recovery_r1_max_attempts:=0` 人为关掉 R1，只为让静态包走到
    LOST 触发 R2；这是钻取路径，不是产品默认（产品里 R1 先试、R2 兜底）。静态包下
    验证的是「LOST→有界重定位→提交→确认→OK」链路，不覆盖移动中全局重定位的
    搜索能力。
"""

import argparse
import json
import math
import os
import re
import signal
import subprocess
import sys
import time

try:
    import rclpy
    from rclpy.node import Node
    from diagnostic_msgs.msg import DiagnosticArray
    from std_msgs.msg import Float64MultiArray
except ImportError:  # pragma: no cover
    sys.exit("rclpy 不可用：先 source /opt/ros/humble/setup.bash 与本工作区 install/setup.bash")

FIELDS = [
    "state", "reason", "armed", "loc_initialized", "data_ok", "recovering",
    "r1_attempts", "last_good_valid", "last_good_age_s", "last_r1_age_s",
    "r1_block_reason", "map_T_base_x", "map_T_base_y", "map_T_base_yaw_deg",
    "reject_streak", "accept_streak", "recovery_enabled", "pose_version",
    "fitness", "last_attempt_rejected", "still", "degraded_hold_s",
    "last_accept_age_s", "odom_net_m", "odom_travel_m", "odom_rot_deg",
    "r2_enabled", "recovery_stage", "r2_local_attempts", "r2_global_attempts",
    "r2_confirm_remaining_s", "r2_block_reason",
]

STATE_TERMINAL_BAD = ("DEGRADED", "LOST")


def wrap_deg(d):
    return (d + 180.0) % 360.0 - 180.0


def pose_err(a, b):
    """a/b = (x, y, yaw_deg)。返回 (xy_m, yaw_deg)。"""
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(wrap_deg(a[2] - b[2]))


class Recorder(Node):
    def __init__(self, tsv_path):
        super().__init__("loc_e2e_recorder")
        self.f = open(tsv_path, "w")
        self.f.write("wall\t" + "\t".join(FIELDS) + "\n")
        self.rows = []
        self.latest = None
        self.create_subscription(DiagnosticArray, "/loc_status", self._cb, 10)
        self.pub = self.create_publisher(Float64MultiArray, "/loc/debug/corrupt_pose", 10)

    def _cb(self, msg):
        if not msg.status:
            return
        kv = {m.key: m.value for m in msg.status[0].values}
        row = {"wall": time.time()}
        row.update({k: kv.get(k, "") for k in FIELDS})
        self.rows.append(row)
        self.latest = row
        self.f.write(f"{row['wall']:.6f}\t" + "\t".join(row[k] for k in FIELDS) + "\n")
        self.f.flush()

    # ---- 等待原语：调用方负责 spin_once ----
    def wait_until(self, pred, timeout, spin):
        deadline = time.time() + timeout
        while time.time() < deadline:
            spin()
            if self.latest is not None and pred(self.latest):
                return True
        return False

    def wait_state_after(self, after_wall, states, timeout, spin):
        return self.wait_until(
            lambda r: r["wall"] > after_wall and r["state"] in states, timeout, spin)

    def publish_inject(self, dx, dy, dyaw_deg):
        msg = Float64MultiArray()
        msg.data = [float(dx), float(dy), float(dyaw_deg)]
        self.pub.publish(msg)
        return time.time()


def _stop(proc, name, hard_timeout=15.0):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=hard_timeout)
        return
    except subprocess.TimeoutExpired:
        pass
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        proc.wait(timeout=5)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass
        print(f"[warn] {name} 未响应 SIGINT/SIGTERM，已 SIGKILL", file=sys.stderr)


def _pose(row):
    try:
        return (float(row["map_T_base_x"]), float(row["map_T_base_y"]),
                float(row["map_T_base_yaw_deg"]))
    except (KeyError, TypeError):
        return None


def _int(v):
    try:
        return int(float(v))
    except (TypeError, ValueError):
        return 0


def _parse_node_events(log_path):
    """从节点日志提取状态迁移与 R1 commit（带 ROS 时间戳）。"""
    pat = re.compile(r"\[(\d+\.\d+)\].*(?:commit \S+ pose_version|-> (?:OK|DEGRADED|LOST))")
    ev = []
    try:
        with open(log_path, errors="replace") as f:
            for line in f:
                m = pat.search(line)
                if m:
                    ev.append({"ros_t": float(m.group(1)), "line": line.strip()})
    except FileNotFoundError:
        pass
    return ev


def main():
    ap = argparse.ArgumentParser(
        description="open3d_loc 健康/恢复端到端回放（真实节点 + bag + 位姿注入）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    ap.add_argument("--bag", required=True, help="含 /Odometry 与 /cloud_registered 的 bag")
    ap.add_argument("--start-offset", type=float, default=0.0, help="bag 起播偏移 s")
    ap.add_argument("--topics", default="/Odometry /cloud_registered")
    ap.add_argument("--inject", action="append", default=None,
                    metavar="DX,DY,DYAW",
                    help="每轮注入：dx m,dy m,dyaw deg；可重复。负值请用 --inject=-1.2,0.8,15 "
                         "形式，避免 argparse 当作选项（默认 1.5,0,0 与 -1.2,0.8,15）")
    ap.add_argument("--out", default="/tmp/loc_e2e_replay", help="产物目录")
    ap.add_argument("--node", default=None, help="节点可执行文件（默认 install/ 下）")
    ap.add_argument("--map", default=None, help="静态地图 pcd（默认 install/ 下同名地图）")
    ap.add_argument("--domain-id", default=None, help="覆盖 ROS_DOMAIN_ID")
    ap.add_argument("--param", action="append", default=None, metavar="KEY:=VALUE",
                    help="追加节点参数（可重复）。例：--param loc_recovery_r1_max_attempts:=0")
    ap.add_argument("--require-r2", action="store_true",
                    help="注入后要求走到恢复梯子 R2（有界重定位），验候选提交+确认窗")
    ap.add_argument("--lost-timeout", type=float, default=30.0,
                    help="--require-r2 时等待 DEGRADED→LOST 的时限 s")
    ap.add_argument("--threshold-fitness", type=float, default=0.75)
    ap.add_argument("--threshold-fitness-init", type=float, default=0.85)
    ap.add_argument("--init-timeout", type=float, default=40.0, help="等待初始锁 s")
    ap.add_argument("--recover-timeout", type=float, default=40.0, help="每轮等待回 OK s")
    ap.add_argument("--settle", type=float, default=3.0, help="两轮注入间隔 s")
    ap.add_argument("--keep-running", action="store_true", help="结束后不杀节点/bag（调试）")
    args = ap.parse_args()

    here = os.path.dirname(os.path.abspath(__file__))
    ws = os.path.dirname(here)
    node = args.node or os.path.join(
        ws, "install/open3d_loc/lib/open3d_loc/global_localization_node")
    map_pcd = args.map or os.path.join(
        ws, "install/open3d_loc/share/open3d_loc/maps/robot_lab_20261030.pcd")
    for p, what in ((node, "节点"), (map_pcd, "地图"), (args.bag, "bag")):
        if not os.path.exists(p):
            sys.exit(f"{what}不存在: {p}")
    # 注意：install 下是 symlink，Resolve 后仍可用；先取绝对路径便于日志
    injections = args.inject or ["1.5,0,0", "-1.2,0.8,15"]
    inj = []
    for spec in injections:
        try:
            dx, dy, dyaw = (float(v) for v in spec.split(","))
        except ValueError:
            sys.exit(f"--inject 格式应为 dx,dy,dyaw: {spec!r}")
        inj.append((dx, dy, dyaw))

    os.makedirs(args.out, exist_ok=True)
    node_log = os.path.join(args.out, "node.log")
    tsv = os.path.join(args.out, "status.tsv")
    summary_path = os.path.join(args.out, "summary.json")
    marks_path = os.path.join(args.out, "marks.txt")

    # 录制/注入节点（本进程内 rclpy）与子进程必须同域：两者都从同一份 env 取值
    os.environ.setdefault("ROS_DOMAIN_ID", "63")
    if args.domain_id is not None:
        os.environ["ROS_DOMAIN_ID"] = str(args.domain_id)
    env = dict(os.environ)
    env.setdefault("RCUTILS_LOGGING_BUFFERED_STREAM", "1")

    log_f = open(node_log, "w")
    marks = open(marks_path, "w")
    node_proc = bag_proc = None
    rec = None
    result = {"setup": {
        "bag": os.path.abspath(os.path.expanduser(args.bag)),
        "start_offset_s": args.start_offset,
        "node": node,
        "map": map_pcd,
        "threshold_fitness": args.threshold_fitness,
        "threshold_fitness_init": args.threshold_fitness_init,
        "domain_id": env["ROS_DOMAIN_ID"],
    }, "injections": [], "ok": False}

    rclpy.init()
    try:
        rec = Recorder(tsv)
        node_args = [node, "--ros-args",
                     "-p", f"path_map:={map_pcd}",
                     "-p", 'initialpose:=[0.0,0.0,0.0,0.0,0.0,0.0]',
                     "-p", f"threshold_fitness:={args.threshold_fitness}",
                     "-p", f"threshold_fitness_init:={args.threshold_fitness_init}",
                     "-p", "loc_health_enable:=true",
                     "-p", "loc_recovery_enable:=true",
                     "-p", "loc_debug_enable:=true"]
        for kv in (args.param or []):
            if ":=" not in kv:
                raise SystemExit(f"--param 格式应为 KEY:=VALUE: {kv!r}")
            node_args += ["-p", kv]
        node_proc = subprocess.Popen(
            node_args,
            stdout=log_f, stderr=subprocess.STDOUT, env=env,
            start_new_session=True, text=True)

        def spin():
            rclpy.spin_once(rec, timeout_sec=0.05)

        print("[1/4] 起播 bag（初始全局锁需要点云输入）...")
        bag_cmd = ["ros2", "bag", "play", os.path.expanduser(args.bag),
                   "--start-offset", str(args.start_offset),
                   "--topics", *args.topics.split()]
        bag_log = os.path.join(args.out, "bag.log")
        bag_f = open(bag_log, "w")
        bag_proc = subprocess.Popen(bag_cmd, stdout=bag_f, stderr=subprocess.STDOUT,
                                    env=env, start_new_session=True, text=True)
        print("[2/4] 等待初始全局锁 ...")
        ok = rec.wait_until(lambda r: r["loc_initialized"] == "1", args.init_timeout, spin)
        if not ok:
            raise RuntimeError("节点未在时限内完成初始锁（check node.log、bag.log）")
        marks.write(f"init_locked {rec.latest['wall']:.6f}\n")
        print(f"      初始锁 OK @ {rec.latest['wall']:.3f}")

        ok = rec.wait_until(
            lambda r: r["last_good_valid"] == "1" and r["still"] == "1",
            args.init_timeout, spin)
        if not ok:
            raise RuntimeError("bag 起播后未建立 last_good/静止窗（check node.log、bag.log）")
        print(f"      last_good 建立 @ {rec.latest['wall']:.3f}")
        marks.write(f"last_good {rec.latest['wall']:.6f}\n")

        for k, (dx, dy, dyaw) in enumerate(inj, 1):
            print(f"[3/4] 注入 {k}/{len(inj)}: dx={dx} dy={dy} dyaw={dyaw}°")
            pre = _pose(rec.latest)
            n_sub = rec.pub.get_subscription_count()
            if n_sub == 0:
                print("[warn] /loc/debug/corrupt_pose 无订阅者，注入可能被丢弃",
                      file=sys.stderr)
            t_pub = rec.publish_inject(dx, dy, dyaw)
            marks.write(f"inject{k}_pub {t_pub:.6f}\n")
            if not rec.wait_state_after(t_pub, STATE_TERMINAL_BAD, 15.0, spin):
                raise RuntimeError(f"注入 {k} 后 15 s 内未进入 DEGRADED/LOST")
            deg_row = rec.latest
            t_deg = deg_row["wall"]
            print(f"      -> {deg_row['state']} ({deg_row['reason']}) "
                  f"@{t_deg:.3f}，时延 {t_deg - t_pub:.2f} s")
            lost_row = None
            if args.require_r2:
                # R1 关闭（--param loc_recovery_r1_max_attempts:=0）后，DEGRADED
                # 需持续 hold 才升级 LOST；本工具验的就是 LOST 后的 R2 梯子。
                if not rec.wait_state_after(t_deg, ("LOST",), args.lost_timeout, spin):
                    raise RuntimeError(
                        f"注入 {k} 后 {args.lost_timeout} s 内未升级 LOST"
                        "（--require-r2 需要 R1 关闭，check --param）")
                lost_row = rec.latest
                print(f"      -> LOST ({lost_row['reason']}) "
                      f"@{lost_row['wall']:.3f}，时延 {lost_row['wall'] - t_pub:.2f} s")
            ok = rec.wait_state_after(
                lost_row["wall"] if lost_row else t_deg, ("OK",), args.recover_timeout, spin)
            if not ok:
                raise RuntimeError(f"注入 {k} 后 {args.recover_timeout} s 内未恢复 OK")
            ok_row = rec.latest
            t_ok = ok_row["wall"]
            r2_ev = None
            if args.require_r2:
                win = [r for r in rec.rows if t_pub <= r["wall"] <= t_ok]
                last = win[-1] if win else ok_row
                # 确认窗只持续到主 ICP 首次接受（接上后 block_reason=confirmed），
                # 可能短于 0.5 s 的 /loc_status 采样周期；stage=r2_confirm 漏采时
                # 以 block_reason=confirmed 作为进入过确认窗的证据。
                confirm_rows = [r for r in win if r["recovery_stage"] == "r2_confirm"]
                r2_ev = {
                    "max_local_attempts": max((_int(r["r2_local_attempts"]) for r in win), default=0),
                    "max_global_attempts": max((_int(r["r2_global_attempts"]) for r in win), default=0),
                    "confirm_rows": len(confirm_rows),
                    "confirm_confirmed_rows": sum(
                        1 for r in win if r["r2_block_reason"] == "confirmed"),
                    "confirm_seen": bool(confirm_rows) or any(
                        r["r2_block_reason"] == "confirmed" for r in win),
                    "stage_at_ok": last["recovery_stage"],
                    "block_reason_at_ok": last["r2_block_reason"],
                    "r2_enabled_at_ok": last["r2_enabled"],
                    "lost_latency_s": (lost_row["wall"] - t_pub) if lost_row else None,
                }
                print(f"      -> R2: local={r2_ev['max_local_attempts']} "
                      f"global={r2_ev['max_global_attempts']} "
                      f"confirm={r2_ev['confirm_seen']} stage={r2_ev['stage_at_ok']} "
                      f"block={r2_ev['block_reason_at_ok']}")
            post = _pose(ok_row)
            xy_e, yaw_e = pose_err(post, pre) if (pre and post) else (float("nan"),) * 2
            entry = {
                "inject": [dx, dy, dyaw],
                "t_pub": t_pub, "t_deg": t_deg, "t_ok": t_ok,
                "deg_state": deg_row["state"], "deg_reason": deg_row["reason"],
                "deg_latency_s": t_deg - t_pub,
                "ok_latency_s": t_ok - t_pub,
                "pose_pre": pre, "pose_post": post,
                "xy_error_m": xy_e, "yaw_error_deg": yaw_e,
                "recovering_at_deg": deg_row["recovering"],
                "r1_attempts_at_deg": deg_row["r1_attempts"],
                "pose_version_deg": deg_row["pose_version"],
                "pose_version_ok": ok_row["pose_version"],
                "lost_reason": lost_row["reason"] if lost_row else None,
                "r2": r2_ev,
            }
            result["injections"].append(entry)
            print(f"      -> OK @{t_ok:.3f}，总时延 {t_ok - t_pub:.2f} s；"
                  f"恢复误差 {xy_e:.3f} m / {yaw_e:.2f}°")
            marks.write(f"recovered{k}_ok {t_ok:.6f}\n")
            if k < len(inj):
                t_end = time.time() + args.settle
                while time.time() < t_end:
                    spin()

        if args.require_r2:
            # A1：DEGRADED ≤5 s、LOST ≤15 s；R2 必须真的跑过（候选提交且进确认窗）；
            # A2：恢复后位姿误差 ≤0.20 m。总 OK 时延含 10 s LOST hold + 三级配准，
            # 不沿用 R1 的 15 s 线。
            result["ok"] = all(
                e["deg_latency_s"] <= 5.0
                and e["r2"]["lost_latency_s"] is not None
                and e["r2"]["lost_latency_s"] <= 15.0
                and (e["r2"]["max_local_attempts"] + e["r2"]["max_global_attempts"]) > 0
                and e["r2"]["confirm_seen"]
                and e["xy_error_m"] <= 0.20
                for e in result["injections"])
            print(f"[4/4] A1(LOST≤15s)/R2 提交确认/A2 判定: "
                  f"{'PASS' if result['ok'] else 'FAIL'}")
        else:
            result["ok"] = all(
                e["deg_latency_s"] <= 5.0 and e["ok_latency_s"] <= 15.0
                and e["xy_error_m"] <= 0.20 for e in result["injections"])
            print(f"[4/4] A1/A2 判定: {'PASS' if result['ok'] else 'FAIL'}")
    except Exception as exc:  # noqa: BLE001
        result["error"] = str(exc)
        print(f"[FAIL] {exc}", file=sys.stderr)
    finally:
        if not args.keep_running:
            _stop(bag_proc, "bag")
            _stop(node_proc, "node", hard_timeout=12.0)
        else:
            for p, name in ((bag_proc, "bag"), (node_proc, "node")):
                if p and p.poll() is None:
                    print(f"[keep-running] {name} pid={p.pid}", file=sys.stderr)
        result["node_events"] = _parse_node_events(node_log)
        try:
            result["status_samples"] = len(rec.rows) if rec else 0
        except Exception:  # noqa: BLE001
            result["status_samples"] = 0
        rec and rec.destroy_node()
        rclpy.try_shutdown()
        for f in (log_f, marks):
            try:
                f.close()
            except Exception:  # noqa: BLE001
                pass
        with open(summary_path, "w") as f:
            json.dump(result, f, ensure_ascii=False, indent=2)
        print(f"产物: {args.out}/{{node.log,status.tsv,summary.json,marks.txt}}")
    return 0 if result.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())