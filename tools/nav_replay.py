#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""nav_replay.py — T3 decision replay：真机 bag 轨迹回放喂 nav2，对比决策层 /cmd_vel 输出。

科学问题（real2sim-T2-指纹v2-2026-11-30.md 排队项）：真机打圈试次的完整轨迹
（/tf /tf_static /odom /odom2map /Odometry）喂给同一套 nav2 决策层，是否复现打圈
cmd_vel 签名？
  复现   → 决策层在真实输入下可复现打圈（差异在输入/状态，非大脑）
  不复现 → 决策层参数/状态差异（221 yaml mtime 未决问题的行为化检验）

用法（双用：单条命令、help 即文档）：
  # 单试次回放（真机 bag trial 目录，goal 自动从 trial_log.csv 取，也可 --goal 覆盖）
  python3 tools/nav_replay.py replay ~/bags/minipc_nav_test_record/20261118_174226_auto_174226
  python3 tools/nav_replay.py replay <trial> --goal "-3.22 3.24 180 120" --out /tmp/r1

  # 对比真机 vs 回放（replay 已跑完的 outdir）
  python3 tools/nav_replay.py compare <trial> <outdir>

  # 批量：按 trial_log.csv 过滤逐试次 replay+compare+汇总表
  python3 tools/nav_replay.py run ~/bags/minipc_nav_test_record --label goalA --rc 124
  python3 tools/nav_replay.py run ~/bags/minipc_nav_test_record --only 174226,174820
  python3 tools/nav_replay.py run ~/bags/minipc_nav_test_record --dry-run   # 只列计划不动手

原理：
  - bag play --clock 白名单重放 TF/odom（排除 /cmd_vel /plan 防回灌）→ use_sim_time
    的 stock nav2_bringup（决策层配置=本仓 nav2_real.yaml + robot_lab 地图，不启
    tf_bridge/odom_bridge——bag /tf 已含完整链）→ sim 时域=源 bag 时域（record
    --use-sim-time 已实测存在），到 goal 锚点（源 bag 首条 /walk_mode，退而 /cmd_vel）
    发 NavigateToPose，录 /cmd_vel /plan。
  - 真机 AMCL 因 scan_topic=/scan 不重放而永不激活 → 无 map→odom 冲突，bag 的
    map→odom（open3d_loc 产物）原样成为 TF 链。
  - 对比口径复用 bag_analyze v2（read_bag/dec_twist/match_seqs 导入复用）：
    wz_sat_frac/turns(∫|wz|dt 圈数) 指纹 + match_seqs 配对 corr/RMSE/符号一致率。
  - MPPI 噪声采样非确定 → 统计指纹口径，不做逐帧精确匹配。

观测层限制（诚实声明，写进 results.json）：
  - 真机 bag 无点云话题 → voxel layer 饿死，回放 costmap=static+inflation only；
    门点附近家具障碍差异须记住。
  - 回放预算=源 bag 窗口（bag EOF 后 TF 冻结，nav2 不再公平）——回放比源慢就会被
    EOF 截断，status=CANCELED + bag_eof=True 须回看。
  - 回放栈=本仓分支文件（hmj worktree）；真机未提交 yaml 漂移（221 mtime 问题）
    本身就是本实验的检验对象。

已知坑教训（勿再引入未实测变体）：
  - latched 订阅须 QoS 双 flag 同给（reliable+transient_local，/map 探针 v1 教训）。
  - kill 清理只按自记 Popen pgid，禁按名 pkill。
"""

import argparse
import csv
import json
import math
import os
import re
import shlex
import shutil
import signal
import sqlite3
import subprocess
import sys
import time
from pathlib import Path

TOOL_DIR = Path(__file__).resolve().parent
NAV_ROOT = TOOL_DIR.parent  # navigation 仓根（当前 worktree，分支显式）
DEFAULT_MAP = NAV_ROOT / "planning/humanoid_sim/maps/robot_lab_20261030.yaml"
DEFAULT_PARAMS = NAV_ROOT / "planning/humanoid_sim/config/nav2_real.yaml"
BT_DIR = NAV_ROOT / "planning/humanoid_sim/behavior_trees"

WZ_SAT = 0.35          # bag_analyze v2 同口径（wz_sat_frac 描述项）
MIN_PAIRS = 30         # 相关性最少配对样本
# 指纹"强"下限（2026-12-01 六腿实证定标）：corr_wz 全腿 0.546–0.818 ≥0.4（主指纹稳）；
# corr_vx 到达腿可弱（173941=0.206，源少 9s+zero_frac 0.1）→ 0.4/0.3 把它降档指纹弱
CORR_WZ_MIN = 0.4
CORR_VX_MIN = 0.3
BOOT_TIMEOUT = 90.0    # TF+/map 绿灯墙钟超时
REPLAY_TOPICS = ("/tf", "/tf_static", "/odom", "/odom2map", "/Odometry")  # 白名单，防回灌
RECORD_TOPICS = ("/cmd_vel", "/plan", "/clock", "/navigate_to_pose/_action/status")

LIMITS = {
    "no_pointcloud": "真机 bag 无点云话题 → voxel layer 饿死，回放 costmap=static+inflation only",
    "mppi_nondeterministic": "MPPI 噪声采样非确定 → 统计指纹口径，非逐帧精确匹配",
    "amcl_idle": "AMCL 因 /scan 不重放而永不激活 → bag map→odom(open3d_loc) 原样生效，无冲突",
    "budget": "回放预算=源 bag 窗口；回放比源慢会被 bag EOF 截断（bag_eof=True）",
}

GOAL_STATUS = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED", 2: "EXECUTING",
               3: "CANCELING", 1: "ACCEPTED", 0: "UNKNOWN"}


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def ros_bootstrap():
    """rclpy 起不来就 source humble 后 exec 重跑自身（保持 argv 原样）。"""
    try:
        import rclpy  # noqa: F401
    except Exception:
        argv = [sys.argv[0]] + sys.argv[1:]
        cmd = "source /opt/ros/humble/setup.bash >/dev/null 2>&1; exec %s %s" % (
            shlex.quote(sys.executable), " ".join(shlex.quote(a) for a in argv))
        os.execvp("bash", ["bash", "-c", cmd])


# ---------------- bag 预扫（sqlite 直查，不解码） ----------------

def _bag_dbs(bag_dir):
    dbs = sorted(Path(bag_dir).glob("*.db3"))
    if not dbs:
        sys.exit(f"[nav_replay] {bag_dir} 里没有 .db3（bag 路径=<trial>/bag）")
    return dbs


def first_topic_ts(bag_dir, topic):
    """首条消息的录制时戳（秒）；无则 None。"""
    best = None
    for db in _bag_dbs(bag_dir):
        con = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
        try:
            row = con.execute(
                "select min(m.timestamp) from messages m join topics t on m.topic_id=t.id "
                "where t.name=?", (topic,)).fetchone()
        finally:
            con.close()
        if row and row[0] is not None:
            best = row[0] * 1e-9 if best is None else min(best, row[0] * 1e-9)
    return best


def bag_end_ts(bag_dir):
    best = 0.0
    for db in _bag_dbs(bag_dir):
        con = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
        try:
            row = con.execute("select max(timestamp) from messages").fetchone()
        finally:
            con.close()
        if row and row[0]:
            best = max(best, row[0] * 1e-9)
    return best


def trial_goal(record_root, label):
    """从 trial_log.csv 取 goal_args → (x, y, yaw_deg, timeout)。"""
    path = Path(record_root) / "trial_log.csv"
    if not path.exists():
        return None
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            if row.get("label") == label:
                parts = row["goal_args"].split()
                x, y, yaw = float(parts[0]), float(parts[1]), float(parts[2])
                timeout = float(parts[3]) if len(parts) > 3 else 120.0
                return (x, y, yaw, timeout)
    return None


def parse_goal_str(goal_str):
    parts = goal_str.split()
    return (float(parts[0]), float(parts[1]), float(parts[2]),
            float(parts[3]) if len(parts) > 3 else 120.0)


# ---------------- nav2 侧 ----------------

def make_params_replay(out_dir, src_path=None):
    """派生 params：唯一改动=bt_xml 的 $(find-pkg-share humanoid_sim) → worktree 绝对路径
    （WSL 无 humanoid_sim 安装环境；BT 文件本身与真机同仓同文件，零内容改动）。
    src_path 用于参数 A/B：同一轨迹、只换 critic 参数（如 GoalAngle 0.5 vs 1.5）。"""
    src_path = Path(src_path) if src_path else DEFAULT_PARAMS
    src = src_path.read_text()

    def repl(m):
        target = BT_DIR / m.group(1)
        if not target.exists():
            sys.exit(f"[nav_replay] BT 文件缺: {target}")
        return f'"{target}"'

    out, nsub = re.subn(r'"\$\(find-pkg-share humanoid_sim\)/behavior_trees/([^"]+)"',
                        repl, src)
    if nsub != 1:
        sys.exit(f"[nav_replay] bt_xml substitution 替换数 {nsub} != 1，人工确认 yaml")
    dst = Path(out_dir) / "params_replay.yaml"
    dst.write_text(
        f"# nav_replay derived from {src_path}\n"
        f"# 唯一改动：bt_xml $(find-pkg-share humanoid_sim) → 本仓 worktree 绝对路径（内容零改动）\n"
        + out)
    return dst


class ReplayCtl:
    """回放控制节点：TF 绿灯 + /map 探针 + /cmd_vel /plan 时域录制。"""

    def __init__(self, node):
        from rclpy.qos import (QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy,
                               QoSHistoryPolicy)
        from rclpy.parameter import Parameter
        from tf2_msgs.msg import TFMessage
        from nav_msgs.msg import OccupancyGrid, Path
        from geometry_msgs.msg import Twist
        self.node = node
        # use_sim_time 由 rclpy 节点构造时预声明（Humble 实测 declare 会撞 already-declared），只改值
        node.set_parameters([Parameter("use_sim_time", value=True)])
        self.clock = node.get_clock()
        self.tf_last = {}   # (parent, child) -> stamp_sec（消息自带时戳=源 bag 时域）
        self.map_seen = False
        self.cmd = []       # (t_sim, vx, vy, wz)
        node.create_subscription(TFMessage, "/tf", self._cb_tf, 100)
        node.create_subscription(OccupancyGrid, "/map", self._cb_map,
                                 QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                                            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                                            history=QoSHistoryPolicy.KEEP_LAST, depth=1))
        node.create_subscription(Twist, "/cmd_vel", self._cb_cmd, 20)
        node.create_subscription(Path, "/plan", self._cb_plan, 10)

    def now(self):
        return self.clock.now().nanoseconds * 1e-9

    def _cb_tf(self, msg):
        for t in msg.transforms:
            self.tf_last[(t.header.frame_id, t.child_frame_id)] = \
                t.header.stamp.sec + t.header.stamp.nanosec * 1e-9

    def _cb_map(self, msg):
        self.map_seen = True

    def _cb_cmd(self, msg):
        self.cmd.append((self.now(), msg.linear.x, msg.linear.y, msg.angular.z))

    def _cb_plan(self, msg):
        self.plan_n = getattr(self, "plan_n", 0) + 1

    def tf_green(self):
        now = self.now()
        if now <= 0:
            return False
        for pair in (("map", "odom"), ("odom", "base_footprint")):
            st = self.tf_last.get(pair)
            if st is None or st <= 0 or now - st > 1.5:
                return False
        return True

    def ready(self):
        return self.tf_green() and self.map_seen


def _spin_until(executor, cond, timeout_wall, what):
    t0 = time.time()
    while time.time() - t0 < timeout_wall:
        executor.spin_once(timeout_sec=0.05)
        if cond():
            return True
    log(f"  !! 等待超时: {what}（{timeout_wall:.0f}s）")
    return False


def run_replay(trial_dir, goal, out_dir, rate=1.0, no_record=False, params_path=None):
    """单试次回放主流程。返回 results dict（并写 out_dir/results.json）。"""
    trial_dir = Path(trial_dir).resolve()
    bag = trial_dir / "bag"
    if not (bag / "metadata.yaml").exists():
        sys.exit(f"[nav_replay] 没有 {bag}/metadata.yaml（bag 嵌套在 <trial>/bag）")
    out_dir = Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    x, y, yaw_deg, goal_timeout = goal
    t_walk = first_topic_ts(bag, "/walk_mode")
    t_cmd = first_topic_ts(bag, "/cmd_vel")
    if t_walk is None and t_cmd is None:
        sys.exit(f"[nav_replay] bag 里 /walk_mode /cmd_vel 都没有，无法定 goal 锚点: {bag}")
    t_anchor = t_walk if t_walk is not None else t_cmd
    t_goal = t_anchor - 0.5   # 提前 0.5s 发，接近真机 goal≈walk_mode 时序
    t_end_bag = bag_end_ts(bag)
    log(f"goal=({x}, {y}, yaw {yaw_deg}°, timeout {goal_timeout:.0f}s) "
        f"锚点 {t_anchor:.2f}s（{'walk_mode' if t_walk is not None else 'cmd_vel'}）"
        f"bag 末尾 {t_end_bag:.1f}s")

    params = make_params_replay(out_dir, params_path)
    launch_cmd = ["ros2", "launch", "nav2_bringup", "bringup_launch.py",
                  f"map:={DEFAULT_MAP}", f"params_file:={params}",
                  "use_sim_time:=True", "autostart:=True"]

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.action import ActionClient
    from nav2_msgs.action import NavigateToPose
    from geometry_msgs.msg import PoseStamped

    rclpy.init()
    results = {"trial": trial_dir.name, "label": _match_label(trial_dir),
               "goal": {"x": x, "y": y, "yaw_deg": yaw_deg, "timeout_s": goal_timeout},
               "t_anchor_bag": t_anchor, "t_goal_bag": t_goal, "bag_end": t_end_bag,
               "rate": rate, "limits": LIMITS,
               "config": {"map": str(DEFAULT_MAP),
                          "params_origin": str(Path(params_path) if params_path else DEFAULT_PARAMS),
                          "params_replay": str(params),
                          "bt_xml": str(BT_DIR / "nav_no_spin_w_replanning.xml")}}
    nav2 = record = player = None
    try:
        nav2 = subprocess.Popen(launch_cmd, stdout=open(out_dir / "nav2.log", "w"),
                                stderr=subprocess.STDOUT, preexec_fn=os.setsid)
        time.sleep(2.0)
        if nav2.poll() is not None:
            results["status"] = "BOOTFAIL"
            results["bootfail"] = "launch_dead"
            raise RuntimeError("nav2 launch 秒退，看 nav2.log")

        node = Node("nav_replay_ctl")
        ctl = ReplayCtl(node)
        executor = SingleThreadedExecutor()
        executor.add_node(node)

        if not no_record:
            # record -o 目录不能预建/复用（ros2bag 直接拒跑），且旧包会污染本次 stats——重跑覆盖口径
            rep_bag = out_dir / "replay"
            if rep_bag.exists():
                shutil.rmtree(rep_bag)
                log(f"清掉旧回放包 {rep_bag}")
            record = subprocess.Popen(
                ["ros2", "bag", "record", "--use-sim-time", "-o", str(out_dir / "replay"),
                 *RECORD_TOPICS],
                stdout=open(out_dir / "record.log", "w"), stderr=subprocess.STDOUT,
                preexec_fn=os.setsid)

        player = subprocess.Popen(
            ["ros2", "bag", "play", str(bag), "--clock", f"--rate={rate}",
             "--topics", *REPLAY_TOPICS],
            stdout=open(out_dir / "play.log", "w"), stderr=subprocess.STDOUT,
            preexec_fn=os.setsid)

        log("等 nav2 绿灯（TF map→odom + odom→base_footprint 鲜度 + /map latched）...")
        if not _spin_until(executor, ctl.ready, BOOT_TIMEOUT, "TF+/map"):
            results["status"] = "BOOTFAIL"
            results["bootfail"] = "tf_or_map_dead"
        else:
            log(f"绿灯（sim {ctl.now():.2f}s）")
            client = ActionClient(node, NavigateToPose, "/navigate_to_pose")
            if not _spin_until(executor, lambda: client.server_is_ready(), 15.0,
                               "action server"):
                results["status"] = "NO_SERVER"
            else:
                while ctl.now() < t_goal and player.poll() is None:
                    executor.spin_once(timeout_sec=0.05)
                if player.poll() is not None:
                    results["status"] = "BAG_END_EARLY"   # bag 短于绿窗，锚点没到
                else:
                    # send-retry：REJECTED 根因=bt_navigator 激活前的竞态窗（SimpleActionServer
                    # 拒收未 active server 的 goal），激活即过——重试而非排 boot（goalclient
                    # send 看门狗同哲学：DDS/竞态一次性，重发几乎必然成功）。
                    gh, rejects = None, 0
                    retry_deadline = time.monotonic() + 30.0
                    while gh is None and time.monotonic() < retry_deadline \
                            and player.poll() is None:
                        g = PoseStamped()
                        g.header.frame_id = "map"
                        g.header.stamp = node.get_clock().now().to_msg()
                        g.pose.position.x, g.pose.position.y = x, y
                        g.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2)
                        g.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2)
                        goal_msg = NavigateToPose.Goal()
                        goal_msg.pose = g
                        results["t_goal_sent_bag"] = ctl.now()
                        gh_future = client.send_goal_async(goal_msg)
                        _spin_until(executor, lambda: gh_future.done(), 15.0, "goal response")
                        if not gh_future.done():
                            results["status"] = "NO_ACCEPT"
                            break
                        if gh_future.result().accepted:
                            gh = gh_future.result()
                            break
                        rejects += 1
                        results["rejected_n"] = rejects
                        log(f"goal 被 nav2 拒收（bt_navigator 未 active？第 {rejects} 次）"
                            f"→ 2s 后重试")
                        if time.monotonic() < retry_deadline and player.poll() is None:
                            time.sleep(2.0)
                    if gh is None and results.get("status") is None:
                        if player.poll() is not None:
                            results["status"] = "BAG_END_EARLY"
                        else:
                            results["status"] = "REJECTED"
                    if gh is not None:
                        log(f"goal 已受理（sim {ctl.now():.2f}s，源锚点 {t_goal:.2f}s"
                            f"{f'，重试 {rejects} 次' if rejects else ''}）")
                        result_future = gh.get_result_async()
                        bag_eof = False
                        while not result_future.done():
                            executor.spin_once(timeout_sec=0.1)
                            if ctl.now() - results["t_goal_sent_bag"] > goal_timeout:
                                log(f"goal 超时（与源同预算 {goal_timeout:.0f}s）→ cancel")
                                results["timeout_cancel"] = True
                                # rclpy 同步 gh.cancel_goal() 是无人 spin 的同步 service call
                                # = 死锁（实测卡死 37min），必须 async + 自己 spin 收响应
                                cf = gh.cancel_goal_async()
                                _spin_until(executor, lambda: cf.done(), 5.0, "cancel 响应")
                                break
                            if player.poll() is not None:   # bag 放完=源试次已结束
                                log("bag EOF（源试次结束）")
                                bag_eof = True
                                cf = gh.cancel_goal_async()
                                _spin_until(executor, lambda: cf.done(), 5.0, "cancel 响应")
                                break
                        _spin_until(executor, lambda: result_future.done(), 10.0,
                                    "result 收尾")
                        if result_future.done():
                            results["status"] = GOAL_STATUS.get(
                                result_future.result().status, "UNKNOWN")
                        else:
                            results["status"] = "CANCELED"
                        results["bag_eof"] = bag_eof
                        results["t_result_bag"] = ctl.now()
                        if results["status"] == "SUCCEEDED":
                            log(f"回放决策层 SUCCEEDED（sim {ctl.now():.2f}s）")
                        else:
                            log(f"回放终态 {results['status']}"
                                f"{'（bag EOF 截断）' if bag_eof else ''}")
    finally:
        _teardown(nav2, record, player)
        try:
            rclpy.shutdown()
        except Exception:
            pass

    _replay_stats_into(results, out_dir)
    (out_dir / "results.json").write_text(json.dumps(results, ensure_ascii=False, indent=2))
    log(f"REPLAY {trial_dir.name}: status={results.get('status')} "
        f"cmd={results.get('cmd_n')} wz_sat={results.get('wz_sat_frac')} "
        f"turns={results.get('turns')} plan_n={results.get('plan_n')}")
    return results


def _teardown(nav2, record, player):
    """只按自记 Popen pgid 清理（81 禁按名 pkill 同纪律）。"""
    for name, proc in (("player", player), ("record", record), ("nav2", nav2)):
        if proc is None or proc.poll() is not None:
            continue
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=15 if name == "nav2" else 10)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.wait(timeout=5)
        log(f"  {name} 已收摊")
    time.sleep(1.0)  # recorder finalize metadata


def _replay_stats_into(results, out_dir):
    """从回放 bag（--use-sim-time → 时戳=源 bag 时域）读回 /cmd_vel /plan 统计。"""
    sys.path.insert(0, str(TOOL_DIR))
    try:
        from bag_analyze import read_bag, dec_twist, dec_path
    except Exception as e:
        results["stats_error"] = f"bag_analyze 导入失败: {e}"
        return
    rbag = out_dir / "replay"
    if not (rbag / "metadata.yaml").exists():
        results["stats_error"] = "replay bag 不存在"
        return
    msgs = read_bag(str(rbag))
    if "/cmd_vel" in msgs:
        typ, series = msgs["/cmd_vel"]
        stamped = "TwistStamped" in typ
        rows = [(t, *dec_twist(b, stamped)) for t, b in series]
        (out_dir / "cmd_replay.csv").write_text(
            "t,vx,vy,wz\n" + "".join(f"{t:.3f},{vx:.4f},{vy:.4f},{wz:.4f}\n"
                                     for t, vx, vy, wz in rows))
        results.update(_cmd_stats([r[0] for r in rows],
                                  [r[1] for r in rows], [r[3] for r in rows]))
    if "/plan" in msgs:
        try:
            dec_path(msgs["/plan"][1][-1][1])  # 可解性自检（不落库）
        except Exception:
            pass
        results["plan_n"] = len(msgs["/plan"][1])


# ---------------- 指纹与对比 ----------------

def _cmd_stats(t, vx, wz):
    """决策层 cmd 指纹（bag_analyze v2 同口径 + 打圈圈数）。"""
    n = len(t)
    if n == 0:
        return {"cmd_n": 0, "zero_cmd_whole": True}
    turns = 0.0
    for i in range(1, n):
        turns += abs(wz[i]) * (t[i] - t[i - 1])
    turns /= 2 * math.pi
    active = [i for i in range(n) if abs(vx[i]) > 0.05 or abs(wz[i]) > 0.05]
    return {
        "cmd_n": n, "dur_s": round(t[-1] - t[0], 1),
        "wz_sat_frac": round(sum(1 for w in wz if abs(w) > WZ_SAT) / n, 3),
        "turns": round(turns, 2),
        "vx_mean": round(sum(vx) / n, 3),
        "vx_absmax": round(max(abs(v) for v in vx), 3),
        "wz_absmax": round(max(abs(w) for w in wz), 3),
        "zero_frac": round(1.0 - len(active) / n, 3),
        "zero_cmd_whole": len(active) == 0,
    }


def _pearson(xs, ys):
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    num = sum((a - mx) * (b - my) for a, b in zip(xs, ys))
    dx = math.sqrt(sum((a - mx) ** 2 for a in xs))
    dy = math.sqrt(sum((b - my) ** 2 for b in ys))
    return num / (dx * dy) if dx > 0 and dy > 0 else float("nan")


def load_cmd_series(bag_dir, t_from=None):
    """从 bag 读 /cmd_vel → rows (t, vx, vy, wz)（bag_analyze 复用，窗口裁剪）。"""
    from bag_analyze import read_bag, dec_twist
    msgs = read_bag(str(bag_dir))
    if "/cmd_vel" not in msgs:
        return None
    typ, series = msgs["/cmd_vel"]
    stamped = "TwistStamped" in typ
    rows = [(t, *dec_twist(b, stamped)) for t, b in series
            if t_from is None or t >= t_from]
    return rows or None


def _tw(rows):
    return ([r[0] for r in rows], [r[1] for r in rows], [r[3] for r in rows])


def compare_one(trial_dir, out_dir):
    """真机 vs 回放决策对比。写 compare.json，打印表。"""
    trial_dir, out_dir = Path(trial_dir).resolve(), Path(out_dir).resolve()
    sys.path.insert(0, str(TOOL_DIR))
    from bag_analyze import match_seqs

    res_path = out_dir / "results.json"
    if not res_path.exists():
        sys.exit(f"[nav_replay] 没有 {res_path}（先跑 replay）")
    rep_meta = json.loads(res_path.read_text())
    t_anchor = rep_meta["t_anchor_bag"]
    # 回放超时收摊判定：timeout_cancel 字段（新）或 t_result≈t_goal_sent+预算（旧结果兼容）
    g_timeout = (rep_meta.get("goal") or {}).get("timeout_s")
    rep_timeout = rep_meta.get("timeout_cancel")
    if rep_timeout is None and g_timeout and rep_meta.get("t_result_bag") \
            and rep_meta.get("t_goal_sent_bag") and not rep_meta.get("bag_eof"):
        rep_timeout = abs(rep_meta["t_result_bag"] - rep_meta["t_goal_sent_bag"]
                          - g_timeout) < 1.0

    src = load_cmd_series(trial_dir / "bag", t_anchor)
    rep = load_cmd_series(out_dir / "replay", t_anchor)
    out = {"trial": trial_dir.name, "replay_status": rep_meta.get("status"),
           "rep_timeout": bool(rep_timeout), "bag_eof": rep_meta.get("bag_eof"),
           "src_rc": _src_rc(trial_dir),
           "src": _cmd_stats(*_tw(src)) if src else {"cmd_n": 0, "zero_cmd_whole": True},
           "rep": _cmd_stats(*_tw(rep)) if rep else {"cmd_n": 0, "zero_cmd_whole": True},
           "limits": LIMITS}
    if src and rep:
        # match_seqs 行=(t, src_vx, src_vy, src_wz, rep_vx, rep_vy, rep_wz)
        m = match_seqs(src, rep, max_gap=0.15)
        out["pairs"] = len(m)
        if len(m) >= MIN_PAIRS:
            sv = [r[1] for r in m]
            sw = [r[3] for r in m]
            rv = [r[4] for r in m]
            rw = [r[6] for r in m]
            out["corr_vx"] = round(_pearson(sv, rv), 3)
            out["corr_wz"] = round(_pearson(sw, rw), 3)
            out["rmse_wz"] = round(math.sqrt(
                sum((a - b) ** 2 for a, b in zip(sw, rw)) / len(m)), 3)
            both = [(a, b) for a, b in zip(sw, rw) if abs(a) > 0.05 and abs(b) > 0.05]
            out["sign_agree_wz"] = round(
                sum(1 for a, b in both if (a > 0) == (b > 0)) / len(both), 3) if both else None
    out["verdict"] = judge(out)

    (out_dir / "compare.json").write_text(json.dumps(out, ensure_ascii=False, indent=2))
    s, r = out["src"], out["rep"]
    log(f"=== T3 对比 {trial_dir.name}（窗口 ≥{t_anchor:.2f}s）===")
    log(f"  {'':16s} {'真机nav2':>12s} {'回放nav2':>12s}")
    for k, name in (("cmd_n", "cmd_n"), ("dur_s", "dur_s"),
                    ("wz_sat_frac", "wz_sat_frac"), ("turns", "turns(∫|wz|dt)"),
                    ("zero_frac", "zero_frac")):
        log(f"  {name:16s} {str(s.get(k, '—')):>12s} {str(r.get(k, '—')):>12s}")
    if "pairs" in out:
        log(f"  配对 N={out['pairs']}  corr_vx={out.get('corr_vx')}  "
            f"corr_wz={out.get('corr_wz')}  rmse_wz={out.get('rmse_wz')}  "
            f"sign_wz={out.get('sign_agree_wz')}")
    log(f"  VERDICT: {out['verdict']}")
    return out


def judge(out):
    """复现判定（outcome-first，2026-12-01 六腿实证改口径）。

    旧口径 TURNS_SPIN 阈值判打圈已删——到达腿实证 turns=2.68 圈，旋转量是双足
    走廊常态，当判据必误判。真判据=outcome 对齐（src rc × 回放终态）；旋转量
    （turns/wz_sat）与 corr 只作指纹强度描述。保守：基础设施失败/EOF→INCONCLUSIVE。
    """
    s, r = out["src"], out["rep"]
    status = out["replay_status"]
    src_rc = out.get("src_rc")
    # 指纹强度：outcome 对齐成立时的佐证分级（非判据）
    if out.get("pairs", 0) >= MIN_PAIRS and out.get("corr_wz") is not None \
            and out.get("corr_vx") is not None:
        strong = out["corr_wz"] >= CORR_WZ_MIN and out["corr_vx"] >= CORR_VX_MIN
        fp = (f"指纹{'强' if strong else '弱'}（corr_wz={out['corr_wz']}"
              f"/corr_vx={out['corr_vx']}）")
    else:
        fp = "指纹 N/A（配对不足）"

    if status in ("NO_ACCEPT", "REJECTED", "BAG_END_EARLY"):
        return f"INCONCLUSIVE — 回放基础设施失败（{status}），非科学判定"
    if r.get("zero_cmd_whole") and not s.get("zero_cmd_whole"):
        return (f"NOT_REPRODUCED — 回放全程零 cmd（{status}），与源不同源"
                f"（零令竞态家族特征；对照 no-start/goalclient 语境）")
    if out.get("bag_eof"):
        if src_rc == 1:
            return ("INCONCLUSIVE — 源 rc=1（操作员取消），回放无操作员 → bag 末尾截断属预期，"
                    "取消决策本身不可回放")
        return (f"INCONCLUSIVE — 回放被 bag EOF 截断（{status}）→ 源包在 outcome 前结束"
                f"（短窗/录制截断），outcome 无法对齐；若回放确比源慢可加长窗口重跑")
    if src_rc == 0:
        if status == "SUCCEEDED":
            return f"REPRODUCED(到达) — 源 rc=0 且回放 SUCCEEDED；{fp}"
        return (f"NOT_REPRODUCED — 源 rc=0 到达而回放 {status}"
                f"{'（超时收摊）' if out.get('rep_timeout') else ''} → 决策层分叉")
    if src_rc == 124:
        if out.get("rep_timeout"):
            return f"REPRODUCED(不到达) — 源 rc=124 超时，回放同预算超时收摊；{fp}"
        if status == "SUCCEEDED":
            return (f"NOT_REPRODUCED — 源 rc=124 超时打圈而回放 SUCCEEDED → "
                    f"回放决策层能到达、真机不能 → 盘上参数/状态与车上有差")
        return (f"NOT_REPRODUCED — 源 rc=124 超时而回放 {status}"
                f"（nav2 自 abort ≠ 满预算）→ 决策层分叉")
    return f"INCONCLUSIVE — 源 rc={src_rc}（非 0/124）或无记录，outcome 无法对齐；{fp}"


# ---------------- 批量 ----------------

def load_trials(record_root):
    path = Path(record_root) / "trial_log.csv"
    if not path.exists():
        sys.exit(f"[nav_replay] {path} 不存在")
    rows = []
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            ts, label = row.get("ts"), row.get("label")
            if not ts or not label:
                continue
            # 目录名={date}_{bagts}_{label}（bagts 与 label 数字段一致），glob 匹配最稳
            cands = [d for d in Path(record_root).glob(f"{ts[:8]}*_{label}")
                     if d.is_dir() and (d / "bag" / "metadata.yaml").exists()]
            if len(cands) > 1:
                log(f"  !! {label} 目录歧义 {len(cands)} 个，取第一个")
            d = cands[0] if cands else Path(record_root) / f"{ts[:8]}_{label}"
            rows.append({"dir": d, "label": label, "ts": ts, "rc": row.get("rc"),
                         "has_bag": (d / "bag" / "metadata.yaml").exists(),
                         "goal_args": row.get("goal_args", "")})
    return rows


def cmd_run(args):
    trials = load_trials(args.record_root)
    keep = []
    for t in trials:
        if args.label and args.label != t["label"] and not t["label"].startswith(args.label):
            continue
        if args.rc and str(t["rc"]) != str(args.rc):
            continue
        if args.only and not any(s in t["label"] for s in args.only.split(",")):
            continue
        keep.append(t)
    log(f"计划 {len(keep)}/{len(trials)} 试次：")
    for t in keep:
        log(f"  {t['label']}  rc={t['rc']}  bag={'✓' if t['has_bag'] else '✗缺'}  "
            f"goal={t['goal_args']}")
    if args.dry_run:
        log("dry-run 结束，未动手。")
        return
    summary = []
    for t in keep:
        if not t["has_bag"]:
            log(f"跳过 {t['label']}（无 bag）")
            continue
        goal = parse_goal_str(t["goal_args"]) if len(t["goal_args"].split()) >= 3 else None
        if goal is None:
            log(f"跳过 {t['label']}（goal_args 无法解析）")
            continue
        out = t["dir"].parent / f"replay_{t['label']}"
        try:
            res = run_replay(t["dir"], goal, out, rate=args.rate,
                             params_path=getattr(args, "params", None))
            cmp_ = compare_one(t["dir"], out)
            summary.append({"label": t["label"], "src_rc": t["rc"],
                            "replay_status": res.get("status"),
                            "bag_eof": res.get("bag_eof"),
                            "src_turns": cmp_["src"].get("turns"),
                            "rep_turns": cmp_["rep"].get("turns"),
                            "rep_wz_sat": cmp_["rep"].get("wz_sat_frac"),
                            "corr_wz": cmp_.get("corr_wz"), "verdict": cmp_["verdict"]})
        except SystemExit as e:
            log(f"!! {t['label']} 中止: {e}")
        except Exception as e:
            log(f"!! {t['label']} 异常: {type(e).__name__}: {e}")
    log("=== 批量汇总 ===")
    log(f"  {'label':18s} {'rc':>4s} {'回放status':>10s} {'eof':>4s} {'src_trn':>7s} "
        f"{'rep_trn':>7s} {'rep_wzs':>7s} {'corr_wz':>8s}  verdict")
    for s in summary:
        log(f"  {s['label']:18s} {str(s['src_rc']):>4s} {str(s['replay_status']):>10s} "
            f"{'Y' if s.get('bag_eof') else '':>4s} {str(s['src_turns']):>7s} "
            f"{str(s['rep_turns']):>7s} {str(s['rep_wz_sat']):>7s} "
            f"{str(s['corr_wz']):>8s}  {s['verdict']}")
    Path(args.record_root, "replay_summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2))
    log(f"汇总落盘 {Path(args.record_root, 'replay_summary.json')}")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("replay", help="单试次回放")
    p.add_argument("trial_dir", help="真机 trial 目录（bag 在 <trial>/bag）")
    p.add_argument("--goal", help='"x y yaw_deg [timeout]"，缺省取 trial_log.csv')
    p.add_argument("--out", help="输出目录，缺省 <trial_dir>_replay/")
    p.add_argument("--rate", type=float, default=1.0, help="回放倍速（默认 1.0）")
    p.add_argument("--no-record", action="store_true", help="不录回放 rosbag（只留结果）")
    p.add_argument("--params", help="参数 yaml 覆盖（同轨迹参数 A/B 用；缺省本仓 nav2_real.yaml）")
    p.set_defaults(fn=lambda a: run_replay(
        a.trial_dir,
        parse_goal_str(a.goal) if a.goal else _goal_from_trial(a.trial_dir),
        a.out or f"{a.trial_dir.rstrip('/')}_replay",
        rate=a.rate, no_record=a.no_record, params_path=a.params))

    p = sub.add_parser("compare", help="真机 vs 回放对比")
    p.add_argument("trial_dir")
    p.add_argument("out_dir")
    p.set_defaults(fn=lambda a: compare_one(a.trial_dir, a.out_dir))

    p = sub.add_parser("run", help="批量 replay+compare")
    p.add_argument("record_root", help="含 trial_log.csv 的记录根目录")
    p.add_argument("--label", help="按 label 前缀过滤（如 auto_）")
    p.add_argument("--rc", help="按 rc 过滤（124=超时打圈腿）")
    p.add_argument("--only", help="按 label 子串过滤（逗号分隔，如 174226,174820）")
    p.add_argument("--rate", type=float, default=1.0)
    p.add_argument("--params", help="参数 yaml 覆盖（同轨迹参数 A/B 用）")
    p.add_argument("--dry-run", action="store_true", help="只列计划不动手")
    p.set_defaults(fn=cmd_run)

    args = ap.parse_args()
    ros_bootstrap()
    args.fn(args)


def _match_label(trial_dir):
    """目录名={date}_{bagts}_{label}：用 csv 逐行 endswith 匹配（label 自身含 '_'，如 auto_160608）。"""
    d = Path(trial_dir).resolve()
    path = d.parent / "trial_log.csv"
    if path.exists():
        with open(path, newline="") as f:
            for row in csv.DictReader(f):
                lab, ts = row.get("label") or "", (row.get("ts") or "")[:8]
                if lab and d.name.endswith(f"_{lab}") and (not ts or d.name.startswith(ts)):
                    return lab
    return d.name.split("_", 1)[1] if "_" in d.name else d.name


def _goal_from_trial(trial_dir):
    d = Path(trial_dir).resolve()
    label = _match_label(d)
    g = trial_goal(d.parent, label)
    if g is None:
        sys.exit(f"[nav_replay] trial_log.csv 里找不到 {label}，用 --goal 指定")
    return g


def _src_rc(trial_dir):
    """源试次 rc（trial_log.csv）：0=到达、124=超时、1=取消/其他、None=无记录。"""
    d = Path(trial_dir).resolve()
    label = _match_label(d)
    path = d.parent / "trial_log.csv"
    if path.exists():
        with open(path, newline="") as f:
            for row in csv.DictReader(f):
                ts = (row.get("ts") or "")[:8]
                if (row.get("label") or "") == label and (not ts or d.name.startswith(ts)):
                    try:
                        return int(row.get("rc") or "")
                    except ValueError:
                        return None
    return None


if __name__ == "__main__":
    main()
