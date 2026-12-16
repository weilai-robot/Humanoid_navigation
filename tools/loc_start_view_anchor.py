#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""loc_start_view_anchor.py — 用「已知位姿的建图起点静止视角」独立判别候选位姿。

为什么需要它
------------
定位节点的全局 fitness 是整幅点云在 0.2 m 体素下的最近邻重叠率。robot_lab 的
PCD 是倒装原生图，地面+天花板占绝大多数，而地面/天花板绕竖直轴 yaw 旋转时完全
不变。于是「地面/天花板对得很好」的位姿也可能拿到 0.9x 的 fitness，仅凭节点
fitness 或整图墙带无法回答：**这个位姿到底是不是真实位姿**。

本工具换一个与日志/PCD 无关的参照：建图回放 bag 的最前面若干秒机器人静止
（`/Odometry` ≈ 0），所以这段窗口里的点云是**位姿已知（= 地图原点）的静止视角**。
把待判定的单帧扫描配准到这个静止视角上（只用离地墙带、只做双向最近邻/栅格
重叠），就能在不使用静态 PCD 的情况下估计该扫描在地图中的位姿。

为什么可信
----------
- 扫描与静止视角来自两个独立 bag（建图回放 vs 待测包），不共享 fitness 链路；
- 默认只取离地 0.5–2.2 m 的墙带，地面/天花板不参与，yaw 不再天然不变；
- 全局搜索（yaw 0–360° 逐度 + 2D FFT 平移相关）不做初值假设；
- `--validate-known` 可做往返自检：把已知位姿 K 的扫描先逆变换到伪 odom 帧，
  再让搜索把它找回来，用真实数据核对恢复精度（robot_lab 实测 ≤0.8°/6 cm）。

局限（诚实声明）
----------------
- 需要建图回放 bag 的前若干秒确实静止（工具会读 `/Odometry` 检查并把漂移打印
  出来；超过阈值只告警不中止）；
- 静止视角只覆盖该视角可见的墙，覆盖率不是 100%；工具给的是**相对优劣 + 全局
  峰位**，不是绝对真值；
- 两次采集间隔较久时，家具/门/杂物变化会降低覆盖率，但不会系统性地把 180°
  对偶抬高；
- 墙带高度依赖地面 z（倒装图地面以上 z 更小），参数给错会让整带失效；
- 单帧扫描有视角遮挡，`src_cov` 只应横向比较，不应作为绝对置信度。

用法（先 source ROS 与本工作区）：
  source /opt/ros/humble/setup.bash && source install/setup.bash
  python3 tools/loc_start_view_anchor.py \\
      --anchor-bag ~/humanoid_ws/rosbag/robot_lab_20261030_reg \\
      --anchor-window 12.4 --anchor-ground-z 1.287 \\
      --scan-bag ~/bags/stand_diag_20261107_stress --scan-offset 100 \\
      --scan-ground-z 1.12 \\
      --candidate startup_lock,-1.481,4.274,-171.7 \\
      --candidate r2_found,0.078,-0.155,9.1 \\
      --json /tmp/anchor.json

往返自检（同一 bag 的 t=60 s 扫描，已知 odom 位姿）：
  python3 tools/loc_start_view_anchor.py \\
      --anchor-bag ~/humanoid_ws/rosbag/robot_lab_20261030_reg \\
      --anchor-window 12.4 --anchor-ground-z 1.287 \\
      --scan-bag ~/humanoid_ws/rosbag/robot_lab_20261030_reg --scan-offset 60 \\
      --scan-ground-z 1.287 --validate-known 1.209,2.844,-152.845
"""

import argparse
import json
import math
import os
import sys

import numpy as np
from scipy.signal import fftconvolve
from scipy.spatial import cKDTree


def _import_ros():
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import PointCloud2
        from sensor_msgs_py import point_cloud2
        from nav_msgs.msg import Odometry
    except ImportError:
        sys.exit("ROS 2 Python 依赖不可用：先 source /opt/ros/humble/setup.bash 与 install/setup.bash")
    return rosbag2_py, deserialize_message, PointCloud2, point_cloud2, Odometry


def _reader(bag, topics):
    rosbag2_py, _, _, _, _ = _import_ros()
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
           rosbag2_py.ConverterOptions("", ""))
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    return r


def _cloud_xyz(msg, point_cloud2):
    p = np.asarray(point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z")),
                   dtype=np.float64)
    return p[np.isfinite(p).all(axis=1)]


def _yaw_of(q):
    return math.degrees(math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


def collect_anchor_view(bag, topic, window_s):
    """聚合建图回放起播后 window_s 内的静止点云，并用 /Odometry 检查确实静止。"""
    _, deserialize_message, PointCloud2, point_cloud2, Odometry = _import_ros()
    r = _reader(bag, [topic, "/Odometry"])
    t0 = None
    pts = []
    odom = []
    first_cloud_t = None
    while r.has_next():
        tp, data, t = r.read_next()
        if t0 is None:
            t0 = t
        dt = (t - t0) * 1e-9
        if dt > window_s:
            break
        if tp == "/Odometry":
            m = deserialize_message(data, Odometry)
            p = m.pose.pose
            odom.append((dt, p.position.x, p.position.y, p.position.z,
                         _yaw_of(p.orientation)))
        else:
            m = deserialize_message(data, PointCloud2)
            p = _cloud_xyz(m, point_cloud2)
            if first_cloud_t is None:
                first_cloud_t = dt
            pts.append(p)
    if not pts:
        sys.exit(f"建图回放 bag 的 {topic} 在前 {window_s} s 内没有点云")
    pts = np.vstack(pts)
    drift = ""
    if odom:
        xs = np.array([o[1:3] for o in odom])
        dr = float(np.max(np.linalg.norm(xs - xs[0], axis=1)))
        drift = f"anchor /Odometry xy drift over window: {dr:.4f} m"
        if dr > 0.10:
            drift += "  [warn] 起点窗口不静止，锚点视角可能被运动污染"
    return pts, drift


def collect_scan(bag, topic, offset_s, min_points):
    """取 offset_s 之后第一帧 >min_points 的点云（单帧，不聚合）。"""
    _, deserialize_message, PointCloud2, point_cloud2, _ = _import_ros()
    r = _reader(bag, [topic])
    t0 = None
    while r.has_next():
        _tp, data, t = r.read_next()
        if t0 is None:
            t0 = t
        dt = (t - t0) * 1e-9
        if dt < offset_s:
            continue
        m = deserialize_message(data, PointCloud2)
        p = _cloud_xyz(m, point_cloud2)
        if len(p) >= min_points:
            return p, dt
    sys.exit(f"bag 中 {topic} 在 {offset_s} s 之后没有 >{min_points} 点的扫描")


def wall_band(pts, ground_z, low, high, z_up):
    if z_up:
        sel = (pts[:, 2] > ground_z + low) & (pts[:, 2] < ground_z + high)
    else:
        sel = (pts[:, 2] < ground_z - low) & (pts[:, 2] > ground_z - high)
    return pts[sel][:, :2]


def voxel_downsample(xy, res):
    if not len(xy):
        return xy
    key = np.floor(xy / res).astype(np.int64)
    _, idx = np.unique(key, axis=0, return_index=True)
    return xy[idx]


def raster(xy, res, half):
    n = int(round(2 * half / res))
    g = np.zeros((n, n), dtype=np.float32)
    ij = np.floor((xy + half) / res).astype(np.int64)
    ok = ((ij[:, 0] >= 0) & (ij[:, 0] < n) & (ij[:, 1] >= 0) & (ij[:, 1] < n))
    g[ij[ok, 1], ij[ok, 0]] = 1.0
    return g, int(ok.sum()), int((~ok).sum())


def global_search(src_xy, tgt_xy, res, half, yaw_step):
    """yaw 逐度 + 2D FFT 平移相关；返回按重叠像元数排序的峰列表。"""
    G, tgt_cells, _ = raster(tgt_xy, res, half)
    tgt_cov = max(tgt_cells, 1)
    peaks = []
    for deg in range(0, 360, int(round(yaw_step))):
        a = math.radians(deg)
        R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        B, src_cells, dropped = raster(src_xy @ R.T, res, half)
        if src_cells == 0:
            continue
        C = fftconvolve(G, B[::-1, ::-1], mode="full")  # C[k] = sum_u G[u+k] B[u]
        k = np.unravel_index(np.argmax(C), C.shape)
        ov = float(C[k])
        if ov <= 0:
            continue
        tx = (k[1] - (B.shape[1] - 1)) * res
        ty = (k[0] - (B.shape[0] - 1)) * res
        peaks.append({"overlap_cells": ov, "yaw_deg": deg, "tx": tx, "ty": ty,
                      "src_cov": ov / src_cells, "tgt_cov": ov / tgt_cov,
                      "src_dropped": dropped})
    peaks.sort(key=lambda p: -p["overlap_cells"])
    return peaks


def distinct_peaks(peaks, n, yaw_gap=8.0, xy_gap=1.0):
    out = []
    for p in peaks:
        if any(abs(p["yaw_deg"] - q["yaw_deg"]) < yaw_gap
               and math.hypot(p["tx"] - q["tx"], p["ty"] - q["ty"]) < xy_gap
               for q in out):
            continue
        out.append(p)
        if len(out) >= n:
            break
    return out


def pose_quality(tree, src_xy, x, y, yaw_deg):
    a = math.radians(yaw_deg)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    q = src_xy @ R.T + np.array([x, y])
    d, _ = tree.query(q, k=1)
    return {"pct_lt_10cm": float(np.mean(d < 0.10)),
            "pct_lt_20cm": float(np.mean(d < 0.20)),
            "median_cm": float(np.median(d) * 100.0),
            "p90_cm": float(np.percentile(d, 90) * 100.0)}


def rotate_into_frame(xy, x, y, yaw_deg):
    """把地图坐标点表达成伪 odom 坐标：p_fake = R_K^T (p_map - t_K)。"""
    a = math.radians(yaw_deg)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    return (xy - np.array([x, y])) @ R


def main():
    ap = argparse.ArgumentParser(
        description="用建图起点静止视角独立判别候选地图位姿（不用静态 PCD 的 fitness）",
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--anchor-bag", required=True, help="建图回放 bag（含位姿已知的静止起点）")
    ap.add_argument("--anchor-window", type=float, default=12.0, help="起点静止窗口长度 s")
    ap.add_argument("--anchor-ground-z", type=float, required=True, help="建图帧地面 z")
    ap.add_argument("--scan-bag", required=True, help="待判定 bag")
    ap.add_argument("--scan-offset", type=float, default=0.0, help="取 offset 之后第一帧 s")
    ap.add_argument("--scan-ground-z", type=float, required=True, help="待测扫描地面 z")
    ap.add_argument("--topic", default="/cloud_registered")
    ap.add_argument("--min-points", type=int, default=1000)
    ap.add_argument("--band-low", type=float, default=0.5, help="墙带离地最低高度 m")
    ap.add_argument("--band-high", type=float, default=2.2, help="墙带离地最高高度 m")
    ap.add_argument("--z-up", action="store_true", help="常规 z 朝上图（默认倒装图）")
    ap.add_argument("--res", type=float, default=0.05, help="栅格分辨率 m")
    ap.add_argument("--half", type=float, default=16.0, help="栅格半边长 m")
    ap.add_argument("--yaw-step", type=float, default=1.0, help="yaw 搜索步长 deg")
    ap.add_argument("--candidate", action="append", default=[], metavar="NAME,X,Y,YAW",
                    help="待评分候选位姿（map_T_odom），可重复")
    ap.add_argument("--validate-known", default=None, metavar="X,Y,YAW",
                    help="往返自检：把扫描按已知位姿逆变换到伪 odom 帧，检查能否找回")
    ap.add_argument("--json", default=None, help="结果 JSON 输出路径")
    ap.add_argument("--png", default=None, help="可选：最优峰俯视叠加图")
    args = ap.parse_args()

    anchor, drift = collect_anchor_view(
        args.anchor_bag, args.topic, args.anchor_window)
    scan, scan_dt = collect_scan(
        args.scan_bag, args.topic, args.scan_offset, args.min_points)
    print(f"anchor clouds: {len(anchor)} pts (window {args.anchor_window:.1f} s)"
          f"  {drift}")
    print(f"scan: {len(scan)} pts (bag_t={scan_dt:.2f} s)")

    ab = voxel_downsample(
        wall_band(anchor, args.anchor_ground_z, args.band_low, args.band_high,
                  args.z_up), args.res)
    sb = voxel_downsample(
        wall_band(scan, args.scan_ground_z, args.band_low, args.band_high,
                  args.z_up), args.res)
    print(f"wall band: anchor {len(ab)} cells, scan {len(sb)} cells"
          f" (band {args.band_low:.1f}-{args.band_high:.1f} m)")
    if len(ab) < 100 or len(sb) < 100:
        sys.exit("墙带点太少：检查地面 z / --z-up / --band-*")

    result = {"setup": vars(args), "anchor_drift": drift,
              "scan_bag_t": scan_dt,
              "anchor_band_cells": len(ab), "scan_band_cells": len(sb)}

    # ---- 往返自检 ----
    if args.validate_known:
        try:
            kx, ky, kyaw = (float(v) for v in args.validate_known.split(","))
        except ValueError:
            sys.exit("--validate-known 格式应为 X,Y,YAW")
        fake = rotate_into_frame(sb, kx, ky, kyaw)
        peaks = global_search(fake, ab, args.res, args.half, args.yaw_step)
        if not peaks:
            sys.exit("往返自检无峰：墙带点可能全部超出 "
                     f"±{args.half:.0f} m 栅格（检查 --half / --band-* / 地面 z）")
        top = distinct_peaks(peaks, 1)[0]
        err_xy = math.hypot(top["tx"] - kx, top["ty"] - ky)
        err_yaw = abs((top["yaw_deg"] - kyaw + 180.0) % 360.0 - 180.0)
        print(f"\n[validate-known] known=({kx:.3f},{ky:.3f},{kyaw:.2f}deg) "
              f"recovered=({top['tx']:.3f},{top['ty']:.3f},{top['yaw_deg']:.1f}deg) "
              f"err={err_xy*100:.1f} cm / {err_yaw:.2f} deg")
        result["validate_known"] = {
            "known": [kx, ky, kyaw],
            "recovered": [top["tx"], top["ty"], top["yaw_deg"]],
            "xy_error_m": err_xy, "yaw_error_deg": err_yaw,
            "peak": top}

    # ---- 主判定 ----
    peaks = global_search(sb, ab, args.res, args.half, args.yaw_step)
    if not peaks:
        sys.exit("全局搜索无峰：墙带点可能全部超出 "
                 f"±{args.half:.0f} m 栅格（检查 --half / --band-* / 地面 z）")
    top = distinct_peaks(peaks, 6)
    print("\n全局搜索峰（重叠像元 / yaw / 平移 / 扫描覆盖率 / 锚点覆盖率）：")
    for p in top:
        print(f"  ov={p['overlap_cells']:6.0f}  yaw={p['yaw_deg']:3.0f}  "
              f"t=({p['tx']:7.3f},{p['ty']:7.3f})  "
              f"src_cov={p['src_cov']:.3f}  anchor_cov={p['tgt_cov']:.3f}")
    result["peaks"] = top

    tree = cKDTree(ab)
    cand = []
    for spec in args.candidate:
        try:
            name, x, y, yaw = spec.split(",")
            x, y, yaw = float(x), float(y), float(yaw)
        except ValueError:
            sys.exit(f"--candidate 格式应为 NAME,X,Y,YAW: {spec!r}")
        q = pose_quality(tree, sb, x, y, yaw)
        q.update({"name": name, "x": x, "y": y, "yaw_deg": yaw})
        cand.append(q)
        print(f"  {name:16s} ({x:7.3f},{y:7.3f},{yaw:8.2f})  "
              f"<10cm={q['pct_lt_10cm']:.3f} <20cm={q['pct_lt_20cm']:.3f} "
              f"med={q['median_cm']:.1f}cm p90={q['p90_cm']:.1f}cm")
    result["candidates"] = cand

    # 最优峰与各候选的距离，用于判断候选是否就是峰
    for c in cand:
        c["dist_to_best_peak_m"] = math.hypot(
            c["x"] - top[0]["tx"], c["y"] - top[0]["ty"])
        c["yaw_to_best_peak_deg"] = abs(
            (c["yaw_deg"] - top[0]["yaw_deg"] + 180.0) % 360.0 - 180.0)
    if cand:
        print("\n候选与最优峰差：")
        for c in cand:
            print(f"  {c['name']:16s} {c['dist_to_best_peak_m']*100:6.1f} cm / "
                  f"{c['yaw_to_best_peak_deg']:.2f} deg")

    if args.png:
        _plot(args.png, ab, sb, top[:2])

    if args.json:
        with open(args.json, "w") as f:
            json.dump(result, f, ensure_ascii=False, indent=2)
        print(f"\nJSON: {args.json}")


def _plot(png, anchor_xy, scan_xy, peaks):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("[warn] matplotlib 不可用，跳过 --png", file=sys.stderr)
        return
    fig, axes = plt.subplots(1, len(peaks), figsize=(9 * len(peaks), 8), squeeze=False)
    for ax, p in zip(axes[0], peaks):
        a = math.radians(p["yaw_deg"])
        R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        q = scan_xy @ R.T + np.array([p["tx"], p["ty"]])
        ax.scatter(anchor_xy[:, 0], anchor_xy[:, 1], s=1, c="0.75", label="anchor view")
        ax.scatter(q[:, 0], q[:, 1], s=2, c="crimson", label="scan")
        ax.set_title(f"yaw={p['yaw_deg']:.0f} t=({p['tx']:.2f},{p['ty']:.2f}) "
                     f"ov={p['overlap_cells']:.0f}")
        ax.set_aspect("equal", adjustable="box")
        ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(png, dpi=130)
    print(f"叠加图: {png}")


if __name__ == "__main__":
    main()
