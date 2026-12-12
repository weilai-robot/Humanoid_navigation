#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""loc_map_ambiguity_check.py — 用墙带重叠独立判别“哪个候选位姿与地图真正吻合”。

为什么需要它
------------
定位节点的 fitness 是整幅点云在 0.2 m 体素下的最近邻重叠率。robot_lab 的 PCD 是
倒装安装的原生图（地面锚 z≈+1.29、地面以上在 z 更小的方向），点云里地面+天花板占
绝大多数，而房间在 180° yaw 旋转下近似对称。于是“地面/天花板对得很好”的假峰也能
拿到 0.93 以上的 fitness，仅凭节点 fitness 无法判别。

本工具去掉地面/天花板，只留人可站立高度的墙带，用双向最近邻距离比较候选位姿：
  scan→map：扫描墙点离地图墙带多近（覆盖地图的程度）
  map→scan：地图墙带离扫描墙点多近（被扫描解释的程度，注意扫描视场只覆盖一部分）
并可选地画俯视叠加图。

用法（先 source ROS 与工作区）：
  source /opt/ros/humble/setup.bash && source install/setup.bash
  python3 tools/loc_map_ambiguity_check.py \\
      --bag ~/bags/stand_diag_20261107_stress --start-offset 100 \\
      --map localization/open3d_loc/maps/robot_lab_20261030.pcd \\
      --scan-ground-z 1.12 --map-ground-z 1.29 \\
      --pose startup_lock,-1.481,4.274,-171.7 \\
      --pose r2_found,0.078,-0.155,9.1 \\
      --png /tmp/loc_amb.png

坐标约定：
  --z-up            地面以上 z 更大（常规图）；默认按倒装图处理（地面以上 z 更小）
  --band-low/--band-high  墙带相对地面的高度范围，默认 0.5–2.2 m

局限：单帧扫描只覆盖视场内的结构；本工具给的是相对优劣，不是绝对真值。
"""

import argparse
import math
import os
import sys

import numpy as np
from scipy.spatial import cKDTree


def load_pcd_xyz(path):
    with open(path, "rb") as f:
        raw = f.read()
    end = raw.index(b"DATA binary\n") + len(b"DATA binary\n")
    header = raw[:end].decode("ascii", errors="replace").splitlines()
    fields, sizes, types, counts = [], [], [], []
    n_points = 0
    for line in header:
        tok = line.split()
        if not tok:
            continue
        if tok[0] == "FIELDS":
            fields = tok[1:]
        elif tok[0] == "SIZE":
            sizes = [int(v) for v in tok[1:]]
        elif tok[0] == "TYPE":
            types = tok[1:]
        elif tok[0] == "COUNT":
            counts = [int(v) for v in tok[1:]]
        elif tok[0] == "POINTS":
            n_points = int(tok[1])
    if not fields or not n_points:
        sys.exit(f"PCD 头解析失败: {path}")
    if not counts:
        counts = [1] * len(fields)
    np_types = {"F": "f", "U": "u", "I": "i"}
    dtype = np.dtype([
        (name, f"{np_types[t]}{s}", (c,) if c > 1 else ())
        for name, s, t, c in zip(fields, sizes, types, counts)
    ])
    arr = np.frombuffer(raw[end:end + dtype.itemsize * n_points], dtype=dtype)
    pts = np.stack([arr["x"], arr["y"], arr["z"]], axis=1).astype(np.float64)
    return pts[np.isfinite(pts).all(axis=1)]


def read_first_scan(bag, topic, start_offset):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    t0 = None
    while reader.has_next():
        _topic, data, t = reader.read_next()
        if t0 is None:
            t0 = t
        if t - t0 < start_offset * 1e9:
            continue
        msg = deserialize_message(data, PointCloud2)
        pts = np.asarray(
            point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z")),
            dtype=np.float64)
        pts = pts[np.isfinite(pts).all(axis=1)]
        if len(pts) > 1000:
            return pts, (t - t0) / 1e9
    sys.exit(f"bag 中 {topic} 在 {start_offset}s 之后没有 >1000 点的扫描")


def pose_matrix(x, y, yaw_deg):
    a = math.radians(yaw_deg)
    M = np.eye(3)
    M[0, 0] = M[1, 1] = math.cos(a)
    M[0, 1] = -math.sin(a)
    M[1, 0] = math.sin(a)
    M[0, 2], M[1, 2] = x, y
    return M


def band(pts, ground_z, low, high, z_up):
    if z_up:
        sel = (pts[:, 2] > ground_z + low) & (pts[:, 2] < ground_z + high)
    else:
        sel = (pts[:, 2] < ground_z - low) & (pts[:, 2] > ground_z - high)
    return pts[sel]


def symmetric_pose_about(center_xy, pose, yaw_deg):
    """绕地图 bbox 中心把位姿转 180°：x'=2cx-x, y'=2cy-y, yaw'=yaw+180."""
    return (2 * center_xy[0] - pose[0], 2 * center_xy[1] - pose[1],
            (yaw_deg + 180.0 + 180.0) % 360.0 - 180.0)


def stats(d):
    return (np.median(d), np.percentile(d, 90), np.mean(d < 0.10), np.mean(d < 0.20))


def plot_overlay(png, map_band, scan_band, candidates, center_xy):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("[warn] matplotlib 不可用，跳过 --png", file=sys.stderr)
        return
    n = len(candidates)
    fig, axes = plt.subplots(1, n, figsize=(9 * n, 8), squeeze=False)
    for ax, c in zip(axes[0], candidates):
        M = c["M"]
        p = scan_band[:, :2] @ M[:2, :2].T + M[:2, 2]
        ax.scatter(map_band[:, 0], map_band[:, 1], s=1, c="0.75", label="map wall band")
        ax.scatter(p[:, 0], p[:, 1], s=2, c="crimson", label="scan wall band")
        ax.scatter([M[0, 2]], [M[1, 2]], marker="*", s=600, c="blue",
                   label="candidate robot xy")
        ax.scatter([center_xy[0]], [center_xy[1]], marker="+", s=200, c="k",
                   label="map bbox center")
        ax.set_title(c["title"])
        ax.set_xlabel("map x [m]")
        ax.set_ylabel("map y [m]")
        ax.set_aspect("equal", adjustable="box")
        ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(png, dpi=130)
    print(f"叠加图: {png}")


def main():
    ap = argparse.ArgumentParser(
        description="墙带双向最近邻判别候选位姿与地图的吻合度（定位假峰诊断）",
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--bag", required=True)
    ap.add_argument("--topic", default="/cloud_registered")
    ap.add_argument("--start-offset", type=float, default=0.0, help="取 offset 后第一帧扫描 s")
    ap.add_argument("--map", required=True, help="静态地图 pcd（binary）")
    ap.add_argument("--scan-ground-z", type=float, required=True,
                    help="扫描帧地面 z（可从 pcd 地面峰或 bag 观测取）")
    ap.add_argument("--map-ground-z", type=float, required=True, help="地图地面 z")
    ap.add_argument("--band-low", type=float, default=0.5, help="墙带离地最低高度 m")
    ap.add_argument("--band-high", type=float, default=2.2, help="墙带离地最高高度 m")
    ap.add_argument("--z-up", action="store_true", help="常规 z 朝上图（默认倒装图）")
    ap.add_argument("--pose", action="append", required=True, metavar="NAME,X,Y,YAW",
                    help="候选位姿（map_T_base），可重复")
    ap.add_argument("--yaw180", action="store_true",
                    help="为每个候选追加绕地图 bbox 中心 180° 的对称位姿（对称假峰探针）")
    ap.add_argument("--png", default=None, help="可选：俯视叠加图输出路径")
    args = ap.parse_args()

    mp = load_pcd_xyz(os.path.expanduser(args.map))
    scan, bag_t = read_first_scan(
        os.path.expanduser(args.bag), args.topic, args.start_offset)
    sb = band(scan, args.scan_ground_z, args.band_low, args.band_high, args.z_up)
    mb = band(mp, args.map_ground_z, args.band_low, args.band_high, args.z_up)
    print(f"scan: {len(scan)} pts (bag_t={bag_t:.2f}s) -> band {len(sb)}")
    print(f"map : {len(mp)} pts -> band {len(mb)}")
    if len(sb) < 100 or len(mb) < 100:
        sys.exit("墙带点太少：检查 --scan-ground-z/--map-ground-z 与 --z-up")

    center = 0.5 * (mp[:, :2].min(axis=0) + mp[:, :2].max(axis=0))
    print(f"map bbox center: ({center[0]:.3f}, {center[1]:.3f})")

    cands = []
    for spec in args.pose:
        try:
            name, x, y, yaw = spec.split(",")
            pose = (float(x), float(y), float(yaw))
        except ValueError:
            sys.exit(f"--pose 格式应为 NAME,X,Y,YAW: {spec!r}")
        cands.append({"name": name, "pose": pose,
                      "M": pose_matrix(*pose)})
        if args.yaw180:
            sy = symmetric_pose_about(center, pose, pose[2])
            cands.append({"name": name + "_yaw180", "pose": sy,
                          "M": pose_matrix(*sy)})

    tree_s = cKDTree(sb[:, :2])
    tree_m = cKDTree(mb[:, :2])
    print(f"{'candidate':22s} {'scan->map med':>13s} {'p90':>7s} {'<10cm':>7s} {'<20cm':>7s}"
          f" | {'map->scan med':>13s} {'p90':>7s} {'<10cm':>7s} {'<20cm':>7s}")
    for c in cands:
        M = c["M"]
        p = sb[:, :2] @ M[:2, :2].T + M[:2, 2]
        d_sm, _ = tree_m.query(p, k=1)
        back = mb[:, :2] @ M[:2, :2] + M[:2, 2]   # 逆变换（R 正交）
        d_ms, _ = tree_s.query(back, k=1)
        sm, ms = stats(d_sm), stats(d_ms)
        c["stats"] = (sm, ms)
        c["title"] = (f"{c['name']}  pose=({M[0, 2]:.2f}, {M[1, 2]:.2f}, "
                      f"{c['pose'][2]:.1f}deg)  scan->map <10cm={sm[2] * 100:.1f}%")
        print(f"{c['name']:22s} {sm[0]*100:12.1f}cm {sm[1]*100:6.1f}cm "
              f"{sm[2]*100:6.1f}% {sm[3]*100:6.1f}% | {ms[0]*100:12.1f}cm "
              f"{ms[1]*100:6.1f}cm {ms[2]*100:6.1f}% {ms[3]*100:6.1f}%")

    if args.png:
        plot_overlay(os.path.expanduser(args.png), mb, sb, cands, center)


if __name__ == "__main__":
    main()