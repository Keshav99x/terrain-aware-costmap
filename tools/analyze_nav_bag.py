"""Analyse a navigation-trial bag from tools/run_nav_trial.bash.

Reports ground-truth path, lateral (sideways) speed, wheel-odometry drift,
SLAM map->odom jumps, odom->base_footprint height/attitude, terrain risk,
the share of /map walls with no real rock nearby ("phantom" lidar walls),
distance to goal, and EKF height error.

Usage: python3 tools/analyze_nav_bag.py BAG_DIR [GOAL_X GOAL_Y]
"""
import math
import re
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

BAG = sys.argv[1]
ROCKS_SDF = (Path(__file__).resolve().parents[1] / "src" / "costmap_research_bringup" / "models"
             / "mars_rocks" / "model.sdf")
ROBOT = "turtlebot3_waffle"


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rp_of(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return math.degrees(roll), math.degrees(pitch)


reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=BAG, storage_id="mcap"),
            rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in reader.get_all_topics_and_types()}
gt, odom, map_odom, odom_base_z, last_map, risk_max = [], [], [], [], None, []
cmd = []
while reader.has_next():
    topic, data, stamp = reader.read_next()
    t = stamp * 1e-9
    if topic not in types:
        continue
    msg = deserialize_message(data, get_message(types[topic]))
    if topic == "/ground_truth/odom":
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        gt.append((t, p.x, p.y, p.z, yaw_of(q), *rp_of(q)))
    elif topic == "/odom":
        p = msg.pose.pose.position
        odom.append((t, p.x, p.y, yaw_of(msg.pose.pose.orientation)))
    elif topic == "/tf":
        for tr in msg.transforms:
            if tr.header.frame_id == "map" and tr.child_frame_id == "odom":
                p = tr.transform.translation
                map_odom.append((t, p.x, p.y, yaw_of(tr.transform.rotation)))
            if tr.header.frame_id == "odom" and tr.child_frame_id == "base_footprint":
                odom_base_z.append((t, tr.transform.translation.z, *rp_of(tr.transform.rotation)))
    elif topic == "/map":
        last_map = msg
    elif topic == "/terrain/risk_grid":
        d = np.array(msg.data, dtype=np.int16)
        risk_max.append(int(d.max()) if d.size else -1)
    elif topic == "/cmd_vel":
        cmd.append((t, msg.linear.x, msg.angular.z))

gt = np.array(gt)
print(f"ground-truth samples {len(gt)}, odom {len(odom)}, map->odom {len(map_odom)}")
if len(gt) > 10:
    # Down-sample to 10 Hz and compute body-frame velocities.
    keep = [0]
    for i in range(1, len(gt)):
        if gt[i, 0] - gt[keep[-1], 0] >= 0.1:
            keep.append(i)
    g = gt[keep]
    dt = np.diff(g[:, 0]); vx = np.diff(g[:, 1]) / dt; vy = np.diff(g[:, 2]) / dt
    yaw = g[:-1, 4]
    v_fwd = np.cos(yaw) * vx + np.sin(yaw) * vy
    v_lat = -np.sin(yaw) * vx + np.cos(yaw) * vy
    moving = np.hypot(vx, vy) > 0.03
    print(f"path length {np.sum(np.hypot(np.diff(g[:,1]), np.diff(g[:,2]))):.2f} m; "
          f"start ({g[0,1]:.2f},{g[0,2]:.2f}) end ({g[-1,1]:.2f},{g[-1,2]:.2f})")
    print(f"z range {g[:,3].min():.3f}..{g[:,3].max():.3f} m; |roll| max {np.abs(g[:,5]).max():.1f} deg; "
          f"|pitch| max {np.abs(g[:,6]).max():.1f} deg")
    if moving.any():
        lat = np.abs(v_lat[moving])
        print(f"lateral speed while moving: median {np.median(lat):.3f} m/s, max {lat.max():.3f} m/s; "
              f"samples > 0.05 m/s: {np.mean(lat > 0.05) * 100:.1f} %  (forward max {np.abs(v_fwd).max():.2f} m/s)")
        worst = np.argsort(-np.abs(v_lat))[:3]
        for i in worst:
            print(f"   t={g[i,0]-g[0,0]:6.1f}s at ({g[i,1]:.2f},{g[i,2]:.2f}) v_fwd={v_fwd[i]:+.3f} v_lat={v_lat[i]:+.3f} "
                  f"roll={g[i,5]:+.1f} pitch={g[i,6]:+.1f}")
    if odom:
        o = np.array(odom)
        go = np.interp(o[:, 0], g[:, 0], g[:, 1]), np.interp(o[:, 0], g[:, 0], g[:, 2])
        err = np.hypot(o[:, 1] - go[0], o[:, 2] - go[1])
        print(f"wheel odom position error vs ground truth: final {err[-1]:.3f} m, max {err.max():.3f} m")
if len(map_odom) > 2:
    m = np.array(map_odom)
    jumps = np.hypot(np.diff(m[:, 1]), np.diff(m[:, 2]))
    yawj = np.degrees(np.abs(np.angle(np.exp(1j * np.diff(m[:, 3])))))
    big = jumps > 0.05
    print(f"map->odom corrections: {len(m)} updates, max jump {jumps.max():.3f} m / {yawj.max():.1f} deg, "
          f"jumps > 5 cm: {int(big.sum())}")
if odom_base_z:
    z = np.array(odom_base_z)
    print(f"odom->base_footprint: z range {z[:,1].min():.3f}..{z[:,1].max():.3f} m, "
          f"|roll| max {np.abs(z[:,2]).max():.1f}, |pitch| max {np.abs(z[:,3]).max():.1f} deg")
if risk_max:
    print(f"risk grid max value over run: {max(risk_max)} (>= 90 is lethal)")
if last_map is not None:
    info = last_map.info; d = np.array(last_map.data).reshape(info.height, info.width)
    rocks = []
    text = open(ROCKS_SDF).read()
    for x, y, sx in re.findall(r"<visual[^>]*>\s*<pose>([-\d.]+) ([-\d.]+) [-\d.]+.*?<scale>([\d.]+)", text, re.S):
        rocks.append((float(x), float(y), float(sx)))
    occ = np.argwhere(d >= 65)
    xs = info.origin.position.x + (occ[:, 1] + 0.5) * info.resolution
    ys = info.origin.position.y + (occ[:, 0] + 0.5) * info.resolution
    near = np.zeros(len(occ), dtype=bool)
    for rx, ry, rs in rocks:
        near |= np.hypot(xs - rx, ys - ry) < rs + 0.35
    print(f"/map: {len(occ)} occupied cells; {int(near.sum())} near the {len(rocks)} real rocks; "
          f"{int((~near).sum())} phantom (no rock within reach) = "
          f"{(~near).mean() * 100 if len(occ) else 0:.0f} %")
if len(sys.argv) >= 4 and len(gt):
    goal = np.array([float(sys.argv[2]), float(sys.argv[3])])
    print(f"distance to goal: start {np.hypot(*(gt[0,1:3]-goal)):.2f} m, end {np.hypot(*(gt[-1,1:3]-goal)):.2f} m; "
          f"lowest point {gt[:,3].min()-gt[0,3]:+.3f} m relative to start")
if odom_base_z and len(gt) and np.abs(np.array(odom_base_z)[:,1]).max() > 0:
    z = np.array(odom_base_z)
    true_dz = np.interp(z[:,0], gt[:,0], gt[:,3]) - gt[0,3]
    print(f"EKF height error vs ground truth: median {np.median(np.abs(z[:,1]-true_dz)):.3f} m, "
          f"max {np.abs(z[:,1]-true_dz).max():.3f} m")
