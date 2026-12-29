"""Replay airy_turn.mcap through the real polka_node, once per config; save raw clouds, TF and outputs as npz."""
import os, subprocess, sys, time, copy, yaml, numpy as np, rclpy, rosbag2_py
from pathlib import Path
from ament_index_python.packages import get_package_prefix
from rclpy.serialization import deserialize_message
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, LaserScan
from sensor_msgs_py import point_cloud2 as pc2

bag, out = sys.argv[1], Path(sys.argv[2]); out.mkdir(exist_ok=True)
NODE = os.path.join(get_package_prefix('polka'), 'lib', 'polka', 'polka_node')
NAMES = ['front', 'rear', 'left_front']
SELF = dict(enabled=True, box_names=['rear', 'front'],
            rear=dict(x_min=-0.75, x_max=0.1, y_min=-0.42, y_max=0.42, z_min=-0.1, z_max=0.62),
            front=dict(x_min=0.1, x_max=0.80, y_min=-0.45, y_max=0.62, z_min=-0.1, z_max=0.62))
base = dict(output_frame_id='base_footprint', output_rate=50.0, enable_gpu=False, timestamp_strategy='earliest',
            motion_compensation=dict(enabled=False),
            outputs=dict(cloud=dict(enabled=True), scan=dict(enabled=True, z_min=0.2, z_max=0.5, range_min=0.1)),
            source_names=NAMES,
            sources={n: dict(topic=f'/pointcloud/airy_{n}', imu_topic=f'/imu/airy_{n}', qos_reliability='reliable', qos_history_depth=5) for n in NAMES})
def cfg(deskew=True, height=None, footprint=None, voxel=None, **filters):
    c = copy.deepcopy(base); o = c['outputs']['cloud']
    if deskew: c['motion_compensation'] = dict(enabled=True, imu_topic='/imu/airy_rear', translation='odometry', odom_topic='/articulated_steering_controller/odom')
    if filters: o['filters'] = {k: dict(enabled=True, **v) for k, v in filters.items()}
    if height: o['height_cap'] = dict(enabled=True, **height)
    if footprint: o['self_filter'] = footprint
    if voxel: o['voxel'] = dict(enabled=True, leaf_size=voxel)
    return c
# keep these numbers in step with FILTERS in render.py, which checks them against the node's output
RUNS = dict(merged=cfg(False), deskew=cfg(),
            range=cfg(range=dict(min=0.1, max=2.0)),
            angular=cfg(angular=dict(ranges=[90.0, 180.0])),
            invert=cfg(angular=dict(ranges=[90.0, 180.0], invert=True)),
            box=cfg(box=dict(x_min=-1.6, x_max=1.4, y_min=-0.6, y_max=2.2, z_min=0.05, z_max=1.8)),
            height=cfg(height=dict(z_min=0.1, z_max=1.0)),
            footprint=cfg(footprint=SELF), voxel=cfg(voxel=0.1))
RUNS = {k: v for k, v in RUNS.items() if k in sys.argv[3:] or not sys.argv[3:]}

r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
msgs = []
while r.has_next():
    t, raw, ns = r.read_next(); msgs.append((ns, t, deserialize_message(raw, get_message(types[t]))))
def xyz(m): return np.stack([pc2.read_points(m, [k])[k].ravel() for k in 'xyz'], 1).astype('f4')
def stamp(m): return m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
raw = {}
for i, (ns, t, m) in enumerate(msgs):
    if 'pointcloud' in t: raw[f"{t.split('airy_')[1]}|{stamp(m)}"] = xyz(m)
np.savez(out / 'raw.npz', **raw)
tfs = [(tr.header.stamp.sec * 10**9 + tr.header.stamp.nanosec, tr.header.frame_id, tr.child_frame_id,
        *[getattr(tr.transform.translation, k) for k in 'xyz'], *[getattr(tr.transform.rotation, k) for k in 'xyzw'])
       for _, t, m in msgs if t.startswith('/tf') for tr in m.transforms]
np.save(out / 'tf.npy', np.array(tfs, dtype=object), allow_pickle=True)

rclpy.init(); node = rclpy.create_node('replay')
latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
pubs = {t: node.create_publisher(get_message(ty), t, latched if t == '/tf_static' else 50) for t, ty in types.items()}
clk = node.create_publisher(Clock, '/clock', 10)
got = {}
node.create_subscription(PointCloud2, '/polka/merged_cloud', lambda m: got.setdefault('cloud', []).append(m), 10)
node.create_subscription(LaserScan, '/polka/merged_scan', lambda m: got.setdefault('scan', []).append(m), 10)
def spin(s):
    end = time.time() + s
    while time.time() < end: rclpy.spin_once(node, timeout_sec=0.002)
def tick(ns):
    c = Clock(); c.clock.sec, c.clock.nanosec = divmod(int(ns), 10**9); clk.publish(c)
stat = [m for m in msgs if m[1] == '/tf_static']; live = [m for m in msgs if m[1] != '/tf_static']
for name, c in RUNS.items():
    got.clear(); p = out / f'{name}.yaml'; p.write_text(yaml.safe_dump({'polka': {'ros__parameters': c}}))
    proc = subprocess.Popen([NODE, '--ros-args', '-r', '__node:=polka', '--params-file', str(p), '-p', 'use_sim_time:=true'], stdout=open(out / f'{name}.log', 'w'), stderr=subprocess.STDOUT)
    try:
        tick(live[0][0] - 10**8); spin(3)
        for _, t, m in stat: pubs[t].publish(m)
        spin(1); last = live[0][0]
        for ns, t, m in live:
            while last < ns: last = min(ns, last + 5 * 10**6); tick(last); spin(0.02)
            pubs[t].publish(m); spin(0.003)
        for _ in range(20): last += 5 * 10**6; tick(last); spin(0.02)
    finally:
        proc.terminate(); proc.wait(10)
    cl = got.get('cloud', []); sc = got.get('scan', [])
    print(name, 'clouds', [(stamp(m) % 10**10 / 1e9, m.width * m.height) for m in cl], 'scans', len(sc), flush=True)
    d = {f'c{stamp(m)}_{i}': xyz(m) for i, m in enumerate(cl)}
    d |= {f's{stamp(m)}_{i}': np.r_[m.angle_min, m.angle_increment, np.array(m.ranges)] for i, m in enumerate(sc)}
    np.savez(out / f'{name}.npz', **d)
