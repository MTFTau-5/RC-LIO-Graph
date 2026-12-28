"""Check distant XYZ transport, snapshot reuse and the legacy cutoff through ROS 2."""
import argparse
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField

ROOT = Path(__file__).resolve().parents[1]


def hall():
    """Three distant patches with floors, two wall normals and vertical details."""
    x, y = np.meshgrid(np.arange(-55, 56)*.07, np.arange(-55, 56)*.07)
    floor = np.column_stack((20.+x.ravel(), y.ravel(), np.zeros(x.size)))
    u, v = np.meshgrid(np.arange(-40, 41)*.07, np.arange(41)*.075)
    walls = np.vstack((np.column_stack((np.full(u.size, 23.), u.ravel(), v.ravel())),
                       np.column_stack((20.+u.ravel(), np.full(u.size, 3.), v.ravel()))))
    posts = np.array([(20.+1.81*i+.2, 1.83*j+.2, .1*k)
                      for i in range(-1, 2) for j in range(-1, 2) for k in range(1, 39)])
    patch = np.vstack((floor, walls, posts))
    points = []
    for a in (0., np.pi/2, np.pi):
        c, s = np.cos(a), np.sin(a)
        points.append(patch @ np.array([[c, s, 0.], [-s, c, 0.], [0., 0., 1.]]))
    out = np.vstack(points).astype('<f4')
    assert (np.linalg.norm(out, axis=1) > 13).all()
    assert (np.linalg.norm(out, axis=1) < 25).all()
    return out


def trial(output, name, points, *, load_map=None, legacy=False):
    log_path, map_path = output/(name+'.log'), output/(name+'.map')
    if map_path.exists():
        map_path.unlink()
    args = [ROOT/'build/lixvo_node', '--ros-args', '--params-file', ROOT/'config/indoor.yaml']
    args += ['--params-file', ROOT/'config'/('range_legacy.yaml' if legacy else 'range25.yaml')]
    args += ['-p', 'use_external_imu:=false', '-p', 'global_odom_source:=eskf',
             '-p', 'lio_mount_rpy_deg:=[0.0,0.0,0.0]', '-p', 'save_on_exit:=true',
             '-p', 'save_path:='+str(map_path)]
    if load_map:
        args += ['-p', 'load_map:='+str(load_map),
                 '-p', 'map_from_odom_xyyaw_deg:=[0.0,0.0,0.0]']
    rclpy.init()
    node = rclpy.create_node('range_transport_test')
    poses = node.create_publisher(Odometry, '/Odometry', 10)
    clouds = node.create_publisher(PointCloud2, '/cloud_registered_body', 10)
    received, status = [], []

    def observe(msg):
        d = msg.status[0]
        status.append(dict(state=d.message, **{v.key: v.value for v in d.values}))

    node.create_subscription(DiagnosticArray, '/lixvo/status', observe, 50)
    subscription = node.create_subscription(Odometry, '/lixvo/global', received.append, 100)
    with log_path.open('w') as stream:
        worker = subprocess.Popen(args, stdout=stream, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic()+15
            while poses.get_subscription_count() == 0 or clouds.get_subscription_count() == 0:
                rclpy.spin_once(node, timeout_sec=.05)
                if worker.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(f'ROS discovery failed, see {log_path}')
            # Confirmation uses non-overlapping 0.9s windows. Keep enough
            # observations after discovery for both sides of that check.
            for i in range(80 if load_map else 40):
                if i == 40:
                    assert received and status[-1]['global_valid'] == 'true', log_path
                    until = time.monotonic()+1.25
                    while time.monotonic() < until:
                        rclpy.spin_once(node, timeout_sec=.01)
                    assert status[-1]['state'] == 'LOST' and status[-1]['global_valid'] == 'false'
                    before, pause = len(received), len(status)

                odom = Odometry()
                odom.header.stamp.sec = 10+i//10
                odom.header.stamp.nanosec = (i % 10)*100_000_000
                odom.header.frame_id = 'odom'
                odom.child_frame_id = 'body'
                odom.pose.pose.orientation.w = 1.
                cloud = PointCloud2()
                cloud.header.stamp = odom.header.stamp
                cloud.header.frame_id = 'body'
                cloud.height, cloud.width = 1, len(points)
                cloud.point_step, cloud.row_step = 12, 12*len(points)
                cloud.is_dense = True
                cloud.fields = [PointField(name=n, offset=4*k, datatype=PointField.FLOAT32, count=1)
                                for k, n in enumerate(('x', 'y', 'z'))]
                cloud.data = points.tobytes()
                if load_map and 40 <= i < 55:
                    assert len(received) == before, 'published an old global transform after loss'
                poses.publish(odom)
                clouds.publish(cloud)
                until = time.monotonic()+.12
                while time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=.01)
            until = time.monotonic()+1
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.02)
            if worker.poll() is not None:
                raise RuntimeError(f'Backend exited early, see {log_path}')
        finally:
            if worker.poll() is None:
                worker.send_signal(signal.SIGINT)
                try:
                    worker.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    worker.kill()
                    worker.wait()
            node.destroy_subscription(subscription)
            node.destroy_node()
            rclpy.shutdown()
    assert worker.returncode == 0, log_path
    log = log_path.read_text()
    assert 'backend:' not in log, log_path
    if legacy and load_map is None:
        assert not received and not map_path.exists(), log_path
        assert 'CLOUD_RANGE max_m=13.00 layered=0 sparse_planes=0' in log
        return {'global_samples': 0, 'cutoff_verified': True}
    assert received and map_path.exists(), log_path
    assert 'CLOUD_RANGE max_m=25.00 layered=1 sparse_planes=1' in log
    assert 'sc_range_m=25.00 sc_grid=25x48/50x50' in log
    counts = re.findall(r'key_corners=(\d+) key_triangles=(\d+)', log)
    assert counts and any(int(k) > 0 and int(t) > 0 for k, t in counts), log_path
    assert re.search(r'range_bands=0/0/[1-9]\d*/0', log), log_path
    if load_map:
        assert log.count('RELOCALIZATION_SUCCESS') == 2 and 'Using saved map range/window/SC++ settings' in log
        assert any(r['state'] == 'RELOCALIZING' and r['local_valid'] == 'true' and
                   r['global_valid'] == 'false' for r in status[pause:])
        assert len(received) > before and any(r['global_valid'] == 'true' for r in status[pause:])
    ply = output/(name+'.ply')
    subprocess.run([ROOT/'build/lixvo_map', 'export', map_path, ply], check=True)
    lines = ply.read_text().splitlines()
    xyz = np.array([[float(v) for v in row.split()] for row in lines[lines.index('end_header')+1:]])
    assert len(xyz) and (np.linalg.norm(xyz, axis=1) > 13).all()
    error = max(np.linalg.norm([m.pose.pose.position.x, m.pose.pose.position.y,
                               m.pose.pose.position.z]) for m in received)
    assert error < .02, (name, error)
    return {'global_samples': len(received), 'max_position_error_m': float(error),
            'exported_points': len(xyz), 'key_counts': counts}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=ROOT/'build/range_validation/ros_hall')
    parser.add_argument('--domain', type=int, default=127)
    args = parser.parse_args()
    args.out = args.out.resolve()
    args.out.mkdir(parents=True, exist_ok=True)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                      ROS_LOG_DIR=str(args.out/'ros'))
    points = hall()
    results = {'input_points_per_scan': len(points)}
    results['wide'] = trial(args.out, 'wide', points)
    results['reload_with_legacy_parameters'] = trial(
        args.out, 'reload', points, load_map=args.out/'wide.map', legacy=True)
    results['legacy_cutoff'] = trial(args.out, 'legacy', points, legacy=True)
    (args.out/'summary.json').write_text(json.dumps(results, indent=2)+'\n')
    print(json.dumps(results, indent=2))


if __name__ == '__main__':
    main()
