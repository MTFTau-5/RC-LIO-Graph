"""Real-time ROS loopback. Measure arrival latency in the subscriber's ROS clock."""
import argparse
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2, JointState
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from std_srvs.srv import Trigger

ROOT = Path(__file__).resolve().parents[1]
NS = 10**9


def stamp(msg):
    return msg.header.stamp.sec*NS+msg.header.stamp.nanosec


def usage(pid):
    stat = Path(f'/proc/{pid}/stat').read_text().split()
    return (int(stat[13])+int(stat[14]))/os.sysconf('SC_CLK_TCK'), int(stat[23])*os.sysconf('SC_PAGE_SIZE')


def trial(args, mode):
    enabled = mode != 'off'
    source = 'local_opt' if mode == 'graph' else 'eskf'
    node = rclpy.create_node('localization_probe')
    imu = node.create_publisher(Imu, '/mg365/imu', 100)
    odom = node.create_publisher(Odometry, '/Odometry', 20)
    cloud = node.create_publisher(PointCloud2, '/cloud_registered_body', 20)
    wheels = node.create_publisher(JointState, '/wheel_states', 30)
    save = node.create_client(Trigger, '/lixvo/save')
    status, local, opt, glob = [], [], [], []
    clock = lambda: node.get_clock().now().nanoseconds

    def record(msg):
        d = msg.status[0]
        status.append(dict(received=clock(), state=d.message, **{v.key: v.value for v in d.values}))

    def check_covariance(msg):
        for cov in (msg.pose.covariance, msg.twist.covariance):
            assert np.linalg.eigvalsh(np.array(cov).reshape(6, 6)).min() > 0, stamp(msg)

    def receive_local(msg):
        received = clock()
        p = msg.pose.pose.position
        if len(local) % 200 == 0:
            check_covariance(msg)
        local.append((stamp(msg), received, (p.x, p.y, p.z)))

    def receive_opt(msg):
        check_covariance(msg)
        opt.append(stamp(msg))

    node.create_subscription(DiagnosticArray, '/lixvo/status', record, 100)
    node.create_subscription(Odometry, '/lixvo/odom', receive_local, 200)
    node.create_subscription(Odometry, '/lixvo/local_opt', receive_opt, 100)
    node.create_subscription(Odometry, '/lixvo/global', lambda m: glob.append(stamp(m)), 100)
    path = args.out/f'{mode}.map'
    command = [str(args.node), '--ros-args', '--params-file', str(ROOT/'config/indoor.yaml'),
               '-p', 'lio_mount_rpy_deg:=[0.0,0.0,0.0]', '-p', 'global_odom_source:='+source,
               '-p', 'use_wheels:=true', '-p', 'wheel_radii:=[0.05,0.05,0.05]',
               '-p', 'wheel_geometry:=[1.0,0.0,0.2,0.0,1.0,0.2,-1.0,0.0,0.2]',
               '-p', 'enable_local_optimizer:='+str(enabled).lower(), '-p', 'save_path:='+str(path)]
    grid = np.arange(-18, 19)*.09
    points = np.array([(x, y, z) for a in grid for b in grid
                       for x, y, z in ((a, b, -1.), (2., a, b), (a, 2., b))], dtype='f4')
    scan = create_cloud_xyz32(Header(frame_id='body'), points)
    msg = Odometry(child_frame_id='body')
    msg.header.frame_id = 'camera_init'
    msg.pose.pose.orientation.w = 1.
    inertial = Imu()
    inertial.linear_acceleration.z = 9.80665
    gaps = []
    steps = round(args.seconds*200)
    if (mode == 'graph' or (mode == 'shadow' and args.compare_sources)) and not args.benchmark_only:
        for length in (.5, 1, 3, 5, 10):
            gaps.append(('lio', steps, steps+round(length*200)))
            steps = gaps[-1][2]+500
        gaps.append(('imu', steps, steps+100))
        steps += 600
    steps += 100
    log = (args.out/f'{mode}.log').open('w')
    measurements = None
    proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
    try:
        deadline = time.monotonic()+10
        while not all(pub.get_subscription_count() for pub in (imu, odom, cloud, wheels)) or not status:
            assert proc.poll() is None and time.monotonic() < deadline, log.name
            rclpy.spin_once(node, timeout_sec=.02)
        start = clock()+100_000_000
        cpu0, mem0 = usage(proc.pid)
        peak = mem0
        measurements = (args.out/f'{mode}_resources.csv').open('w', buffering=1)
        resources = csv.writer(measurements, lineterminator='\n')
        resources.writerow(['elapsed_s', 'cpu_s', 'rss_bytes', 'local_count', 'opt_count',
                            'global_count', 'imu_dropped', 'opt_dropped', 'backend_dropped'])
        saves = []
        for k in range(steps):
            target = start+k*5_000_000
            while clock() < target:
                rclpy.spin_once(node, timeout_sec=max(0., min(.002, (target-clock())/NS)))
            gap = next((sensor for sensor, begin, end in gaps if begin <= k < end), None)
            t = rclpy.time.Time(nanoseconds=target).to_msg()
            if gap != 'imu':
                inertial.header.stamp = t
                imu.publish(inertial)
            if k % 4 == 0:
                w = JointState(header=Header(stamp=t), velocity=[0., 0., 0.])
                if steps-90 <= k < steps-55:
                    w.velocity[1] = 100.
                wheels.publish(w)
            if k % 20 == 0 and gap != 'lio':
                msg.header.stamp = scan.header.stamp = t
                odom.publish(msg)
                cloud.publish(scan)
            if k == 360 or (k > 360 and k % 2000 == 0):
                saves.append(save.call_async(Trigger.Request()))
            if k % 20 == 0:
                cpu, mem = usage(proc.pid)
                peak = max(peak, mem)
                if k % 200 == 0:
                    resources.writerow([k//200, round(cpu-cpu0, 3), mem, len(local), len(opt), len(glob),
                                        *(status[-1][key] for key in ('imu_dropped', 'opt_dropped', 'backend_dropped'))])
            if k == round(args.seconds*200)-1:
                cpu1, mem1 = usage(proc.pid)
        until = time.monotonic()+.12
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.005)
        assert proc.poll() is None, log.name
    finally:
        if measurements is not None:
            measurements.close()
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        proc.wait(timeout=10)
        log.close()
        node.destroy_node()
        with (args.out/f'{mode}.jsonl').open('w') as stream:
            stream.writelines(json.dumps(row)+'\n' for row in status)
        with (args.out/f'{mode}.csv').open('w') as f:
            writer = csv.writer(f, lineterminator='\n')
            writer.writerow(['sample_ns', 'control_received_ns', 'latency_ms'])
            writer.writerows((t, n, (n-t)*1e-6) for t, n, _ in local)
    assert local and glob and bool(opt) == enabled
    assert saves and saves[0].result().success and path.stat().st_size > 100
    assert all(b[0] > a[0] for a, b in zip(local, local[1:]))
    assert all(b > a for a, b in zip(opt, opt[1:])) and all((t-start) % 100_000_000 == 0 for t in opt)
    assert any(d['active_odom_source'] == source for d in status)
    assert any(d['wheel_rejected_mask'] == '2' and d['state'] == 'DEGRADED' for d in status)
    assert all(d['global_valid'] == 'false' for d in status if d['local_valid'] == 'false')
    benchmark = [(t, n) for t, n, _ in local if start+NS <= t < start+args.seconds*NS]
    samples, arrivals = np.array(benchmark).T
    summary = dict(mode=mode, warmup_s=1, duration_s=args.seconds, samples=len(samples),
                   coverage=len(samples)/((args.seconds-1)*200), cpu_percent=100*(cpu1-cpu0)/args.seconds,
                   rss_delta_mb=(mem1-mem0)/1e6, peak_rss_mb=peak/1e6,
                   latency_p99_ms=np.percentile((arrivals-samples)*1e-6, 99),
                   interval_p99_ms=np.percentile(np.diff(arrivals)*1e-6, 99),
                   backend_peak=max(int(d['backend_queue']) for d in status),
                   opt_peak=max(int(d['opt_queue']) for d in status),
                   drops={k: int(status[-1][k]) for k in ('imu_dropped','opt_dropped','backend_dropped')}, gaps=[])
    for sensor, begin, end in gaps:
        low, high = start+begin*5000000, start+end*5000000
        during = [d for d in status if low+350000000 < d['received'] < high]
        assert during and all(d['global_valid'] == 'false' for d in during), (sensor, begin, during)
        assert not any(low <= t < high for t in opt)
        if sensor == 'imu' or end-begin >= 200:
            assert any(d['state'] == 'LOST' for d in during), during[-1]
        after = [d for d in status if high <= d['received'] < high+2400000000]
        restored = next(d for d in after if d['active_odom_source'] == source and d['opt_valid'] == 'true'
                        and int(d['last_opt_ns']) >= high and d['global_valid'] == 'true')
        assert any(d['active_odom_source'] == 'eskf' and d['local_valid'] == 'true' for d in after)
        positions = np.array([p for t, _, p in local if low-200000000 <= t < high+2400000000])
        valid = next(d for d in after if d['global_valid'] == 'true' and int(d['last_global_update_ns']) >= high)
        summary['gaps'].append(dict(sensor=sensor, seconds=(end-begin)/200,
                                    global_recovery_ms=(valid['received']-high)*1e-6,
                                    last_opt_ns=during[-1]['last_opt_ns'], age_ms=during[-1]['last_opt_age_ms'],
                                    last_global_ns=during[-1]['last_global_update_ns'],
                                    global_age_ms=during[-1]['last_global_update_age_ms'],
                                    fallback_ms=(next(d['received'] for d in after
                                                      if d['active_odom_source'] == 'eskf')-high)*1e-6,
                                    recovery_ms=(restored['received']-high)*1e-6,
                                    jump_m=np.linalg.norm(np.diff(positions, axis=0), axis=1).max()))
    print(json.dumps(summary), flush=True)
    (args.out/f'{mode}.json').write_text(json.dumps(summary, indent=2)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--node', type=Path, default=ROOT/'build/lixvo_node')
    parser.add_argument('--out', type=Path, default=ROOT/'build/v15/recovery')
    parser.add_argument('--domain', type=int, default=116)
    parser.add_argument('--seconds', type=int, default=5)
    parser.add_argument('--compare-sources', action='store_true', help='inject the same outages in shadow mode')
    parser.add_argument('--benchmark-only', action='store_true')
    parser.add_argument('--mode', choices=['off', 'shadow', 'graph', 'all'], default='all')
    args = parser.parse_args()
    if args.seconds < 3:
        parser.error('use at least 3 seconds')
    args.out = args.out.resolve()
    args.out.mkdir(exist_ok=True, parents=True)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                      ROS_LOG_DIR=str(args.out/'ros'))
    for mode in (['off', 'shadow', 'graph'] if args.mode == 'all' else [args.mode]):
        rclpy.init()
        try:
            trial(args, mode)
        except (KeyboardInterrupt, ExternalShutdownException):
            print(f'Interrupted {mode}, partial measurements saved under {args.out}')
            break
        finally:
            rclpy.try_shutdown()
