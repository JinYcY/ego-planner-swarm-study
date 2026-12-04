#!/usr/bin/env python3
import argparse
import csv
import gzip
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time
import xmlrpc.client
from contextlib import ExitStack

from allocation import DEMO_SEED, estimate, greedy, pso, validate_routes
from mission import ODOM, Tracker, launch_xml, load_scene


HERE = Path(__file__).resolve().parent
SMOKE = [['P1', 'P2', 'P3'], ['P5', 'P6', 'P4']]


def wait_for(check, seconds, description):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if check():
            return
        time.sleep(0.05)
    raise RuntimeError(f'timed out: {description}')


def start_process(stack, command, log):
    proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def stop():
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(12)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()

    stack.callback(stop)
    return proc


def map_points(scene):
    spacing = scene['map_spacing_m']
    for obstacle in scene['obstacles']:
        steps = [range(math.floor((hi - lo) / spacing + 1e-8) + 1)
                 for lo, hi in zip(obstacle['min_m'], obstacle['max_m'])]
        x, y, z = obstacle['min_m']
        for a in steps[0]:
            for b in steps[1]:
                for c in steps[2]:
                    if a in (0, steps[0][-1]) or b in (0, steps[1][-1]) or c == steps[2][-1]:
                        yield (x + a * spacing, y + b * spacing, z + c * spacing)


def simulate(scene, routes, out, rviz=None, linger=0):
    import rospy
    from geometry_msgs.msg import Point, PoseStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs import point_cloud2
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Header
    from traj_utils.msg import Bspline
    from visualization_msgs.msg import Marker, MarkerArray

    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    os.environ.pop('ROS_HOSTNAME', None)
    os.environ.update(ROS_MASTER_URI=f'http://127.0.0.1:{port}', ROS_IP='127.0.0.1',
                      ROS_LOG_DIR=str(out / 'ros_logs'))
    launch = out / 'course.generated.launch'
    launch.write_text(launch_xml(scene, routes, rviz))
    with ExitStack() as stack:
        log = stack.enter_context((out / 'launch.log').open('w'))
        raw = stack.enter_context(gzip.open(out / 'odometry.csv.gz', 'wt', newline=''))
        rows = csv.writer(raw)
        rows.writerow(['drone_id', 'stamp_ns', 'x_m', 'y_m', 'z_m'])
        core = start_process(stack, ['roscore', '-p', str(port)], log)
        master = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])

        def master_ready():
            if core.poll() is not None:
                raise RuntimeError('roscore exited; see launch.log')
            try:
                return master.getPid('/course5735')[0] == 1
            except OSError:
                return False

        wait_for(master_ready, 15, 'private ROS master')
        rospy.init_node('course5735', disable_signals=True)
        stack.callback(rospy.signal_shutdown, 'course run finished')
        latest, first_plan = {}, {}
        trackers = []
        lock = threading.Lock()
        recording = True

        def odom(msg, i):
            p = msg.pose.pose.position
            position, stamp = (p.x, p.y, p.z), msg.header.stamp.to_nsec()
            if msg.header.frame_id != 'world' or stamp <= 0 or not all(map(math.isfinite, position)):
                return
            with lock:
                if (not recording or (trackers and stamp > deadline_ns)
                        or (i in latest and stamp <= latest[i][0])):
                    return
                latest[i] = (stamp, position)
                rows.writerow((i, stamp, *position))
                if trackers:
                    trackers[i].sample(stamp, position)

        def plan(msg, i):
            with lock:
                first_plan.setdefault(i, msg.start_time.to_nsec())

        trigger = rospy.Publisher('/traj_start_trigger', PoseStamped, queue_size=1)
        cloud = rospy.Publisher('/map_generator/global_cloud', PointCloud2, queue_size=1, latch=True)
        labels = rospy.Publisher('/course/inspection', MarkerArray, queue_size=1, latch=True)
        routes_pub = rospy.Publisher('/course/assigned_routes', MarkerArray, queue_size=1, latch=True)
        static_cloud = point_cloud2.create_cloud_xyz32(Header(frame_id='world'), list(map_points(scene)))
        inspection = MarkerArray()
        route_lines = MarkerArray()
        for i, route in enumerate(routes):
            rgb = [(0.15, 0.80, 1.0), (1.0, 0.58, 0.18)][i]
            line = Marker(action=Marker.ADD, type=Marker.LINE_STRIP, ns='Estimates', id=i)
            line.header.frame_id, line.pose.orientation.w, line.scale.x = 'world', 1, 0.045
            line.color.r, line.color.g, line.color.b, line.color.a = *rgb, 0.43
            line.points = [Point(*p) for p in [scene['start_m'][i]] + [scene['points'][k] for k in route]]
            route_lines.markers.append(line)
            for rank, point in enumerate(route, 1):
                for typ, size in [(Marker.SPHERE, 0.28), (Marker.TEXT_VIEW_FACING, 0.38)]:
                    m = Marker(action=Marker.ADD, type=typ, ns=point, id=typ)
                    m.header.frame_id, m.pose.orientation.w = 'world', 1
                    m.pose.position = Point(*scene['points'][point])
                    m.scale.x = m.scale.y = m.scale.z = size
                    m.color.r, m.color.g, m.color.b, m.color.a = *rgb, 1
                    if typ == Marker.TEXT_VIEW_FACING:
                        m.pose.position.z += 0.50
                        m.text = f'{point} / UAV{i}.{rank}'
                    inspection.markers.append(m)
        def publish_scene(_event):
            cloud.publish(static_cloud)
            labels.publish(inspection)
            routes_pub.publish(route_lines)

        publish_scene(None)
        scene_timer = rospy.Timer(rospy.Duration(0.5), publish_scene)
        stack.callback(scene_timer.shutdown)
        subscribers = []
        for i in range(2):
            subscribers.append(rospy.Subscriber(f'/drone_{i}_{ODOM}', Odometry, odom, i, queue_size=100))
            subscribers.append(rospy.Subscriber(f'/drone_{i}_planning/bspline', Bspline, plan, i, queue_size=10))
        sim = start_process(stack, ['roslaunch', str(launch)], log)

        def check_running():
            if sim.poll() is not None:
                raise RuntimeError('roslaunch exited; see launch.log')

        def ready():
            check_running()
            with lock:
                return len(latest) == 2 and trigger.get_num_connections() == 2 and cloud.get_num_connections() >= 2

        wait_for(ready, 20, 'both odometry streams, static map consumers and both trigger subscriptions')
        # Allow both local map grids to warm up. This interval is not included in the metric.
        time.sleep(1.2)
        with lock:
            check_running()
            start = PoseStamped(header=Header(stamp=rospy.Time.now(), frame_id='world'))
            start.pose.orientation.w = 1
            start_ns = start.header.stamp.to_nsec()
            deadline_ns = start_ns + int(scene["timeout_s"] * 1e9)
            for i in range(2):
                stamp, position = latest[i]
                if not 0 <= start_ns - stamp < 250_000_000 or math.dist(position, scene['start_m'][i]) > 0.05:
                    raise RuntimeError(f'UAV{i} not publishing recent stationary start odometry')
                trackers.append(Tracker(scene['points'], routes[i], scene['arrival_radius_m'], position, start_ns))
            if first_plan:
                raise RuntimeError('planner produced a trajectory before the shared trigger')
            trigger.publish(start)
        print(f'Shared trigger: {start_ns}', flush=True)
        while True:
            check_running()
            with lock:
                if all(t.complete for t in trackers) or rospy.Time.now().to_nsec() >= deadline_ns:
                    recording = False
                    break
            time.sleep(0.05)
        vehicles = []
        for i, tracker in enumerate(trackers):
            vehicles.append({'id': i, 'arrivals': tracker.events, 'complete': tracker.complete,
                             'finish_s': tracker.events[-1]['elapsed_s'] if tracker.complete else None,
                             'odometry_distance_m': tracker.distance,
                             'first_bspline_ns': first_plan.get(i)})
        count = sum(len(t.events) for t in trackers)
        complete = count == 6 and all(first_plan.get(i, 0) >= start_ns for i in range(2))
        result = {'status': 'complete' if complete else ('invalid' if count == 6 else 'timeout'),
                  'map_id': scene['map_id'], 'start_ns': start_ns, 'timeout_s': scene['timeout_s'],
                  'arrival_radius_m': scene['arrival_radius_m'], 'arrived': count, 'total_points': 6,
                  'makespan_s': max(v['finish_s'] for v in vehicles) if complete else None,
                  'total_odometry_distance_m': sum(t.distance for t in trackers) if complete else None,
                  'vehicles': vehicles}
        (out / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
        print(f"{result['status']}: {count}/6, makespan={result['makespan_s']}", flush=True)
        if linger:
            time.sleep(linger)
        return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--algorithm', choices=['pso', 'greedy', 'smoke'], default='pso')
    parser.add_argument('--seed', type=int, default=DEMO_SEED)
    parser.add_argument('--allocate-only', action='store_true')
    parser.add_argument('--scene', type=Path, default=HERE / 'facility.json')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--rviz', action='store_true')
    parser.add_argument('--linger', type=int, default=0)
    args = parser.parse_args()
    scene = load_scene(args.scene)
    if args.algorithm == 'pso':
        allocation = pso(scene, args.seed)
    else:
        allocation = {'routes': greedy(scene) if args.algorithm == 'greedy' else SMOKE}
    routes = allocation['routes']
    validate_routes(scene, routes)
    distances, (longest, total) = estimate(scene, routes)
    allocation.update(algorithm=args.algorithm, map_id=scene['map_id'],
                      estimated_per_drone_m=distances, estimated_longest_m=longest,
                      estimated_total_m=total)
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    (out / 'scene.json').write_text(json.dumps(scene, indent=2) + '\n')
    (out / 'allocation.json').write_text(json.dumps(allocation, indent=2) + '\n')
    if args.allocate_only:
        return 0
    try:
        result = simulate(scene, routes, out, HERE / 'course.rviz' if args.rviz else None, args.linger)
    except (RuntimeError, KeyboardInterrupt) as error:
        if not (out / 'result.json').exists():
            (out / 'result.json').write_text(json.dumps({'status': 'invalid', 'reason': str(error)}) + '\n')
        raise
    return 0 if result['status'] == 'complete' else 1


if __name__ == '__main__':
    raise SystemExit(main())
