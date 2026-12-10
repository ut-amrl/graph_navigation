"""Exercise real navigation with fake GPS/odom/Memo on an empty ROS domain 89.

Run inside the deployment container from memo_ws after building graph_navigation:
    python3 src/graph_navigation/test/gps_memo_pipeline_test.py
Requires the configured OSRM dataset, but no robot, camera, or model server.
"""
import os

os.environ['ROS_DOMAIN_ID'] = '89'

import math
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from rclpy.action import ActionServer
from amrl_msgs.action import MemoMotionPlan
from amrl_msgs.msg import GPSMsg, VisualizationMsg, MissionStatusMsg
from amrl_msgs.srv import GraphNavGPSSrv
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

rclpy.init()
node = rclpy.create_node('gps_memo_pipeline_test')
discovery_deadline = time.monotonic() + 2.
while time.monotonic() < discovery_deadline:
    rclpy.spin_once(node, timeout_sec=.05)
nodes = node.get_node_names_and_namespaces()
if nodes != [('gps_memo_pipeline_test', '/')]:
    node.destroy_node()
    rclpy.shutdown()
    raise RuntimeError('Test ROS domain 89 must be empty; found: ' + repr(nodes))
state = dict(enabled=False, age=0.05, requests=0, overlay=0, speed=0., commands=0,
             route_points=0, mission=None, short=False, raw_points=0, stale_raw_points=0,
             prediction_end=None, labels=0, curvature=0., blocked=False, yaw_rate=0., forward=0.,
             gps_offset_lon=0., route_id=None, map_vertices=None, route_placement=None)
odom_pub = node.create_publisher(Odometry, '/odometry', 10)
gps_pub = node.create_publisher(GPSMsg, '/phone/gps_heading', 10)
scan_pub = node.create_publisher(LaserScan, '/scan', 10)
enable_pub = node.create_publisher(Bool, '/autonomy_arbiter/enabled', 10)

def sensors():
    stamp = node.get_clock().now().to_msg()
    odom = Odometry()
    odom.header.stamp = stamp
    odom.header.frame_id = 'odom'
    odom.child_frame_id = 'body'
    odom.pose.pose.position.x, odom.pose.pose.position.y = 12., -4.
    odom.pose.pose.orientation.w = 1.
    odom_pub.publish(odom)
    gps = GPSMsg()
    gps.header.stamp = stamp
    gps.latitude, gps.longitude, gps.heading = 30.2882, -97.7381 + state['gps_offset_lon'], 0.
    gps_pub.publish(gps)
    scan = LaserScan()
    scan.header.stamp = stamp
    scan.header.frame_id = 'base_link'
    scan.angle_min, scan.angle_max = -math.pi, math.pi
    scan.angle_increment = math.pi / 180
    scan.range_min, scan.range_max = 0.1, 30.
    scan.ranges = [float('inf')] * 361
    if state['blocked']:
        scan.ranges[180] = .4  # inside the forward safety footprint
    scan_pub.publish(scan)
    enable_pub.publish(Bool(data=state['enabled']))

timer = node.create_timer(.02, sensors)

def plan(handle):
    state['requests'] += 1
    state['route_points'] = len(handle.request.route.poses)
    assert handle.request.route.header.frame_id == 'memo_gps_map'
    placement = handle.request.route_to_odom
    assert placement.header.frame_id == 'odom' and placement.child_frame_id == 'memo_gps_map'
    assert placement.header.stamp == handle.request.route.header.stamp
    assert handle.request.route_id > 0
    vertices = [(p.pose.position.x, p.pose.position.y) for p in handle.request.route.poses]
    if state['route_id'] is None:
        state['route_id'], state['map_vertices'] = handle.request.route_id, vertices
    assert handle.request.route_id == state['route_id'] and vertices == state['map_vertices']
    t, r = placement.transform.translation, placement.transform.rotation
    state['route_placement'] = (t.x, t.y)
    yaw = 2 * math.atan2(r.z, r.w)
    for pose in handle.request.route.poses:
        assert math.isfinite(pose.pose.position.x) and math.isfinite(pose.pose.position.y)
        x, y = pose.pose.position.x, pose.pose.position.y
        odom_x, odom_y = math.cos(yaw)*x - math.sin(yaw)*y + t.x, math.sin(yaw)*x + math.cos(yaw)*y + t.y
        assert math.hypot(odom_x - 12., odom_y + 4.) < 200.
    reply = MemoMotionPlan.Result()
    stamp_ns = node.get_clock().now().nanoseconds - int(state['age'] * 1e9)
    reply.image_stamp.sec, reply.image_stamp.nanosec = divmod(stamp_ns, 10**9)
    reply.plan.header.stamp = reply.image_stamp
    reply.plan.header.frame_id = 'base_link'
    reply.image_pose.header.stamp = reply.image_stamp
    reply.image_pose.header.frame_id = 'odom'
    reply.image_pose.pose.position.x, reply.image_pose.pose.position.y = 12., -4.
    reply.image_pose.pose.orientation.w = 1.
    for i in range(1, 17):
        pose = PoseStamped()
        pose.header = reply.plan.header
        distance = (.01 if state['short'] else .2) * i
        curvature = state['curvature']
        pose.pose.position.x = math.sin(curvature * distance) / curvature if curvature else distance
        pose.pose.position.y = (1. - math.cos(curvature * distance)) / curvature if curvature else 0.
        pose.pose.orientation.w = 1.
        reply.plan.poses.append(pose)
    handle.succeed()
    return reply

server = ActionServer(node, MemoMotionPlan, '/memo/motion_plan', plan)

def command(msg):
    state['commands'] += 1
    state['speed'] = abs(msg.linear.x) + abs(msg.linear.y) + abs(msg.angular.z)
    state['yaw_rate'], state['forward'] = msg.angular.z, msg.linear.x

def visualization(msg):
    if msg.header.frame_id == 'base_link':
        lines = [line for line in msg.lines if line.color == 0x00FFFF]
        state['overlay'] = len(lines)
        state['prediction_end'] = lines[-1].p1.x if lines else None
        state['labels'] = len(msg.text_annotations)
        state['raw_points'] = sum(point.color == 0xFF9B32 for point in msg.points)
        state['stale_raw_points'] = sum(point.color == 0x996633 for point in msg.points)

def mission(msg):
    state['mission'] = (msg.status, msg.mission_id, msg.next_goal_id, len(msg.goals.data))

subs = [node.create_subscription(Twist, '/navigation/cmd_vel', command, 10),
        node.create_subscription(VisualizationMsg, '/visualization', visualization, 10),
        node.create_subscription(MissionStatusMsg, '/navigation/mission_status', mission, 10)]
client = node.create_client(GraphNavGPSSrv, '/graphNavGPSSrv')

def wait(predicate, timeout=8.):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.02)
        if process.poll() is not None:
            raise RuntimeError('Navigation exited unexpectedly')
        if predicate():
            return
    raise AssertionError('Timed out; state=' + repr(state))

root = Path('/home/ros/memo_ws')
with tempfile.TemporaryFile(mode='w+') as log:
    process = subprocess.Popen([
        str(root / 'install/graph_navigation/lib/graph_navigation/navigation'),
        '--robot_config=' + str(root / 'src/graph_navigation/config/navigation_spot.lua'),
    ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        wait(lambda: client.service_is_ready() and state['commands'] > 5, 35.)
        req = GraphNavGPSSrv.Request()
        req.start.latitude, req.start.longitude = 30.2882, -97.7381
        goal = GPSMsg()
        goal.latitude, goal.longitude = 30.2887, -97.7381
        req.goals.data.append(goal)
        future = client.call_async(req)
        wait(future.done)
        response = future.result()
        print('OSRM route points:', len(response.plan.data), flush=True)
        assert len(response.plan.data) >= 2
        wait(lambda: state['requests'] > 2 and state['overlay'] == 15)
        assert state['raw_points'] == state['stale_raw_points'] == state['labels'] == 0
        assert abs(state['prediction_end'] - 3.2) < .01
        assert state['route_points'] >= 2, state
        assert state['speed'] == 0., state
        print('GPS route -> Memo action result -> 15 viewer line segments: PASS', flush=True)
        print('Autonomy disabled -> zero command: PASS', flush=True)
        before_requests, before_placement = state['requests'], state['route_placement']
        state['gps_offset_lon'] = .00005
        wait(lambda: state['requests'] > before_requests + 2 and
             math.dist(before_placement, state['route_placement']) > 1.)
        assert abs(state['prediction_end'] - 3.2) < .01
        state['gps_offset_lon'] = 0.
        print('GPS correction updates route placement without moving the odometry-tracked plan: PASS', flush=True)
        state['enabled'] = True
        wait(lambda: state['speed'] > 0.)
        print('Autonomy enabled -> controller follows Memo plan:', state, flush=True)
        for curvature in [.6, -.6]:
            state['curvature'] = curvature
            wait(lambda: state['forward'] > 0. and
                 abs(state['yaw_rate'] / state['forward'] - curvature) < .12)
            print('Full-polyline tracking curvature:', state['yaw_rate'] / state['forward'], flush=True)
        state['blocked'] = True
        wait(lambda: state['speed'] == 0.)
        print('Blocked prediction -> stop instead of reusing an old rollout: PASS', flush=True)
        state['blocked'] = False
        state['curvature'] = 0.
        state['short'] = True
        wait(lambda: state['speed'] == 0. and state['overlay'] == 15 and
             abs(state['prediction_end'] - .16) < .01)
        assert state['raw_points'] == state['stale_raw_points'] == state['labels'] == 0
        print('New short prediction replaces the previous chunk with one cyan line: PASS', flush=True)
        state['short'] = False
        state['age'] = 3.
        wait(lambda: state['overlay'] == 0 and state['speed'] == 0., 6.)
        assert state['stale_raw_points'] == state['labels'] == 0
        print('Expired prediction disappears with no stale markers or text: PASS', flush=True)
    except BaseException:
        log.seek(0)
        print(log.read()[-10000:], flush=True)
        raise
    finally:
        state['enabled'] = False
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        server.destroy()
        node.destroy_node()
        rclpy.shutdown()
