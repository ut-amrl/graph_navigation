"""Real graph navigation + carrot adapter + display bridge, with fake sensors/model.

Run inside memo_foresight in a container with --network none. No robot drivers,
GPU, or physical sensors are used. Requires the existing OSRM dataset.
"""
import os
os.environ['ROS_DOMAIN_ID'] = '88'
import json
import math
from pathlib import Path as FilePath
import signal
import subprocess
import tempfile
import threading
import time
import sys

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from amrl_msgs.msg import ForesightPlannerMsg
from amrl_msgs.srv import ForesightPlannerSrv
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

ROOT = FilePath(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src/foresight_public/legged_deployment'))
from legged_deployment.carrot_adapter_node import CarrotAdapter
from legged_deployment.interactive_bridge_node import InteractiveBridge


def check(condition, message):
    if not condition:
        raise AssertionError(message)


class World(Node):
    def __init__(self):
        super().__init__('foresight_test_sensors')
        self.nav = {}
        self.display = {}
        self.chunk = Path()
        self.proposal = Path()
        self.snapshot = CompressedImage()
        self.speed = 0.
        self.sensors_alive = True
        self.motion = True
        self.reject = False
        self.block = False
        self.requested = threading.Event()
        self.release = threading.Event()
        self.release.set()
        self.image_bytes = cv2.imencode('.jpg', np.zeros((720,1280,3), np.uint8))[1].tobytes()
        self.odom_pub = self.create_publisher(Odometry, '/odometry', 10)
        self.rgb_pub = self.create_publisher(CompressedImage, '/camera/rgb/image_raw/compressed', 1)
        self.scans = [self.create_publisher(LaserScan, topic, 10) for topic in ['/scan','/kinect_scan']]
        self.motion_pub = self.create_publisher(Bool, '/foresight/motion_enabled', 1)
        self.task_pub = self.create_publisher(String, '/foresight/task', 1)
        self.round_pub = self.create_publisher(ForesightPlannerMsg, '/legged_deployment/foresight_status', 1)
        self.create_subscription(String, '/foresight/navigation_status', lambda m: setattr(self,'nav',json.loads(m.data)), 1)
        self.create_subscription(String, '/foresight/status', lambda m: setattr(self,'display',json.loads(m.data)), 1)
        self.create_subscription(Path, '/foresight/action_chunk', lambda m: setattr(self,'chunk',m), 1)
        self.create_subscription(Path, '/foresight/proposed_path', lambda m: setattr(self,'proposal',m), 1)
        self.create_subscription(CompressedImage, '/foresight/plan_image/compressed', lambda m: setattr(self,'snapshot',m), 1)
        self.create_subscription(Twist, '/foresight/cmd_vel', lambda m: setattr(self,'speed',abs(m.linear.x)+abs(m.angular.z)), 1)
        self.create_service(ForesightPlannerSrv, '/legged_deployment/foresight_planner', self.plan,
                            callback_group=ReentrantCallbackGroup())
        self.client = self.create_client(SetBool, '/foresight/enable')
        self.create_timer(.03, self.sensors)

    def sensors(self):
        self.motion_pub.publish(Bool(data=self.motion))
        if not self.sensors_alive:
            return
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = stamp, 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.orientation.w = 1.
        self.odom_pub.publish(odom)
        image = CompressedImage()
        image.header.stamp, image.header.frame_id = stamp, 'kinect_color'
        image.format, image.data = 'jpeg', self.image_bytes
        self.rgb_pub.publish(image)
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = stamp, 'base_link'
        scan.angle_min, scan.angle_max, scan.angle_increment = -math.pi, math.pi, math.pi/180
        scan.range_min, scan.range_max = .1, 30.
        scan.ranges = [float('inf')]*361
        for pub in self.scans:
            pub.publish(scan)

    def plan(self, request, response):
        stamp = self.get_clock().now().to_msg()
        rejected = self.reject
        self.requested.set()
        if self.block:
            self.release.wait(timeout=5.)
        plan = ForesightPlannerMsg()
        plan.header.stamp, plan.header.frame_id = stamp, 'odom'
        plan.path.header = plan.header
        for x in [.5,1.,2.]:
            pose = PoseStamped()
            pose.header = plan.header
            pose.pose.position.x, pose.pose.orientation.w = x, 1.
            plan.path.poses.append(pose)
        plan.verdict.data = not rejected
        plan.critic_text.data = 'checked'
        plan.reason.data = 'blocked route' if rejected else 'clear route'
        plan.motion_image.header = plan.header
        plan.motion_image.format, plan.motion_image.data = 'jpeg', self.image_bytes
        self.round_pub.publish(plan)
        response.foresight_plan = plan
        return response

    def enable(self, value):
        future = self.client.call_async(SetBool.Request(data=value))
        wait(future.done)
        check(future.result().success, future.result().message)
        return int(future.result().message)


def wait(predicate, timeout=10.):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError('navigation exited')
        if predicate():
            return
        time.sleep(.02)
    raise AssertionError('timeout; navigation='+repr(world.nav)+'; display='+repr(world.display))


rclpy.init()
world = World()
# Check this test is alone before launching its other nodes.
rclpy.spin_once(world, timeout_sec=.05)
check(all(name == 'foresight_test_sensors' for name, _ in world.get_node_names_and_namespaces()),
      'test domain must be empty')
adapter, bridge = CarrotAdapter(), InteractiveBridge()
executor = MultiThreadedExecutor(num_threads=6)
for node in [world, adapter, bridge]:
    executor.add_node(node)
spin = threading.Thread(target=executor.spin, daemon=True)
spin.start()
with tempfile.TemporaryFile(mode='w+') as log:
    process = subprocess.Popen([
        str(ROOT/'install/graph_navigation/lib/graph_navigation/navigation'),
        '--robot_config='+str(ROOT/'src/graph_navigation/config/navigation_interactive_foresight.lua'),
        '--interactive_foresight=true', '--twist_drive_topic=/foresight/cmd_vel',
    ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        wait(lambda: world.client.service_is_ready() and world.nav.get('ready'), 40.)
        check(not world.nav['enabled'], 'backend must start disabled')
        world.enable(True)
        world.task_pub.publish(String(data='Door A'))
        wait(lambda: world.speed > 0 and world.chunk.poses and world.snapshot.data and world.proposal.poses)
        check(world.chunk.header.frame_id == 'base_link', 'accepted path frame')
        check(world.proposal.header.frame_id == 'odom', 'proposal frame')
        check(world.display['verdict'] is True, 'critic status missing')

        # Delay one inference, cancel it, then release the old response.
        world.block = True
        world.release.clear()
        world.requested.clear()
        world.enable(True)
        world.task_pub.publish(String(data='Door B'))
        wait(world.requested.is_set)
        world.enable(False)
        world.release.set()
        world.block = False
        time.sleep(.6)
        check(not world.chunk.poses and world.speed == 0., 'cancelled path drove navigation')
        check(not world.proposal.poses and not world.snapshot.data, 'late preview restored cancelled task')

        # Rejection produces an error and never an active chunk.
        world.reject = True
        world.enable(True)
        world.task_pub.publish(String(data='Door B'))
        wait(lambda: world.display.get('state') == 'error')
        check(not world.chunk.poses and world.speed == 0., 'rejected plan drove navigation')
        world.reject = False
        wait(lambda: world.speed > 0 and world.chunk.poses)

        # Backend heartbeat gating and sensor-loss cancellation.
        world.motion = False
        wait(lambda: world.speed == 0.)
        world.sensors_alive = False
        wait(lambda: not world.nav.get('ready') and not world.nav.get('enabled'))
        check(not world.chunk.poses and world.speed == 0., 'sensor loss did not stop navigation')
        print('PASS: navigation, adapter, display, cancellation, rejection, motion gate and sensor loss')
    except Exception:
        log.seek(0)
        print(log.read()[-14000:])
        raise
    finally:
        world.release.set()
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5.)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        executor.shutdown(timeout_sec=3.)
        spin.join(timeout=3.)
        for node in [world, adapter, bridge]:
            node.destroy_node()
        rclpy.try_shutdown()
