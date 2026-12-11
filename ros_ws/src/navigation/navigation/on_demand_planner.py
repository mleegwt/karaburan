"""Start an isolated Smac process only for a tight forward-planning request."""

from collections import deque
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Path as NavigationPath
from navigation.planner_readiness import (
    evidence_is_fresh,
    map_contains_hits,
    path_clears_hits,
    project_scan,
    scan_for_map,
)
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


class PlanningCanceled(Exception):
    """The caller canceled or the hosting process is shutting down."""


class OnDemandPlanner(Node):
    """Expose the normal planner action without a permanently running planner.

    Hosted beside ReverseArcController in its existing Python process. All
    expensive subscriptions, TF buffers, and the native planner live only for
    one request. The native process exits before the action result is sent.
    """

    def __init__(self, use_sim_time=False):
        super().__init__(
            'on_demand_planner', use_global_arguments=False,
            parameter_overrides=[Parameter('use_sim_time', value=use_sim_time)])
        self.declare_parameter('request_timeout', 20.0)
        self.declare_parameter('sensor_max_age', 1.0)
        self.group = ReentrantCallbackGroup()
        self.request_lock = threading.Lock()
        self.data_lock = threading.Lock()
        self.process_lock = threading.Lock()
        self.closing = threading.Event()
        self.process = None
        self.generation = 0
        self.scan = None
        self.scan_history = deque(maxlen=32)
        self.pending_scans = deque(maxlen=32)
        self.ready_scan_ns = self.ready_map_ns = 0
        self.evidence_reason = 'waiting for sensors'
        self.costmap = None
        self.scan_count = 0
        self.map_count = 0
        self.start_ns = 0
        self.last_scan_ns = 0
        self.last_map_ns = 0
        self.listener = None
        self.buffer = None
        self.scan_sub = None
        self.map_sub = None
        self.raw_client = None
        self.lifecycle_client = None
        self.io_node = self.io_executor = self.io_thread = None
        self.status_pub = self.create_publisher(
            String, '/close_quarters/status', QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.plan_pub = self.create_publisher(NavigationPath, '/plan', 10)
        self.server = ActionServer(
            self, ComputePathToPose, '/close_quarters/compute_path_to_pose',
            execute_callback=self.execute, goal_callback=self.accept_goal,
            cancel_callback=lambda _handle: CancelResponse.ACCEPT,
            callback_group=self.group)
        self.publish_status('idle')

    def publish_status(self, state, **details):
        if not rclpy.ok():
            return
        with self.process_lock:
            pid = self.process.pid if self.process and self.process.poll() is None else 0
        message = String()
        message.data = json.dumps({
            'state': state, 'pid': pid, 'generation': self.generation, **details})
        self.status_pub.publish(message)

    def accept_goal(self, _request):
        if self.closing.is_set() or not self.request_lock.acquire(blocking=False):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def check_request(self, handle, deadline):
        if self.closing.is_set() or handle.is_cancel_requested or not rclpy.ok():
            raise PlanningCanceled()
        if time.monotonic() >= deadline:
            raise TimeoutError('Tight planner startup, fresh-map or planning deadline exceeded')
        with self.process_lock:
            if self.process and self.process.poll() is not None:
                raise RuntimeError(f'Tight planner exited with code {self.process.returncode}')

    def await_future(self, future, handle, deadline):
        while not future.done():
            self.check_request(handle, deadline)
            self.closing.wait(0.01)
        self.check_request(handle, deadline)
        return future.result()

    def start_process(self):
        if self.closing.is_set():
            raise PlanningCanceled()
        executable = Path(get_package_prefix('nav2_planner')) / 'lib/nav2_planner/planner_server'
        config = (Path(get_package_share_directory('navigation'))
                  / 'config/planner_close_quarters.yaml')
        command = [
            str(executable), '--ros-args', '-r', '__node:=planner_server',
            '-r', '__ns:=/close_quarters', '--params-file', str(config),
            '-p', f'use_sim_time:={str(self.get_parameter("use_sim_time").value).lower()}',
            '-p', 'bond_heartbeat_period:=0.0',
            '-r', ('/close_quarters/compute_path_to_pose:='
                   '/close_quarters/internal_compute_path_to_pose'),
            '-r', '/close_quarters/plan:=/close_quarters/raw_plan',
        ]
        with self.process_lock:
            if self.closing.is_set():
                raise PlanningCanceled()
            self.process = subprocess.Popen(command, start_new_session=True)
        self.publish_status('starting')
        self.get_logger().info(f'Started tight planner generation {self.generation}')

    def stop_process(self):
        with self.process_lock:
            child, self.process = self.process, None
            if child is None:
                return
            if child.poll() is None:
                try:
                    os.killpg(child.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    child.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait(timeout=3.0)
            else:
                child.wait()
        self.get_logger().info(f'Tight planner process {child.pid} fully stopped')

    def scan_callback(self, message, generation):
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        with self.data_lock:
            if (generation == self.generation and self.scan_sub is not None
                    and stamp > self.start_ns):
                self.pending_scans.append(message)

    def consume_scans(self):
        """Allow TF to arrive after its laser message, as a message filter does."""
        with self.data_lock:
            pending = list(self.pending_scans)
        buffer = self.buffer
        if buffer is None:
            return
        consumed = set()
        for message in pending:
            stamp = Time.from_msg(message.header.stamp).nanoseconds
            if self.get_clock().now().nanoseconds - stamp > 1e9:
                consumed.add(stamp)
                continue
            try:
                transform = buffer.lookup_transform(
                    'map', message.header.frame_id, Time.from_msg(message.header.stamp))
            except TransformException:
                continue
            t, q = transform.transform.translation, transform.transform.rotation
            valid, hits = project_scan(
                message.ranges, message.angle_min, message.angle_increment,
                message.range_min, message.range_max, (t.x, t.y, t.z, q.x, q.y, q.z, q.w))
            consumed.add(stamp)
            if not valid:
                continue
            with self.data_lock:
                if stamp > self.last_scan_ns:
                    self.scan_count += 1
                    self.last_scan_ns = stamp
                    self.scan = (stamp, time.monotonic(), hits)
                    self.scan_history.append(self.scan)
        with self.data_lock:
            self.pending_scans = deque((
                msg for msg in self.pending_scans
                if Time.from_msg(msg.header.stamp).nanoseconds not in consumed), maxlen=32)

    def map_callback(self, message, generation):
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if message.header.frame_id != 'map' or stamp <= self.start_ns:
            return
        with self.data_lock:
            if generation != self.generation or self.map_sub is None:
                return
            if stamp > self.last_map_ns:
                self.map_count += 1
                self.last_map_ns = stamp
                self.costmap = (stamp, time.monotonic(), message)

    def ready_evidence(self):
        self.consume_scans()
        with self.data_lock:
            scan, costmap = self.scan, self.costmap
            scans = list(self.scan_history)
            counts = self.scan_count, self.map_count
        if scan is None or costmap is None:
            self.evidence_reason = f'waiting for scan/map ({counts})'
            return None
        map_ns, map_received, message = costmap
        paired = scan_for_map(scans, map_ns)
        if paired is None:
            self.evidence_reason = 'costmap predates all post-start scans'
            return None
        scan_ns, scan_received, _paired_hits = paired
        hits = scan[2]
        age = time.monotonic() - min(scan_received, map_received)
        if not evidence_is_fresh(
                self.start_ns, scan_ns, map_ns, self.get_clock().now().nanoseconds,
                age, *counts, max_age=self.get_parameter('sensor_max_age').value):
            self.evidence_reason = 'scan/map timestamps or receipt ages are stale'
            return None
        metadata = message.metadata
        if not map_contains_hits(
                message.data, metadata.size_x, metadata.size_y, metadata.resolution,
                (metadata.origin.position.x, metadata.origin.position.y), hits):
            self.evidence_reason = f'waiting for {len(hits)} laser endpoints in costmap'
            return None
        self.ready_scan_ns, self.ready_map_ns = scan_ns, map_ns
        return hits

    def wait_for_evidence(self, handle, deadline):
        next_status = time.monotonic() + 1.0
        while True:
            self.check_request(handle, deadline)
            hits = self.ready_evidence()
            if hits is not None:
                return hits
            if time.monotonic() >= next_status:
                self.get_logger().info(self.evidence_reason)
                next_status = time.monotonic() + 1.0
            self.closing.wait(0.02)

    def open_io(self):
        self.start_ns = self.get_clock().now().nanoseconds
        with self.data_lock:
            self.scan = self.costmap = None
            self.scan_history.clear()
            self.pending_scans.clear()
            self.scan_count = self.map_count = 0
            self.last_scan_ns = self.last_map_ns = 0
        # A request owns its executor as well as its entities. Stop that
        # executor before destroying subscriptions: the shared action executor
        # must never build a wait set containing handles being destroyed.
        self.io_node = Node('tight_planner_request_io', use_global_arguments=False)
        self.io_executor = SingleThreadedExecutor(context=self.context)
        self.io_executor.add_node(self.io_node)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self.io_node)
        generation = self.generation
        self.scan_sub = self.io_node.create_subscription(
            LaserScan, '/scan', lambda msg: self.scan_callback(msg, generation),
            qos_profile_sensor_data, callback_group=self.group)
        self.map_sub = self.io_node.create_subscription(
            Costmap, '/close_quarters/global_costmap/costmap_raw',
            lambda msg: self.map_callback(msg, generation), QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE), callback_group=self.group)
        self.raw_client = ActionClient(
            self.io_node, ComputePathToPose, '/close_quarters/internal_compute_path_to_pose',
            callback_group=self.group)
        self.lifecycle_client = self.io_node.create_client(
            ChangeState, '/close_quarters/planner_server/change_state',
            callback_group=self.group)
        self.io_thread = threading.Thread(
            target=self.io_executor.spin, name='tight-planner-request-io', daemon=True)
        self.io_thread.start()

    def activate_process(self, handle, deadline):
        while not self.lifecycle_client.service_is_ready():
            self.check_request(handle, deadline)
            self.closing.wait(0.02)
        for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            request = ChangeState.Request()
            request.transition.id = transition
            response = self.await_future(
                self.lifecycle_client.call_async(request), handle, deadline)
            if not response.success:
                raise RuntimeError(f'Tight planner lifecycle transition {transition} failed')

    def close_io(self):
        if self.io_executor:
            self.io_executor.shutdown()
        if self.io_thread:
            self.io_thread.join()
        if self.io_node:
            if self.listener:
                self.listener.unregister()
            if self.raw_client:
                self.raw_client.destroy()
            self.io_node.destroy_node()
        self.io_node = self.io_executor = self.io_thread = None
        self.scan_sub = self.map_sub = None
        self.listener = self.buffer = None
        self.raw_client = self.lifecycle_client = None
        with self.data_lock:
            self.scan = self.costmap = None
            self.scan_history.clear()
            self.pending_scans.clear()

    def execute(self, handle):
        result = ComputePathToPose.Result()
        result.error_code = result.UNKNOWN
        succeeded = False
        raw_handle = None
        started = time.monotonic()
        deadline = started + self.get_parameter('request_timeout').value
        self.generation += 1
        try:
            self.open_io()
            self.check_request(handle, deadline)
            self.start_process()
            self.activate_process(handle, deadline)
            self.publish_status('warming')
            self.wait_for_evidence(handle, deadline)
            while not self.raw_client.server_is_ready():
                self.check_request(handle, deadline)
                self.closing.wait(0.02)
            self.publish_status('planning', scans=self.scan_count, maps=self.map_count,
                                scan_stamp=self.ready_scan_ns, map_stamp=self.ready_map_ns,
                                started_stamp=self.start_ns)
            raw_handle = self.await_future(
                self.raw_client.send_goal_async(handle.request), handle, deadline)
            if not raw_handle.accepted:
                raise RuntimeError('Native tight planner rejected the request')
            response = self.await_future(raw_handle.get_result_async(), handle, deadline)
            result = response.result
            if response.status == GoalStatus.STATUS_SUCCEEDED:
                hits = self.wait_for_evidence(handle, deadline)
                poses = []
                for pose in result.path.poses:
                    p, q = pose.pose.position, pose.pose.orientation
                    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                     1 - 2 * (q.y * q.y + q.z * q.z))
                    poses.append((p.x, p.y, yaw))
                if result.path.header.frame_id != 'map' or not path_clears_hits(poses, hits):
                    raise RuntimeError('Tight path intersects the current padded-hull laser sweep')
                succeeded = True
        except PlanningCanceled:
            result.error_code = result.UNKNOWN
            result.error_msg = 'Tight planning canceled'
        except TimeoutError as error:
            result.error_code = result.TIMEOUT
            result.error_msg = str(error)
        except Exception as error:
            result.error_code = result.NO_VALID_PATH
            result.error_msg = str(error)
            self.get_logger().warning(result.error_msg)
        finally:
            try:
                if raw_handle and handle.is_cancel_requested:
                    raw_handle.cancel_goal_async()
                try:
                    self.publish_status('stopping')
                finally:
                    try:
                        self.stop_process()
                    finally:
                        self.close_io()
                self.publish_status('idle', elapsed=time.monotonic() - started,
                                    error=result.error_msg)
            finally:
                self.request_lock.release()
        if not rclpy.ok():
            return result
        if handle.is_cancel_requested:
            handle.canceled()
        elif succeeded:
            self.plan_pub.publish(result.path)
            handle.succeed()
        else:
            result.path = NavigationPath()
            if result.error_code == result.NONE:
                result.error_code = result.NO_VALID_PATH
            handle.abort()
        elapsed = time.monotonic() - started
        result.planning_time.sec = int(elapsed)
        result.planning_time.nanosec = int((elapsed % 1) * 1e9)
        return result

    def close(self):
        self.closing.set()
        self.stop_process()
