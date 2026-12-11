from collections import deque
import subprocess
import sys
import threading
from types import SimpleNamespace

from nav2_msgs.action import ComputePathToPose
from navigation.on_demand_planner import OnDemandPlanner, PlanningCanceled
import pytest
import rclpy
from rclpy.action import GoalResponse
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformException


def test_native_process_is_terminated_and_reaped():
    child = subprocess.Popen(
        [sys.executable, '-c', 'import time; time.sleep(60)'], start_new_session=True)
    owner = SimpleNamespace(
        process_lock=threading.Lock(), process=child,
        get_logger=lambda: SimpleNamespace(info=lambda _message: None))
    try:
        OnDemandPlanner.stop_process(owner)
        assert child.poll() is not None
        assert owner.process is None
        OnDemandPlanner.stop_process(owner)
    finally:
        if child.poll() is None:
            child.kill()
            child.wait()


@pytest.mark.parametrize('error,terminal,error_code', [
    (RuntimeError('native process died'), 'abort', ComputePathToPose.Result.NO_VALID_PATH),
    (TimeoutError('sensor missing'), 'abort', ComputePathToPose.Result.TIMEOUT),
    (PlanningCanceled(), 'canceled', ComputePathToPose.Result.UNKNOWN),
])
def test_failure_timeout_and_cancel_stop_process_before_return(
        error, terminal, error_code, monkeypatch):
    monkeypatch.setattr(rclpy, 'ok', lambda: True)
    events = []

    def fail(_handle, _deadline):
        raise error

    lock = threading.Lock()
    lock.acquire()
    owner = SimpleNamespace(
        get_parameter=lambda _name: SimpleNamespace(value=20.0),
        generation=0, closing=threading.Event(), request_lock=lock,
        open_io=lambda: events.append('open'), check_request=fail,
        publish_status=lambda state, **_kwargs: events.append(state),
        stop_process=lambda: events.append('stop'), close_io=lambda: events.append('close'),
        get_logger=lambda: SimpleNamespace(warning=lambda _message: None),
    )
    handle = SimpleNamespace(
        is_cancel_requested=isinstance(error, PlanningCanceled),
        canceled=lambda: events.append('canceled'),
        abort=lambda: events.append('abort'),
    )
    result = OnDemandPlanner.execute(owner, handle)
    assert result.error_code == error_code
    assert len(result.path.poses) == 0
    assert events.index('stop') < events.index(terminal)
    assert events.index('close') < events.index(terminal)
    assert not lock.locked()


def test_busy_and_shutdown_requests_are_rejected():
    lock = threading.Lock()
    owner = SimpleNamespace(closing=threading.Event(), request_lock=lock)
    lock.acquire()
    assert OnDemandPlanner.accept_goal(owner, None) == GoalResponse.REJECT
    lock.release()
    owner.closing.set()
    assert OnDemandPlanner.accept_goal(owner, None) == GoalResponse.REJECT
    owner.closing.clear()
    assert OnDemandPlanner.accept_goal(owner, None) == GoalResponse.ACCEPT
    lock.release()


def test_scan_is_retained_until_its_transform_arrives():
    class DelayedTransform:

        ready = False

        def lookup_transform(self, *_args):
            if not self.ready:
                raise TransformException('TF follows laser delivery')
            return SimpleNamespace(transform=SimpleNamespace(
                translation=SimpleNamespace(x=0.0, y=0.0, z=0.2),
                rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))

    scan = LaserScan()
    scan.header.stamp.nanosec = 20
    scan.angle_increment = 0.1
    scan.range_min, scan.range_max = 0.1, 10.0
    scan.ranges = [1.0]
    buffer = DelayedTransform()
    owner = SimpleNamespace(
        data_lock=threading.Lock(), pending_scans=deque([scan], maxlen=32),
        buffer=buffer, scan_count=0, last_scan_ns=0,
        scan_history=deque(maxlen=32),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=40)))
    OnDemandPlanner.consume_scans(owner)
    assert owner.scan_count == 0
    assert len(owner.pending_scans) == 1
    buffer.ready = True
    OnDemandPlanner.consume_scans(owner)
    assert owner.scan_count == 1
    assert len(owner.pending_scans) == 0
    assert owner.scan[2] == [(1.0, 0.0)]


def test_shutdown_prevents_starting_another_native_process():
    closing = threading.Event()
    closing.set()
    with pytest.raises(PlanningCanceled):
        OnDemandPlanner.start_process(SimpleNamespace(closing=closing))
