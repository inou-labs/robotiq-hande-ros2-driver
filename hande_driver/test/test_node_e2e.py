"""端から端まで：ノードを別のプロセスで、127.0.0.1 の偽の Hand-E に向けて立て、各サービスとアクションを呼ぶ。"""

from __future__ import annotations

import os
import random
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from hande_driver.fake_hande import FakeOptions, TcpFakeHande
from hande_msgs.action import GripFingers, InitialiseGripper, MoveFingers, ReleaseFingers
from hande_msgs.srv import GetFingerState, ReconcileFingers, StopFingers

SCRIPT = Path(__file__).resolve().parent.parent / "scripts" / "hande_driver"
PARAMS = {
    "unit": 9, "call_timeout_ms": 200.0, "max_late_reply_ms": 400.0, "connect_timeout_ms": 2000.0, "read_attempts": 2,
    "open_width_mm": 50.0, "closed_width_mm": 0.0, "stroke_mm": 50.0, "open_position_count": 3,
    "closed_position_count": 230, "width_tolerance_mm": 1.0, "settle_ms": 100.0, "stop_confirm_reads": 5,
    "force_ceiling_n": 100.0, "speed_ceiling_mm_s": 150.0, "poll_period_ms": 20.0, "unsecured_for_fake_only": True,
}
DOMAIN = str(random.randint(1, 100))
SUCCEEDED, CANCELED, ABORTED = 4, 5, 6


@pytest.fixture(scope="module")
def world():
    os.environ.update({"ROS_DOMAIN_ID": DOMAIN, "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"})
    locks = tempfile.mkdtemp(prefix="hande-lock-")
    fake = TcpFakeHande(FakeOptions(initialised=False, object_at=120)).start()
    args = [sys.executable, str(SCRIPT), "--ros-args"]
    for name, value in {**PARAMS, "host": "127.0.0.1", "port": fake.port, "lock_dir": locks}.items():
        args += ["-p", f"{name}:={value}"]
    process = subprocess.Popen(args, env={**os.environ, "PYTHONUNBUFFERED": "1"}, start_new_session=True)
    rclpy.init()
    node = Node("hande_e2e_client")
    try:
        yield node, fake
    finally:
        node.destroy_node()
        rclpy.shutdown()
        process.send_signal(signal.SIGINT)
        try:
            code = process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            process.kill()
            code = process.wait()
        fake.close()
        assert code == 0


def spin(node, future, timeout=30.0):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    assert future.done(), "no answer"
    return future.result()


def call(node, kind, name, **fields):
    client = node.create_client(kind, f"/hande_driver/{name}")
    assert client.wait_for_service(timeout_sec=30)
    try:
        return spin(node, client.call_async(kind.Request(**fields)))
    finally:
        node.destroy_client(client)


def send(node, kind, name, **fields):
    client = ActionClient(node, kind, f"/hande_driver/{name}")
    assert client.wait_for_server(timeout_sec=30)
    handle = spin(node, client.send_goal_async(kind.Goal(**fields)))
    assert handle.accepted
    return client, handle


def run(node, kind, name, **fields):
    client, handle = send(node, kind, name, **fields)
    answer = spin(node, handle.get_result_async())
    client.destroy()
    return answer.status, answer.result


def test_the_whole_way(world):
    node, fake = world
    state = call(node, GetFingerState, "get_state").state
    assert state.connected and state.identity == "robotiq-hande/modbus-unit-9"
    assert state.state.kind == "uninitialised" and state.initialisation == "not_initialised"
    status, result = run(node, GripFingers, "grip", command_id="early", force_n=50.0, speed_mm_s=50.0)
    assert status == ABORTED and not result.accepted
    status, result = run(node, InitialiseGripper, "initialise", command_id="i", mode="quick")
    assert status == SUCCEEDED and result.outcome.kind == "idle"
    status, result = run(node, GripFingers, "grip", command_id="g", force_n=50.0, speed_mm_s=100.0)
    assert status == SUCCEEDED and result.outcome.kind == "holding" and result.outcome.force_n <= 50.0
    status, result = run(node, ReleaseFingers, "release", command_id="r", force_n=50.0, speed_mm_s=100.0)
    assert status == SUCCEEDED and result.outcome.kind == "open"
    status, result = run(node, MoveFingers, "move_to", command_id="m", width_mm=40.0, force_n=50.0, speed_mm_s=100.0)
    assert status == SUCCEEDED and result.outcome.width_mm == pytest.approx(40.0, abs=0.3)
    client, handle = send(node, ReleaseFingers, "release", command_id="r2", force_n=50.0, speed_mm_s=20.0)
    time.sleep(0.2)
    spin(node, handle.cancel_goal_async())
    answer = spin(node, handle.get_result_async())
    client.destroy()
    assert answer.status == CANCELED and answer.result.outcome.kind == "stopped_part_way"


def test_a_lost_line_is_unknown_and_not_healthy(world):
    node, fake = world
    fake.hang_up()
    time.sleep(0.5)
    state = call(node, GetFingerState, "get_state").state
    assert state.state.kind == "unknown" and state.stop_owed and not state.healthy and not state.connected
    assert not call(node, StopFingers, "stop", why="test").confirmed
    assert not call(node, ReconcileFingers, "reconcile", width_mm=40.0).accepted
