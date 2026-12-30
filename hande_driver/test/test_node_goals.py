"""ゴールの予約（node.py）：同じプロセスでノードを作り、偽の回線の指につなぐ。ノードの関数を直接呼ぶ。"""

from __future__ import annotations

import uuid

import pytest
import rclpy
from rclpy.action import CancelResponse, GoalResponse
from rclpy.parameter import Parameter

import hande_driver.node as node_module
from hande_driver import registers as reg
from hande_driver.fake_hande import FakeBus, FakeClock, FakeDevice, FakeOptions
from hande_driver.fingers import ACCEPTED, HandeFingers
from hande_driver.node import ConfigError, HandeDriverNode
from hande_msgs.action import GripFingers, InitialiseGripper, ReleaseFingers
from hande_msgs.msg import FingerState
from hande_msgs.srv import ReconcileFingers, StopFingers

from test_fingers import CONFIG
from test_node_e2e import PARAMS


class Handle:
    """ServerGoalHandle の、ノードが使う分だけ。"""

    def __init__(self, request) -> None:
        self.goal_id = type("GoalId", (), {"uuid": list(uuid.uuid4().bytes)})()
        self.request = request
        self.is_cancel_requested = False
        self.ended: str | None = None

    def execute(self) -> None:
        pass

    def publish_feedback(self, _feedback) -> None:
        pass

    def succeed(self) -> None:
        self.ended = "succeeded"

    def abort(self) -> None:
        self.ended = "aborted"

    def canceled(self) -> None:
        self.ended = "canceled"


@pytest.fixture(scope="module")
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def build(argv=None, **extra):
    params = {**PARAMS, "host": "127.0.0.1", "port": 1, "poll_period_ms": 1.0, **extra}
    return HandeDriverNode(argv=[], cli_args=argv, parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])


@pytest.fixture
def rig(ros, monkeypatch):
    n = build()
    clock = FakeClock()
    device = FakeDevice(FakeOptions(), clock.elapsed_ms)
    n.fingers = HandeFingers(FakeBus(device, clock), clock, CONFIG)
    assert n.fingers.connect() is ACCEPTED
    n.state_pub = n.create_publisher(FingerState, "~/state", 10)
    hooks: list = []

    def sleep(_s):
        clock.pause(10)
        if hooks:
            hooks.pop(0)()

    monkeypatch.setattr(node_module.time, "sleep", sleep)
    yield n, device, hooks
    n.destroy_node()


GRIP = lambda f, g: f.grip(g.force_n, g.speed_mm_s)  # noqa: E731


def grip_goal(command_id: str):
    return GripFingers.Goal(command_id=command_id, force_n=50.0, speed_mm_s=50.0)


def accept(n, request) -> Handle:
    assert n._on_goal(request) == GoalResponse.ACCEPT
    handle = Handle(request)
    n._on_accepted(handle)
    return handle


def execute(n, handle, kind=GripFingers, run=GRIP):
    return n._executor_for(kind, run)(handle)


def cancel(n, handle):
    assert n._on_cancel(handle) == CancelResponse.ACCEPT
    handle.is_cancel_requested = True


def nothing():
    pass


def stop(n, why="operator"):
    return n._stop(StopFingers.Request(why=why), StopFingers.Response())


def test_one_goal_holds_the_driver_until_its_end(rig):
    n, device, _ = rig
    first = accept(n, grip_goal("a"))
    assert n._on_goal(grip_goal("b")) == GoalResponse.REJECT
    result = execute(n, first)
    assert first.ended == "succeeded" and result.outcome.kind == "closed_on_nothing"
    second = accept(n, ReleaseFingers.Goal(command_id="r", force_n=50.0, speed_mm_s=50.0))
    assert n._on_cancel(first) == CancelResponse.REJECT  # 遅れた取り消しは2つ目に効かない
    result = execute(n, second, ReleaseFingers, lambda f, g: f.release(g.force_n, g.speed_mm_s))
    assert second.ended == "succeeded" and result.outcome.kind == "open"
    assert len(device.writes) == 2 and n._reserved is None


def test_a_duplicate_command_is_never_sent_twice(rig):
    n, device, _ = rig
    execute(n, accept(n, grip_goal("a")))
    again = accept(n, grip_goal("a"))
    assert "duplicate" in execute(n, again).refused_reason and again.ended == "aborted"
    assert len(device.writes) == 1


def test_a_goal_cancelled_or_stopped_before_it_starts_writes_nothing(rig):
    n, device, _ = rig
    one = accept(n, grip_goal("a"))
    cancel(n, one)
    assert not execute(n, one).accepted and one.ended == "canceled"
    two = accept(n, grip_goal("b"))
    assert stop(n).confirmed
    assert "operator" in execute(n, two).refused_reason and two.ended == "aborted"
    assert device.writes == []


def test_a_cancel_during_the_reads_before_the_command_sends_nothing(rig):
    n, device, _ = rig
    handle = accept(n, grip_goal("a"))
    real, reads = device.read, []

    def read(address, count):
        reads.append(address)
        if len(reads) == 2:
            cancel(n, handle)
        return real(address, count)

    device.read = read
    assert not execute(n, handle).accepted
    assert handle.ended == "canceled" and device.writes == [] and not n.fingers.stop_owed


def test_a_cancel_mid_motion_stops_and_confirms(rig):
    n, device, hooks = rig
    handle = accept(n, grip_goal("a"))
    hooks[:] = [nothing] * 4 + [lambda: cancel(n, handle)]
    result = execute(n, handle)
    assert handle.ended == "canceled" and result.outcome.kind == "stopped_part_way"
    assert device.writes[-1] == (reg.OUTPUT, reg.STOP)


def test_a_stop_mid_motion_ends_the_goal_and_a_reconcile_waits_for_it(rig):
    n, _, hooks = rig
    handle = accept(n, grip_goal("a"))
    said = []

    def both():
        said.append(stop(n).confirmed)
        said.append(n._reconcile(ReconcileFingers.Request(width_mm=20.0), ReconcileFingers.Response()))

    hooks[:] = [nothing] * 4 + [both]
    result = execute(n, handle)
    assert said[0] is True and not said[1].accepted and "still holds" in said[1].reason
    assert result.outcome.kind == "stopped_part_way"


@pytest.mark.parametrize("order", [(True, False), (False, True)])
def test_a_confirmed_and_an_unconfirmed_stop_are_both_answered(rig, order):
    """rclpy のロガーは、同じ行から重さを変えて呼ぶと ValueError を投げる。"""
    n, _, _ = rig
    for confirmed in order:
        n.fingers.bus.lost_reads = 0 if confirmed else 5
        assert stop(n).confirmed is confirmed


def test_shutting_down_mid_motion_is_not_success_and_stops(rig):
    n, device, hooks = rig
    handle = accept(n, grip_goal("a"))
    hooks[:] = [nothing] * 4 + [n._closing.set]
    result = execute(n, handle)
    assert handle.ended == "aborted" and result.outcome.kind == "unknown" and n.fingers.stop_owed
    n.shut_down()
    assert device.writes[-1] == (reg.OUTPUT, reg.STOP) and n.fingers is None


def test_a_lost_acknowledgement_with_a_stop_waiting_is_stopped(rig):
    """目標が出て答えが欠けた間に取り消された：指を動いたままにしない。"""
    n, device, _ = rig
    handle = accept(n, grip_goal("a"))
    real = device.write

    def write(address, values):
        answer = real(address, values)
        if values[0] >> 8 & reg.GO_TO:
            n.fingers.bus.lost_writes = 1
            handle.is_cancel_requested = True
        return answer

    device.write = write
    result = execute(n, handle)
    assert handle.ended == "canceled" and result.outcome.kind == "stopped_part_way"
    assert device.writes[-1] == (reg.OUTPUT, reg.STOP)


def test_initialise_goal(rig):
    n, device, _ = rig
    handle = accept(n, InitialiseGripper.Goal(command_id="i", mode="quick"))
    result = execute(n, handle, InitialiseGripper, lambda f, g: f.initialise(g.mode))
    assert handle.ended == "succeeded" and result.outcome.kind == "idle" and result.outcome.width_known


@pytest.mark.parametrize("what", ["stop", "cancel"])
def test_an_interruption_between_the_reset_and_the_activation_moves_nothing(rig, what):
    n, device, _ = rig
    handle = accept(n, InitialiseGripper.Goal(command_id="i", mode="quick"))
    real = device.write

    def write(address, values):
        answer = real(address, values)
        if values == reg.CLEAR:
            if what == "stop":
                n._stopping += 1  # 停止が入口を通り、バスの鍵を待っている
            else:
                assert n._on_cancel(handle) == CancelResponse.ACCEPT  # ROS はまだ CANCELING にしていない
        return answer

    device.write = write
    result = execute(n, handle, InitialiseGripper, lambda f, g: f.initialise(g.mode))
    assert not result.accepted and handle.ended == "aborted"
    assert device.writes == [(reg.OUTPUT, reg.CLEAR)] and device.stage == reg.RESET
    if what == "stop":
        n._stopping -= 1


def test_the_address_is_canonical_and_the_lock_directory_is_fixed(ros, monkeypatch):
    n = build(host="::ffff:127.0.0.1")
    assert n.config[0].host == "127.0.0.1"
    n.destroy_node()
    with pytest.raises(ConfigError, match="lock_dir"):
        build(unsecured_for_fake_only=False, lock_dir="/tmp/elsewhere")


def test_no_goal_is_accepted_during_a_stop(rig):
    n, *_ = rig
    n._stopping = 1
    assert n._on_goal(grip_goal("a")) == GoalResponse.REJECT


@pytest.mark.parametrize("change,word", [
    (dict(unsecured_for_fake_only=False), "SROS2"), (dict(host="192.0.2.1"), "loopback"),
    (dict(host=""), "IP address"), (dict(host="localhost"), "IP address"), (dict(open_position_count=-1), "count"),
    (dict(poll_period_ms=float("nan")), "poll_period_ms")])
def test_it_refuses_to_start(ros, monkeypatch, change, word):
    monkeypatch.delenv("ROS_SECURITY_ENABLE", raising=False)
    with pytest.raises(ConfigError, match=word):
        build(**change)


@pytest.mark.parametrize("rule", ["__ns:=/other", "__node:=other", "~/grip/_action/send_goal:=/elsewhere",
                                  "~/stop:=/elsewhere", "/hande_driver/state:=/elsewhere"])
def test_the_names_are_fixed(ros, rule):
    with pytest.raises(ConfigError, match="names are fixed"):
        build(["--ros-args", "-r", rule])


def test_every_parameter_is_read_only(rig):
    n, *_ = rig
    for name in node_module.REQUIRED:
        value = n.get_parameter(name).value
        other = value + "9" if isinstance(value, str) else value + 1
        assert not n.set_parameters([Parameter(name, value=other)])[0].successful, name
