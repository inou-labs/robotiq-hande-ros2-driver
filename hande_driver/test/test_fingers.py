"""指の規則を、同じプロセスの偽の Hand-E と偽の時計で。"""

from __future__ import annotations

from dataclasses import replace

import pytest

from hande_driver import registers as reg
from hande_driver.fake_hande import FakeBus, FakeClock, FakeDevice, FakeOptions
from hande_driver.fingers import ACCEPTED, FingerConfig, HandeFingers, Refusal

CONFIG = FingerConfig(unit=9, open_width_mm=50.0, closed_width_mm=0.0, stroke_mm=50.0, open_position_count=3,
                      closed_position_count=230, width_tolerance_mm=1.0, settle_ms=100.0, stop_confirm_reads=5,
                      force_ceiling_n=100.0, speed_ceiling_mm_s=100.0)


class Rig:
    def __init__(self, config=CONFIG, **options):
        self.clock = FakeClock()
        self.device = FakeDevice(FakeOptions(**options), self.clock.elapsed_ms)
        self.bus = FakeBus(self.device, self.clock)
        self.fingers = HandeFingers(self.bus, self.clock, config)

    def connect(self):
        assert self.fingers.connect() is ACCEPTED
        return self

    def run(self, limit_ms=60000):
        end = self.clock.now + limit_ms
        while self.clock.now < end:
            said = self.fingers.poll()
            if self.fingers.command is None:
                return said
            self.clock.pause(20)
        raise AssertionError("never ended")

    @property
    def writes(self):
        return [values for _, values in self.device.writes]


def refused(said) -> str:
    assert isinstance(said, Refusal), said
    return said.reason


# ── 接続 ──

def test_connecting_only_reads():
    rig = Rig().connect()
    assert rig.writes == [] and rig.fingers.poll().kind == "idle"
    assert rig.fingers.position.width_mm == pytest.approx(50.0)
    assert rig.fingers.identity == "robotiq-hande/modbus-unit-9"


def test_an_uninitialised_gripper_is_said_so_and_never_initialised_by_itself():
    rig = Rig(initialised=False).connect()
    assert rig.fingers.poll().kind == "uninitialised" and not rig.fingers.position.known
    for said in (rig.fingers.grip(50, 50), rig.fingers.release(50, 50), rig.fingers.move_to(10, 50, 50)):
        assert "初期化" in refused(said)
    assert rig.fingers.stop("why").kind == "uninitialised"
    assert rig.writes == []


@pytest.mark.parametrize("initialised, kind", [(False, "uninitialised"), (True, "idle")])
def test_the_silence_before_connecting_is_not_taken_for_motion(initialised, kind):
    """黙っていた後の最初の読みにだけ通信断（9）が載る。実機では、これを「動いている」と読んで unknown になった。"""
    rig = Rig(initialised=initialised)
    first, second = (reg.parse_status(rig.device.read(reg.INPUT, reg.STATUS_COUNT)) for _ in range(2))
    assert (first.fault, second.fault) == (0x09, 0)
    rig.clock.pause(5000)
    rig.connect()
    assert rig.fingers.poll().kind == kind and rig.fingers.awaits_reconciliation() is None
    assert rig.writes == []


def test_after_a_power_loss_the_gripper_may_still_say_activated():
    """マニュアル §4.3.1「Power loss will set rACT」：gACT が 1 でも gSTA が 0 なら未初期化。"""
    rig = Rig(initialised=False)
    rig.device.act = True
    rig.connect()
    assert rig.fingers.poll().kind == "uninitialised"
    assert rig.fingers.stop("why").kind == "uninitialised" and rig.writes == []
    assert rig.fingers.initialise("quick") is ACCEPTED
    assert rig.run().kind == "idle"


def test_the_initialisation_waits_for_the_fingers_to_rest_after_it_says_it_finished():
    """実機では「終わった」の直後の静止の確かめが通らず、初期化できているのに unknown になった（動きは推定）。"""
    rig = Rig(initialised=False, active_before_rest_ms=800.0).connect()
    assert rig.fingers.initialise("quick") is ACCEPTED
    assert rig.run().kind == "idle"
    assert rig.device._rests_at is None
    assert rig.fingers.position.width_mm == pytest.approx(50.0) and not rig.fingers.stop_owed
    assert rig.fingers.release(50, 50) is ACCEPTED


def test_an_initialisation_that_never_rests_is_unknown():
    rig = Rig(initialised=False, active_before_rest_ms=float("inf")).connect()
    assert rig.fingers.initialise("quick") is ACCEPTED
    said = rig.run()
    assert said.kind == "unknown" and rig.fingers.stop_owed
    assert 30000 < rig.clock.now < 35000


def test_another_request_as_the_initialisation_ends_is_not_success():
    rig = Rig(initialised=False).connect()
    rig.fingers.initialise("quick")
    rig.clock.pause(700)
    real = rig.clock.pause

    def pause(ms):
        real(ms)
        if ms == 100.0:  # 静止を見る2回の読みの間
            rig.device.echo = 7

    rig.clock.pause = pause
    assert rig.fingers.poll().kind == "unknown" and rig.fingers.stop_owed


def test_another_request_between_two_looks_at_a_finishing_initialisation_is_not_success():
    rig = Rig(initialised=False, active_before_rest_ms=800.0).connect()
    rig.fingers.initialise("quick")
    rig.clock.pause(700)
    assert rig.fingers.poll().kind == "initialising"
    rig.device.echo = 7
    assert rig.fingers.poll().kind == "unknown" and rig.fingers.stop_owed


@pytest.mark.parametrize("fault", [0x05, 0x07])
def test_a_fault_that_asks_for_the_activation_as_it_ends_is_not_success(fault):
    rig = Rig(initialised=False, active_before_rest_ms=800.0).connect()
    rig.fingers.initialise("quick")
    rig.clock.pause(700)
    assert rig.fingers.poll().kind == "initialising"
    rig.device.fault = fault
    assert rig.fingers.poll().kind == "unknown" and rig.fingers.stop_owed


def test_rest_seen_after_the_deadline_is_not_a_finished_initialisation():
    rig = Rig(initialised=False).connect()
    assert rig.fingers.initialise("quick") is ACCEPTED
    rig.clock.now = rig.fingers.command.deadline_ms - 20
    assert rig.fingers.poll().kind == "unknown" and rig.fingers.stop_owed


def test_a_stop_after_the_gripper_says_it_finished_but_before_it_rests_resets_it():
    rig = Rig(initialised=False, active_before_rest_ms=float("inf")).connect()
    assert rig.fingers.initialise("quick") is ACCEPTED
    rig.clock.pause(1500)
    assert rig.fingers.poll().kind == "initialising"
    assert rig.fingers.stop("why").kind == "uninitialised"
    assert rig.writes[-1] == reg.CLEAR


@pytest.mark.parametrize("position", [120, 230])
@pytest.mark.parametrize("command", [
    lambda fingers: fingers.release(50, 50), lambda fingers: fingers.grip(50, 20),
    lambda fingers: fingers.move_to(30.0, 50, 50), lambda fingers: fingers.initialise("quick")])
def test_fingers_that_are_not_open_when_it_connects_take_commands_without_a_reconcile(position, command):
    """物を落とさないように見るのは操作する人（2026-12-30、使う人の決定）。つなぐだけでは何も書かない。"""
    rig = Rig(position=position).connect()
    assert rig.writes == [] and rig.fingers.awaits_reconciliation() is None
    assert command(rig.fingers) is ACCEPTED


def test_a_gripper_that_says_it_holds_something_when_it_connects_is_released_before_initialising():
    rig = Rig(object_at=120).connect()
    rig.fingers.grip(50, 50)
    assert rig.run().kind == "holding"
    rig.fingers = HandeFingers(rig.bus, rig.clock, CONFIG)
    rig.connect()
    assert "Release it first" in refused(rig.fingers.initialise("quick"))
    assert rig.fingers.release(50, 50) is ACCEPTED
    assert rig.run().kind == "open"
    assert rig.fingers.initialise("quick") is ACCEPTED


# ── 指令 ──

def test_grip_holds_and_says_the_commanded_force():
    rig = Rig(object_at=120).connect()
    assert rig.fingers.grip(50.0, 60.0) is ACCEPTED
    said = rig.run()
    assert said.kind == "holding" and said.at.width_mm == pytest.approx(CONFIG.width_at(120))
    assert 49.0 < said.at.force_n <= 50.0
    assert rig.writes == [reg.go_to(255, reg.speed_count(60.0), reg.force_count(50.0))]
    assert rig.fingers.release(50, 60) is ACCEPTED
    assert rig.run().kind == "open"


def test_grip_on_nothing_and_move_to():
    rig = Rig().connect()
    rig.fingers.grip(50, 100)
    assert rig.run().kind == "closed_on_nothing"
    assert rig.fingers.move_to(20.0, 50, 100) is ACCEPTED
    assert rig.fingers.command.kind == "opening"
    said = rig.run()
    assert said.kind == "arrived" and said.at.width_mm == pytest.approx(20.0, abs=0.2)


def test_the_measured_ends_are_the_widths():
    """位置 13 で開き終えるグリッパ（マニュアルの実例）を、0〜255 とみなすと 47 mm と読む。"""
    config = replace(CONFIG, open_position_count=13)
    rig = Rig(config, open_count=13, position=13).connect()
    assert rig.fingers.position.width_mm == pytest.approx(50.0)
    assert replace(CONFIG, open_position_count=0, closed_position_count=255).width_at(13) < 48.0


def test_met_something_while_opening():
    rig = Rig(position=230, blocked_opening_at=100).connect()
    rig.fingers.reconcile(0.0, 0)
    rig.fingers.release(50, 100)
    said = rig.run()
    assert said.kind == "stopped_part_way" and "opening" in said.why


@pytest.mark.parametrize("force,speed,word", [
    (19.9, 50, "least"), (100.1, 50, "ceiling"), (50, 19.9, "least"), (50, 100.1, "ceiling"),
    (float("nan"), 50, "finite"), (50, float("inf"), "finite")])
def test_out_of_range_is_refused_not_rounded(force, speed, word):
    rig = Rig().connect()
    assert word in refused(rig.fingers.grip(force, speed))
    assert rig.writes == []


@pytest.mark.parametrize("width", [-0.1, 50.1, float("nan")])
def test_a_width_outside_the_fingers_is_refused(width):
    assert "outside" in refused(Rig().connect().fingers.move_to(width, 50, 50))


def test_a_stale_status_after_a_command_is_not_its_end():
    """書き込みの後も前の結末（到着、写しは前の目標）を言い続けるグリッパ。"""
    rig = Rig(stale_ms=80).connect()
    rig.fingers.grip(50, 20)
    rig.clock.pause(10)
    assert rig.fingers.poll().kind == "closing"
    assert rig.run().kind == "closed_on_nothing"


def test_a_status_still_echoing_the_old_request_past_settle_is_unknown():
    rig = Rig(stale_ms=5000).connect()
    rig.fingers.grip(50, 50)
    said = rig.run()
    assert said.kind == "unknown" and rig.fingers.stop_owed


def test_a_second_command_is_refused_while_one_runs():
    rig = Rig().connect()
    rig.fingers.grip(50, 20)
    assert "in flight" in refused(rig.fingers.release(50, 20))
    assert "in flight" in refused(rig.fingers.initialise("quick"))


def test_fingers_that_never_arrive_end_unknown():
    rig = Rig().connect()
    rig.device.o.closed_count = 10 ** 6  # 目標（255）へ向かい続けて
    rig.fingers.grip(50, 100)
    rig.device.speed_mm_s = 0.0
    assert "time" in rig.run().why and rig.fingers.stop_owed


# ── 失ったもの ──

def test_a_lost_acknowledgement_is_unknown_and_never_sent_again():
    rig = Rig().connect()
    rig.bus.lost_writes = 1
    refused(rig.fingers.grip(50, 50))
    assert rig.fingers.poll().kind == "unknown" and rig.fingers.stop_owed
    assert len(rig.writes) == 1
    assert "Stop them" in refused(rig.fingers.release(50, 50))
    assert "Stop them" in refused(rig.fingers.reconcile(50.0, 0))
    said = rig.fingers.stop("operator")
    assert said.kind == "stopped_part_way" and rig.writes[-1] == reg.STOP
    # 止まっても、人が見るまで動かさない。
    assert "reconcile" in refused(rig.fingers.release(50, 50))
    assert rig.fingers.reconcile(said.at.width_mm, 0) is ACCEPTED
    assert rig.fingers.release(50, 50) is ACCEPTED


def test_a_lost_reading_mid_command_is_unknown():
    rig = Rig().connect()
    rig.fingers.grip(50, 50)
    rig.bus.lost_reads = 1
    assert rig.fingers.poll().kind == "unknown"


def test_after_a_missed_answer_one_reading_is_not_trusted():
    rig = Rig().connect()
    rig.bus._misses += 1
    real, answers = rig.device.read, []

    def read(address, count):
        words = real(address, count)
        answers.append(words)
        # 1つ目は遅れて届いた古い答え。
        return reg.status_words(replace(reg.parse_status(words), position=200)) if len(answers) == 1 else words

    rig.device.read = read
    assert rig.fingers.poll().kind == "unknown"


@pytest.mark.parametrize("happen,word", [
    (lambda d: d.power_cycle(), "power"),
    (lambda d: setattr(d, "fault", 0x0E), "overcurrent"),
    (lambda d: d.lose_the_object(), "slipped"),
    (lambda d: setattr(d, "contact", reg.AT_REQUEST), "slipped"),
    (lambda d: setattr(d, "echo", 7), "something other"),
    (lambda d: setattr(d, "at", 160.0), "last known"),
])
def test_what_happens_to_a_held_object_is_noticed(happen, word):
    rig = Rig(object_at=120).connect()
    rig.fingers.grip(50, 50)
    assert rig.run().kind == "holding"
    happen(rig.device)
    said = rig.fingers.poll()
    assert said.kind == "unknown" and word in said.why, said


def test_a_communication_timeout_flag_is_not_a_fault():
    rig = Rig()
    rig.device.fault = 0x09
    rig.connect()
    assert rig.fingers.poll().kind == "idle"
    assert rig.fingers.grip(50, 50) is ACCEPTED


@pytest.mark.parametrize("lose", [
    lambda rig: setattr(rig.bus, "lost_reads", 1), lambda rig: setattr(rig.device, "fault", 0x0E)])
def test_a_held_object_is_not_dropped_by_initialising_after_a_loss(lose):
    rig = Rig(object_at=120).connect()
    rig.fingers.grip(50, 50)
    assert rig.run().kind == "holding"
    lose(rig)
    assert rig.fingers.poll().kind == "unknown"
    assert rig.fingers.stop("why").kind == "stopped_part_way"
    sent = len(rig.writes)
    assert "drop" in refused(rig.fingers.initialise("quick")) and len(rig.writes) == sent
    # 人が見た後は進める。
    rig.fingers.reconcile(rig.fingers.position.width_mm, 0)
    assert rig.fingers.initialise("quick") is ACCEPTED


# ── 停止 ──

def test_a_stop_mid_close_clears_go_to_and_is_seen():
    rig = Rig().connect()
    rig.fingers.grip(50, 20)
    rig.clock.pause(500)
    rig.fingers.poll()
    said = rig.fingers.stop("operator")
    assert said.kind == "stopped_part_way" and said.why == "operator"
    assert rig.writes[-1] == reg.STOP and not rig.fingers.stop_owed
    at = rig.device.at
    rig.clock.pause(1000)
    assert rig.fingers.poll().kind == "stopped_part_way" and rig.device.at == at


def test_a_stop_after_a_missed_answer_is_sent_to_moving_fingers():
    rig = Rig().connect()
    rig.bus.call_ms = 30  # 2回の読みの間に、位置が1刻みより大きく変わる
    rig.fingers.grip(50, 100)
    rig.bus.lost_reads = 1
    assert rig.fingers.poll().kind == "unknown"
    assert rig.fingers.stop("why").kind == "stopped_part_way"
    assert rig.writes[-1] == reg.STOP


def test_a_stop_that_does_not_stop_is_not_confirmed():
    rig = Rig().connect()
    rig.fingers.grip(50, 20)
    rig.device.stuck_moving = True
    assert rig.fingers.stop("operator").kind == "unknown" and rig.fingers.stop_owed


def test_a_stop_with_nothing_moving_sends_nothing_and_keeps_the_hold():
    rig = Rig(object_at=120).connect()
    rig.fingers.grip(50, 50)
    rig.run()
    sent = len(rig.writes)
    assert rig.fingers.stop("why").kind == "holding" and len(rig.writes) == sent


def test_a_stop_never_starts_an_initialisation_on_a_gripper_that_lost_power():
    """rACT = 1 の書き込みは、リセットの中のグリッパには初期化の合図になる。"""
    rig = Rig(object_at=120).connect()
    rig.fingers.grip(50, 50)
    rig.device.power_cycle()
    sent = len(rig.writes)
    assert rig.fingers.stop("why").kind == "uninitialised"
    assert len(rig.writes) == sent and rig.device.stage == reg.RESET


def test_a_stop_is_not_sent_blind():
    rig = Rig().connect()
    rig.fingers.grip(50, 20)
    rig.bus.lost_reads = 1
    sent = len(rig.writes)
    assert "not sent" in rig.fingers.stop("why").why
    assert len(rig.writes) == sent and rig.fingers.stop_owed
    assert rig.fingers.stop("again").kind == "stopped_part_way"


# ── 初期化 ──

def test_initialise_resets_then_activates():
    rig = Rig(initialised=False).connect()
    assert rig.fingers.initialise("full") is ACCEPTED
    assert rig.fingers.poll().kind == "initialising" and not rig.fingers.position.known
    assert rig.run().kind == "idle" and rig.fingers.position.known
    assert rig.writes == [reg.CLEAR, reg.ACTIVATION]
    assert rig.fingers.grip(50, 50) is ACCEPTED


def test_a_fault_as_the_initialisation_ends_is_not_success():
    rig = Rig(initialised=False).connect()
    rig.fingers.initialise("quick")
    rig.clock.pause(700)
    real, pauses = rig.clock.pause, []

    def pause(ms):
        real(ms)
        if ms == 100.0:  # 静止を見る2回の読みの間
            pauses.append(ms)
            rig.device.fault = 0x0E

    rig.clock.pause = pause
    assert rig.fingers.poll().kind == "unknown" and rig.fingers.stop_owed and pauses


def test_a_stop_does_not_trust_a_stage_read_across_a_missed_answer():
    rig = Rig().connect()
    rig.fingers.grip(50, 20)
    rig.bus._misses += 1
    real = rig.device.read

    def read(address, count):
        rig.bus._misses += 1  # 読むたびに答えが欠け、訊き直しで返る
        return real(address, count)

    rig.device.read = read
    sent = len(rig.writes)
    assert rig.fingers.stop("why").kind == "unknown" and len(rig.writes) == sent


def test_initialise_is_refused_over_a_held_object():
    rig = Rig(object_at=120).connect()
    rig.fingers.grip(50, 50)
    rig.run()
    assert "drop" in refused(rig.fingers.initialise("quick"))
    assert len(rig.writes) == 1


def test_a_stop_while_initialising_clears_the_activation():
    rig = Rig(initialised=False).connect()
    rig.fingers.initialise("quick")
    rig.clock.pause(200)
    assert rig.fingers.stop("why").kind == "uninitialised"
    assert rig.writes[-1] == reg.CLEAR


def test_a_stop_right_after_the_activation_is_sent_even_if_the_status_is_still_reset():
    rig = Rig(initialised=False).connect()
    rig.fingers.initialise("quick")
    rig.device._stale = (rig.clock.now + 50, replace(rig.device.status(), activated=False, stage=reg.RESET))
    assert rig.fingers.stop("why").kind == "uninitialised"
    assert rig.writes[-1] == reg.CLEAR and rig.device.stage == reg.RESET


def test_a_lost_activation_with_stale_answers_is_still_reset_by_the_stop():
    rig = Rig(initialised=False).connect()
    real = rig.device.write

    def write(address, values):
        before = rig.device.status()
        answer = real(address, values)
        if values == reg.ACTIVATION:
            rig.bus.lost_writes = 1
            rig.device._stale = (rig.clock.now + 5000, before)
        return answer

    rig.device.write = write
    assert rig.fingers.initialise("quick").maybe_sent
    rig.fingers.stop("why")
    assert rig.writes[-1] == reg.CLEAR and rig.device.stage == reg.RESET


def test_a_grip_stopped_on_an_object_is_not_dropped_by_initialising():
    rig = Rig(object_at=120).connect()
    rig.fingers.grip(50, 100)
    rig.clock.pause(2000)  # 当たって止まったが、まだ読んでいない
    assert rig.fingers.stop("why").kind == "stopped_part_way"
    assert "drop" in refused(rig.fingers.initialise("quick"))
    assert rig.fingers.release(50, 100) is ACCEPTED  # 開くのは人の指令：止めない
    assert rig.run().kind == "open"
    assert rig.fingers.initialise("quick") is ACCEPTED


def test_closed_on_nothing_may_be_something_thin_so_it_is_opened_before_initialising():
    rig = Rig().connect()
    rig.fingers.grip(50, 100)
    assert rig.run().kind == "closed_on_nothing"
    assert "thin" in refused(rig.fingers.initialise("quick"))
    rig.fingers.release(50, 100)
    rig.run()
    assert rig.fingers.initialise("quick") is ACCEPTED


def test_the_configured_open_width_is_not_taken_for_fully_open():
    config = replace(CONFIG, open_width_mm=30.0)
    rig = Rig(config).connect()
    rig.fingers.release(50, 50)
    assert rig.run().kind == "open"
    assert "drop" in refused(rig.fingers.initialise("quick"))


def test_a_power_loss_while_holding_needs_somebody_to_look_before_initialising():
    rig = Rig(object_at=120).connect()
    rig.fingers.grip(50, 50)
    rig.run()
    rig.device.power_cycle()
    assert rig.fingers.poll().kind == "unknown"
    assert rig.fingers.stop("why").kind == "uninitialised"
    assert "drop" in refused(rig.fingers.initialise("quick")) and rig.fingers.awaits_reconciliation()
    assert rig.fingers.reconcile(25.0, 0) is ACCEPTED
    assert rig.fingers.poll().kind == "uninitialised"
    assert rig.fingers.initialise("quick") is ACCEPTED


def test_a_power_loss_of_open_fingers_needs_only_the_initialisation():
    rig = Rig().connect()
    rig.device.power_cycle()
    rig.fingers.poll()
    assert rig.fingers.stop("why").kind == "uninitialised"
    assert rig.fingers.initialise("quick") is ACCEPTED
    assert rig.run().kind == "idle" and rig.fingers.awaits_reconciliation() is None


def test_a_fault_that_comes_back_is_a_new_fault():
    rig = Rig().connect()
    rig.device.fault = 0x0E
    rig.fingers.poll()
    rig.fingers.stop("why")
    rig.device.fault = 0
    assert rig.fingers.reconcile(50.0, 0) is ACCEPTED
    rig.device.fault = 0x0E
    assert rig.fingers.poll().kind == "unknown"


def test_the_ends_can_be_measured_with_provisional_ends():
    """README の「両端を測る」：0・255 と仮に書いたまま、初期化して開閉し、位置の読みを見る。"""
    rig = Rig(replace(CONFIG, open_position_count=0, closed_position_count=255), open_count=13, position=13,
              initialised=False).connect()
    assert rig.fingers.initialise("quick") is ACCEPTED
    rig.run()
    assert "position reading 13/255" in rig.fingers.health()[1]
    assert rig.fingers.grip(20, 20) is ACCEPTED
    rig.run()
    assert "position reading 230/255" in rig.fingers.health()[1]
    assert rig.fingers.release(20, 20) is ACCEPTED


def test_a_major_fault_is_cleared_only_by_initialising():
    rig = Rig().connect()
    rig.device.fault = 0x0E
    assert rig.fingers.poll().kind == "unknown"
    rig.fingers.stop("why")
    assert not rig.fingers.stop_owed
    assert rig.fingers.poll().kind == "stopped_part_way"
    assert "initialise" in refused(rig.fingers.reconcile(50.0, 0))
    assert "reconcile" in refused(rig.fingers.grip(50, 50))
    assert rig.fingers.initialise("quick") is ACCEPTED
    assert rig.run().kind == "idle" and rig.fingers.awaits_reconciliation() is None


# ── 照合 ──

def test_reconcile_checks_the_width_against_the_gripper():
    rig = Rig(position=120).connect()
    rig.fingers._lose("why")
    rig.fingers.stop("why")
    assert "reconcile" in refused(rig.fingers.release(50, 50))
    assert "Look again" in refused(rig.fingers.reconcile(5.0, 0))
    assert rig.fingers.awaits_reconciliation()


@pytest.mark.parametrize("change", [
    dict(open_position_count=-1), dict(closed_position_count=256), dict(open_position_count=230),
    dict(force_ceiling_n=0.0), dict(force_ceiling_n=186.0), dict(speed_ceiling_mm_s=10.0), dict(open_width_mm=51.0),
    dict(width_tolerance_mm=0.1), dict(width_tolerance_mm=25.0), dict(stop_confirm_reads=1),
    dict(settle_ms=float("nan"))])
def test_a_config_that_cannot_be_right_is_refused(change):
    with pytest.raises(ValueError):
        replace(CONFIG, **change).validate()
