"""TCP の上の Modbus RTU を、127.0.0.1 の偽の転送と。"""

from __future__ import annotations

import time

import pytest

from hande_driver import registers as reg
from hande_driver.fake_hande import FakeOptions, TcpFakeHande
from hande_driver.tcp_link import LinkOptions, TcpHandeBus


@pytest.fixture
def rig(tmp_path):
    fake = TcpFakeHande(FakeOptions()).start()
    options = LinkOptions(host="127.0.0.1", port=fake.port, unit=9, call_timeout_ms=60.0, read_attempts=2,
                          max_late_reply_ms=200.0, connect_timeout_ms=1000.0, lock_dir=str(tmp_path))
    bus = TcpHandeBus(options)
    assert bus.open().ok
    yield fake, bus, options
    bus.close()
    fake.close()


def test_read_and_write(rig):
    fake, bus, _ = rig
    assert reg.parse_status(bus.read(reg.INPUT, 3).value).active
    assert bus.write(reg.OUTPUT, reg.go_to(255, 0, 0)).ok
    assert fake.device.writes == [(reg.OUTPUT, reg.go_to(255, 0, 0))]
    assert bus.misses() == 0


def test_one_driver_per_gripper_on_this_computer(rig):
    _, bus, options = rig
    second = TcpHandeBus(options)
    assert "holds the gripper" in second.open().reason
    bus.close()
    assert second.open().ok
    second.close()


def test_silence_is_lost_and_a_write_is_sent_once(rig):
    fake, bus, _ = rig
    fake.silent = True
    said = bus.write(reg.OUTPUT, reg.STOP)
    assert not said.ok and said.lost and bus.misses() == 1
    assert len(fake.device.writes) == 1
    fake.silent = False
    assert bus.read(reg.INPUT, 3).ok


def test_a_late_answer_is_not_the_next_answer(rig):
    """遅れた読みの答えは、次の読みの答えと見分けられない：待って捨てる。"""
    fake, bus, _ = rig
    fake.delay_s = 0.1
    fake.device.at = 50.0
    one = TcpHandeBus.read(bus, reg.INPUT, 3)
    assert not one.ok and one.lost
    fake.delay_s = 0.0
    fake.device.at = 200.0
    assert reg.parse_status(bus.read(reg.INPUT, 3).value).position == 200


def test_a_closed_connection_is_lost_and_stays_closed(rig):
    fake, bus, _ = rig
    assert bus.read(reg.INPUT, 3).ok  # 偽物が接続を受けたのを待つ
    fake.hang_up()
    time.sleep(0.05)
    said = bus.read(reg.INPUT, 3)
    assert said.lost and not bus.is_open() and "Restart" in said.reason
    assert not bus.write(reg.OUTPUT, reg.STOP).ok
    assert fake.device.writes == []


def test_the_gate_holds_back_every_byte(rig):
    fake, bus, _ = rig
    said = bus.write(reg.OUTPUT, reg.go_to(255, 0, 0), lambda first: ("cancelled", 0))
    assert said.held_back and not said.lost and bus.misses() == 0
    time.sleep(0.05)
    assert fake.device.writes == []


def test_nobody_listening(tmp_path):
    fake = TcpFakeHande(FakeOptions())
    port = fake.port
    fake.close()
    bus = TcpHandeBus(LinkOptions("127.0.0.1", port, 9, 60.0, 2, 200.0, 500.0, str(tmp_path)))
    assert "could not be opened" in bus.open().reason


@pytest.mark.parametrize("change", [dict(call_timeout_ms=0.0), dict(max_late_reply_ms=100.0), dict(port=0),
                                    dict(unit=0), dict(read_attempts=0)])
def test_options_that_cannot_be_right(rig, change):
    from dataclasses import replace
    with pytest.raises(ValueError):
        TcpHandeBus(replace(rig[2], **change))
