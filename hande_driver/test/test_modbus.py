"""マニュアル（Hand-E Instruction Manual、2024-04-02）§4.7 に印字されたバイトと比べる。"""

import pytest

from hande_driver import modbus
from hande_driver import registers as reg


def hexed(request: modbus.Request) -> str:
    return request.data.hex(" ").upper()


def test_the_manuals_requests():
    assert hexed(modbus.read_input(9, 0x07D0, 2)) == "09 04 07 D0 00 02 70 0E"
    assert hexed(modbus.read_input(9, reg.INPUT, reg.STATUS_COUNT)) == "09 04 07 D0 00 03 B1 CE"
    assert hexed(modbus.write_multiple(9, 0x03E9, (0x60E6, 0x3CC8))) == "09 10 03 E9 00 02 04 60 E6 3C C8 EC 7C"
    assert hexed(modbus.write_multiple(9, reg.OUTPUT, reg.CLEAR)) == "09 10 03 E8 00 03 06 00 00 00 00 00 00 73 30"
    assert hexed(modbus.write_multiple(9, reg.OUTPUT, reg.ACTIVATION)) == "09 10 03 E8 00 03 06 01 00 00 00 00 00 72 E1"
    close, open_ = reg.go_to(255, 255, 255), reg.go_to(0, 255, 255)
    assert hexed(modbus.write_multiple(9, reg.OUTPUT, close)) == "09 10 03 E8 00 03 06 09 00 00 FF FF FF 42 29"
    assert hexed(modbus.write_multiple(9, reg.OUTPUT, open_)) == "09 10 03 E8 00 03 06 09 00 00 00 FF FF 72 19"


def test_the_stop_keeps_the_activation_and_clears_only_go_to():
    assert modbus.write_multiple(9, reg.OUTPUT, reg.STOP).data[:9] == bytes.fromhex("091003E8000102 0100".replace(" ", ""))


@pytest.mark.parametrize("answer,expected", [
    ("09 04 06 39 00 00 FF 0E 0A B6 6D", dict(going=True, stage=3, contact=0, echo=255, position=14, current_ma=100)),
    ("09 04 06 B9 00 00 FF BD 00 5C 9A", dict(going=True, stage=3, contact=2, echo=255, position=189, current_ma=0)),
    ("09 04 06 39 00 00 00 BB 10 71 06", dict(going=True, stage=3, contact=0, echo=0, position=187, current_ma=160)),
    ("09 04 06 F9 00 00 00 0D 00 17 AA", dict(going=True, stage=3, contact=3, echo=0, position=13, current_ma=0)),
])
def test_the_manuals_answers(answer, expected):
    reply = modbus.decode_reply(modbus.read_input(9, reg.INPUT, 3), bytes.fromhex(answer.replace(" ", "")))
    assert reply.ok
    seen = reg.parse_status(reply.registers)
    assert seen.activated and seen.fault == 0
    assert {k: getattr(seen, k) for k in expected} == expected
    assert reg.status_words(seen) == reply.registers


def test_the_activation_answers():
    one = modbus.read_input(9, reg.INPUT, 1)
    for text, stage in (("09 04 02 11 00 54 A1", 1), ("09 04 02 31 00 4D 61", 3)):
        words = modbus.decode_reply(one, bytes.fromhex(text.replace(" ", ""))).registers
        assert reg.parse_status((*words, 0, 0)).stage == stage


def test_what_is_not_an_answer_is_noise_and_only_an_exception_is_a_refusal():
    request = modbus.write_multiple(9, reg.OUTPUT, reg.STOP)
    good = modbus.with_crc([9, 0x10, 3, 0xE8, 0, 1])
    assert modbus.decode_reply(request, good).ok
    for bad in (good[:-1], good[:-1] + b"\0", modbus.with_crc([8, 0x10, 3, 0xE8, 0, 1]),
                modbus.with_crc([9, 0x10, 3, 0xE9, 0, 1]), modbus.with_crc([9, 4, 2, 0, 0])):
        reply = modbus.decode_reply(request, bad)
        assert not reply.ok and not reply.refused
    assert modbus.decode_reply(request, modbus.with_crc([9, 0x90, 2])).refused
    assert not modbus.decode_reply(request, modbus.with_crc([9, 0x90, 4])).refused
