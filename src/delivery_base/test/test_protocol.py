#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""delivery_base 协议 v2 编解码与流式解析单元测试。"""

import math
import struct

import pytest

from delivery_base.models import VelocityCommand, WheelSpeedCommand
from delivery_base.protocol import (
    COMMAND_FRAME_SIZE,
    CommandLimits,
    FEEDBACK_FRAME_SIZE,
    FeedbackStreamParser,
    ProtocolError,
    V2_HEAD0,
    V2_HEAD1,
    V2_TELEMETRY_PAYLOAD_LEN,
    V2_TYPE_CMD_TWIST,
    V2_TYPE_CMD_WHEEL,
    V2_TYPE_TELEMETRY,
    crc16_modbus,
    decode_feedback_frame,
    encode_velocity_command,
    encode_wheel_command,
)


def make_telemetry_v2(
    seq: int = 1,
    t_ms: int = 1000,
    enc_cum=(100, 100, 100, 100),
    tgt_x100=(500, 500, 500, 500),
    acc_raw=(0, 0, 4096),
    gyro_raw=(0, 0, 0),
    yaw_cdeg: int = 0,
    vbat_mv: int = 12200,
    flags: int = 0x05,
) -> bytes:
    prefix = struct.pack(
        "<BBBBHI4i4h3h3hhHH",
        V2_HEAD0,
        V2_HEAD1,
        V2_TYPE_TELEMETRY,
        V2_TELEMETRY_PAYLOAD_LEN,
        seq & 0xFFFF,
        t_ms & 0xFFFFFFFF,
        *enc_cum,
        *tgt_x100,
        *acc_raw,
        *gyro_raw,
        yaw_cdeg,
        vbat_mv,
        flags,
    )
    return prefix + struct.pack("<H", crc16_modbus(prefix))


def test_crc16_modbus_vector():
    assert crc16_modbus(b"123456789") == 0x4B37


def test_encode_twist_and_wheel_commands():
    limits = CommandLimits(linear_x=1.0, angular_z=3.0)
    f_twist = encode_velocity_command(VelocityCommand(linear_x=1.5, angular_z=-0.5), limits, seq=9)
    assert len(f_twist) == COMMAND_FRAME_SIZE
    assert f_twist[:4] == bytes((0xAA, 0x55, V2_TYPE_CMD_TWIST, 6))
    seq, vx, wz, crc = struct.unpack_from("<HhhH", f_twist, 4)
    assert (seq, vx, wz) == (9, 1000, -500)
    assert crc == crc16_modbus(f_twist[:10])

    f_wheel = encode_wheel_command(WheelSpeedCommand(v_left=0.25, v_right=0.40), max_wheel_mps=1.2, seq=3)
    assert len(f_wheel) == COMMAND_FRAME_SIZE
    assert f_wheel[2] == V2_TYPE_CMD_WHEEL
    seq2, vl, vr, crc2 = struct.unpack_from("<HhhH", f_wheel, 4)
    assert (seq2, vl, vr) == (3, 250, 400)
    assert crc2 == crc16_modbus(f_wheel[:10])


def test_decode_and_stream_resync():
    f1 = make_telemetry_v2(seq=10, t_ms=100, enc_cum=(10, 20, 10, 20), yaw_cdeg=9000)
    f2 = make_telemetry_v2(seq=12, t_ms=120, enc_cum=(20, 30, 20, 30), yaw_cdeg=-4500)
    assert len(f1) == FEEDBACK_FRAME_SIZE

    bad = bytearray(f1)
    bad[18] ^= 0x55
    with pytest.raises(ProtocolError):
        decode_feedback_frame(bytes(bad))

    stream = b"\x00noise\xAA\x55\x99\x00" + bytes(bad) + f1 + b"\xFF" + f2
    parser = FeedbackStreamParser()
    out = []
    for i in range(0, len(stream), 9):
        out.extend(parser.feed(stream[i : i + 9]))

    assert len(out) == 2
    assert out[0].seq == 10
    assert math.isclose(out[0].yaw, math.pi / 2, abs_tol=1e-4)
    assert out[1].seq == 12
    assert parser.invalid_frames == 1
    assert parser.seq_gaps == 1
