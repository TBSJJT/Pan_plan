#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
STM32F407 <-> ROS2 纯协议 v2 编解码与流式解析器（与 STM32 usart3.c 严格字节对齐）。

全部多字节整数采用 Little-Endian + CRC-16/MODBUS：
1. 上行遥测帧（54 字节 @ 100 Hz）：
   [0..3]   0xAA 0x55 0x01 0x30
   [4..5]   seq (u16)
   [6..9]   t_ms (u32, system_time_ms)
   [10..25] enc_cum[4] (i32 x 4: LF, RF, LB, RB)
   [26..33] target_x100[4] (i16 x 4)
   [34..39] acc_raw[3] (i16 x 3)
   [40..45] gyro_raw[3] (i16 x 3)
   [46..47] yaw_cdeg (i16, 0.01 deg)
   [48..49] vbat_mv (u16)
   [50..51] status_flags (u16)
   [52..53] crc16 (u16)

2. 下行控制帧（12 字节）：
   - Twist (0x10): AA 55 10 06 | seq(u16) | vx_mmps(i16) | wz_mradps(i16) | crc16(u16)
   - Wheel (0x11): AA 55 11 06 | seq(u16) | vl_mmps(i16) | vr_mmps(i16)   | crc16(u16)
"""

from dataclasses import dataclass
import math
import struct
from typing import List, Optional

from delivery_base.models import RawFeedback, VelocityCommand, WheelSpeedCommand

V2_HEAD0 = 0xAA
V2_HEAD1 = 0x55
V2_HEADER_BYTES = bytes((V2_HEAD0, V2_HEAD1))

V2_TYPE_TELEMETRY = 0x01
V2_TYPE_CMD_TWIST = 0x10
V2_TYPE_CMD_WHEEL = 0x11

V2_TELEMETRY_PAYLOAD_LEN = 48
FEEDBACK_FRAME_SIZE = 54

V2_CMD_PAYLOAD_LEN = 6
COMMAND_FRAME_SIZE = 12

_TELEMETRY_STRUCT = struct.Struct("<BBBBHI4i4h3h3hhHHH")


class ProtocolError(ValueError):
    """协议帧头、长度或 CRC-16 校验错误。"""


@dataclass(frozen=True)
class CommandLimits:
    """速度限幅（m/s 与 rad/s）。"""

    linear_x: float = 1.2
    angular_z: float = 4.0


def crc16_modbus(data: bytes) -> int:
    """CRC-16/MODBUS（多项式 0xA001，初值 0xFFFF），与 STM32 固件逐位一致。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def _clamp_i16(val: float, limit: int) -> int:
    iv = int(round(val))
    if iv > limit:
        iv = limit
    elif iv < -limit:
        iv = -limit
    return max(-32768, min(32767, iv))


def encode_velocity_command(
    command: VelocityCommand,
    limits: CommandLimits,
    seq: int = 0,
) -> bytes:
    """将车体速度 (vx, wz) 编码为 12 字节协议 v2 Twist 帧 (0x10)。"""
    vx_lim = int(round(abs(limits.linear_x) * 1000.0))
    wz_lim = int(round(abs(limits.angular_z) * 1000.0))
    vx_mmps = _clamp_i16(command.linear_x * 1000.0, vx_lim)
    wz_mradps = _clamp_i16(command.angular_z * 1000.0, wz_lim)
    prefix = struct.pack(
        "<BBBBHhh",
        V2_HEAD0,
        V2_HEAD1,
        V2_TYPE_CMD_TWIST,
        V2_CMD_PAYLOAD_LEN,
        seq & 0xFFFF,
        vx_mmps,
        wz_mradps,
    )
    return prefix + struct.pack("<H", crc16_modbus(prefix))


def encode_wheel_command(
    command: WheelSpeedCommand,
    max_wheel_mps: float = 1.2,
    seq: int = 0,
) -> bytes:
    """将左右侧直接目标线速度编码为 12 字节协议 v2 Wheel 帧 (0x11)。"""
    v_lim = int(round(abs(max_wheel_mps) * 1000.0))
    vl_mmps = _clamp_i16(command.v_left * 1000.0, v_lim)
    vr_mmps = _clamp_i16(command.v_right * 1000.0, v_lim)
    prefix = struct.pack(
        "<BBBBHhh",
        V2_HEAD0,
        V2_HEAD1,
        V2_TYPE_CMD_WHEEL,
        V2_CMD_PAYLOAD_LEN,
        seq & 0xFFFF,
        vl_mmps,
        vr_mmps,
    )
    return prefix + struct.pack("<H", crc16_modbus(prefix))


def decode_feedback_frame(frame: bytes) -> RawFeedback:
    """校验并解包 54 字节协议 v2 遥测帧。"""
    if len(frame) != FEEDBACK_FRAME_SIZE:
        raise ProtocolError(f"Expected {FEEDBACK_FRAME_SIZE}B, got {len(frame)}B")
    if frame[0] != V2_HEAD0 or frame[1] != V2_HEAD1:
        raise ProtocolError("Invalid v2 frame header")
    if frame[2] != V2_TYPE_TELEMETRY or frame[3] != V2_TELEMETRY_PAYLOAD_LEN:
        raise ProtocolError(f"Unexpected type/len: {frame[2]:#x}/{frame[3]}")

    expected_crc = crc16_modbus(frame[:52])
    received_crc = struct.unpack_from("<H", frame, 52)[0]
    if expected_crc != received_crc:
        raise ProtocolError(
            f"CRC16 mismatch: expected {expected_crc:#06x}, got {received_crc:#06x}"
        )

    u = _TELEMETRY_STRUCT.unpack(frame)
    return RawFeedback(
        seq=u[4],
        stm32_time_ms=u[5],
        encoder_cum=(u[6], u[7], u[8], u[9]),
        target_c5ms_x100=(u[10], u[11], u[12], u[13]),
        acceleration_raw=(u[14], u[15], u[16]),
        gyroscope_raw=(u[17], u[18], u[19]),
        yaw=math.radians(u[20] / 100.0),
        battery_v=u[21] / 1000.0,
        status_flags=u[22],
    )


class FeedbackStreamParser:
    """带自动帧同步、CRC16 检错与丢帧计数统计的流式解析器。"""

    def __init__(self, max_buffer_size: int = 4096) -> None:
        self._buffer = bytearray()
        self.max_buffer_size = max_buffer_size
        self.dropped_bytes = 0
        self.invalid_frames = 0
        self.seq_gaps = 0
        self._last_seq: Optional[int] = None

    def reset(self) -> None:
        self._buffer.clear()
        self._last_seq = None

    def feed(self, chunk: bytes) -> List[RawFeedback]:
        if not chunk:
            return []
        self._buffer.extend(chunk)

        if len(self._buffer) > self.max_buffer_size:
            trim = len(self._buffer) - self.max_buffer_size
            del self._buffer[:trim]
            self.dropped_bytes += trim

        frames: List[RawFeedback] = []
        while len(self._buffer) >= FEEDBACK_FRAME_SIZE:
            idx = self._buffer.find(V2_HEADER_BYTES)
            if idx < 0:
                if self._buffer[-1] == V2_HEAD0:
                    self.dropped_bytes += len(self._buffer) - 1
                    del self._buffer[:-1]
                else:
                    self.dropped_bytes += len(self._buffer)
                    self._buffer.clear()
                break

            if idx > 0:
                self.dropped_bytes += idx
                del self._buffer[:idx]
                if len(self._buffer) < FEEDBACK_FRAME_SIZE:
                    break

            if (
                self._buffer[2] != V2_TYPE_TELEMETRY
                or self._buffer[3] != V2_TELEMETRY_PAYLOAD_LEN
            ):
                del self._buffer[:2]
                self.dropped_bytes += 2
                continue

            candidate = bytes(self._buffer[:FEEDBACK_FRAME_SIZE])
            try:
                frame = decode_feedback_frame(candidate)
            except ProtocolError:
                self.invalid_frames += 1
                del self._buffer[:2]
                continue

            del self._buffer[:FEEDBACK_FRAME_SIZE]

            if self._last_seq is not None:
                expected = (self._last_seq + 1) & 0xFFFF
                if frame.seq != expected:
                    gap = (frame.seq - expected) & 0xFFFF
                    if gap < 32768:
                        self.seq_gaps += gap
            self._last_seq = frame.seq
            frames.append(frame)

        return frames
