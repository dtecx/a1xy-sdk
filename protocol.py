"""A1XY CAN FD payloads from Galaxea's ATC V2.0.4 analysis headers.

Arm joints and the gripper use the same five signed 16-bit command fields.
Transport setup and motor state transitions belong to the backend.
"""

import struct

import numpy as np

from .types import Command

ARM_ID = 0x50
GRIPPER_ID = 0x51
FEEDBACK_ID = 0x52
FUNCTION_ID = 0x53
STATUS_ID = 0x54
VERSION_ID = 0x55

STATUS_BITS = (
    "MOTOR_DISABLE", "DISCONNECT", "POS_JUMP", "TOR_JUMP", "RECEIVE_TIMEOUT",
    "POS_EXCEED", "VEL_EXCEED", "TOR_EXCEED", "OVER_VOLTAGE", "UNDER_VOLTAGE",
    "OVER_CURRENT", "MOS_OVER_TEMP", "MOTOR_OVER_TEMP", "COMMUNICATION_LOSS", "OVERLOAD",
)

_FIELDS = (
    ("q", -6.5, 6.5, 4700.0),
    ("dq", -40.0, 40.0, 750.0),
    ("kp", 0.0, 500.0, 60.0),
    ("kd", 0.0, 200.0, 150.0),
    ("tau_ff", -50.0, 50.0, 600.0),
)


def encode_command(cmd: Command) -> tuple[bytes, bytes]:
    """Encode seven joints, padding the arm and gripper to CAN FD lengths 64 and 12."""
    columns = []
    for name, lower, upper, scale in _FIELDS:
        values = np.asarray(getattr(cmd, name), dtype=float)
        if values.shape != (7,) or not np.isfinite(values).all():
            raise ValueError(f"{name} must contain 7 finite values")
        # The SDK multiplies float operands before its truncating int16 conversion.
        values = np.clip(values, lower, upper).astype(np.float32)
        columns.append(np.trunc(values * np.float32(scale)))
    payload = np.column_stack(columns).astype(">i2").tobytes()
    return payload[:60] + bytes(4), payload[60:] + bytes(2)


def decode_feedback(data: bytes) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Decode seven position/velocity/effort groups; leave the unknown footer uninterpreted."""
    if len(data) != 48:
        raise ValueError("feedback payload must contain exactly 48 bytes")
    groups = np.array(struct.unpack_from(">21h", data), dtype=float).reshape(7, 3)
    effort_scale = np.array([600.0] * 6 + [750.0])  # Vendor gripper feedback differs; physical units unverified.
    return groups[:, 0] / 4700.0, groups[:, 1] / 750.0, groups[:, 2] / effort_scale


def decode_status(data: bytes) -> tuple[int, ...]:
    """Decode seven unsigned error words; the eighth word is not a joint status."""
    if len(data) != 16:
        raise ValueError("status payload must contain exactly 16 bytes")
    return struct.unpack_from(">7H", data)
