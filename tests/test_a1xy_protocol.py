"""Wire-format checks against Galaxea's ATC V2.0.4 header definitions."""

import importlib
import struct

import numpy as np
import pytest

from a1xy_sdk import Command as MitCommand


def protocol():
    return importlib.import_module("a1xy_sdk.protocol")


def test_command_fields_are_big_endian_and_fd_padding_is_zero():
    cmd = MitCommand(q=np.ones(7), dq=np.full(7, -2.0), kp=np.full(7, 3.0),
                     kd=np.full(7, 4.0), tau_ff=np.full(7, -5.0))
    arm, gripper = protocol().encode_command(cmd)
    group = bytes.fromhex("125c fa24 00b4 0258 f448")
    assert arm == group * 6 + bytes(4)
    assert gripper == group + bytes(2)
    assert len(arm) == 64 and len(gripper) == 12


@pytest.mark.parametrize(("sign", "group"), [
    (1.0, "7756 7530 7530 7530 7530"),
    (-1.0, "88aa 8ad0 0000 0000 8ad0"),
])
def test_command_clamps_each_field_before_scaling(sign, group):
    vector = np.full(7, sign * 1000.0)
    arm, gripper = protocol().encode_command(MitCommand(vector, vector, vector, vector, vector))
    assert arm == bytes.fromhex(group) * 6 + bytes(4)
    assert gripper == bytes.fromhex(group) + bytes(2)


def test_command_multiplies_in_binary32_before_truncating():
    # These decimal inputs multiply to less than one in binary64, but one in binary32.
    cmd = MitCommand(q=np.array([0.00021276595, -0.00021276595, 0, 0, 0, 0, 0]))
    arm, _ = protocol().encode_command(cmd)
    assert arm[:2] == bytes.fromhex("0001")
    assert arm[10:12] == bytes.fromhex("ffff")


@pytest.mark.parametrize("field", ["q", "dq", "kp", "kd", "tau_ff"])
@pytest.mark.parametrize("value", [np.nan, np.inf, -np.inf])
def test_command_rejects_nonfinite_values_in_every_vector(field, value):
    cmd = MitCommand(q=np.zeros(7))
    getattr(cmd, field)[6] = value
    with pytest.raises(ValueError, match=field):
        protocol().encode_command(cmd)


@pytest.mark.parametrize("field", ["q", "dq", "kp", "kd", "tau_ff"])
@pytest.mark.parametrize("shape", [(6,), (8,), (1, 7)])
def test_command_rejects_wrong_vector_shapes(field, shape):
    cmd = MitCommand(q=np.zeros(7))
    setattr(cmd, field, np.zeros(shape))
    with pytest.raises(ValueError, match=field):
        protocol().encode_command(cmd)


def test_feedback_decodes_seven_groups_and_ignores_unknown_footer():
    raw = struct.pack(">21h", 4700, -1500, 1800, -9400, 2250, -2400,
                      *([0] * 12), 2350, -375, 300)
    for footer in (bytes(6), bytes.fromhex("ffffffffffff")):
        q, dq, tau = protocol().decode_feedback(raw + footer)
        np.testing.assert_allclose(q, [1, -2, 0, 0, 0, 0, 0.5])
        np.testing.assert_allclose(dq, [-2, 3, 0, 0, 0, 0, -0.5])
        np.testing.assert_allclose(tau, [3, -4, 0, 0, 0, 0, 0.4])


def test_feedback_keeps_vendor_gripper_effort_scale():
    raw = struct.pack(">21h", *([0, 0, 750] * 7)) + bytes(6)
    _, _, tau = protocol().decode_feedback(raw)
    np.testing.assert_allclose(tau, [1.25] * 6 + [1.0])


@pytest.mark.parametrize("length", [0, 42, 47, 49, 64])
def test_feedback_requires_exact_frame_length(length):
    with pytest.raises(ValueError, match="48"):
        protocol().decode_feedback(bytes(length))


def test_status_decodes_seven_unsigned_words_and_ignores_eighth():
    status = protocol().decode_status(bytes.fromhex("1000 8000 ffff 0000 0001 0002 0004 1234"))
    assert status == (4096, 32768, 65535, 0, 1, 2, 4)
    assert protocol().STATUS_BITS[12] == "MOTOR_OVER_TEMP"
    assert protocol().STATUS_BITS == (
        "MOTOR_DISABLE", "DISCONNECT", "POS_JUMP", "TOR_JUMP", "RECEIVE_TIMEOUT",
        "POS_EXCEED", "VEL_EXCEED", "TOR_EXCEED", "OVER_VOLTAGE", "UNDER_VOLTAGE",
        "OVER_CURRENT", "MOS_OVER_TEMP", "MOTOR_OVER_TEMP", "COMMUNICATION_LOSS", "OVERLOAD",
    )


@pytest.mark.parametrize("length", [0, 14, 15, 17, 48])
def test_status_requires_exact_frame_length(length):
    with pytest.raises(ValueError, match="16"):
        protocol().decode_status(bytes(length))
