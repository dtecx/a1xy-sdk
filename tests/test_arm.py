"""Hardware lifecycle regressions reused from teleop, with an in-memory CAN bus."""
import importlib
import math
import struct
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest
from a1xy_sdk import Arm, ArmError, Command
from a1xy_sdk.arm import COMM_LOSS, FAULT, STALE
from a1xy_sdk.transport import Frame

class Clock:
    def __init__(self):
        self.now = 0.0

    def perf_counter(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class Bus:
    def __init__(self, clock):
        self.clock = clock
        self.frames = []
        self.sent = []
        self.closed = False
        self.fail_send = False

    def recv(self, timeout=0):
        if self.frames:
            return self.frames.pop(0)
        self.clock.sleep(timeout)
        return None

    def send(self, message):
        if self.fail_send:
            raise OSError("adapter disconnected")
        self.sent.append(message)

    def shutdown(self):
        self.closed = True

    def feedback(self, q=None, status=0, base=0x50, received_at=None):
        q = [0.1, 0.2, -0.3, 0, 0, 0, 0.1] if q is None else q
        self.clock.sleep(0.000001)
        stamp = self.clock.now if received_at is None else received_at
        raw = [x for p in q for x in (round(p * 4700), 0, 0)]
        self.frames.extend([
            frame(base + 2, struct.pack(">21h", *raw) + bytes(6), received_at=stamp),
            frame(base + 4, struct.pack(">8H", *([status] * 7), 0), received_at=stamp),
        ])


def frame(can_id, data, **kw):
    return Frame(arbitration_id=can_id, data=data, **kw)


@pytest.fixture
def rig(monkeypatch):
    module = importlib.import_module("a1xy_sdk.arm")
    clock = Clock()
    bus = Bus(clock)
    monkeypatch.setattr(module, "time", clock)
    monkeypatch.setattr(module, "XcanTransport", lambda channel: bus)
    spec = SimpleNamespace(park_deg=np.degrees([.1,.2,-.3,0,0,0,.1]).tolist())
    def backend(**kw):
        return Arm("usb:1.2", park=np.radians(spec.park_deg),
                   joint_lower=kw.pop("joint_lower", np.full(6, -3.)),
                   joint_upper=kw.pop("joint_upper", np.full(6, 3.)), **kw)
    return SimpleNamespace(module=module, clock=clock, bus=bus, spec=spec, backend=backend)


@pytest.mark.parametrize("bits,expected", [(0x12, None), (0x12 | (1 << 12), FAULT),
                                          (1 << 13, COMM_LOSS)])
def test_local_park_release_does_not_hide_unexpected_faults(rig, bits, expected):
    rig.bus.feedback()
    b = rig.backend()
    b.connect()
    b.enable(kp=np.ones(7), kd=np.ones(7), motion_confirmed=True)
    b.disable()
    rig.bus.feedback(status=bits)
    state = b.read_state()
    if expected is None:
        assert not state.issues and not state.warnings
    else:
        assert set(state.issues.values()) == {expected}
        assert state.warnings
    rig.clock.sleep(2.1)
    assert set(b.read_state().issues.values()) == {STALE}
    with pytest.raises(ArmError):
        b.enable(kp=np.ones(7), kd=np.ones(7), motion_confirmed=True)



def test_released_status_on_initial_connection_remains_a_fault(rig):
    rig.bus.feedback(status=0x12)
    b = rig.backend()
    b.connect()
    assert set(b.read_state().issues.values()) == {FAULT}
    assert b.read_state().warnings



def test_connect_acknowledges_without_application_commands_and_close_never_transmits(rig):
    rig.bus.feedback()
    b = rig.backend()
    b.connect()
    assert not rig.bus.sent
    np.testing.assert_allclose(b.read_state().q[:3], [0.1, 0.2, -0.3], atol=1 / 4700)
    b.close()
    assert rig.bus.closed and not rig.bus.sent



def test_connect_no_feedback_times_out_and_shuts_down(rig):
    with pytest.raises(ArmError, match="feedback"):
        rig.backend().connect()
    assert rig.clock.now <= 1.001 and rig.bus.closed and not rig.bus.sent



def test_connect_rejects_joint_limits_without_transmitting(rig):
    rig.bus.feedback()
    with pytest.raises(ArmError, match="limits"):
        rig.backend(joint_lower=np.full(6, -0.05), joint_upper=np.full(6, 0.05)).connect()
    assert rig.bus.closed and not rig.bus.sent



@pytest.mark.parametrize("status", [0, 0x10])
def test_enable_sends_only_measured_hold_without_mode_commands(rig, status):
    rig.bus.feedback(status=status)
    b = rig.backend()
    b.connect()
    b.enable(kp=np.ones(7), kd=np.ones(7), motion_confirmed=True)
    assert [m.arbitration_id for m in rig.bus.sent] == [0x50, 0x51]
    arm, gripper = rig.bus.sent
    assert arm.data[:2] == bytes.fromhex("01d6")  # measured 0.1 rad, never zero
    assert gripper.data[:2] == bytes.fromhex("01d6")
    assert all(m.is_fd and m.bitrate_switch for m in rig.bus.sent)
    assert len(arm.data) == 64 and len(gripper.data) == 12
    assert rig.clock.now < 0.001 and b._enabled
    sent = len(rig.bus.sent)
    b.enable(kp=np.ones(7), kd=np.ones(7), motion_confirmed=True)
    assert len(rig.bus.sent) == sent



def test_enabled_close_rejects_stale_park_feedback(rig):
    rig.bus.feedback()
    b = rig.backend()
    b.connect()
    b._enabled = True
    rig.clock.sleep(0.11)
    with pytest.raises(ArmError, match="fresh"):
        b.close()
    assert not rig.bus.closed and not rig.bus.sent



def test_receive_adapter_errors_propagate_and_close_passive_bus(rig):
    def fail(timeout=0):
        raise OSError("adapter unplugged")

    rig.bus.recv = fail
    with pytest.raises(OSError, match="unplugged"):
        rig.backend().connect()
    assert rig.bus.closed and not rig.bus.sent



def test_one_hz_status_does_not_make_fast_feedback_stale(rig):
    rig.bus.feedback(status=0)
    b = rig.backend()
    b.connect()
    b._enabled = True
    for tick in range(1, 31):
        rig.clock.sleep(0.05)
        rig.bus.feedback(status=0)
        if tick % 20:
            rig.bus.frames.pop()
        assert not b.read_state().issues



def test_connect_rejects_buffered_stale_feedback_without_commands(rig):
    rig.clock.sleep(1.0)
    rig.bus.feedback(received_at=0.0)
    with pytest.raises(ArmError, match="fresh.*feedback"):
        rig.backend().connect()
    assert rig.bus.closed and not rig.bus.sent



@pytest.mark.parametrize("kind", ["feedback", "status"])
def test_buffered_stale_timestamps_do_not_refresh_state(rig, kind):
    rig.bus.feedback()
    b = rig.backend()
    b.connect()
    rig.clock.sleep(2.1)
    rig.bus.feedback()
    fresh_feedback, fresh_status = rig.bus.frames
    stale_feedback = replace(fresh_feedback, received_at=0.05)
    stale_status = replace(fresh_status, received_at=0.05)
    rig.bus.frames = ([stale_feedback, fresh_status] if kind == "feedback"
                      else [fresh_feedback, stale_status])
    state = b.read_state()
    assert set(state.issues.values()) == {STALE}
    with pytest.raises(ArmError):
        b.enable(kp=np.ones(7), kd=np.ones(7), motion_confirmed=True)
    assert not rig.bus.sent



@pytest.mark.parametrize("stamp", [-1.0, float("nan"), float("inf"), 100.0])
def test_out_of_order_or_invalid_timestamps_cannot_replace_fresh_state(rig, stamp):
    rig.bus.feedback()
    b = rig.backend()
    b.connect()
    old = b.read_state()
    rig.bus.feedback(q=[0.5] * 7, status=1 << 12, received_at=stamp)
    state = b.read_state()
    np.testing.assert_equal(state.q, old.q)
    assert not state.issues



def test_idle_timeout_is_warning_until_holding(rig):
    rig.bus.feedback(status=0x10)
    b = rig.backend()
    b.connect()
    assert not b.read_state().issues and b.read_state().warnings
    b.enable(kp=np.ones(7), kd=np.ones(7), motion_confirmed=True)
    assert not b.read_state().issues



def test_first_hold_send_failure_keeps_transport_enabled_for_retry(rig):
    rig.bus.feedback()
    b = rig.backend()
    b.connect()
    rig.bus.fail_send = True
    with pytest.raises(OSError, match="adapter"):
        b.enable(kp=np.ones(7), kd=np.ones(7), motion_confirmed=True)
    assert b._enabled and not rig.bus.closed and b._bus is rig.bus
    rig.bus.fail_send = False
    b.send(Command(q=b.read_state().q))
    assert [m.arbitration_id for m in rig.bus.sent] == [0x50, 0x51]



def test_pre_start_idle_status_does_not_fault_first_hold_tick(rig):
    rig.bus.feedback(status=0x10)
    b = rig.backend()
    b.connect()
    b.enable(kp=np.ones(7), kd=np.ones(7), motion_confirmed=True)
    assert not b.read_state().issues
    rig.clock.sleep(.01)
    rig.bus.feedback(status=0x10)
    assert set(b.read_state().issues.values()) == {COMM_LOSS}



def test_enable_waits_for_first_one_hz_status_without_motor_commands(rig):
    rig.bus.feedback()
    rig.bus.frames.pop()
    b = rig.backend()
    b.connect()
    receive = rig.bus.recv
    def delayed(timeout=0):
        if timeout > 0 and rig.clock.now >= .2 and not rig.bus.frames:
            assert not rig.bus.sent
            rig.bus.feedback(status=0x10)
        return receive(timeout)
    rig.bus.recv = delayed
    b.enable(kp=np.ones(7), kd=np.ones(7), motion_confirmed=True)
    assert b._enabled and rig.clock.now >= .2
    assert {f.arbitration_id for f in rig.bus.sent} == {0x50, 0x51}



def test_noisy_velocity_can_use_a_stationary_position_window(rig):
    rig.bus.feedback()
    b = rig.backend()
    b.connect()
    for _ in range(5):
        rig.clock.sleep(.025)
        rig.bus.feedback()
        b.read_state()
    b._state.dq[3] = math.radians(10)
    b.enable(kp=np.ones(7), kd=np.ones(7), motion_confirmed=True)
    assert b._enabled



def test_position_window_does_not_hide_actual_motion(rig):
    rig.bus.feedback()
    b = rig.backend()
    b.connect()
    for i in range(1, 6):
        rig.clock.sleep(.025)
        rig.bus.feedback(q=[.1,.2,-.3,.01*i,0,0,.1])
        b.read_state()
    b._state.dq[3] = math.radians(10)
    with pytest.raises(ArmError):
        b.enable(kp=np.ones(7), kd=np.ones(7), motion_confirmed=True)
    assert not rig.bus.sent



def test_stationary_history_cannot_hide_a_new_terminal_movement(rig):
    rig.bus.feedback()
    b = rig.backend()
    b.connect()
    for _ in range(39):
        rig.clock.sleep(.005)
        rig.bus.feedback()
        b.read_state()
    rig.clock.sleep(.005)
    rig.bus.feedback(q=[.1015,.2,-.3,0,0,0,.1])
    state = b.read_state()
    state.dq[0] = .3
    assert not b._folded(state)



def test_enable_requires_explicit_calibration_and_confirmation(rig):
    gains = dict(kp=np.ones(7), kd=np.ones(7))
    for options in ({}, {'park': np.zeros(7)},
                    {'joint_lower': np.full(6, -3.), 'joint_upper': np.full(6, 3.)}):
        arm = Arm('usb:1.2', **options)
        with pytest.raises(ArmError, match='motion_confirmed'):
            arm.enable(**gains, motion_confirmed=True)
    arm = rig.backend()
    with pytest.raises(ArmError, match='motion_confirmed'):
        arm.enable(**gains)
    assert not rig.bus.sent


@pytest.mark.parametrize('options', [
    {'park': [0.] * 6}, {'park': [float('nan')] * 7},
    {'joint_lower': [-3.] * 6}, {'joint_upper': [3.] * 6},
    {'joint_lower': [1.] * 6, 'joint_upper': [0.] * 6},
    {'joint_lower': [-3.] * 5, 'joint_upper': [3.] * 6},
    {'can_base_id': 0x10}, {'can_base_id': 80.0}, {'can_base_id': 96.0}, {'stale_after_ms': 0}, {'stale_after_ms': float('nan')},
])
def test_bad_calibration_is_rejected_before_usb(rig, options):
    with pytest.raises(ArmError):
        Arm('usb:1.2', **options)
    assert not rig.bus.sent


def test_standalone_commands_keep_gripper_passive_and_do_not_mutate_inputs(rig):
    rig.bus.feedback()
    arm = rig.backend()
    arm.connect()
    arm.enable(kp=np.ones(7), kd=np.ones(7), motion_confirmed=True)
    assert arm.connected and arm.enabled
    cmd = Command(np.array([.1, .2, -.3, 0, 0, 0, 2.]),
                  dq=np.ones(7), kp=np.ones(7), kd=np.ones(7), tau_ff=np.ones(7))
    arm.send(cmd)
    assert cmd.q[6] == 2. and cmd.kp[6] == 1.
    raw = struct.unpack_from('>5h', rig.bus.sent[-1].data)
    assert raw[0] / 4700 == pytest.approx(.1, abs=1/4700)
    assert raw[1:] == (0, 0, 0, 0)
    arm.close()
    assert not arm.connected and not arm.enabled
    assert rig.bus.sent[-1].data == b'\x02'


@pytest.mark.parametrize('field,value', [('q', [0.] * 6), ('dq', [float('nan')] * 7),
                                         ('kp', [float('inf')] * 7), ('tau_ff', [float('nan')] * 7)])
def test_commands_validate_all_fields_before_passive_gripper_override(rig, field, value):
    rig.bus.feedback()
    arm = rig.backend()
    arm.connect()
    arm.enable(kp=np.ones(7), kd=np.ones(7), motion_confirmed=True)
    sent = len(rig.bus.sent)
    cmd = Command(arm.read_state().q)
    setattr(cmd, field, value)
    with pytest.raises(ValueError):
        arm.send(cmd)
    assert len(rig.bus.sent) == sent


def test_state_snapshots_cannot_modify_cached_state(rig):
    rig.bus.feedback(status=0x10)
    arm = rig.backend()
    arm.connect()
    state = arm.read_state()
    state.q[:] = 3.
    state.dq[:] = 4.
    state.tau[:] = 5.
    state.warnings.clear()
    state.issues['joint1'] = 'fake'
    current = arm.read_state()
    assert current.q[0] == pytest.approx(.1)
    assert not current.dq.any() and not current.tau.any()
    assert not current.issues and current.warnings


def test_diagnostics_report_timestamp_rates_gaps_and_stale_status(rig):
    rig.bus.feedback()
    arm = rig.backend()
    arm.connect()
    for _ in range(4):
        rig.clock.sleep(.005)
        rig.bus.feedback()
        arm.read_state()
    report = arm.diagnostics()
    assert report['feedback_frames'] == 5 and report['status_frames'] == 5
    assert report['feedback_hz'] == pytest.approx(200., rel=.001)
    assert report['feedback_age_ms'] == 0. and report['status_age_ms'] == 0.
    assert report['feedback_gaps'] == 0
    report['status'][0] = 0xffff
    assert arm.diagnostics()['status'][0] == 0
    rig.clock.sleep(.15)
    rig.bus.feedback(status=0x12)
    arm.read_state()
    report = arm.diagnostics()
    assert report['feedback_gaps'] == 1
    assert report['max_feedback_gap_ms'] == pytest.approx(150., abs=.01)
    assert any('0x12' in hint for hint in report['hints'])
    rig.clock.sleep(2.1)
    report = arm.diagnostics()
    assert not report['feedback_fresh'] and not report['status_fresh']
    assert report['feedback_hz'] is None
    assert report['feedback_age_ms'] == pytest.approx(2100.)
    assert report['hints']


def test_diagnostics_mark_missing_data_and_reset_on_reconnect(rig):
    arm = rig.backend()
    empty = arm.diagnostics()
    assert empty['feedback_age_ms'] is None and empty['status_age_ms'] is None
    assert empty['status'] is None and empty['feedback_frames'] == 0
    rig.bus.feedback()
    arm.connect()
    assert arm.diagnostics()['feedback_frames'] == 1
    arm.close()
    rig.bus.closed = False
    rig.bus.feedback()
    arm.connect()
    assert arm.diagnostics()['feedback_frames'] == 1
    assert not arm.enabled and not rig.bus.sent


def test_connect_forwards_exact_channel(rig, monkeypatch):
    channels = []
    monkeypatch.setattr(rig.module, 'XcanTransport', lambda channel: channels.append(channel) or rig.bus)
    rig.bus.feedback()
    arm = Arm('usb:2.7')
    arm.connect()
    arm.close()
    assert channels == ['usb:2.7']


def test_validate_command_is_offline_and_checks_limits_before_codec_clipping(rig):
    arm = rig.backend()
    encoded = arm.validate_command(Command(np.zeros(7)))
    assert tuple(map(len, encoded)) == (64, 12)
    with pytest.raises(ArmError, match='limits'):
        arm.validate_command(Command(np.full(7, 9.)))
    assert not arm.connected and not rig.bus.sent


@pytest.mark.parametrize('operation', ['connect', 'close'])
def test_cleanup_error_after_transport_closed_allows_explicit_reconnect(rig, monkeypatch, operation):
    arm = rig.backend()
    if operation == 'close':
        rig.bus.feedback()
        arm.connect()
    shutdown = rig.bus.shutdown
    def fail_after_close():
        shutdown()
        raise OSError('USB cleanup error after close')
    monkeypatch.setattr(rig.bus, 'shutdown', fail_after_close)
    with pytest.raises(OSError, match='cleanup error'):
        getattr(arm, operation)()
    assert not arm.connected
    monkeypatch.setattr(rig.bus, 'shutdown', shutdown)
    rig.bus.closed = False
    rig.bus.feedback()
    arm.connect()
    assert arm.connected and not arm.enabled and not rig.bus.sent


def test_cleanup_error_before_transport_closed_retains_owner(rig, monkeypatch):
    rig.bus.feedback()
    arm = rig.backend()
    arm.connect()
    def stuck():
        raise OSError('worker did not stop')
    monkeypatch.setattr(rig.bus, 'shutdown', stuck)
    with pytest.raises(OSError, match='worker did not stop'):
        arm.close()
    assert arm.connected and not rig.bus.closed
