"""Measured A1XY state and guarded hardware lifecycle, independent of teleop.

Connect is receive-only (CAN ACKs). Enabling holds a calibrated folded pose;
no method selects a motor mode, zeroes encoders or recovers a fault.
"""
from __future__ import annotations

from collections import deque
import math
import threading
import time

import numpy as np

from . import protocol
from .transport import Frame, XcanTransport
from .types import Command, State

JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper")
STALE, MISSING, DISABLED, COMM_LOSS, FAULT = "stale", "missing", "disabled", "comm_loss", "fault"


class ArmError(RuntimeError):
    """Configuration or arm health prevents the requested operation."""


class Arm:
    """One arm on an exclusive adapter. All angles are native motor radians.

    No USB access occurs until connect(). Motion needs explicit measured park,
    six-axis limits, gains and confirmation. The standalone API keeps jaws passive.
    Trajectory, collision and E-stop supervision remain the caller's responsibility.
    """

    def __init__(self, channel: str, *, can_base_id: int = 0x50, stale_after_ms: float = 100.,
                 park: np.ndarray | None = None, joint_lower: np.ndarray | None = None,
                 joint_upper: np.ndarray | None = None):
        if not isinstance(can_base_id, (int, np.integer)) or can_base_id not in (0x50, 0x60):
            raise ArmError("can_base_id must be integer 0x50 or 0x60")
        if not math.isfinite(stale_after_ms) or stale_after_ms <= 0:
            raise ArmError("stale_after_ms must be finite and positive")
        self.channel, self._base, self.stale_after_ms = channel, can_base_id, stale_after_ms
        self.park = self._vector(park, 7, "park")
        self.joint_lower = self._vector(joint_lower, 6, "joint_lower")
        self.joint_upper = self._vector(joint_upper, 6, "joint_upper")
        if (self.joint_lower is None) != (self.joint_upper is None):
            raise ArmError("both joint limits are required together")
        if self.joint_lower is not None and (self.joint_lower >= self.joint_upper).any():
            raise ArmError("joint_lower must be below joint_upper")
        self._bus = None
        self._enabled = False
        self._released_at = math.inf
        self._stream_started_at = -math.inf
        self._lock = threading.RLock()
        self._state = self._status = None
        self._pose_history = deque(maxlen=256)
        self._feedback_at = self._status_at = -math.inf
        self._passive_gripper_q = None
        self._feedback_count = self._status_count = self._feedback_gaps = 0
        self._max_feedback_gap = 0.0

    @staticmethod
    def _vector(value, size, name):
        if value is None:
            return None
        vector = np.array(value, dtype=float, copy=True)
        if vector.shape != (size,) or not np.isfinite(vector).all():
            raise ArmError(f"{name} must contain {size} finite values")
        return vector

    @property
    def connected(self) -> bool:
        return self._bus is not None

    @property
    def enabled(self) -> bool:
        # True also after a partial first write: the arm may already be holding.
        return self._enabled

    def connect(self) -> None:
        if self._bus is not None:
            return
        self._state = self._status = None
        self._released_at = math.inf
        self._pose_history.clear()
        self._feedback_at = self._status_at = -math.inf
        self._feedback_count = self._status_count = self._feedback_gaps = 0
        self._max_feedback_gap = 0.0
        self._bus = XcanTransport(self.channel)
        try:
            deadline = time.perf_counter() + 1.0
            while (self._state is None or not self._fresh(self._feedback_at)) and time.perf_counter() < deadline:
                self._drain(min(0.05, max(0.0, deadline - time.perf_counter())))
            if self._state is None or not self._fresh(self._feedback_at):
                raise ArmError(f"{self.channel}: no fresh A1XY feedback within 1 s; "
                               "check power, adapter, CAN FD timing and can_base_id")
            self._check_limits(self._state.q)
        except Exception:
            try:
                self._bus.shutdown()
            finally:
                if self._bus.closed:
                    self._bus = None
            raise

    def _drain(self, timeout: float = 0.0) -> None:
        with self._lock:
            for i in range(128):
                msg = self._bus.recv(timeout if i == 0 else 0.0)
                if msg is None:
                    break
                if (not msg.is_fd or msg.is_extended_id or msg.is_remote_frame or msg.is_error_frame):
                    continue
                stamp = msg.received_at
                if not math.isfinite(stamp) or stamp > time.perf_counter():
                    continue
                if (msg.arbitration_id == self._base + 2 and len(msg.data) == 48
                        and stamp > self._feedback_at):
                    q, dq, tau = protocol.decode_feedback(msg.data)
                    if math.isfinite(self._feedback_at):
                        gap = stamp - self._feedback_at
                        self._max_feedback_gap = max(self._max_feedback_gap, gap)
                        self._feedback_gaps += gap > self.stale_after_ms / 1000
                    self._feedback_count += 1
                    self._feedback_at = stamp
                    self._state = State(q, dq, tau, self._feedback_at)
                    self._pose_history.append((stamp, q[:6].copy()))
                elif (msg.arbitration_id == self._base + 4 and len(msg.data) == 16
                      and stamp > self._status_at):
                    self._status = protocol.decode_status(msg.data)
                    self._status_at = stamp
                    self._status_count += 1

    def _fresh(self, stamp: float) -> bool:
        return 0.0 <= time.perf_counter() - stamp <= self.stale_after_ms / 1000

    def _status_fresh(self) -> bool:
        # Firmware publishes status at about 1 Hz; feedback has its own shorter deadline.
        return 0.0 <= time.perf_counter() - self._status_at <= 2.0

    def read_state(self, timeout: float = 0.0) -> State:
        if self._bus is None:
            raise ArmError("A1XY backend is not connected")
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError("timeout must be finite and non-negative")
        self._drain(timeout)
        with self._lock:
            s = self._state
            if s is None:
                return State(np.zeros(7), np.zeros(7), np.zeros(7), time.perf_counter(),
                                  {n: MISSING for n in JOINT_NAMES})
            issues, warnings = {}, {}
            for i, name in enumerate(JOINT_NAMES):
                if not self._fresh(self._feedback_at) or not self._status_fresh():
                    issues[name] = STALE if self._status is not None else MISSING
                    continue
                bits = self._status[i]
                # This firmware reports 0x12 and freezes encoders after our Park release.
                # Only that exact, fresh, locally requested response is expected.
                if not self._enabled and self._status_at > self._released_at and bits == 0x12:
                    continue
                labels = [label for bit, label in enumerate(protocol.STATUS_BITS) if bits & (1 << bit)]
                if labels:
                    warnings[name] = ", ".join(labels)
                if bits & ~((1 << 0) | (1 << 4) | (1 << 13)):
                    issues[name] = FAULT
                elif bits & (1 << 13) or (self._enabled and bits & (1 << 4)
                                             and self._status_at > self._stream_started_at):
                    issues[name] = COMM_LOSS
                elif self._enabled and bits & 1:
                    issues[name] = DISABLED
            return State(s.q.copy(), s.dq.copy(), s.tau.copy(), s.stamp, issues, warnings)

    def diagnostics(self) -> dict:
        """Snapshot of received data; call read_state() first to consume queued frames.

        Rate uses up to 256 accepted feedback samples within the last two seconds.
        Gaps count observed intervals exceeding stale_after_ms, not lost packets.
        Ages include ongoing silence; maximum gap covers completed intervals only.
        """
        with self._lock:
            now = time.perf_counter()
            times = [t for t, _ in self._pose_history if 0 <= now - t <= 2.0]
            hz = (len(times) - 1) / (times[-1] - times[0]) if len(times) >= 2 else None
            feedback_fresh, status_fresh = self._fresh(self._feedback_at), self._status_fresh()
            hints = []
            if not feedback_fresh:
                hints.append("No fresh position feedback; check arm power, CAN wiring, CAN FD timing and can_base_id.")
            if not status_fresh:
                hints.append("Status missing or stale; allow for 1 Hz status and check the CAN connection.")
            if self._status is not None and any(x == 0x12 for x in self._status):
                hints.append("Status 0x12 is not a recovery signal; inspect hardware before another hold. Automatic recovery is unsupported.")
            return dict(channel=self.channel, can_base_id=self._base, connected=self.connected,
                        enabled=self.enabled, feedback_frames=self._feedback_count,
                        status_frames=self._status_count, feedback_hz=hz,
                        feedback_age_ms=(now - self._feedback_at) * 1000 if math.isfinite(self._feedback_at) else None,
                        status_age_ms=(now - self._status_at) * 1000 if math.isfinite(self._status_at) else None,
                        feedback_fresh=feedback_fresh, status_fresh=status_fresh,
                        feedback_gaps=self._feedback_gaps, max_feedback_gap_ms=self._max_feedback_gap * 1000,
                        status=list(self._status) if self._status is not None else None, hints=hints)

    def _check_limits(self, q: np.ndarray) -> None:
        if not np.isfinite(q).all():
            raise ArmError("A1XY joint position must be finite")
        if self.joint_lower is not None and self.joint_upper is not None:
            # The supported rest settled 18 encoder counts below URDF zero after Park.
            tolerance = 8 / 4700.0
            if self.park is not None and np.max(np.abs(q[:6] - self.park[:6])) <= .06:
                tolerance = 20 / 4700.0
            if ((q[:6] < self.joint_lower - tolerance) | (q[:6] > self.joint_upper + tolerance)).any():
                raise ArmError("A1XY joint position is outside the URDF limits")

    def _folded(self, state: State) -> bool:
        if (self.park is None or self.park.shape != (7,) or not np.isfinite(self.park).all()
                or np.max(np.abs(state.q[:6] - self.park[:6])) > .06):
            return False
        speed = np.max(np.abs(state.dq[:6]))
        if speed <= .05:
            return True
        if speed > math.radians(20):
            return False
        # This firmware's velocity field is noisy at rest; require regular position
        # samples over >=100 ms instead of relaxing the stationary check globally.
        window = [(t, q) for t, q in self._pose_history if 0 <= state.stamp - t <= .2]
        if len(window) < 4 or window[-1][0] - window[0][0] < .1:
            return False
        times = np.array([t for t, _ in window])
        positions = np.array([q for _, q in window])
        intervals = np.diff(times)
        span = np.ptp(positions, axis=0)
        # Check every terminal step too: earlier still samples must not dilute
        # newly started motion. Two counts cover observed encoder quantization.
        step_ok = np.all(np.abs(np.diff(positions, axis=0))
                         <= 2 / 4700.0 + math.radians(1) * intervals[:, None])
        return bool(np.max(intervals) <= .04 and step_ok
                    and np.max(span) / (times[-1] - times[0]) <= math.radians(1))

    def _prepare_hold(self) -> State:
        if self._bus is None:
            raise ArmError("A1XY arm is not connected")
        # Position arrives at ~200 Hz, status only at ~1 Hz. Wait without
        # sending anything, then validate the latest measured pose together.
        deadline = time.perf_counter() + 1.1
        while (not self._status_fresh() or self._state is None or not self._folded(self._state)) and time.perf_counter() < deadline:
            self._drain(min(.05, max(0.0, deadline - time.perf_counter())))
        state = self.read_state()
        if (not self._fresh(self._feedback_at) or not self._status_fresh()
                or not self._folded(state) or self._status is None):
            raise ArmError("A1XY hold needs fresh feedback/status at the calibrated folded pose")
        # Idle TIMEOUT is expected before commands start. Disabled/disconnected
        # motors require explicit commissioning; never select or recover a mode.
        if any(x & ~(1 << 4) for x in self._status):
            raise ArmError("A1XY disabled, disconnected or fault status must be resolved before holding")
        self._check_limits(state.q)
        return state

    def _start_hold(self, hold: Command) -> None:
        payloads = self.validate_command(hold)
        with self._lock:
            # A partial write may already start holding even if USB reports an
            # error. Preserve the transport and let the control loop keep holding.
            self._stream_started_at = time.perf_counter()
            self._released_at = math.inf
            self._enabled = True
            self._write(*payloads)

    def enable(self, *, kp: np.ndarray, kd: np.ndarray, motion_confirmed: bool = False) -> None:
        """Start holding the fresh measured folded pose, with passive jaws.

        This does not select MIT/PID mode. The caller must commission the arm and
        supervise the command stream continuously, including exceptions and E-stop.
        """
        if self._enabled:
            return
        if (not motion_confirmed or self.park is None or self.joint_lower is None
                or np.max(np.abs(self.park)) > 6.5):
            raise ArmError("enable requires motion_confirmed, measured park and explicit joint limits")
        # Validate all seven gains before making the gripper passive.
        protocol.encode_command(Command(self.park, kp=kp, kd=kd))
        state = self._prepare_hold()
        self._passive_gripper_q = float(state.q[6])
        hold = Command(state.q.copy(), kp=np.array(kp, dtype=float), kd=np.array(kd, dtype=float))
        hold.kp[6] = hold.kd[6] = 0.0
        self._start_hold(hold)

    def validate_command(self, cmd: Command) -> tuple[bytes, bytes]:
        """Validate finite seven-value fields and configured joint limits, offline.

        Return arm/gripper payloads using the unchanged wire encoder (including
        its clipping). This does not validate trajectories, gains or force safety.
        """
        payloads = protocol.encode_command(cmd)
        self._check_limits(np.asarray(cmd.q, dtype=float))
        return payloads

    def send(self, cmd: Command) -> None:
        """Send a validated native command while enabled; keep the jaws passive.

        A stale/fault status is reported by read_state(). It does not silently
        stop holding or close USB; the supervising caller must handle that state.
        """
        if not self._enabled:
            return
        with self._lock:
            self.validate_command(cmd)
            q = np.array(cmd.q, dtype=float, copy=True)
            q[6] = self._passive_gripper_q
            actual = Command(q, *(np.array(v, dtype=float, copy=True)
                                  for v in (cmd.dq, cmd.kp, cmd.kd, cmd.tau_ff)))
            actual.dq[6] = actual.kp[6] = actual.kd[6] = actual.tau_ff[6] = 0.0
            self._write(*protocol.encode_command(actual))

    def _function(self, code: int) -> None:
        self._bus.send(Frame(arbitration_id=self._base + 3, data=bytes([code]),
                             is_fd=False, bitrate_switch=False))

    def _write(self, arm: bytes, gripper: bytes) -> None:
        for can_id, data in ((self._base, arm), (self._base + 1, gripper)):
            self._bus.send(Frame(arbitration_id=can_id, data=data))

    def check_disable(self) -> None:
        if not self._enabled:
            return
        state = self.read_state()
        if not self._fresh(self._feedback_at) or not self._folded(state):
            raise ArmError("A1XY motors can switch off only at the measured folded park pose with fresh feedback")

    def check_shutdown(self) -> None:
        if self._enabled:
            raise ArmError("Park the A1XY arm before exit; its motors must already be disabled")

    def disable(self) -> None:
        self.check_disable()
        if not self._enabled:
            return
        with self._lock:
            self._function(2)
            self._released_at = time.perf_counter()
            self._enabled = False

    def clear_faults(self) -> None:
        state = self.read_state()
        if state.issues:
            raise ArmError("A1XY hardware status must be resolved before reset; automatic fault clear is unsupported")

    def recover(self, motors: list[str]) -> None:
        if motors:
            raise ArmError("A1XY automatic motor recovery is unsupported; inspect hardware status")

    def close(self) -> None:
        self.check_disable()
        self.disable()
        if self._bus is not None:
            try:
                self._bus.shutdown()
            finally:
                if self._bus.closed:
                    self._bus = None
