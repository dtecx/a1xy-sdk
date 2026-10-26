"""Transport-neutral A1XY commands. Seven joints: six arm axes, then gripper."""
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Command:
    """Vendor position, velocity, gains and effort fields in native joint units.

    Firmware determines their control semantics; gains are not a torque safety limit.
    """
    q: np.ndarray
    dq: np.ndarray = field(default_factory=lambda: np.zeros(7))
    kp: np.ndarray = field(default_factory=lambda: np.zeros(7))
    kd: np.ndarray = field(default_factory=lambda: np.zeros(7))
    tau_ff: np.ndarray = field(default_factory=lambda: np.zeros(7))


@dataclass
class State:
    """Measured native joint state; stamp uses time.perf_counter() seconds.

    Effort fields retain protocol-native scaling; physical gripper force is unknown.
    Arrays and health dictionaries returned by Arm are independent snapshots.
    """
    q: np.ndarray
    dq: np.ndarray
    tau: np.ndarray
    stamp: float
    issues: dict[str, str] = field(default_factory=dict)
    warnings: dict[str, str] = field(default_factory=dict)

    def has(self, kinds: tuple[str, ...]) -> bool:
        return any(v in kinds for v in self.issues.values())
