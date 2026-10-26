"""Validate supplied calibration and command, then print wire bytes without USB access."""
import argparse
import json
from pathlib import Path

from a1xy_sdk import Arm, Command


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration', required=True, type=Path,
                        help='JSON with channel, park[7], joint_lower[6], joint_upper[6] in native radians')
    parser.add_argument('--command', required=True, type=Path, help='JSON with q[7] and optional dq/kp/kd/tau_ff[7]')
    args = parser.parse_args(argv)
    calibration = json.loads(args.calibration.read_text())
    if not all(key in calibration and calibration[key] is not None for key in ('channel', 'park', 'joint_lower', 'joint_upper')):
        parser.error('explicit channel, park and both joint limits are required')
    arm = Arm(**calibration)
    command = Command(**json.loads(args.command.read_text()))
    arm_payload, gripper_payload = arm.validate_command(command)
    print(json.dumps(dict(arm=arm_payload.hex(), gripper=gripper_payload.hex(),
                          note='Offline encoding only; trajectory, gain, mode and force safety are not validated.')))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
