"""Receive-only A1XY diagnostics. Opening the adapter sends CAN ACKs, no motor commands."""
import argparse
import json
import time

import numpy as np

from a1xy_sdk import Arm, ArmError
from a1xy_sdk.transport import TransportError, list_adapters


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--channel', help='USB topology from --list; no installation default')
    parser.add_argument('--can-base-id', type=lambda value: int(value, 0), choices=(0x50, 0x60), default=0x50)
    parser.add_argument('--list', action='store_true')
    parser.add_argument('--seconds', type=float, default=5)
    args = parser.parse_args(argv)
    if not args.list and (not args.channel or not 0 < args.seconds <= 60):
        parser.error('--channel and --seconds in (0, 60] are required')
    try:
        if args.list:
            print(json.dumps(list_adapters(), indent=2))
            return 0
        arm = Arm(args.channel, can_base_id=args.can_base_id)
        try:
            arm.connect()
            deadline, last_print = time.perf_counter() + args.seconds, -float('inf')
            while True:
                state = arm.read_state(timeout=min(.05, max(0., deadline - time.perf_counter())))
                now = time.perf_counter()
                if now >= deadline or now - last_print >= .5:
                    print(json.dumps(dict(**arm.diagnostics(), degrees=np.degrees(state.q).round(3).tolist(),
                                          issues=state.issues, warnings=state.warnings), allow_nan=False))
                    last_print = now
                if now >= deadline:
                    return 1 if state.issues else 0
        finally:
            arm.close()
    except (ArmError, TransportError, OSError, ValueError) as exc:
        print(json.dumps(dict(channel=args.channel, error=str(exc),
                              hint='No motor commands were sent. Check adapter ownership, USB access, arm power, CAN wiring and base ID.')))
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
