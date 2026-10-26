"""Read A1XY state using only the SDK; opening the channel sends CAN ACKs, no motor commands."""
import argparse
import json
import time

import numpy as np

from a1xy_sdk.protocol import FEEDBACK_ID, decode_feedback
from a1xy_sdk.transport import XcanTransport, list_adapters


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--channel', help='USB topology from --list, e.g. usb:1.2')
    parser.add_argument('--list', action='store_true')
    parser.add_argument('--seconds', type=float, default=5)
    args = parser.parse_args(argv)
    if args.list:
        print(json.dumps(list_adapters(), indent=2))
        return
    if not args.channel or not 0 < args.seconds <= 60:
        parser.error('--channel and --seconds in (0, 60] are required')
    bus = XcanTransport(args.channel)
    deadline, last_print = time.perf_counter() + args.seconds, -float('inf')
    received = 0
    try:
        while time.perf_counter() < deadline:
            frame = bus.recv(.05)
            if (frame is None or frame.arbitration_id != FEEDBACK_ID or not frame.is_fd
                    or frame.is_extended_id or frame.is_remote_frame or frame.is_error_frame):
                continue
            age = time.perf_counter() - frame.received_at
            if age > .1:
                continue
            q, _, _ = decode_feedback(frame.data)
            received += 1
            if time.perf_counter() - last_print >= .5:
                print(json.dumps(dict(channel=args.channel, age_ms=round(age*1000, 2),
                                      degrees=np.degrees(q).round(3).tolist())))
                last_print = time.perf_counter()
        if not received:
            raise RuntimeError('no fresh A1XY position frames; no motion was sent')
    finally:
        bus.shutdown()


if __name__ == '__main__':
    main()
