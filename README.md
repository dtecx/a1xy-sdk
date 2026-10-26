# A1XY SDK

Independent Python command codec and native XCAN USB transport for Galaxea A1X/A1Y.
Extracted from [a1xy-teleop](https://github.com/dtecx/a1xy-teleop), preserving the SDK source history
and existing wire behavior. No ROS, Docker, web server, MuJoCo or camera dependencies.

This is an unofficial implementation. The current hardware evidence is from A1X arms on macOS
with MiniCANFD ISO V3.0 / XCAN USB FD adapters. A1Y hardware, Linux USB access and Windows USB access
are not validated. Windows transport opening currently requires replacing the Unix `fcntl` ownership
lock. The codec can be used without USB dependencies. See [platform work](docs/platforms.md).

## Install from source

Python 3.11, Git and [uv](https://docs.astral.sh/uv/) are required for these development commands.
This package has not been published to PyPI.

```bash
git clone git@github.com:dtecx/a1xy-sdk.git
cd a1xy-sdk
uv sync --extra usb
uv run pytest -q
```

Or install the local checkout with `python -m pip install './a1xy-sdk[usb]'` from its parent directory.
The base install needs only NumPy; the `usb` extra supplies PyUSB and bundled libusb.

## Read feedback

Stop any other process owning the adapter first. These commands configure the CAN adapter and
acknowledge bus traffic; they do not transmit arm command frames or enable motors.

```bash
uv run python examples/read_state.py --list
uv run python examples/read_state.py --channel usb:1.2 --seconds 5
```

Use the enumerated topology for your adapter. Moving USB ports can change it. An arm's built-in
USB port is not a verified control interface here. Classic CAN-only adapters cannot carry the
64-byte CAN FD command.

```python
from a1xy_sdk import Command
from a1xy_sdk.protocol import decode_feedback, encode_command
from a1xy_sdk.transport import Frame, StreamDecoder, XcanTransport, list_adapters
```

`Command` has seven position, velocity, stiffness, damping and feed-forward fields: six joints,
then the gripper. The codec bounds represent the wire encoding, not safe operating limits.
The SDK does not commission an arm, constrain trajectories, calibrate force, choose motor modes,
or provide a motion controller. The teleoperation application owns those checks and lifecycle rules.
Do not send arbitrary targets to a physical arm.

## Repository boundaries

- `a1xy-sdk`: commands, wire protocol and USB transport.
- [a1xy-teleop](https://github.com/dtecx/a1xy-teleop): gestures, lifecycle, calibration, motion limits,
  simulation, cameras and web panel; depends on this package.
- [lerobot-a1xy](https://github.com/dtecx/lerobot-a1xy): planned LeRobot and leader integration;
  depends on this package when implemented.
- [a1xy-vlm-vla](https://github.com/dtecx/a1xy-vlm-vla): research protocol, experiments and evaluation.

Protocol evidence and redistribution status are recorded in [PROVENANCE.md](PROVENANCE.md).
