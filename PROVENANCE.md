# Provenance and distribution status

The Python sources were extracted from `dtecx/a1xy-teleop` at
`2ef61dff8144422262182b7153987c74bb107510`. The history before the extraction commit contains only
changes under the original `src/a1xy_sdk` prefix, produced by `git subtree split`.
Protocol and transport regression tests and the receive-only example were moved with the code.

SDK 0.2.0 additionally extracts hardware lifecycle and measured-state checks from
`a1xy-teleop` commit `92fa5ef` (`src/a1xy_teleop/robot/a1xy.py` and `robot/base.py`).
The corresponding lifecycle regression tests were reused; teleop retains its application and active
gripper policy. This follow-up preserves the existing protocol encoding and guarded release command.

The arm codec was developed using Galaxea ATC V2.0.4 analysis headers. Access to a newer official
SDK and clarification of firmware control-mode semantics remain pending. No official SDK archive,
vendor binary, firmware or robot mesh is included in this package.

USB wire records were investigated using the primary Linux driver definitions:

- [pcan_usb_fd.c](https://github.com/torvalds/linux/blob/master/drivers/net/can/usb/peak_usb/pcan_usb_fd.c)
- [peak_canfd.h](https://github.com/torvalds/linux/blob/master/include/linux/can/dev/peak_canfd.h)

These links record technical evidence; they do not grant a license to copy those implementations.
The repository contains the existing independent Python implementation, without a bundled external
Python CAN driver. A source and license review is required before public redistribution. No new
open-source license is granted by this extraction; keep the repository private until that review
and any necessary vendor permissions are resolved.
