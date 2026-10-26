# Platform status

Software portability and hardware validation are separate requirements.

| Component | macOS | Linux | Windows |
| --- | --- | --- | --- |
| Arm lifecycle, commands, codec and USB record parser | Local software tests | Full suite configured in CI; execution pending | Full suite configured in CI; execution pending |
| Exclusive ownership | Native flock and cross-process tests | flock; native execution pending | msvcrt byte lock; simulated branch tests on macOS only |
| XCAN USB transport | Prior A1X bench evidence | Hardware validation pending | Hardware validation pending |
| A1Y hardware behavior | Not validated | Not validated | Not validated |

The unconditional fcntl dependency has been removed from transport opening. Windows uses Python's
[msvcrt.locking](https://docs.python.org/3.11/library/msvcrt.html#msvcrt.locking) with a nonblocking lock
on byte zero. Unix retains flock. Process-local reservations supplement the OS lock; file close
releases process ownership even when USB cleanup raises. Lock files remain in the temporary directory
and are never unlinked while another process could hold them. Never delete a lock file to bypass
ownership. A worker that cannot stop retains ownership and reports an error.

All USB tests use fake devices and transfer records. Tests cover process contention before USB
access, partial writes, receive failures, timestamp ordering/drift, initialization failure and cleanup.
The Windows branch tests substitute msvcrt on macOS and cannot prove native Windows lock or USB
behavior. Existing cross-process tests will exercise the real OS lock when run on that OS.

GitHub Actions previously could not start because of account billing restrictions. A configured matrix
is not a passing run. Native Windows/Linux software runs and real adapter enumeration, permissions,
driver/interface claiming, receive-only diagnostics, disconnect behavior and safe supervised tests
are still needed. No Windows driver or Linux USB permission changes have been installed or verified.

Do not infer mode changes from successful USB writes. MIT/PID mode detection/switching, gravity
compensation, gripper effort units and recovery after status 0x12 require current official vendor
SDK/firmware evidence. Freshness, fault and ownership checks stay in place.
