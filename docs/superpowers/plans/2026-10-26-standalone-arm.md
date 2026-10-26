# Standalone arm implementation plan

Goal: extract verified hardware management from teleop without changing the wire protocol or commissioning any hardware.

Architecture: SDK Arm owns connection, measured State, status classification, freshness, limit checks, folded-pose checks and explicit hold/release. Teleop subclasses it to retain application configuration, dry-run behavior and active gripper policy. Public SDK motion keeps the gripper passive. No calibration, topology, gains or commissioning confirmation is inferred from historical installations.

Constraints: Python 3.11; existing dependencies; software tests only; no USB enumeration or device access during development. No mode switching, zeroing, fault clearing, reconnect resumption or vendor-dependent protocol changes. Work on clean main checkouts and push verified commits to both existing remotes.

- [x] Extract Arm/State and adapt teleop. Reuse lifecycle regression tests; add public API tests for explicit calibration/enablement, malformed commands, state copies, freshness and failure cleanup. Keep partial-write ownership behavior.
- [x] Extend existing receive-only example and teleop probe using SDK diagnostics. Test timestamps, frequency, observed gaps, missing/stale status and errors without transmitting motor frames.
- [x] Replace unconditional fcntl usage with Unix flock / Windows msvcrt byte locking. Test contention before USB access, close/reopen and initialization cleanup; simulate Windows branch and label it as software evidence only.
- [x] Add standalone receive-only and offline command-check examples. Document explicit calibration/gain/enable gates; leave physical motion execution with the supervising application. Verify refusal paths without hardware.
- [x] Run both Python suites, frontend suite/build and both package builds. Review diffs.

Finish by committing on main, pushing both existing remotes without force, and verifying remote heads and clean worktrees.

Review focus: stale or future timestamps; false freshness from buffered frames; post-release 0x12 masking; partial CAN writes; malformed calibration before USB; lock release after failed open; disconnected receive workers; no automatic release from an unsafe pose.


Verification: baseline SDK 77, teleop 341 and frontend 22 tests passed. Final software verification:
SDK 135, teleop 341 and frontend 22 tests passed; both Python wheels/source distributions and the
frontend production build passed. SDK 0.2.0 wheel imported independently in an isolated environment
without application or USB modules. Protocol source and teleop calibration defaults are unchanged.

Independent review found two issues, fixed with failing-then-passing regressions: a completed USB
cleanup error retained a closed bus reference, and integral float CAN IDs passed the configuration
boundary. A transport whose worker cannot stop still retains ownership. No actionable findings remain.
Native Windows/Linux execution, physical calibration, firmware modes, recovery, gain/force safety and
hardware behavior remain outside this software evidence. No USB devices were opened or enumerated.
GitNexus listed no registered indexes, so verification used targeted source and caller searches.
