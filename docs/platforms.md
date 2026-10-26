# Platform status and next work

Extraction preserves the existing implementation. It does not complete a cross-platform SDK.

| Component | macOS | Linux | Windows |
| --- | --- | --- | --- |
| Command types and wire codec | Tested locally | Software CI configured | Software CI configured |
| USB record parser | Tested locally | Software CI configured | Software CI configured |
| XCAN transport | Prior A1X bench evidence | Hardware validation pending | Unix lock prevents opening |
| A1Y hardware behavior | Not validated | Not validated | Not validated |

Only macOS results were executed during extraction. CI configuration is not proof that a remote
job has passed. Fake-device tests exercise ownership, partial transfers, stale feedback, clock drift,
controller errors and shutdown without connecting a robot.

The next transport change should replace only process ownership with a tested Windows implementation
while preserving exclusive ownership and failure cleanup. Linux needs USB permission/driver-claim
instructions verified on a real host. Both platforms then need adapter enumeration, receive-only
checks, disconnect recovery and bounded supported-arm tests before being called supported.

Keep motor-mode detection, gravity compensation and force semantics separate from OS transport work.
They require compatible official SDK/protocol evidence. Do not infer successful mode changes from
accepted USB writes. Do not remove freshness, fault or exclusive-ownership checks to make a platform pass.
