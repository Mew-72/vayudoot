# G3 verification · 16 December 2026

## Scope

The Scout survey runs through the mission controls, preparation workers, action executor and separation monitor. Both delivery vehicles stay on the pad. G4 companion processing and G5 delivery assignment remain separate work. Review is pending.

## Local checks

The test environment used Linux, Python 3.12 and an isolated Chromium 152 executable. See [testing](../../docs/testing.md) for the development dependencies, browser setup and worker checks.

| Area | Evidence |
| --- | --- |
| Preparation | Parameter resolution and readback on simulated 4.6 and 4.7 firmware, failed state, missing parameters and interrupted replies |
| Mission lifecycle | Countdown cancellation, settings lock, time reserve, completion, internal errors and operator log |
| Scout and landing | Pad queue, overlapping holds, stale tracks, hover timing, battery return, landing clearance and pilot override |
| HTTP and browser | Command validation, confirmation expiration, map overlays, timers and locked settings |
| Session reporting | Checklist, original parameter values, settings snapshot, telemetry, conflict log and final summary |

## Three-vehicle rehearsal

Follow [the local dashboard guide](../../docs/gcs-dashboard.md#rehearse-the-mission-controls) with the sample square KML. The browser run used temporary loopback ports, a temporary session directory, the simulated companion heartbeat and five times normal simulation speed.

Both runs reached READY, COUNTDOWN, RUNNING and the Scout SURVEY phase. The first used Recall all and reached COMPLETE through RECALLING. The second used Abort and reached COMPLETE through EMERGENCY. The final snapshots showed all three fakes disarmed. The offline report generator read both sessions and returned COMPLETE with no parsing issues.

The automated UDP tests also exercise uninterrupted survey completion and external pilot takeover. Those tests use the optional companion setting. The browser rehearsal keeps the companion check enabled.

## Remaining validation

Real radios, aircraft, companion hardware, field imagery alignment and G3 ArduPilot SITL have not been verified. The simulated fleet checks software behavior only. A successful rehearsal does not establish flight readiness or certify separation.
