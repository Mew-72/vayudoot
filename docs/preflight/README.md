# Preflight diagnostics

Load a mission, resolve any plan or settings errors, then choose **Refresh diagnostics**. Expand Scout, Delivery A or Delivery B to inspect individual readings. PASS describes the telemetry checks only. It does not authorize flight, prepare any vehicle or change the mission state.

| All checks passing | Mixed results |
| --- | --- |
| ![25 checks passing](pass.png) | ![Scout failures and a Delivery B warning](fail.png) |

The panel starts at PENDING. After a refresh, checks follow the live fleet snapshots. A new mission or an applied settings change returns the panel to PENDING until the next refresh. A disconnected vehicle shows a link failure alone because its cached readings cannot be trusted. The summary counts checks, so the total can change.

GPS, system status and position each use the configured heartbeat freshness limit (`gcs.link_stale_s`). Scout companion heartbeat freshness uses the existing companion limit. An unavailable companion fails the check when required and produces a warning when optional. The pad check uses the center of the available homes from connected vehicles.

## API and logs

Send an empty JSON object to `POST /api/preflight/diagnostics` with the existing same-origin guard and `X-RescueSwarm: 1` header. A 200 response means the evaluation ran, including when checks failed. The operator inbox may return 202 with an operation ID. A 409 indicates an ineligible mission state or invalid configuration.

Read `diagnostics.status`, `diagnostics.counts` and `drones[].checklist` from `GET /api/state`. Status values are `pass`, `warn`, `fail` and `pending`. The session records requests in `operator_log.jsonl` and full results on refresh and check status changes in `events.jsonl` under source `diagnostics`.

Run `python -m pytest -q tests/test_diagnostics.py` with the development dependencies. The browser test also needs Python Playwright and a local Chromium or Google Chrome executable. The screenshots use simulated readings.
