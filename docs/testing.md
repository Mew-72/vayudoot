# Testing RescueSwarm

Use Python 3.11 and Node.js 22 from the repository root. On Linux, install
the system OpenGL runtime (libgl1 on Ubuntu) if importing cv2 fails with
a missing libGL.so.1.

## Setup

Linux (Bash)

```bash
python3.11 -m venv .venv
source .venv/bin/activate
export PYTHONUTF8=1 CHECK_TEST_WORKERS=1
```

Windows (PowerShell)

```powershell
py -3.11 -m venv .venv
.\.venv\Scripts\Activate.ps1
$env:PYTHONUTF8 = "1"
$env:CHECK_TEST_WORKERS = "1"
```

Then on either OS run

```text
python -m pip install -r requirements-dev.txt
python -m pytest -q
```

The dev file includes the GCS dependencies and OpenCV. The companion
deployment stack, model weights, cameras, drones, SITL and map servers
are unnecessary. Tests use local fixtures, Flask clients, injected tile
downloaders and loopback UDP. Keep COM250 unused for the missing-port
test. Run serially to reduce timing and port contention.

## Reproduce CI

Run the syntax checks in Bash (Git Bash on Windows) with the same Python
environment active. Git limits checks to tracked files.

```bash
set -eo pipefail
git ls-files -z '*.py' | xargs -0 python -m py_compile
git ls-files -z '*.js' | xargs -0 -n 1 node --check
```

Run the full reporting command in either shell.

```text
python -m pytest -q --durations=15 -W default::ResourceWarning --junitxml=reports/junit.xml --cov=. --cov-report=term-missing --cov-report=xml:reports/coverage.xml --cov-report=html:reports/htmlcov
```

Open `reports/htmlcov/index.html` locally. Coverage measures the checkout,
including tests. In GitHub Actions, open **RescueSwarm tests**, select a run,
and download the OS-specific artifact under **Artifacts**. JUnit XML and
both coverage formats are uploaded even when pytest reports failures.
A setup failure or job timeout can prevent report generation.

## Investigating failures

```text
python -m pytest -vv tests/test_make_mission_golden.py tests/test_vehicle.py::test_param_set_and_get_timeout
python -m pytest -vv -m integration --durations=15
```

- The golden hashes pin the original CRLF files. Only the expected bytes
  are adapted to native line endings. Keep the fixtures and their Git
  attributes intact.
- The fake drops one read reply, then returns the seeded value. Check
  loopback firewall rules if the link never connects. Fleet ports are
  selected together, but another process can bind one before startup.
- Repeat suspect tests in fresh processes and compare durations. Check
  resource warnings and fixture cleanup before increasing deadlines.
  With `CHECK_TEST_WORKERS=1` the suite reports new Python threads and
  child PIDs still present three seconds after teardown. Inspect PIDs
  with `ps -fp PID` or `Get-Process -Id PID`.
