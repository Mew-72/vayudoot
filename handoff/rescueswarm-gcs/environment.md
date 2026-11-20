# Environment survey

- Python: 3.11.9 (d:/rescue_demo_pack/.venv/Scripts/python.exe)
- pip: not installed in the venv (`No module named pip`); package list below taken via importlib.metadata.
- pymavlink: installed, 2.4.50

## Packages (venv)
anyio==4.15.1, blinker==1.9.0, certifi==2026.7.22, charset-normalizer==3.5.2, click==8.5.0, colorama==0.4.6, contourpy==1.3.3, cycler==0.12.1, fastcrc==0.5.0, filelock==4.1.0, Flask==3.1.3, fonttools==4.66.1, fsspec==2026.9.0, h11==0.16.0, httpcore==1.0.9, httpx==0.28.1, idna==3.20, itsdangerous==2.2.0, Jinja2==3.1.6, kiwisolver==1.5.1, lxml==6.1.3, MarkupSafe==3.0.4, matplotlib==3.11.2, mpmath==1.3.0, ncnn==1.0.20260526, networkx==3.6.1, numpy==2.4.6, nvidia-ml-py==13.615.71, opencv-python==5.0.0.93, packaging==26.3, pillow==12.3.0, polars==2.0.0, polars-runtime-32==2.0.0, portalocker==4.4.0, psutil==7.2.2, pymavlink==2.4.50, pyparsing==3.3.3, python-dateutil==2.9.0.post0, PyYAML==6.0.3, requests==2.34.2, setuptools==84.0.0, shapely==2.2.0, six==1.17.0, sympy==1.14.0, torch==2.14.1, torchvision==0.29.1, tqdm==4.70.1, typing_extensions==4.16.0, ultralytics==8.4.175, ultralytics-platform==0.1.83, ultralytics-thop==2.2.2, urllib3==2.8.0, Werkzeug==3.1.9

## ArduPilot SITL
- Windows: `where.exe sim_vehicle.py` / `where.exe arducopter` find nothing; no arducopter*.exe on C:\ or D:\ (depth 4).
- WSL: distro `Ubuntu` present. `~/ardupilot` checkout exists with `Tools/autotest/sim_vehicle.py` on PATH and built binary `~/ardupilot/build/sitl/bin/arducopter`. SITL is available via WSL.

## make_mission baseline
Command: `make_mission.py sitl_test_field.json --out .agents/tasks/rescueswarm-gcs/baseline-make-mission`
(alt 15 m, 3 m/s, 6 waypoints, 299 m path, 4 fence vertices)

| file | SHA256 |
|---|---|
| fence.poly | A0837D74BC3CA430FEBB07098585129690D6B05BD523B3F50BFAE89EF1DA3A7E |
| mission.json | 2ADE02F2D4153B21452810AE289A0909B341BBBBBF2805DD940D9C4726DC5F2C |
| mission.waypoints | F766327C0038CD6998F6CA5F6EA22DEEFD924CCCF5DC8059F01851CB1E1AB7D8 |
| preview.geojson | 8FB2C72AB2E9793E565A4A940596338B1706FA363C7B790E949FB6A9660B28BA |

Second run (baseline-make-mission-2): byte-identical. Output is deterministic (no timestamps).
