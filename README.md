# FlyPath Engine

Shared Python planning engine used by the FlyPath Django website and QGIS
plugin. The package has no Django, QGIS, UI or persistence dependencies.

## DJI mission export

Version 2.5.0 adds a separate version 1 export API for one prepared flight.

```python
from flypath_engine.wpml import MissionSpec, export_kmz

spec = MissionSpec(
    waypoints=[(-114.0, 51.0), (-114.0, 51.001)],
    altitude_m=100, speed_ms=5, finish_action="goHome", rc_lost_action="goBack",
)
archive = export_kmz("mini4pro", spec)
```

The drone or sensor profile code selects DJI Fly or DJI Pilot 2. Consumer
WPML 1.0.2 uses the UAV namespace by default and accepts
`consumer_namespace="dji"`. For Pilot 2 use `enterprise_mode="waypoint"`
or supply a polygon or corridor line for System mode. Pass
`dji_route=system_route(result)` from `flypath_engine.wpml` to preserve a
saved System route, including oblique views. Provide the flight's ordered
actions, terrain heights and DSM data where applicable. A fixed
`create_time_ms` makes repeated exports reproducible.

Callers validate mission limits, select available aircraft, prepare each
flight, and save or deliver the returned KMZ bytes. Export does not change
planning contract versions or certify controller compatibility.

The planning core is Apache-2.0. The optional [WPML module](src/flypath_engine/wpml)
retains the plugin's [GPL-3.0-only license](src/flypath_engine/wpml/COPYING).

## Planning

Release `v0.4.0` adds the versioned `plan_2d(request)` boundary for 2D routes,
time-balanced flights, explicit capture actions, complete/known estimates,
warnings, and export validation. Release `v1.2.0` adds `plan_orbit(request)`
for a ring of centre-facing waypoints around an object, and `v1.3.0` adds up to
three rings per orbit and orbit splitting into flights. Release `v1.4.0` adds
`plan_oblique(request)` for oblique photography of an area: an optional nadir
pass plus four grid passes with a tilted camera, one facing each side.
Release `v1.4.1` handles narrow survey grids and continuously sweeps Fast oblique
passes. It keeps contract version 1 and accepts `plan_oblique(request,
engine_version="1.4.0")` when verifying a saved result made by v1.4.0.
Release `v2.3.0` adds contract-2 `plan_corridor(request)` and the deterministic
`corridor_sample_points(request)` terrain lookup helper. See the
[contract](docs/contract.md) for the request and replay rules.
The lower-level geometry, measurement, statistics, split-helper, and profile APIs remain
available.

The website and plugin adapters consume the released engine; the plugin vendors
the pinned release source. See [integration status](docs/integration-status.md)
for tested behavior and remaining public limits.

The package is not published to PyPI. Consumers install the released Git tag
or pin its commit; CI-built wheel and source archives are validation artifacts.

Run the checks with a Python environment containing Shapely and pyproj:

```powershell
python tests/test_route.py
python tests/test_grid.py
python tests/test_measurements.py
python tests/test_statistics.py
python tests/test_profiles.py
python tests/test_planning.py
python -m pytest -q tests/test_corridor.py
```

With the website virtual environment, compare both local adapters and their
consumer KMZ output without accessing the application database:

```powershell
python tools/check_consumer_parity.py --website ../flypath.io --plugin ../FlyPath
```

CI runs on Linux x64, Windows x64, and macOS ARM with Python 3.10 and
3.13 coverage. It also builds and installs the wheel and source distribution,
uploads those artifacts, and scans Git history for secrets. macOS Intel remains
part of the QGIS installation matrix but is not covered by the standard hosted
runner matrix.
