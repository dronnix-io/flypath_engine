"""Compatibility checks for the public single-flight KMZ API."""
from io import BytesIO
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import pytest

from flypath_engine.wpml import MissionSpec, export_kmz, system_route


POINTS = [(-114., 51.), (-114., 51.001), (-113.999, 51.001), (-113.999, 51.)]


def flight(**kwargs):
    return MissionSpec(POINTS, 100., 5., "Return to Home", "Return to Home",
                       create_time_ms=1700000000000, **kwargs)


@pytest.mark.parametrize("namespace", ["uav", "dji"])
def test_consumer_rebuild_and_execution_match(namespace):
    spec = flight(consumer_namespace=namespace, capture_mode="full", heights=[99, 100, 101, 102])
    data = export_kmz("mini4pro", spec)
    assert data == export_kmz("mini4pro", spec)
    with ZipFile(BytesIO(data)) as archive:
        assert set(archive.namelist()) == {"wpmz/template.kml", "wpmz/waylines.wpml"}
        for path in archive.namelist():
            root = ET.fromstring(archive.read(path))
            ns = {"w": f"http://www.{namespace}.com/wpmz/1.0.2"}
            actions = root.findall(".//w:actionActuatorFunc", ns)
            assert [a.text for a in actions].count("takePhoto") == len(POINTS)
            assert [float(h.text) for h in root.findall(".//w:executeHeight", ns)] == spec.heights


def test_enterprise_sensor_and_terrain_resource():
    options = dict(altitude_mode="agl", polygon=POINTS, dsm=("a&b.tif", b"raster"))
    data = export_kmz("matrice4t-ir", flight(**options))
    assert data == export_kmz("matrice4t", flight(sensor_name="IR", **options))
    with ZipFile(BytesIO(data)) as archive:
        root = ET.fromstring(archive.read("wpmz/template.kml"))
        assert root.findtext(".//{*}templateType") == "mapping2d"
        assert archive.read(root.findtext(".//{*}dsmFile")) == b"raster"
        ET.fromstring(archive.read("wpmz/waylines.wpml"))


@pytest.mark.parametrize("options,kind", [
    ({"line": POINTS, "buffer_m": 50}, "mappingStrip"),
    ({"enterprise_mode": "waypoint"}, "waypoint"),
])
def test_enterprise_templates(options, kind):
    with ZipFile(BytesIO(export_kmz("matrice4e", flight(**options)))) as archive:
        root = ET.fromstring(archive.read("wpmz/template.kml"))
        assert root.findtext(".//{*}templateType") == kind
        ET.fromstring(archive.read("wpmz/waylines.wpml"))



def _functions(data, path="wpmz/waylines.wpml"):
    with ZipFile(BytesIO(data)) as archive:
        root = ET.fromstring(archive.read(path))
    return root, [action.text for action in root.findall(".//{*}actionActuatorFunc")]


@pytest.mark.parametrize("code", ["matrice30", "matrice30t-ir"])
def test_matrice30_writes_pilot2_timed_take_photo(code):
    # Pilot 2 writes Matrice 30 and 30T area routes with no start action group
    # and no focus, and times the photos as takePhoto on a multipleTiming
    # trigger (RC Plus 2, 2026-12-17). Waypoint photos have no focus either.
    root, functions = _functions(export_kmz(code, flight(polygon=POINTS)))
    assert root.find(".//{*}startActionGroup") is None
    assert functions == ["gimbalRotate", "takePhoto"]
    assert [t.text for t in root.findall(".//{*}actionTriggerType")] == ["multipleTiming"]
    root, functions = _functions(export_kmz(code, flight(enterprise_mode="waypoint", capture_mode="full")))
    assert functions.count("takePhoto") == len(POINTS) and "focus" not in functions


def test_other_enterprise_drones_keep_the_time_lapse():
    for code in ("matrice4e", "mavic3e", "matrice3d", "mavic3t-ir"):
        root, functions = _functions(export_kmz(code, flight(polygon=POINTS)))
        assert root.find(".//{*}startActionGroup") is not None, code
        assert "startTimeLapse" in functions and "stopTimeLapse" in functions, code

def test_saved_oblique_route():
    assert system_route(None) is None
    route = system_route({
        "operation": "plan_enterprise_oblique",
        "capture": {"shot_spacing_m": 12},
        "dji_route": {"distance_m": 100, "duration_s": 20, "gimbal_pitch_deg": -45},
        "route": {"waypoints": [{
            "position": {"longitude_deg": -114, "latitude_deg": 51},
            "speed_m_s": 5, "roles": ["survey_strip_end"],
            "oblique_views": [{"pitch_deg": -45, "yaw_deg": 12, "stay_s": 1}],
        }]},
    })
    assert route["oblique_points"] == [
        dict(position=(-114, 51), speed_m_s=5, views=[(-45, 12, 1)], line_end=True)
    ]


def test_invalid_requests():
    with pytest.raises(ValueError):
        export_kmz("mini4pro", flight(), version=2)
    with pytest.raises(ValueError):
        export_kmz("unknown", flight())
    with pytest.raises(ValueError):
        export_kmz("matrice4t-ir", flight(sensor_name="Wide", polygon=POINTS))
    with pytest.raises(ValueError):
        export_kmz("matrice4e", flight(polygon=POINTS, dsm=("../a", b"")))
