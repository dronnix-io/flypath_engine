"""The Matrice 4T Wide camera, checked against an area route DJI Pilot 2
created and saved itself (engine 2.4.1)."""

import json
from pathlib import Path

import pytest
from pyproj import Geod

from flypath_engine import plan_enterprise_area
from flypath_engine.enterprise import DIRECTION_CONVENTION
from flypath_engine.flight_accounting import legacy_engine
from flypath_engine.profiles import PROFILE_VERSION, drone_profile

FIXTURE = json.loads((Path(__file__).parent / "fixtures" / "pilot2_area_route_m4t_wide.json")
                     .read_text(encoding="utf-8"))
GEOD = Geod(ellps="WGS84")


def request(profile="matrice4t-wide"):
    settings = FIXTURE["settings"]
    return {
        "contract_version": 2,
        "operation": "plan_enterprise_area",
        "mapping_style": "2d",
        "survey_area": {"exterior": FIXTURE["exterior"], "holes": []},
        "drone_profile_id": profile,
        "profile_version": PROFILE_VERSION,
        "altitude_m": settings["altitude_m"],
        "speed_m_s": settings["speed_m_s"],
        "side_overlap_ratio": settings["side_overlap_ratio"],
        "margin_m": settings["margin_m"],
        "direction": {"mode": "manual", "convention": DIRECTION_CONVENTION,
                      "value_deg": settings["direction_deg"]},
        "capture": {"mode": "dji_interval", "shoot_type": settings["shoot_type"],
                    "front_overlap_ratio": settings["front_overlap_ratio"]},
        "finish_action": "return_to_home",
    }


def test_wide_ground_resolution_matches_pilot2():
    # Pilot 2 maps with 12 MP photos (4032 x 3024) from the 48 MP sensor, so
    # the Wide GSD is coarser than the Matrice 4E's, not finer.
    for code in ("matrice4t", "matrice4t-wide"):
        camera = drone_profile(code)[1]["camera"]
        assert (camera["image_width_px"], camera["image_height_px"]) == (4032, 3024)
        gsd_cm = 100 * camera["sensor_width_mm"] / camera["focal_length_mm"] / camera["image_width_px"] * 100
        assert round(gsd_cm, 2) == FIXTURE["pilot2"]["gsd_cm"]
    m4e = drone_profile("matrice4e")[1]["camera"]
    assert gsd_cm > 100 * m4e["sensor_width_mm"] / m4e["focal_length_mm"] / m4e["image_width_px"] * 100


def test_wide_lines_match_the_route_pilot2_saved():
    result = plan_enterprise_area(request())
    pilot2 = FIXTURE["pilot2"]
    native = [(point["longitude_deg"], point["latitude_deg"]) for point in pilot2["waypoints"]]
    planned = [(row["position"]["longitude_deg"], row["position"]["latitude_deg"])
               for row in result["route"]["waypoints"]]
    # Pilot 2's Elevation Optimization adds one diagonal pass (two points)
    # after the lines; every line point FlyPath plans is one of Pilot 2's.
    assert len(planned) == len(native) - 2 == 28
    assert result["statistics"]["strip_count"] == 14
    for point in planned:
        assert min(GEOD.inv(*point, *other)[2] for other in native) < 0.1
    assert result["capture"]["shoot_interval_s"] == pytest.approx(pilot2["shoot_interval_s"], abs=1e-4)


def test_ir_and_combined_sensors_keep_their_thermal_camera():
    for code in ("matrice4t-ir", "matrice4t-wide-ir"):
        camera = drone_profile(code)[1]["camera"]
        assert (camera["image_width_px"], camera["image_height_px"]) == (640, 512)
        assert "pilot2_footprint_per_m" not in camera


def test_only_the_thermal_sensors_use_payload_sub_code_2():
    # Pilot 2 lays a route out by the payload sub code, not the lens list: a
    # Wide route marked sub 2 was rebuilt with the thermal footprint.
    expected = {"matrice4t": 0, "matrice4t-wide": 0, "matrice4t-ir": 2, "matrice4t-wide-ir": 2}
    for code, sub in expected.items():
        assert drone_profile(code)[1]["camera"]["payload_sub_enum"] == sub, code


def test_current_engine_plans_with_the_stop_rule():
    assert result_version() == "2.5.1"
    assert not legacy_engine(result_version())
    assert not legacy_engine("2.5.0") and not legacy_engine("2.4.1") and not legacy_engine("2.4.0") and not legacy_engine(None)
    assert legacy_engine("2.3.0")


def result_version():
    return plan_enterprise_area(request())["engine_version"]
