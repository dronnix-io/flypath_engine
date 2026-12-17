"""The Matrice 4D and 4TD, checked against area routes DJI Pilot 2 rebuilt
from FlyPath routes on an RC Plus 2 (engine 2.5.1)."""

import json
from pathlib import Path

import pytest
from pyproj import Geod

from flypath_engine import plan_enterprise_area
from flypath_engine.enterprise import DIRECTION_CONVENTION
from flypath_engine.profiles import PROFILE_VERSION, drone_profile

FIXTURE = json.loads((Path(__file__).parent / "fixtures" / "pilot2_area_route_m4d_m4td.json")
                     .read_text(encoding="utf-8"))
GEOD = Geod(ellps="WGS84")


def request(profile, altitude_m):
    settings = FIXTURE["settings"]
    return {
        "contract_version": 2,
        "operation": "plan_enterprise_area",
        "mapping_style": "2d",
        "survey_area": {"exterior": FIXTURE["exterior"], "holes": []},
        "drone_profile_id": profile,
        "profile_version": PROFILE_VERSION,
        "altitude_m": altitude_m,
        "speed_m_s": settings["speed_m_s"],
        "side_overlap_ratio": settings["side_overlap_ratio"],
        "margin_m": settings["margin_m"],
        "direction": {"mode": "manual", "convention": DIRECTION_CONVENTION,
                      "value_deg": settings["direction_deg"]},
        "capture": {"mode": "dji_interval", "shoot_type": settings["shoot_type"],
                    "front_overlap_ratio": settings["front_overlap_ratio"]},
        "finish_action": "return_to_home",
    }


def gsd_cm(camera, altitude_m=100):
    return altitude_m * camera["sensor_width_mm"] / camera["focal_length_mm"] / camera["image_width_px"] * 100


def assert_same_lines(profile, pilot2, strips):
    result = plan_enterprise_area(request(profile, pilot2["altitude_m"]))
    native = [(point["longitude_deg"], point["latitude_deg"]) for point in pilot2["waypoints"]]
    planned = [(row["position"]["longitude_deg"], row["position"]["latitude_deg"])
               for row in result["route"]["waypoints"]]
    assert len(planned) == len(native) == 2 * strips
    assert result["statistics"]["strip_count"] == strips
    for point in planned:
        assert min(GEOD.inv(*point, *other)[2] for other in native) < 0.1
    return result


def test_matrice_4d_lines_match_the_route_pilot2_rebuilt():
    pilot2 = FIXTURE["pilot2"]["matrice4d"]
    result = assert_same_lines("matrice4d", pilot2, strips=6)
    assert result["statistics"]["route_distance_m"] == pytest.approx(pilot2["distance_m"], abs=0.5)
    assert round(gsd_cm(drone_profile("matrice4d")[1]["camera"]), 2) == pilot2["gsd_cm"]


def test_matrice_4td_thermal_lines_match_the_route_pilot2_rebuilt():
    pilot2 = FIXTURE["pilot2"]["matrice4td-ir"]
    for code in ("matrice4td-ir", "matrice4td-wide-ir"):
        result = assert_same_lines(code, pilot2, strips=13)
        assert result["statistics"]["route_distance_m"] == pytest.approx(pilot2["distance_m"], abs=0.5)


def test_matrice_4td_wide_writes_payload_sub_0_like_the_matrice_4t():
    # A Wide route marked payload sub 2 was rebuilt by Pilot 2 with the
    # thermal footprint (the IR route's 13 lines), as on the Matrice 4T.
    wrong = FIXTURE["pilot2"]["matrice4td-wide-payload-sub-2"]
    ir = FIXTURE["pilot2"]["matrice4td-ir"]
    assert wrong["payload_sub_enum"] == 2 and wrong["waypoints"] == ir["waypoints"]
    expected = {"matrice4td": 0, "matrice4td-wide": 0, "matrice4td-ir": 2, "matrice4td-wide-ir": 2}
    for code, sub in expected.items():
        assert drone_profile(code)[1]["camera"]["payload_sub_enum"] == sub, code


def test_matrice_4td_wide_camera_is_the_matrice_4t_wide_camera():
    m4t = drone_profile("matrice4t-wide")[1]["camera"]
    keys = ("sensor_width_mm", "sensor_height_mm", "focal_length_mm", "image_width_px",
            "image_height_px", "pilot2_footprint_per_m")
    for code in ("matrice4td", "matrice4td-wide"):
        camera = drone_profile(code)[1]["camera"]
        assert {key: camera[key] for key in keys} == {key: m4t[key] for key in keys}
        assert round(gsd_cm(camera), 2) == 3.56
    wide = plan_enterprise_area(request("matrice4td-wide", 100.0))
    same = plan_enterprise_area(request("matrice4t-wide", 100.0))
    assert wide["route"]["waypoints"] == same["route"]["waypoints"]


def test_pilot2_drone_sub_codes():
    # Pilot 2 kept sub 0 for the Matrice 4D and wrote sub 1 for the 4TD.
    assert drone_profile("matrice4d")[1]["aircraft"]["drone_sub_enum"] == FIXTURE["pilot2"]["matrice4d"]["drone_sub_enum"]
    for code in ("matrice4td", "matrice4td-wide", "matrice4td-ir", "matrice4td-wide-ir"):
        assert drone_profile(code)[1]["aircraft"]["drone_sub_enum"] == 1, code


if __name__ == "__main__":
    for name, test in list(globals().items()):
        if name.startswith("test_"):
            test()
            print("PASS ", name)
