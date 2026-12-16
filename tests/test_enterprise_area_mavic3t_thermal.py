"""The Mavic 3T thermal camera, checked against two area routes DJI Pilot 2
saved on an RC Plus 2: one it made with IR only, and one switched to Wide + IR."""

import json
from pathlib import Path

import pytest
from pyproj import Geod

from flypath_engine import plan_enterprise_area
from flypath_engine.enterprise import DIRECTION_CONVENTION
from flypath_engine.profiles import PROFILE_VERSION, drone_profile

FIXTURE = json.loads((Path(__file__).parent / "fixtures" / "pilot2_area_route_mavic3t_thermal.json")
                     .read_text(encoding="utf-8"))
GEOD = Geod(ellps="WGS84")
ROUTES = {"ir_only": "mavic3t-ir", "wide_ir": "mavic3t-wide-ir"}


def plan(route):
    case = FIXTURE[route]
    settings = case["settings"]
    return plan_enterprise_area({
        "contract_version": 2,
        "operation": "plan_enterprise_area",
        "mapping_style": "2d",
        "survey_area": {"exterior": case["exterior"], "holes": []},
        "drone_profile_id": ROUTES[route],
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
    })


@pytest.mark.parametrize("route", ROUTES)
def test_thermal_routes_write_the_codes_pilot2_wrote(route):
    pilot2 = FIXTURE[route]["pilot2"]
    _, profile = drone_profile(ROUTES[route])
    assert (profile["aircraft"]["drone_enum"], profile["aircraft"]["drone_sub_enum"]) == (
        pilot2["drone_enum"], pilot2["drone_sub_enum"])
    assert (profile["camera"]["payload_enum"], profile["camera"]["payload_sub_enum"]) == (
        pilot2["payload_enum"], pilot2["payload_sub_enum"]) == (67, 2)
    assert profile["camera"]["image_format"] == pilot2["image_format"]


def test_wide_keeps_payload_sub_0():
    for code in ("mavic3t", "mavic3t-wide"):
        assert drone_profile(code)[1]["camera"]["payload_sub_enum"] == 0, code


@pytest.mark.parametrize("route", ROUTES)
def test_lines_match_pilot2(route):
    result = plan(route)
    native = [(point["longitude_deg"], point["latitude_deg"]) for point in FIXTURE[route]["pilot2"]["waypoints"]]
    planned = [(row["position"]["longitude_deg"], row["position"]["latitude_deg"])
               for row in result["route"]["waypoints"]]
    # Pilot 2's IR-only route stops 0.2 m short of the edge at the end of its
    # last line and then steps onto it: one point more than FlyPath's lines.
    assert len(planned) == len(native) - (1 if route == "ir_only" else 0)
    assert result["statistics"]["strip_count"] == {"ir_only": 20, "wide_ir": 258}[route]
    # Wide + IR: 258 lines 4.7 m apart, all within 3 cm across the lines; where
    # they end on an edge almost parallel to them, a line end is up to 0.2 m
    # further along.
    tolerance = {"ir_only": 0.1, "wide_ir": 0.25}[route]
    for point in planned:
        assert min(GEOD.inv(*point, *other)[2] for other in native) < tolerance


def test_wide_ir_distance_matches_pilot2():
    result = plan("wide_ir")
    assert result["statistics"]["route_distance_m"] == pytest.approx(
        FIXTURE["wide_ir"]["pilot2"]["distance_m"], abs=1.0)


@pytest.mark.parametrize("route", ROUTES)
def test_shot_interval_matches_pilot2(route):
    # Pilot 2 spaces thermal photos 0.065 % closer than 6.144 / 9.1 mm gives.
    result = plan(route)
    assert result["capture"]["shoot_interval_s"] == pytest.approx(
        FIXTURE[route]["pilot2"]["shoot_interval_s"], abs=2e-5)


if __name__ == "__main__":
    for name, test in list(globals().items()):
        if name.startswith("test_") and not hasattr(test, "pytestmark"):
            test()
            print("PASS ", name)
