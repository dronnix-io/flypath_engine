"""The Matrice 3TD and 30T thermal cameras, checked against four area routes
DJI Pilot 2 made on an RC Plus 2: one with IR only and one with Wide + IR for
each drone."""

import json
from pathlib import Path

import pytest
from pyproj import Geod

from flypath_engine import plan_enterprise_area
from flypath_engine.enterprise import DIRECTION_CONVENTION
from flypath_engine.profiles import PROFILE_VERSION, drone_profile

FIXTURE = json.loads((Path(__file__).parent / "fixtures" / "pilot2_area_route_thermal_m3td_m30t.json")
                     .read_text(encoding="utf-8"))
GEOD = Geod(ellps="WGS84")
ROUTES = {"matrice3td_ir": "matrice3td-ir", "matrice3td_wide_ir": "matrice3td-wide-ir",
          "matrice30t_ir": "matrice30t-ir", "matrice30t_wide_ir": "matrice30t-wide-ir"}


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
        pilot2["payload_enum"], pilot2["payload_sub_enum"])
    assert pilot2["payload_sub_enum"] == 2
    # Pilot 2 lists the lenses in the order they were switched on.
    assert sorted(profile["camera"]["image_format"].split(",")) == sorted(pilot2["image_format"].split(","))


def test_wide_keeps_payload_sub_0():
    for code in ("matrice3td", "matrice3td-wide", "matrice30t", "matrice30t-wide"):
        assert drone_profile(code)[1]["camera"]["payload_sub_enum"] == 0, code


@pytest.mark.parametrize("route", ROUTES)
def test_lines_match_pilot2(route):
    result = plan(route)
    native = [(point["longitude_deg"], point["latitude_deg"]) for point in FIXTURE[route]["pilot2"]["waypoints"]]
    planned = [(row["position"]["longitude_deg"], row["position"]["latitude_deg"])
               for row in result["route"]["waypoints"]]
    # 17 lines. On the Matrice 3TD Pilot 2's last line stops 0.2 m short of
    # the edge and then steps onto it: one point more than FlyPath's lines.
    assert result["statistics"]["strip_count"] == 17
    assert len(planned) == len(native) - (1 if route.startswith("matrice3td") else 0)
    for point in planned:
        assert min(GEOD.inv(*point, *other)[2] for other in native) < 0.05


@pytest.mark.parametrize("route", ROUTES)
def test_shot_interval_matches_pilot2(route):
    # Pilot 2 spaces thermal photos 0.065 % closer than 6.144 / 9.1 mm gives,
    # as on the Mavic 3T.
    result = plan(route)
    assert result["capture"]["shoot_interval_s"] == pytest.approx(
        FIXTURE[route]["pilot2"]["shoot_interval_s"], abs=2e-5)


if __name__ == "__main__":
    for name, test in list(globals().items()):
        if name.startswith("test_") and not hasattr(test, "pytestmark"):
            test()
            print("PASS ", name)
