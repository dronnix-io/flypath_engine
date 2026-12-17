"""DJI Pilot 2 times the Matrice 30 and 30T with their own acceleration and
turn speed. Checked against one area route and one waypoint mission that
Pilot 2 saved on an RC Plus 2 at 3, 5, 8, 12 and 15 m/s."""

import json
from pathlib import Path

import pytest
from pyproj import Geod

from flypath_engine import plan_enterprise_area, plan_enterprise_strip
from flypath_engine.enterprise import DIRECTION_CONVENTION, sphere, timing
from flypath_engine.flight_accounting import DEFAULT_MOTION, stop_allowance, waypoint_motion
from flypath_engine.profiles import PROFILE_VERSION, drone_profile

FIXTURE = json.loads((Path(__file__).parent / "fixtures" / "pilot2_timing_matrice30.json")
                     .read_text(encoding="utf-8"))
GEOD = Geod(ellps="WGS84")
SPEEDS = (3, 5, 8, 12, 15)


def plan(speed):
    case = FIXTURE["system"]
    settings = case["settings"]
    return plan_enterprise_area({
        "contract_version": 2,
        "operation": "plan_enterprise_area",
        "mapping_style": "2d",
        "survey_area": {"exterior": case["exterior"], "holes": []},
        "drone_profile_id": "matrice30",
        "profile_version": PROFILE_VERSION,
        "altitude_m": settings["altitude_m"],
        "speed_m_s": speed,
        "side_overlap_ratio": settings["side_overlap_ratio"],
        "margin_m": settings["margin_m"],
        "direction": {"mode": "manual", "convention": DIRECTION_CONVENTION,
                      "value_deg": settings["direction_deg"]},
        "capture": {"mode": "dji_interval", "shoot_type": settings["shoot_type"],
                    "front_overlap_ratio": settings["front_overlap_ratio"]},
        "finish_action": "return_to_home",
    })


def test_matrice30_profiles_carry_their_pilot2_timing():
    for code in ("matrice30", "matrice30t", "matrice30t-wide", "matrice30t-ir", "matrice30t-wide-ir"):
        aircraft = drone_profile(code)[1]["aircraft"]
        assert aircraft["pilot2_timing"] == {"acceleration_m_s2": 2.0, "turn_lateral_m_s2": 1.95,
                                             "start_hover_s": 0, "waypoint_stop_s": 1.31,
                                             "waypoint_min_point_s": 7.98}, code
        assert waypoint_motion(aircraft) == (2.0, 1.31, 7.98)
    # The other drones keep the shared laws.
    for code in ("matrice4e", "matrice4t", "mavic3e", "matrice3d"):
        aircraft = drone_profile(code)[1]["aircraft"]
        assert timing.own_motion(aircraft) is None and waypoint_motion(aircraft) == DEFAULT_MOTION, code


@pytest.mark.parametrize("speed", SPEEDS)
def test_area_route_time_matches_pilot2(speed):
    result = plan(speed)
    native = [(p["longitude_deg"], p["latitude_deg"]) for p in FIXTURE["system"]["waypoints"]]
    planned = [(row["position"]["longitude_deg"], row["position"]["latitude_deg"])
               for row in result["route"]["waypoints"]]
    assert len(planned) == len(native)
    for point, other in zip(planned, native):
        assert GEOD.inv(*point, *other)[2] < 0.1
    # Within 1.1 s from 3 to 15 m/s (the shared law was 21 to 34 s short above 5 m/s).
    assert result["dji_route"]["duration_s"] == pytest.approx(
        FIXTURE["system"]["durations_s"][str(speed)], abs=1.1)


def test_straight_through_point_keeps_the_time():
    # A waypoint on a straight line is passed no faster than the aircraft can
    # reach and brake from, so splitting a leg does not change the time.
    motion = drone_profile("matrice30")[1]["aircraft"]["pilot2_timing"]
    whole = timing.flown_seconds([20.0], [], 15, motion)
    assert whole == pytest.approx(2 * (20.0 / 2.0) ** 0.5)  # never reaches 15 m/s
    assert timing.flown_seconds([10.0, 10.0], [0.0], 15, motion) == pytest.approx(whole)
    assert timing.flown_seconds([5.0, 7.0, 8.0], [0.0, 0.0], 15, motion) == pytest.approx(whole)
    # A long leg still reaches the set speed between two short ones.
    long_leg = timing.flown_seconds([10.0, 300.0, 10.0], [0.0, 0.0], 15, motion)
    assert long_leg == pytest.approx(timing.flown_seconds([320.0], [], 15, motion))


@pytest.mark.parametrize("centre_xs", ([0, 20], [0, 10, 20], [0, 4, 13, 20]))
def test_corridor_time_ignores_straight_through_points(centre_xs):
    strip = json.loads((Path(__file__).parent / "fixtures" / "pilot2_linear_route.json")
                       .read_text(encoding="utf-8"))
    settings = strip["settings"]
    result = plan_enterprise_strip({
        "contract_version": 2,
        "operation": "plan_enterprise_strip",
        "mapping_style": "corridor",
        "centre_line": [{"latitude_deg": 0.0, "longitude_deg": x / 111320} for x in centre_xs],
        "left_extend_m": 1,
        "right_extend_m": 1,
        "drone_profile_id": "matrice30",
        "profile_version": PROFILE_VERSION,
        "altitude_m": 100,
        "speed_m_s": 15,
        "side_overlap_ratio": settings["side_overlap_ratio"],
        "capture": {"mode": "dji_interval", "shoot_type": settings["shoot_type"],
                    "front_overlap_ratio": settings["front_overlap_ratio"]},
        "finish_action": "return_to_home",
    })
    # 20 m at 2.0 m/s2 never reaches 15 m/s: 2 x sqrt(20 / 2) s, whatever the
    # points on the line (before, a midpoint made it 15.00 s).
    assert result["dji_route"]["duration_s"] == pytest.approx(6.32, abs=0.02)


@pytest.mark.parametrize("speed", SPEEDS)
def test_waypoint_mission_time_matches_pilot2(speed):
    case = FIXTURE["waypoint"]
    positions = case["waypoints"]
    hovers = case["hovers_s"]
    _, profile = drone_profile("matrice30")
    stops = stop_allowance(speed, profile["camera"]["min_shoot_interval_s"], None, profile["aircraft"])
    stops = stops.with_hovers({index: hover for index, hover in enumerate(hovers) if hover})
    legs = [sphere.haversine_m(a, b) for a, b in zip(positions, positions[1:])]
    seconds = sum(leg / speed + stops.leg(leg, index + 1) for index, leg in enumerate(legs)) + sum(hovers)
    # Within 0.3 s; above 8 m/s the 30 m legs never reach the set speed.
    assert seconds == pytest.approx(case["durations_s"][str(speed)], abs=0.3)


if __name__ == "__main__":
    test_matrice30_profiles_carry_their_pilot2_timing()
    for value in SPEEDS:
        test_area_route_time_matches_pilot2(value)
        test_waypoint_mission_time_matches_pilot2(value)
    print("Matrice 30 timing checks passed")
