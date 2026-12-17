"""DJI Pilot 2 times Waypoint missions of the Matrice 4D and 4TD, and the
short legs of the Matrice 30 and 30T, with their own values (pilot2_timing).
Checked against FlyPath 2D Waypoint missions Pilot 2 saved on an RC Plus 2
at 5 to 15 m/s, with 15 to 31 m between photo points."""

import json
from pathlib import Path

import pytest

from flypath_engine.enterprise import timing
from flypath_engine.flight_accounting import DEFAULT_MOTION, stop_allowance, waypoint_motion
from flypath_engine.profiles import drone_profile

FIXTURE = json.loads((Path(__file__).parent / "fixtures" / "pilot2_waypoint_durations_m4d_m30t.json")
                     .read_text(encoding="utf-8"))
ROUTES = FIXTURE["routes"]


def flight_seconds(route, aircraft=None):
    """The engine's time for one saved route: legs at the set speed plus each
    point's stop, hovers counted at their length."""
    _, profile = drone_profile(route["drone_profile_id"])
    speed = route["speed_m_s"]
    stops = stop_allowance(speed, profile["camera"]["min_shoot_interval_s"], None,
                           profile["aircraft"] if aircraft is None else aircraft)
    hovers = route["hover_s_at"]
    stops = stops.with_hovers({index: hover for index, hover in enumerate(hovers) if hover})
    legs = route["legs_m"]
    return sum(leg / speed + stops.leg(leg, index + 1) for index, leg in enumerate(legs)) + sum(hovers)


def test_profiles_carry_their_waypoint_timing():
    for code in ("matrice4d", "matrice4td", "matrice4td-wide", "matrice4td-ir", "matrice4td-wide-ir"):
        aircraft = drone_profile(code)[1]["aircraft"]
        assert waypoint_motion(aircraft) == (2.56, 1.59, 6.98), code
        # Waypoint values only: their area routes keep the shared laws.
        assert timing.own_motion(aircraft) is None, code
    for code in ("matrice30", "matrice30t", "matrice30t-ir"):
        aircraft = drone_profile(code)[1]["aircraft"]
        assert waypoint_motion(aircraft) == (2.0, 1.31, 7.98), code
        assert timing.own_motion(aircraft)["acceleration_m_s2"] == 2.0, code
    for code in ("matrice4e", "matrice4t", "mavic3e", "mavic3t", "matrice3d", "matrice3td"):
        assert waypoint_motion(drone_profile(code)[1]["aircraft"]) == DEFAULT_MOTION, code


@pytest.mark.parametrize("route", ROUTES, ids=[r["name"] for r in ROUTES])
def test_waypoint_mission_time_matches_pilot2(route):
    seconds = flight_seconds(route)
    # Within 1 %; the shared rule (3.8 m/s2, 1.7 s, 5.85 s) was 5 to 16 %
    # short on these missions.
    assert seconds == pytest.approx(route["pilot2_duration_s"], rel=0.01)
    shared = flight_seconds(route, aircraft={})
    assert abs(shared - route["pilot2_duration_s"]) > 3 * abs(seconds - route["pilot2_duration_s"])


if __name__ == "__main__":
    test_profiles_carry_their_waypoint_timing()
    for case in ROUTES:
        test_waypoint_mission_time_matches_pilot2(case)
    print("Matrice 4D, 4TD and 30T waypoint timing checks passed")
