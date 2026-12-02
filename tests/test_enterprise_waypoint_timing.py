"""DJI Pilot 2 flight time for enterprise waypoint (full-auto) missions."""

import copy
import json
import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from flypath_engine import plan_2d  # noqa: E402
from flypath_engine.flight_accounting import (  # noqa: E402
    WaypointStops, heading_turn_seconds, waypoint_leg_seconds, with_heading_turns)
from flypath_engine.planning import _edge_distances  # noqa: E402

FIXTURE = json.loads((ROOT / "tests/fixtures/pilot2_waypoint_durations.json").read_text())
ROUTES = FIXTURE["routes"]


@pytest.mark.parametrize("route", ROUTES, ids=lambda route: "%s m/s" % route["speed_m_s"])
def test_waypoint_time_matches_pilot2(route):
    seconds = sum(waypoint_leg_seconds(leg, route["speed_m_s"]) for leg in route["legs_m"]) + route["hover_s"]
    # Within 1 % for 2026 routes; the 2025 Pilot 2 route is 1.7 % under.
    assert abs(seconds - route["pilot2_duration_s"]) / route["pilot2_duration_s"] < 0.02


@pytest.mark.parametrize("route", FIXTURE["turn_routes"], ids=lambda route: route["name"])
def test_heading_turns_match_pilot2(route):
    # Pilot 2 shows these durations to the second; FlyPath set every heading.
    stops = with_heading_turns(WaypointStops(route["speed_m_s"]), route["headings_deg"])
    legs = route["legs_m"]
    seconds = sum(legs) / route["speed_m_s"] + math.fsum(stops.leg(leg) for leg in legs) + route["hover_s"]
    seconds += math.fsum(stops.pauses.values())
    assert abs(seconds - route["pilot2_duration_s"]) < 1.5


def test_heading_turns_take_the_short_way_round():
    assert math.isclose(heading_turn_seconds(170, -170), 2 * math.sqrt(20 / 130))
    assert heading_turn_seconds(-45, -45) == 0
    stops = with_heading_turns(WaypointStops(5), [0, None, 90, 90, 180])
    assert stops.pauses == {4: heading_turn_seconds(90, 180)}
    assert stops.from_index(3).pauses == {1: heading_turn_seconds(90, 180)}
    assert with_heading_turns(2.5, [0, 90]) == 2.5     # replays of engines before 2.4.0


def test_short_legs_never_reach_the_set_speed():
    # 30 m at 18.5 m/s: speed up and brake the whole way, then the stop.
    assert math.isclose(waypoint_leg_seconds(30, 18.5), 2 * math.sqrt(30 / 3.8) + 1.7)
    assert math.isclose(waypoint_leg_seconds(30, 18.5), waypoint_leg_seconds(30, 21))


def _full(drone):
    request = json.loads((ROOT / "tests/fixtures/reported-mission-126-input.json").read_text())
    request = copy.deepcopy(request)
    request["capture"] = {"mode": "full_auto", "front_overlap_ratio": .7}
    request["drone_profile_id"] = drone
    request["speed_m_s"] = 8
    request["split"] = {"enabled": False, "requested_flights": 1, "max_waypoints_per_flight": 200}
    return request


def test_enterprise_full_auto_uses_pilot2_waypoint_time():
    result = plan_2d(_full("matrice4e"))
    flight, = result["flights"]
    points = [row["position"] for row in result["route"]["waypoints"]]
    edges = _edge_distances(points)
    stops = WaypointStops(8)
    expected = sum(edges) / 8 + math.fsum(stops.leg(edge) for edge in edges) + 3
    assert math.isclose(flight["known_estimated_seconds"], expected, rel_tol=1e-9)
    # Pilot 2's stops cost more than the consumer 2.5 s a photo on short legs.
    assert flight["capture_allowance_seconds"] > 2.5 * flight["photo_count"]
