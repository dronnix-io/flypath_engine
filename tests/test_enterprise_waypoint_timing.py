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
from flypath_engine.enterprise.timing import WaypointStops, waypoint_leg_seconds  # noqa: E402
from flypath_engine.planning import _edge_distances  # noqa: E402

ROUTES = json.loads((ROOT / "tests/fixtures/pilot2_waypoint_durations.json").read_text())["routes"]


@pytest.mark.parametrize("route", ROUTES, ids=lambda route: "%s m/s" % route["speed_m_s"])
def test_waypoint_time_matches_pilot2(route):
    seconds = sum(waypoint_leg_seconds(leg, route["speed_m_s"]) for leg in route["legs_m"]) + route["hover_s"]
    # Within 1 % for 2026 routes; the 2025 Pilot 2 route is 1.7 % under.
    assert abs(seconds - route["pilot2_duration_s"]) / route["pilot2_duration_s"] < 0.02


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
