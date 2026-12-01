"""Waypoints per flight: 200 in DJI Fly, 2,000 for an enterprise drone."""

import copy
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from flypath_engine import PlanningError, plan_2d  # noqa: E402


def _full(drone, limit):
    request = json.loads((ROOT / "tests/fixtures/reported-mission-126-input.json").read_text())
    request = copy.deepcopy(request)
    request["capture"] = {"mode": "full_auto", "front_overlap_ratio": .7}
    request["drone_profile_id"] = drone
    request["speed_m_s"] = 8
    request["altitude_m"] = 40   # a long route: about 800 photo waypoints
    request["split"] = {"enabled": True, "requested_flights": 1, "max_waypoints_per_flight": limit}
    return request


def test_enterprise_flights_take_up_to_2000_waypoints():
    started = time.perf_counter()
    result = plan_2d(_full("matrice4e", 2000))
    assert time.perf_counter() - started < 20
    assert max(flight["waypoint_count"] for flight in result["flights"]) > 200
    assert all(flight["waypoint_count"] <= 2000 for flight in result["flights"])


def test_consumer_flights_stay_at_200_waypoints():
    try:
        plan_2d(_full("mini4pro", 2000))
    except PlanningError as exc:
        assert exc.code == "invalid_integer" or exc.field == "split.max_waypoints_per_flight", exc.as_dict()
    else:
        raise AssertionError("a consumer drone took 2000 waypoints per flight")
