"""DJI Pilot 2 area routes (enterprise System mode), checked against a route
Pilot 2 rebuilt and saved itself."""

import json
import math
from pathlib import Path

import pytest
from pyproj import Geod

from flypath_engine import PlanningError, plan_2d, plan_enterprise_area
from flypath_engine.enterprise import DIRECTION_CONVENTION
from flypath_engine.profiles import PROFILE_VERSION

FIXTURE = json.loads((Path(__file__).parent / "fixtures" / "pilot2_area_route.json").read_text(encoding="utf-8"))
GEOD = Geod(ellps="WGS84")


def request(**changes):
    settings = FIXTURE["settings"]
    value = {
        "contract_version": 2,
        "operation": "plan_enterprise_area",
        "mapping_style": "2d",
        "survey_area": {"exterior": FIXTURE["exterior"], "holes": []},
        "drone_profile_id": "matrice4e",
        "profile_version": PROFILE_VERSION,
        "altitude_m": settings["altitude_m"],
        "speed_m_s": settings["speed_m_s"],
        "side_overlap_ratio": settings["side_overlap_ratio"],
        "margin_m": 0,
        "direction": {"mode": "manual", "convention": DIRECTION_CONVENTION, "value_deg": settings["direction_deg"]},
        "capture": {"mode": "dji_interval", "shoot_type": settings["shoot_type"],
                    "front_overlap_ratio": settings["front_overlap_ratio"]},
        "finish_action": "return_to_home",
    }
    value.update(changes)
    return value


def positions(result):
    return [(row["position"]["longitude_deg"], row["position"]["latitude_deg"]) for row in result["route"]["waypoints"]]


def test_matches_the_route_pilot2_saved():
    result = plan_enterprise_area(request())
    pilot2 = FIXTURE["pilot2"]
    native = [(point["longitude_deg"], point["latitude_deg"]) for point in pilot2["waypoints"]]
    planned = positions(result)
    assert len(planned) == len(native) == 12
    # The same points in the same order as Pilot 2, within 5 cm on its sphere:
    # it starts at the line end nearest the takeoff reference point.
    for point, other in zip(native, planned):
        assert GEOD.inv(*point, *other)[2] < 0.05
    statistics = result["statistics"]
    assert statistics["strip_count"] == 6
    # Pilot 2 stores the haversine sum on its 6371 km sphere.
    assert statistics["route_distance_m"] == pytest.approx(pilot2["distance_m"], abs=0.05)
    assert statistics["known_estimated_seconds"] == pytest.approx(pilot2["duration_s"], abs=3.0)
    assert statistics["photo_count"] == pilot2["photo_count"]
    assert result["capture"]["shoot_interval_s"] == pytest.approx(pilot2["shoot_interval_s"], abs=1e-3)
    assert result["resolved_direction"] == {"convention": DIRECTION_CONVENTION, "value_deg": 0}


def test_ground_resolution_matches_pilot2():
    from flypath_engine.profiles import drone_profile
    camera = drone_profile("matrice4e")[1]["camera"]
    gsd_cm = 100 * camera["sensor_width_mm"] / camera["focal_length_mm"] / camera["image_width_px"] * 100
    assert round(gsd_cm, 2) == FIXTURE["pilot2"]["gsd_cm"]


@pytest.mark.parametrize("bearing", [0, 30, 107, 278])
def test_lines_follow_the_dji_direction(bearing):
    """The direction is the line bearing, clockwise from true north."""
    result = plan_enterprise_area(request(direction={"mode": "manual", "convention": DIRECTION_CONVENTION, "value_deg": bearing}))
    first, second = positions(result)[:2]
    azimuth = GEOD.inv(*first, *second)[0] % 180
    assert min(abs(azimuth - bearing % 180), 180 - abs(azimuth - bearing % 180)) < 0.2
    assert result["dji_route"]["direction_deg"] == bearing


def test_lines_are_centred_in_the_area():
    result = plan_enterprise_area(request())
    longitudes = [point["longitude_deg"] for point in FIXTURE["exterior"]]
    latitude = sum(point["latitude_deg"] for point in FIXTURE["exterior"]) / len(FIXTURE["exterior"])
    lines = sorted({round(lon, 7) for lon, _ in positions(result)})
    west = GEOD.inv(min(longitudes), latitude, lines[0], latitude)[2]
    east = GEOD.inv(lines[-1], latitude, max(longitudes), latitude)[2]
    assert west == pytest.approx(east, abs=0.5)
    assert west < result["dji_route"]["line_spacing_m"]


def test_route_starts_nearest_the_takeoff_reference():
    exterior = FIXTURE["exterior"]
    corner = max(exterior, key=lambda point: point["latitude_deg"] - point["longitude_deg"])   # north-west
    result = plan_enterprise_area(request(takeoff_reference=corner))
    planned = positions(result)
    ends = [planned[0], planned[1], planned[-2], planned[-1]]
    nearest = min(ends, key=lambda end: GEOD.inv(*end, corner["longitude_deg"], corner["latitude_deg"])[2])
    assert planned[0] == nearest
    assert result["dji_route"]["takeoff_reference"] == corner


def test_route_turns_without_stopping_count():
    result = plan_enterprise_area(request())
    assert result["dji_route"]["coordinated_turns"] == len(result["route"]["waypoints"]) - 2
    assert result["flights"][0]["actions"] == [{"type": "rotate_camera", "waypoint_index": 0, "pitch_deg": -90}]


def test_automatic_direction_is_a_whole_degree():
    result = plan_enterprise_area(request(direction={"mode": "automatic", "convention": DIRECTION_CONVENTION}))
    value = result["resolved_direction"]["value_deg"]
    assert type(value) is int and 0 <= value < 180


def test_distance_capture_counts_photos_by_distance():
    result = plan_enterprise_area(request(capture={"mode": "dji_interval", "shoot_type": "distance", "front_overlap_ratio": 0.7}))
    statistics = result["statistics"]
    assert statistics["photo_count"] == math.ceil(statistics["route_distance_m"] / result["capture"]["shot_spacing_m"])


def test_pilot2_area_routes_have_no_double_grid():
    """DJI Pilot 2 offers no cross-hatch for a 2D area route."""
    with pytest.raises(PlanningError) as error:
        plan_enterprise_area(request(double_grid=True))
    assert error.value.code == "unknown_field"


def test_result_is_deterministic():
    assert plan_enterprise_area(request()) == plan_enterprise_area(request())


@pytest.mark.parametrize("changes, code", [
    ({"survey_area": {"exterior": FIXTURE["exterior"], "holes": [FIXTURE["exterior"][:3]]}}, "invalid_geometry"),
    ({"survey_area": {"parts": [{"exterior": FIXTURE["exterior"]}]}}, "invalid_geometry"),
    ({"drone_profile_id": "mini4pro"}, "unsupported_drone"),
    ({"capture": {"mode": "semi_auto"}}, "invalid_capture_mode"),
    ({"contract_version": 1}, "unsupported_version"),
    ({"speed_m_s": 40}, "speed_out_of_profile_range"),
])
def test_rejects_requests_pilot2_cannot_fly(changes, code):
    with pytest.raises(PlanningError) as error:
        plan_enterprise_area(request(**changes))
    assert error.value.code == code


def test_consumer_planning_does_not_accept_the_enterprise_operation():
    with pytest.raises(PlanningError):
        plan_2d(request())


def test_matrice_4e_flies_routes_from_0_1_to_21_m_s():
    for speed in (0.1, 21):
        result = plan_enterprise_area(request(speed_m_s=speed))
        assert result["statistics"]["known_estimated_seconds"] > 0
    for speed in (0.05, 21.5):
        with pytest.raises(PlanningError):
            plan_enterprise_area(request(speed_m_s=speed))


def test_reverse_flies_the_same_lines_from_the_other_end():
    forward = plan_enterprise_area(request())
    backward = plan_enterprise_area(request(reverse_route=True))
    assert positions(backward) == positions(forward)[::-1]
    assert backward["statistics"]["route_distance_m"] == pytest.approx(forward["statistics"]["route_distance_m"])
    assert backward["statistics"]["photo_count"] == forward["statistics"]["photo_count"]
    # The takeoff reference moves to the new start, so a Pilot 2 rebuild starts there too.
    start = backward["route"]["waypoints"][0]["position"]
    reference = backward["dji_route"]["takeoff_reference"]
    assert GEOD.inv(start["longitude_deg"], start["latitude_deg"],
                    reference["longitude_deg"], reference["latitude_deg"])[2] < 0.2
    rebuilt = plan_enterprise_area(request(takeoff_reference=reference))
    assert positions(rebuilt)[0] == pytest.approx(positions(backward)[0], abs=1e-6)
    assert backward["dji_route"]["reverse_route"] is True


def test_batteries_include_the_trips_to_and_from_the_route():
    """A route under one battery of flight time can need two once each battery
    also climbs, flies to the route, flies home and lands."""
    result = plan_enterprise_area(request(speed_m_s=1))
    statistics = result["statistics"]
    estimate = result["dji_route"]["battery_estimate"]
    budget = estimate["usable_battery_seconds"]
    assert statistics["known_estimated_seconds"] < budget
    assert statistics["batteries_needed"] == len(estimate["battery_seconds"]) == 2
    assert all(seconds <= budget + 1e-6 for seconds in estimate["battery_seconds"])
    assert "battery_swap_needed" in {warning["code"] for warning in result["warnings"]}


def test_one_battery_route_counts_its_climb_and_transit():
    result = plan_enterprise_area(request())
    estimate = result["dji_route"]["battery_estimate"]
    assert result["statistics"]["batteries_needed"] == 1
    assert estimate["battery_seconds"][0] > result["statistics"]["known_estimated_seconds"]
    assert estimate["launch"] == result["dji_route"]["takeoff_reference"]


@pytest.mark.parametrize("changes", [
    {"launch": "far"},
    {"speed_m_s": 0.1},         # reported: nine batteries with no sign of the problem
])
def test_a_route_out_of_reach_from_the_takeoff_point_stays_exportable_with_a_warning(changes):
    # Pilot 2 resumes after a battery swap from wherever the pilot takes off,
    # so the route can still be flown: warn, and count the fewest batteries.
    if changes.get("launch") == "far":
        changes = {"launch": dict(FIXTURE["exterior"][0],
                                  latitude_deg=FIXTURE["exterior"][0]["latitude_deg"] + 0.1)}
    result = plan_enterprise_area(request(**changes))
    estimate = result["dji_route"]["battery_estimate"]
    statistics = result["statistics"]
    assert estimate["reachable_from_launch"] is False and estimate["battery_seconds"] == []
    assert statistics["batteries_needed"] == math.ceil(
        statistics["known_estimated_seconds"] / estimate["usable_battery_seconds"] - 1e-9)
    assert result["validation"] == {"export_allowed": True, "errors": []}
    assert "launch_too_far" in {warning["code"] for warning in result["warnings"]}


def test_a_reachable_route_says_so():
    assert plan_enterprise_area(request())["dji_route"]["battery_estimate"]["reachable_from_launch"] is True


@pytest.mark.parametrize("direction", ["manual", "automatic"])
def test_a_route_over_capacity_is_refused_before_its_lines_are_laid_out(monkeypatch, direction):
    # Reported: the 4,000-waypoint cap ran after generating every line.
    from flypath_engine.enterprise import area_route
    cuts = []
    real = area_route.LineString
    monkeypatch.setattr(area_route, "LineString", lambda *args: cuts.append(1) or real(*args))
    changes = {"altitude_m": 5, "side_overlap_ratio": 0.99}
    if direction == "automatic":
        changes["direction"] = {"mode": "automatic", "convention": DIRECTION_CONVENTION}
    with pytest.raises(PlanningError) as error:
        plan_enterprise_area(request(**changes))
    assert error.value.code == "capacity_exceeded"
    assert cuts == []
