"""Acceptance checks for the oblique planning boundary (grid passes, tilted camera)."""

import copy
import json
import math
from pathlib import Path
import sys

import pytest
from pyproj import Geod
from shapely import affinity
from shapely.geometry import MultiPolygon, Polygon, Point

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from flypath_engine import PlanningError, plan_2d, plan_oblique  # noqa: E402
from flypath_engine import grid  # noqa: E402
from flypath_engine.oblique import _stretched_area, _survey_area  # noqa: E402

GEOD = Geod(ellps="WGS84")
AREA = {"exterior": [
    {"latitude_deg": 51.05, "longitude_deg": -114.09},
    {"latitude_deg": 51.05, "longitude_deg": -114.087},
    {"latitude_deg": 51.0515, "longitude_deg": -114.087},
    {"latitude_deg": 51.0515, "longitude_deg": -114.09},
]}


def _request(mode="full_auto", **overrides):
    request = {
        "contract_version": 1,
        "operation": "plan_oblique",
        "mapping_style": "oblique",
        "profile_version": 1,
        "drone_profile_id": "mini4pro",
        "survey_area": copy.deepcopy(AREA),
        "altitude_m": 60,
        "speed_m_s": 5,
        "side_overlap_ratio": .7,
        "margin_m": 0,
        "direction": {"mode": "manual", "value_deg": 0},
        "capture": {"mode": mode},
        "gimbal_pitch_deg": -45,
        "turn_style": "curved",
        "finish_action": "return_to_home",
        "split": {"enabled": True, "requested_flights": 1, "max_waypoints_per_flight": 200},
    }
    if mode == "full_auto":
        request["capture"]["front_overlap_ratio"] = .8
    request.update(overrides)
    return request


def _centroid(points):
    return (sum(point["longitude_deg"] for point in points) / len(points),
            sum(point["latitude_deg"] for point in points) / len(points))


def _pass_points(result, survey_pass):
    rows = result["route"]["waypoints"]
    return [row["position"] for row in rows[survey_pass["start_waypoint_index"]:survey_pass["end_waypoint_index"] + 1]]


def test_five_passes_nadir_first_then_four_looks():
    result = plan_oblique(_request())
    passes = result["oblique"]["passes"]
    assert [p["kind"] for p in passes] == ["nadir", "forward", "right", "back", "left"]
    assert passes[0]["gimbal_pitch_deg"] == -90 and passes[0]["heading_deg"] is None
    assert all(p["gimbal_pitch_deg"] == -45 for p in passes[1:])
    looks = [p["look_bearing_deg"] for p in passes[1:]]
    assert [(look - looks[0]) % 360 for look in looks] == [0, 90, 180, 270]
    assert result["operation"] == "plan_oblique" and result["mapping_style"] == "oblique"
    assert result["engine_version"] == "2.5.1"
    assert result["validation"]["export_allowed"] is True
    json.dumps(result)


def test_without_nadir_only_four_oblique_passes():
    result = plan_oblique(_request(include_nadir=False))
    assert [p["kind"] for p in result["oblique"]["passes"]] == ["forward", "right", "back", "left"]
    assert all(row["heading_deg"] is not None for row in result["route"]["waypoints"])


def test_pitch_is_user_defined_and_drives_offset_and_slant():
    for pitch in (-30, -45, -60, -75):
        oblique = plan_oblique(_request(gimbal_pitch_deg=pitch))["oblique"]
        tilt = math.radians(90 + pitch)
        assert oblique["gimbal_pitch_deg"] == pitch
        assert oblique["offset_m"] == pytest.approx(60 * math.tan(tilt))
        assert oblique["slant_distance_m"] == pytest.approx(60 / math.cos(tilt))


@pytest.mark.parametrize("pitch", [-90, -86, -19, 0, 10])
def test_pitch_outside_range_fails(pitch):
    with pytest.raises(PlanningError) as error:
        plan_oblique(_request(gimbal_pitch_deg=pitch))
    assert error.value.code == "number_out_of_range" and error.value.field == "gimbal_pitch_deg"


def test_each_oblique_pass_moves_against_its_look_by_the_offset():
    result = plan_oblique(_request(direction={"mode": "manual", "value_deg": 0}))
    area_lon, area_lat = _centroid(AREA["exterior"])
    nadir = result["oblique"]["passes"][0]
    nadir_lon, nadir_lat = _centroid(_pass_points(result, nadir))
    for survey_pass in result["oblique"]["passes"][1:]:
        lon, lat = _centroid(_pass_points(result, survey_pass))
        azimuth, _back, distance = GEOD.inv(nadir_lon, nadir_lat, lon, lat)
        # The pass sits behind the camera: opposite the heading, by the offset.
        assert abs(((azimuth - survey_pass["heading_deg"]) % 360) - 180) < 8
        assert distance == pytest.approx(result["oblique"]["offset_m"], rel=.25)
    assert GEOD.inv(area_lon, area_lat, nadir_lon, nadir_lat)[2] < 15


def test_waypoints_carry_pass_heading_and_flights_tilt_the_camera(result=None):
    result = result or plan_oblique(_request())
    rows = result["route"]["waypoints"]
    for index, survey_pass in enumerate(result["oblique"]["passes"]):
        span = rows[survey_pass["start_waypoint_index"]:survey_pass["end_waypoint_index"] + 1]
        assert {row["pass_index"] for row in span} == {index}
        assert {row["heading_deg"] for row in span} == {survey_pass["heading_deg"]}
        assert "pass_start" in span[0]["roles"] and "pass_end" in span[-1]["roles"]
    passes = result["oblique"]["passes"]
    starts = {survey_pass["start_waypoint_index"]: survey_pass for survey_pass in passes}
    for flight in result["flights"]:
        start, end = flight["route_start_waypoint_index"], flight["route_end_waypoint_index"]
        pitch = passes[rows[start]["pass_index"]]["gimbal_pitch_deg"]
        assert flight["actions"][0] == {"type": "rotate_camera", "waypoint_index": start, "pitch_deg": pitch}
        assert flight["actions"][1]["type"] == "hover"
        # A flight that runs on into the next pass turns the camera and hovers
        # at that pass's first waypoint, before its photo.
        for index in starts:
            if start < index <= end:
                at = [action for action in flight["actions"] if action["waypoint_index"] == index]
                assert at == [{"type": "rotate_camera", "waypoint_index": index,
                               "pitch_deg": starts[index]["gimbal_pitch_deg"]},
                              {"type": "hover", "waypoint_index": index, "duration_s": 3.0},
                              {"type": "take_photo", "waypoint_index": index}]
        photos = [action for action in flight["actions"] if action["type"] == "take_photo"]
        assert len(photos) == flight["waypoint_count"]


COMBINED = {"enabled": True, "requested_flights": 1, "max_waypoints_per_flight": 200, "combine_passes": True}


def test_flights_carry_whole_passes_while_the_battery_lasts():
    """split.combine_passes (engine 2.4.0): a flight carries whole passes, as
    many in a row as one battery allows. Without it every pass flies on its
    own, as before 2.4.0."""
    result = plan_oblique(_request(pattern="fast", split=COMBINED))
    passes = result["oblique"]["passes"]
    rows = result["route"]["waypoints"]
    assert len(result["flights"]) < len(passes)
    usable = result["flights"][0]["usable_battery_seconds"]
    for flight in result["flights"]:
        assert flight["known_estimated_seconds"] <= usable
        assert "pass_start" in rows[flight["route_start_waypoint_index"]]["roles"]
        assert "pass_end" in rows[flight["route_end_waypoint_index"]]["roles"]
    # Inside a flight, each later pass starts with a camera turn and a hover.
    test_waypoints_carry_pass_heading_and_flights_tilt_the_camera(result)
    # A pass too long for one battery is still cut into its own flights.
    long = plan_oblique(_request(pattern="fast", altitude_m=30, split=COMBINED))
    rows = long["route"]["waypoints"]
    assert any(rows[flight["route_start_waypoint_index"]]["pass_index"]
               == rows[flight["route_end_waypoint_index"]]["pass_index"]
               and "pass_start" not in rows[flight["route_start_waypoint_index"]]["roles"]
               for flight in long["flights"])
    for each_pass in (plan_oblique(_request(pattern="fast")),
                      plan_oblique(_request(pattern="fast"), engine_version="2.3.0")):
        rows = each_pass["route"]["waypoints"]
        assert len(each_pass["flights"]) >= len(passes)
        assert all(rows[flight["route_start_waypoint_index"]]["pass_index"]
                   == rows[flight["route_end_waypoint_index"]]["pass_index"] for flight in each_pass["flights"])
    with pytest.raises(PlanningError) as error:
        plan_oblique(_request(pattern="fast", split=COMBINED), engine_version="2.3.0")
    assert error.value.code == "unsupported_feature"
    with pytest.raises(PlanningError) as error:
        plan_oblique(_request(split=dict(COMBINED, combine_passes=1)))
    assert error.value.code == "invalid_split"


def test_flights_follow_each_other_and_cover_the_route():
    result = plan_oblique(_request(split={"enabled": True, "requested_flights": 1, "max_waypoints_per_flight": 40}))
    rows = result["route"]["waypoints"]
    flights = result["flights"]
    assert flights[0]["route_start_waypoint_index"] == 0
    assert flights[-1]["route_end_waypoint_index"] == len(rows) - 1
    for previous, flight in zip(flights, flights[1:]):
        start = flight["route_start_waypoint_index"]
        if start == previous["route_end_waypoint_index"] + 1:
            assert "pass_start" in rows[start]["roles"]
        else:
            assert start == previous["route_end_waypoint_index"]
    assert all(flight["waypoint_count"] <= 40 for flight in flights)
    assert len(flights) > 5
    assert result["statistics"]["battery_count"] == len(flights)
    # A seam inside a pass is photographed by both of its flights, as in plan_2d.
    seams = sum(flight["route_start_waypoint_index"] == previous["route_end_waypoint_index"]
                for previous, flight in zip(flights, flights[1:]))
    assert result["statistics"]["photo_count"] == len(rows) + seams


def test_requested_flights_beyond_passes_adds_flights():
    result = plan_oblique(_request(split={"enabled": True, "requested_flights": 8, "max_waypoints_per_flight": 200}))
    assert len(result["flights"]) == 8


def test_unsplit_pass_over_the_waypoint_limit_needs_splitting():
    result = plan_oblique(_request(split={"enabled": False, "max_waypoints_per_flight": 30}))
    codes = [error["code"] for error in result["validation"]["errors"]]
    assert codes == ["splitting_required_waypoint_limit"]
    assert len(result["flights"]) == 5


def test_semi_auto_uses_speed_and_interval_and_estimates_photos():
    result = plan_oblique(_request("semi_auto"))
    assert result["capture"]["mode"] == "semi_auto"
    assert result["statistics"]["photo_count_kind"] == "estimate"
    for flight in result["flights"]:
        # The camera turns at the flight's start and at each later pass in it.
        assert {action["type"] for action in flight["actions"]} == {"rotate_camera"}
        assert flight["actions"][0]["waypoint_index"] == flight["route_start_waypoint_index"]


def test_oblique_spacing_uses_the_slant_distance():
    result = plan_oblique(_request())
    nadir, forward = result["oblique"]["passes"][:2]
    ratio = result["oblique"]["slant_distance_m"] / 60
    assert forward["line_spacing_m"] == pytest.approx(nadir["line_spacing_m"] * ratio)
    assert forward["shot_spacing_m"] == pytest.approx(nadir["shot_spacing_m"] * ratio)


def test_nadir_pass_matches_plan_2d():
    oblique = plan_oblique(_request(split={"enabled": False, "max_waypoints_per_flight": 200}))
    request = _request(split={"enabled": False, "requested_flights": 1, "max_waypoints_per_flight": 200})
    for key in ("gimbal_pitch_deg",):
        request.pop(key)
    request.update(operation="plan_2d", mapping_style="2d")
    flat = plan_2d(request)
    nadir = oblique["oblique"]["passes"][0]
    assert _pass_points(oblique, nadir) == [row["position"] for row in flat["route"]["waypoints"]]


def test_deterministic():
    assert plan_oblique(_request()) == plan_oblique(_request())


@pytest.mark.parametrize("overrides, code, field", [
    ({"terrain_follow": True}, "unsupported_feature", "terrain_follow"),
    ({"include_nadir": "yes"}, "invalid_boolean", "include_nadir"),
    ({"mapping_style": "2d"}, "unsupported_feature", "mapping_style"),
    ({"operation": "plan_2d"}, "unsupported_operation", "operation"),
    ({"cross_hatch": True}, "unknown_field", "request.cross_hatch"),
    ({"reverse_route": 1}, "invalid_boolean", "reverse_route"),
    ({"locations": {"per_flight": [{}]}}, "unsupported_feature", "locations.per_flight"),
])
def test_invalid_requests_fail(overrides, code, field):
    with pytest.raises(PlanningError) as error:
        plan_oblique(_request(**overrides))
    assert (error.value.code, error.value.field) == (code, field)


def test_fast_pattern_flies_two_crossing_grids_facing_along_the_lines():
    result = plan_oblique(_request(pattern="fast", include_nadir=False))
    oblique = result["oblique"]
    assert oblique["pattern"] == "fast"
    passes = oblique["passes"]
    assert [p["kind"] for p in passes] == ["grid", "cross_grid"]
    assert (passes[1]["grid_direction_deg"] - passes[0]["grid_direction_deg"]) % 180 == 90
    assert all(p["heading_deg"] is None and p["look_bearing_deg"] is None for p in passes)
    assert all(row["heading_deg"] is None for row in result["route"]["waypoints"])
    for flight in result["flights"]:
        assert flight["actions"][0]["pitch_deg"] == -45
    assert result["validation"]["export_allowed"] is True


def test_fast_pattern_lines_reach_past_the_area_by_the_offset():
    # Direction 0 flies north-south lines, so the grid reaches past the area
    # to the north and south by about the offset, not to the east and west.
    result = plan_oblique(_request(pattern="fast", include_nadir=False))
    grid = result["oblique"]["passes"][0]
    latitudes = [point["latitude_deg"] for point in _pass_points(result, grid)]
    south = GEOD.inv(-114.0885, min(latitudes), -114.0885, 51.05)[2]
    north = GEOD.inv(-114.0885, 51.0515, -114.0885, max(latitudes))[2]
    offset = result["oblique"]["offset_m"]
    assert south == pytest.approx(offset, abs=10) and north == pytest.approx(offset, abs=10)


def test_fast_sweep_is_continuous_for_a_thin_rectangle():
    area = {"exterior": [
        {"latitude_deg": 51, "longitude_deg": -114},
        {"latitude_deg": 51, "longitude_deg": -113.998},
        {"latitude_deg": 51.000009, "longitude_deg": -113.998},
        {"latitude_deg": 51.000009, "longitude_deg": -114},
    ]}
    swept, _ = grid._metric_polygon(_stretched_area(area, 0, 60))
    source, _ = grid._metric_polygon(area)
    assert swept.geom_type == "Polygon"
    assert swept.area == pytest.approx(source.area + 120 * (source.bounds[2] - source.bounds[0]), rel=.02)


def test_fast_sweep_preserves_holes_concavity_and_separate_parts():
    metric, inverse = grid._metric_polygon(AREA)
    x, y = metric.centroid.x, metric.centroid.y
    shell = Polygon([(0, 0), (12, 0), (12, 12), (0, 12)],
                    holes=[[(4, 4), (8, 4), (8, 8), (4, 8)]])
    concave = Polygon([(20, 0), (32, 0), (32, 12), (30, 12),
                       (30, 3), (22, 3), (22, 12), (20, 12)])
    source = affinity.translate(MultiPolygon([shell, concave]), xoff=x, yoff=y)
    result, _ = grid._metric_polygon(_stretched_area(_survey_area(source, inverse), 90, 1))
    assert result.geom_type == "MultiPolygon" and len(result.geoms) == 2
    assert not result.contains(Point(x + 6, y + 6))  # Hole survives the horizontal sweep.
    assert not result.contains(Point(x + 26, y + 8))  # Concave gap stays open.
    for shift in (-1, -.37, 0, .42, 1):
        assert result.buffer(.001).covers(affinity.translate(source, xoff=shift))


@pytest.mark.parametrize("pattern", ["full", "fast"])
@pytest.mark.parametrize("direction", [{"mode": "automatic"}, {"mode": "manual", "value_deg": 0}])
def test_narrow_oblique_area_plans(pattern, direction):
    area = {"exterior": [
        {"latitude_deg": 51, "longitude_deg": -114},
        {"latitude_deg": 51, "longitude_deg": -113.9996},
        {"latitude_deg": 51.0008, "longitude_deg": -113.9996},
        {"latitude_deg": 51.0008, "longitude_deg": -114},
    ]}
    result = plan_oblique(_request(survey_area=area, direction=direction,
                                   gimbal_pitch_deg=-20, pattern=pattern, include_nadir=False))
    assert result["route"]["waypoints"]
    assert len(result["oblique"]["passes"]) == (2 if pattern == "fast" else 4)
    assert result["validation"]["export_allowed"] is True


def test_fast_140_replay_matches_frozen_result():
    fixture = json.loads((ROOT / "tests/fixtures/oblique-fast-1.4.0.json").read_text())
    request, expected = fixture["request"], fixture["result"]
    assert request["direction"]["mode"] == "automatic" and request["reverse_route"] is True
    assert plan_oblique(request, engine_version="1.4.0") == expected
    current = plan_oblique(request)
    assert current["engine_version"] == "2.5.1"
    assert current["contract_version"] == expected["contract_version"] == 1
    # Results saved by each earlier contract release still replay.
    for version in ("1.4.1", "2.0.0", "2.1.0", "2.4.0", "2.4.1", "2.5.0"):
        assert plan_oblique(request, engine_version=version)["route"] == current["route"]
    for version in ("1.3.0", "", 1, []):
        with pytest.raises(PlanningError) as error:
            plan_oblique(request, engine_version=version)
        assert (error.value.code, error.value.field) == ("unsupported_version", "engine_version")


@pytest.mark.parametrize("contract", (1, 2))
def test_results_saved_by_recent_releases_replay(contract):
    # An oblique result saved by each release with the stop rule replays under
    # both contracts; 2.5.0 had dropped out of the accepted versions.
    request = _request(contract_version=contract)
    current = plan_oblique(request)
    for version in ("2.4.0", "2.4.1", "2.5.0", "2.5.1"):
        replay = plan_oblique(copy.deepcopy(request), engine_version=version)
        assert replay["engine_version"] == version
        assert replay["route"] == current["route"], version


def test_fast_pattern_takes_less_flying_than_full():
    assert [p["kind"] for p in plan_oblique(_request(pattern="fast"))["oblique"]["passes"]] == [
        "nadir", "grid", "cross_grid"]
    fast = plan_oblique(_request(pattern="fast", include_nadir=False))
    full = plan_oblique(_request(pattern="full", include_nadir=False))
    assert fast["statistics"]["known_distance_m"] < .8 * full["statistics"]["known_distance_m"]
    assert fast["statistics"]["photo_count"] < full["statistics"]["photo_count"]


def test_full_is_the_default_pattern_and_others_fail():
    assert plan_oblique(_request())["oblique"]["pattern"] == "full"
    with pytest.raises(PlanningError) as error:
        plan_oblique(_request(pattern="smart"))
    assert (error.value.code, error.value.field) == ("invalid_pattern", "pattern")


@pytest.mark.parametrize("pattern", ["full", "fast"])
def test_reverse_route_flies_each_pass_from_its_other_end(pattern):
    forward = plan_oblique(_request(pattern=pattern))
    reverse = plan_oblique(_request(pattern=pattern, reverse_route=True))
    assert reverse["oblique"]["reverse_route"] is True
    assert [p["kind"] for p in reverse["oblique"]["passes"]] == [p["kind"] for p in forward["oblique"]["passes"]]
    for ahead, back in zip(forward["oblique"]["passes"], reverse["oblique"]["passes"]):
        assert _pass_points(reverse, back) == list(reversed(_pass_points(forward, ahead)))
        assert back["heading_deg"] == ahead["heading_deg"]
    assert reverse["statistics"]["waypoint_count"] == forward["statistics"]["waypoint_count"]
    assert reverse["validation"]["export_allowed"] is True
