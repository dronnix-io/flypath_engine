"""DJI Pilot 2 linear routes (mappingStrip), matched to a route Pilot 2 saved."""

import json
import math
from pathlib import Path

import pytest

from flypath_engine import PlanningError, plan_enterprise_strip
from flypath_engine.enterprise import sphere
from flypath_engine.enterprise.strip_route import check_bends, corners, offset_line, pass_offsets
from flypath_engine.profiles import PROFILE_VERSION

FIXTURE = json.loads((Path(__file__).parent / "fixtures" / "pilot2_linear_route.json").read_text(encoding="utf-8"))


def request(**changes):
    settings = FIXTURE["settings"]
    value = {
        "contract_version": 2,
        "operation": "plan_enterprise_strip",
        "mapping_style": "corridor",
        "centre_line": FIXTURE["centre_line"],
        "left_extend_m": settings["left_extend_m"],
        "right_extend_m": settings["right_extend_m"],
        "drone_profile_id": "matrice4e",
        "profile_version": PROFILE_VERSION,
        "altitude_m": settings["altitude_m"],
        "speed_m_s": settings["speed_m_s"],
        "side_overlap_ratio": settings["side_overlap_ratio"],
        "capture": {"mode": "dji_interval", "shoot_type": settings["shoot_type"],
                    "front_overlap_ratio": settings["front_overlap_ratio"]},
        "finish_action": "return_to_home",
    }
    value.update(changes)
    return value


def positions(result):
    return [row["position"] for row in result["route"]["waypoints"]]


def test_matches_the_route_pilot2_saved():
    result = plan_enterprise_strip(request())
    pilot2 = FIXTURE["pilot2"]
    planned = positions(result)
    assert len(planned) == len(pilot2["waypoints"]) == 36
    # Every waypoint, in Pilot 2's order, within a centimetre.
    for point, native in zip(planned, pilot2["waypoints"]):
        assert sphere.haversine_m(point, native) < 0.01
    # Turn damping is a third of the shorter neighbouring leg, up to 10 m.
    for (_, damping), native in zip(corners(planned), pilot2["waypoints"][1:-1]):
        assert damping == pytest.approx(native["damping_m"], abs=1e-3)
    assert result["dji_route"]["distance_m"] == pytest.approx(pilot2["distance_m"], abs=0.05)
    assert result["dji_route"]["duration_s"] == pytest.approx(pilot2["duration_s"], abs=5.0)
    assert result["dji_route"]["pass_count"] == 6
    assert result["statistics"]["strip_count"] == 6


def test_passes_are_centred_and_the_centre_is_not_flown():
    assert pass_offsets(50, 50, 20) == [-50, -30, -10, 10, 30, 50]
    assert pass_offsets(50, 50, 30) == [-45, -15, 15, 45]
    assert 0 not in pass_offsets(50, 50, 30)


def test_outer_corners_are_cut_square_and_inner_corners_meet():
    centre = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0)]   # a left turn
    inner = offset_line(centre, 20)        # left side of a left turn
    outer = offset_line(centre, -20)       # right side
    assert inner == [(0, 20), (80, 20), (80, 100)]
    assert len(outer) == 4
    # The square cut sits 20 m from the corner, along the bisector.
    middle = ((outer[1][0] + outer[2][0]) / 2, (outer[1][1] + outer[2][1]) / 2)
    assert math.dist(middle, (100, 0)) == pytest.approx(20)


def test_short_square_cuts_merge_into_one_point():
    centre = [(0.0, 0.0), (100.0, 0.0), (200.0, 10.0)]    # a gentle bend
    assert len(offset_line(centre, -8)) == 3


def test_route_starts_on_the_right_pass_at_the_first_vertex():
    result = plan_enterprise_strip(request())
    first = positions(result)[0]
    line = FIXTURE["centre_line"]
    heading = sphere.bearing_deg(line[0], line[1])
    to_start = sphere.bearing_deg(line[0], first)
    assert (to_start - heading) % 360 == pytest.approx(90, abs=1)


def test_result_is_deterministic():
    assert plan_enterprise_strip(request()) == plan_enterprise_strip(request())


@pytest.mark.parametrize("changes, code", [
    ({"drone_profile_id": "mini4pro"}, "unsupported_drone"),
    ({"left_extend_m": 0, "right_extend_m": 0}, "invalid_geometry"),
    ({"centre_line": FIXTURE["centre_line"][:1]}, "invalid_geometry"),
    ({"speed_m_s": 30}, "speed_out_of_profile_range"),
])
def test_rejects_requests_pilot2_cannot_fly(changes, code):
    with pytest.raises(PlanningError) as error:
        plan_enterprise_strip(request(**changes))
    assert error.value.code == code


def _line_from_metres(points, origin=(51.05, -114.07)):
    """A centre line in degrees from plane metres (east, north) near origin."""
    lat0, lon0 = origin
    return [{"latitude_deg": lat0 + north / 111_320.0,
             "longitude_deg": lon0 + east / (111_320.0 * math.cos(math.radians(lat0)))}
            for east, north in points]


def _distance_to_line_m(point, line):
    forward, _ = sphere.plane([p["longitude_deg"] for p in line], [p["latitude_deg"] for p in line])
    x, y = forward.transform(point["longitude_deg"], point["latitude_deg"])
    ends = [forward.transform(p["longitude_deg"], p["latitude_deg"]) for p in line]
    best = math.inf
    for (ax, ay), (bx, by) in zip(ends, ends[1:]):
        dx, dy = bx - ax, by - ay
        t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)))
        best = min(best, math.hypot(x - ax - t * dx, y - ay - t * dy))
    return best


def test_rejects_a_near_reversal_instead_of_a_far_waypoint():
    # Reported: 50 m each side and a near-reversal put a waypoint 2.95 km
    # from the centre line, with export allowed.
    line = _line_from_metres([(0, 0), (500, 0), (0, 10)])
    with pytest.raises(PlanningError) as error:
        plan_enterprise_strip(request(centre_line=line, left_extend_m=50, right_extend_m=50))
    assert error.value.code == "invalid_geometry"
    assert "point 2" in error.value.message


def test_a_bend_the_passes_can_follow_stays_near_the_centre_line():
    line = _line_from_metres([(0, 0), (500, 0), (300, 300)])      # 124 degree turn
    result = plan_enterprise_strip(request(centre_line=line, left_extend_m=50, right_extend_m=50))
    assert result["validation"]["export_allowed"] is True
    # Inner joins stay on the passes; outer square cuts reach at most
    # sqrt(2) times the width from the corner.
    assert max(_distance_to_line_m(point, line) for point in positions(result)) <= 50 * math.sqrt(2) + 0.5


def test_neighbouring_inner_joins_must_fit_their_segment():
    centre = [(0.0, 0.0), (300.0, 0.0), (300.0, 60.0), (0.0, 60.0)]   # two left turns, 60 m apart
    check_bends(centre, [-20.0, 20.0])          # 20 m + 20 m of joins fit in 60 m
    with pytest.raises(PlanningError):
        check_bends(centre, [-40.0, 40.0])      # 40 m + 40 m do not
    check_bends(centre, [-40.0])                # outer side only: square cuts fit
    with pytest.raises(PlanningError):
        check_bends([(0.0, 0.0), (100.0, 0.0), (0.0, 0.0)], [-5.0, 5.0])   # full reversal


def test_a_corridor_one_battery_cannot_reach_warns_and_stays_exportable():
    far = dict(FIXTURE["centre_line"][0], latitude_deg=FIXTURE["centre_line"][0]["latitude_deg"] + 0.3)
    result = plan_enterprise_strip(request(launch=far))
    assert result["dji_route"]["battery_estimate"]["reachable_from_launch"] is False
    assert result["statistics"]["batteries_needed"] >= 1
    assert result["validation"]["export_allowed"] is True
    assert "launch_too_far" in {warning["code"] for warning in result["warnings"]}


def test_a_corridor_over_capacity_is_refused_before_its_passes_are_laid_out(monkeypatch):
    from flypath_engine.enterprise import strip_route
    laid = []
    monkeypatch.setattr(strip_route, "offset_line", lambda *args: laid.append(1))
    with pytest.raises(PlanningError) as error:
        plan_enterprise_strip(request(altitude_m=5, side_overlap_ratio=0.99,
                                      left_extend_m=500, right_extend_m=500))
    assert error.value.code == "capacity_exceeded"
    assert laid == []
