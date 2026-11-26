"""DJI Pilot 2 linear routes (mappingStrip), matched to a route Pilot 2 saved."""

import json
import math
from pathlib import Path

import pytest

from flypath_engine import PlanningError, plan_enterprise_strip
from flypath_engine.enterprise import sphere
from flypath_engine.enterprise.strip_route import corners, offset_line, pass_offsets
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
