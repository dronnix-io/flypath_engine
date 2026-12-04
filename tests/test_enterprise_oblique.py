"""DJI Pilot 2 Smart Oblique area routes, matched to a route Pilot 2 saved."""

import json
import math
from pathlib import Path

import pytest

from flypath_engine import PlanningError, plan_enterprise_oblique
from flypath_engine.enterprise import sphere
from flypath_engine.enterprise.area_route import DIRECTION_CONVENTION
from flypath_engine.enterprise.oblique_route import views
from flypath_engine.profiles import PROFILE_VERSION

FIXTURE = json.loads((Path(__file__).parent / "fixtures" / "pilot2_smart_oblique_route.json").read_text(encoding="utf-8"))
LINES = json.loads((Path(__file__).parent / "fixtures" / "pilot2_smart_oblique_lines.json").read_text(encoding="utf-8"))
SHORT = {"nadir": "N", "front_left": "FL", "front_right": "FR", "back_left": "BL", "back_right": "BR"}


def request(**changes):
    settings = FIXTURE["settings"]
    value = {
        "contract_version": 2,
        "operation": "plan_enterprise_oblique",
        "mapping_style": "2d",
        "survey_area": {"exterior": FIXTURE["exterior"], "holes": []},
        "drone_profile_id": "matrice4e",
        "profile_version": PROFILE_VERSION,
        "altitude_m": settings["altitude_m"],
        "speed_m_s": settings["speed_m_s"],
        "side_overlap_ratio": settings["side_overlap_ratio"],
        "margin_m": 0,
        "direction": {"mode": "manual", "convention": DIRECTION_CONVENTION, "value_deg": settings["direction_deg"]},
        "capture": {"mode": "dji_interval", "shoot_type": "time", "front_overlap_ratio": settings["front_overlap_ratio"]},
        "finish_action": "return_to_home",
        "takeoff_reference": FIXTURE["takeoff_reference"],
        "gimbal_pitch_deg": settings["gimbal_pitch_deg"],
    }
    value.update(changes)
    return value


def test_matches_the_route_pilot2_saved():
    result = plan_enterprise_oblique(request())
    rows = result["route"]["waypoints"]
    pilot2 = FIXTURE["pilot2"]
    assert len(rows) == len(pilot2["waypoints"]) == 44
    for row, native in zip(rows, pilot2["waypoints"]):
        # Within a metre: Pilot 2's small extra oblique offset varies by route.
        assert sphere.haversine_m(row["position"], native) < 1.0
        assert [SHORT[view["view"]] for view in row["oblique_views"] or ()] == (native["views"] or [])
        assert row["speed_m_s"] == pytest.approx(native["speed_m_s"], abs=1e-4)
    assert result["dji_route"]["distance_m"] == pytest.approx(pilot2["distance_m"], rel=0.01)
    assert result["dji_route"]["duration_s"] == pytest.approx(pilot2["duration_s"], abs=6.0)


@pytest.mark.parametrize("pitch", sorted(LINES["pilot2_line_counts"], key=float))
def test_line_count_follows_the_angle_as_pilot2(pitch):
    """Steeper views reach less far to the side, so Pilot 2 adds fewer lines
    past the area; one area saved by Pilot 2 at each of its angles."""
    settings = LINES["settings"]
    result = plan_enterprise_oblique(request(
        survey_area={"exterior": LINES["exterior"], "holes": []},
        altitude_m=settings["altitude_m"], speed_m_s=settings["speed_m_s"],
        side_overlap_ratio=settings["side_overlap_ratio"],
        direction={"mode": "manual", "convention": DIRECTION_CONVENTION, "value_deg": settings["direction_deg"]},
        capture={"mode": "dji_interval", "shoot_type": "time", "front_overlap_ratio": settings["front_overlap_ratio"]},
        takeoff_reference=LINES["takeoff_reference"], gimbal_pitch_deg=float(pitch)))
    # The lines run north, so each line keeps one longitude.
    longitudes = sorted(row["position"]["longitude_deg"] for row in result["route"]["waypoints"])
    lines = 1 + sum(1 for a, b in zip(longitudes, longitudes[1:]) if b - a > 1e-4)
    assert lines == LINES["pilot2_line_counts"][pitch]


def test_backward_views_tilt_past_straight_down():
    angles = views(-45)
    assert angles["front_left"] == (-45, -45) and angles["front_right"] == (-45, 45)
    assert angles["back_right"] == (-125, -45) and angles["back_left"] == (-125, 45)
    assert views(-60)["back_left"] == (-120, 45)
    assert views(-70)["back_left"] == (-110, 45)


def test_more_views_fly_slower_and_hold_the_cycle():
    result = plan_enterprise_oblique(request())
    spacing = result["capture"]["shot_spacing_m"]
    for row in result["route"]["waypoints"]:
        if row["oblique_views"]:
            count = len(row["oblique_views"])
            assert row["speed_m_s"] == pytest.approx(min(15.0, spacing / (0.6 * count)))
            # One capture cycle covers the photo spacing.
            cycle = sum(view["stay_s"] for view in row["oblique_views"])
            assert max(cycle, 0.6 * count) == pytest.approx(spacing / row["speed_m_s"], abs=1e-6)


def test_photos_round_up_each_piece_as_pilot2_counts():
    """Pilot 2 counts each piece's photos (views x length / photo spacing)
    rounded up, then adds them (matched to its own counts, 273 and 268)."""
    result = plan_enterprise_oblique(request())
    rows = result["route"]["waypoints"]
    spacing = result["capture"]["shot_spacing_m"]
    expected = sum(
        math.ceil(len(row["oblique_views"]) * sphere.haversine_m(row["position"], after["position"]) / spacing - 1e-9)
        for row, after in zip(rows, rows[1:]) if row["oblique_views"])
    assert result["statistics"]["photo_count"] == expected


def test_reverse_starts_where_the_route_ended():
    forward = plan_enterprise_oblique(request())
    backward = plan_enterprise_oblique(request(reverse_route=True))
    end = forward["route"]["waypoints"][-1]["position"]
    start = backward["route"]["waypoints"][0]["position"]
    assert sphere.haversine_m(end, start) < 1.0
    reference = backward["dji_route"]["takeoff_reference"]
    assert sphere.haversine_m(reference, start) < 0.2


@pytest.mark.parametrize("changes, code", [
    ({"gimbal_pitch_deg": -90}, "number_out_of_range"),
    ({"gimbal_pitch_deg": -20}, "number_out_of_range"),
    ({"gimbal_pitch_deg": -85}, "number_out_of_range"),
    ({"gimbal_pitch_deg": -40}, "number_out_of_range"),
    ({"drone_profile_id": "mini4pro"}, "unsupported_drone"),
])
def test_rejects_requests_pilot2_cannot_fly(changes, code):
    with pytest.raises(PlanningError) as error:
        plan_enterprise_oblique(request(**changes))
    assert error.value.code == code


def test_an_oblique_route_one_battery_cannot_reach_warns_and_stays_exportable():
    far = dict(FIXTURE["exterior"][0], latitude_deg=FIXTURE["exterior"][0]["latitude_deg"] + 0.3)
    result = plan_enterprise_oblique(request(launch=far))
    assert result["dji_route"]["battery_estimate"]["reachable_from_launch"] is False
    assert result["statistics"]["batteries_needed"] >= 1
    assert result["validation"]["export_allowed"] is True
    assert "launch_too_far" in {warning["code"] for warning in result["warnings"]}


def test_an_oblique_route_over_capacity_is_refused_before_its_lines_are_flown(monkeypatch):
    from flypath_engine.enterprise import oblique_route
    flown = []
    monkeypatch.setattr(oblique_route._Layout, "_fly", lambda *args: flown.append(1) or [])
    with pytest.raises(PlanningError) as error:
        plan_enterprise_oblique(request(altitude_m=3, side_overlap_ratio=0.99))
    assert error.value.code == "capacity_exceeded"
    assert flown == []
