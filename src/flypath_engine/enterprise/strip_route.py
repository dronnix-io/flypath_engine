"""DJI Pilot 2 linear route (WPML mappingStrip), as Pilot 2 lays it out itself.

Rules measured from native Pilot 2 linear routes saved on an RC Plus 2
(Matrice 4E); they reproduce Pilot 2's waypoints to the millimetre:

* everything is on Pilot 2's sphere (see sphere.py);
* the passes run alongside the centre line, `left + right` extend wide: their
  count is that width divided by the pass spacing, rounded down, plus one; they
  are centred on the line and the centre line itself is not flown;
* each pass is the centre line offset sideways. At a bend, the inner side takes
  the corner where the two offset lines meet, and the outer side cuts the
  corner square (two points, each d tan(deviation / 4) from the offset corner);
  two cut points closer than MERGE_BELOW_M become the later one;
* passes end level with the line ends, without extension;
* the route starts on the rightmost pass at the first vertex of the line and
  flies the passes back and forth, from right to left;
* the first and last waypoints stop; the others are coordinated turns.
"""

import math

from shapely.geometry import LineString

from ..flight_accounting import mission_statistics
from ..planning import (
    ENGINE_VERSION, MAX_ALTITUDE_M, PlanningError,
    _ensure_finite_json, _issue, _keys, _number, _position, _version,
)
from ..precision import canonical_planning, number, result_numbers
from ..profiles import PROFILE_VERSION, drone_profile
from . import capture, sphere, timing

OPERATION = "plan_enterprise_strip"
CAPTURE_MODE = "dji_interval"
SHOOT_TYPES = ("time", "distance")
MAX_EXTEND_M = 1_000.0
MAX_ROUTE_WAYPOINTS = 4_000
MERGE_BELOW_M = 5.0    # measured between 3.8 m (merged) and 5.9 m (kept)
GIMBAL_PITCH_DEG = -90


def plan_enterprise_strip(request):
    """Return one deterministic, JSON-compatible Pilot 2 linear-route result."""
    with canonical_planning():
        return result_numbers(_plan(request))


def _plan(request):
    common = _prepare(request)
    line = common["centre_line"]
    forward, inverse = sphere.plane([p["longitude_deg"] for p in line], [p["latitude_deg"] for p in line])
    centre = [forward.transform(p["longitude_deg"], p["latitude_deg"]) for p in line]
    if LineString(centre).length <= 0:
        raise PlanningError("invalid_geometry", "The centre line has no length.", "centre_line")
    spacing = capture.line_spacing_m(common["camera"], common["altitude"], common["side_overlap"])
    photo_spacing = capture.photo_spacing_m(common["camera"], common["altitude"], common["front_overlap"])
    if spacing <= 0 or photo_spacing <= 0:
        raise PlanningError("invalid_geometry", "Overlap leaves no spacing between passes or photos.", "side_overlap_ratio")

    # Every pass has at least one waypoint per centre line point: refuse
    # before laying out passes that cannot fit.
    if pass_count(common["left"], common["right"], spacing) * len(centre) > MAX_ROUTE_WAYPOINTS:
        raise PlanningError("capacity_exceeded", "Planned route exceeds the engine waypoint capacity.", "centre_line")
    offsets = pass_offsets(common["left"], common["right"], spacing)
    check_bends(centre, offsets)
    passes = []
    for index, offset in enumerate(offsets):
        # Odd passes fly the line backwards: offset the reversed line the other
        # way, so the points come in flight order.
        points = (offset_line(centre[::-1], -offset) if index % 2
                  else offset_line(centre, offset))
        passes.append(points)
    metric_points = [point for points in passes for point in points]
    if len(metric_points) > MAX_ROUTE_WAYPOINTS:
        raise PlanningError("capacity_exceeded", "Planned route exceeds the engine waypoint capacity.", "centre_line")
    positions = []
    for x, y in metric_points:
        longitude, latitude = inverse.transform(x, y)
        positions.append({"latitude_deg": latitude, "longitude_deg": longitude})

    distance = sphere.route_distance_m(positions)
    motion = timing.own_motion(common["aircraft"])
    if motion:
        duration = timing.sphere_flown_seconds(positions, common["speed"], motion)
    else:
        duration = timing.START_HOVER_S + distance / common["speed"] + sum(
            timing.corner_seconds(common["speed"], deviation, damping)
            for deviation, damping in corners(positions))
    interval = photo_spacing / common["speed"]
    photos = capture.photo_count(common["shoot_type"], duration, distance, interval, photo_spacing)

    waypoints, strips = _route_rows(positions, passes)
    finish_recovery = common["finish"] in ("return_to_home", "return_to_first_waypoint")
    budget = common["aircraft"]["battery_safe_min"] * 60
    flight = {
        "index": 0,
        "route_start_waypoint_index": 0,
        "route_end_waypoint_index": len(positions) - 1,
        "waypoint_count": len(positions),
        "actions": [{"type": "rotate_camera", "waypoint_index": 0, "pitch_deg": GIMBAL_PITCH_DEG}],
        "route_distance_m": distance,
        "outbound_distance_m": None,
        "recovery_distance_m": None if finish_recovery else 0.0,
        "known_distance_m": distance,
        "total_distance_m": None,
        "capture_allowance_seconds": 0.0,
        "startup_wait_seconds": 0.0,
        "known_estimated_seconds": duration,
        "total_estimated_seconds": None,
        "usable_battery_seconds": budget,
        "estimates_complete": False,
        "photo_count": photos,
        "photo_count_kind": "estimate",
    }
    width = common["left"] + common["right"]
    statistics = mission_statistics([flight], LineString(centre).length * width, len(passes), len(positions))
    launch = common["launch"] or positions[0]
    legs = timing.battery_legs(
        metric_points, duration, forward.transform(launch["longitude_deg"], launch["latitude_deg"]),
        common["altitude"], common["speed"], budget)
    warnings = [_issue("travel_estimate_incomplete", "Flight time is the route only, as in DJI Pilot 2; the battery estimate adds the trips to and from it.")]
    reachable = legs is not None
    if not reachable:
        # From this takeoff point a battery cannot reach part of the route.
        # Pilot 2 resumes after a swap from wherever the pilot takes off, so
        # the route stays exportable: count the fewest batteries it needs.
        legs = []
        statistics["batteries_needed"] = timing.minimum_batteries(duration, budget)
        warnings.append(_issue("launch_too_far", timing.LAUNCH_TOO_FAR))
    else:
        statistics["batteries_needed"] = len(legs)
    if common["shoot_type"] == "time" and interval < common["camera"]["min_shoot_interval_s"]:
        warnings.append(_issue(
            "shoot_interval_below_camera_minimum",
            "The photo interval is shorter than the camera can shoot; lower the speed or the front overlap."))
    if statistics["batteries_needed"] > 1:
        warnings.append(_issue(
            "battery_swap_needed",
            "The route needs more than one battery; DJI Pilot 2 resumes it after a battery swap."))

    result = {
        "contract_version": 2,
        "engine_version": ENGINE_VERSION,
        "profile_version": PROFILE_VERSION,
        "operation": OPERATION,
        "mapping_style": "corridor",
        "drone_profile_id": common["profile_id"],
        "drone_profile_name": common["profile_name"],
        "finish_action": common["finish"],
        "route": {"waypoints": waypoints, "strips": strips},
        "flights": [flight],
        "statistics": statistics,
        "capture": {
            "mode": CAPTURE_MODE,
            "shoot_type": common["shoot_type"],
            "profile_interval_s": common["camera"]["min_shoot_interval_s"],
            "front_overlap_ratio": common["front_overlap"],
            "shot_spacing_m": photo_spacing,
            "shoot_interval_s": interval,
        },
        "dji_route": {
            "pass_spacing_m": spacing,
            "pass_count": len(passes),
            "pass_offsets_m": offsets,
            "left_extend_m": common["left"],
            "right_extend_m": common["right"],
            "distance_m": distance,
            "duration_s": duration,
            "battery_estimate": {
                "launch": launch,
                "ascent_speed_m_s": timing.ASCENT_M_S,
                "descent_speed_m_s": timing.DESCENT_M_S,
                "transit_speed_m_s": common["speed"],
                "usable_battery_seconds": budget,
                "battery_seconds": legs,
                "reachable_from_launch": reachable,
            },
        },
        "assumptions": [
            {"code": "dji_pilot2_rules", "message": "Layout, time and photos follow DJI Pilot 2's linear-route rules."},
        ],
        "warnings": warnings,
        "validation": {"export_allowed": True, "errors": []},
    }
    _ensure_finite_json(result)
    return result


def pass_count(left_m, right_m, spacing_m):
    """How many passes Pilot 2 flies: the width over the spacing, rounded
    down, plus one."""
    return int(math.floor((left_m + right_m) / spacing_m + 1e-9)) + 1


def pass_offsets(left_m, right_m, spacing_m):
    """Sideways offsets of Pilot 2's passes, left positive, in flight order
    (rightmost first)."""
    count = pass_count(left_m, right_m, spacing_m)
    middle = (left_m - right_m) / 2
    return [number(middle + (index - (count - 1) / 2) * spacing_m, 6) for index in range(count)]


def check_bends(centre, offsets):
    """Refuse a centre line whose bends the passes cannot follow.

    On the inner side of a bend the passes meet `offset * tan(deviation / 2)`
    before the corner, on both neighbouring segments. When the joins at the two
    ends of a segment need more than its length, the pass folds back on itself;
    near a reversal the join runs off without bound (kilometres away)."""
    units = [_unit(a, b) for a, b in zip(centre, centre[1:])]
    lengths = [math.dist(a, b) for a, b in zip(centre, centre[1:])]
    left = max([offset for offset in offsets if offset > 0], default=0.0)
    right = max([-offset for offset in offsets if offset < 0], default=0.0)
    cuts = [0.0] * len(centre)
    for index in range(1, len(centre) - 1):
        before, after = units[index - 1], units[index]
        cross = before[0] * after[1] - before[1] * after[0]
        deviation = math.atan2(cross, before[0] * after[0] + before[1] * after[1])
        inner = left if deviation > 0 else right
        if abs(deviation) >= math.pi - 1e-9:
            cuts[index] = math.inf
        elif inner and abs(deviation) >= 1e-12:
            cuts[index] = inner * math.tan(abs(deviation) / 2)
    for index, length in enumerate(lengths):
        if cuts[index] + cuts[index + 1] > length:
            vertex = index + 1 if cuts[index + 1] >= cuts[index] else index
            raise PlanningError(
                "invalid_geometry",
                f"The bend at centre line point {vertex + 1} is too sharp for the corridor "
                "width: the passes would fold back. Smooth the bend, lengthen the segments "
                "beside it, or narrow the corridor.",
                "centre_line")


def offset_line(centre, offset):
    """The centre polyline (plane metres) offset sideways by `offset` (left
    positive), with Pilot 2's corners."""
    units = [_unit(a, b) for a, b in zip(centre, centre[1:])]
    normals = [(-u[1], u[0]) for u in units]
    out = [_add(centre[0], (offset, normals[0]))]
    for index in range(1, len(centre) - 1):
        before, after = units[index - 1], units[index]
        cross = before[0] * after[1] - before[1] * after[0]
        deviation = math.atan2(cross, before[0] * after[0] + before[1] * after[1])
        if abs(deviation) < 1e-12:
            out.append(_add(centre[index], (offset, normals[index - 1])))
        elif (deviation > 0) == (offset > 0):
            # Inner side: where the two offset lines meet.
            cut = abs(offset) * math.tan(abs(deviation) / 2)
            out.append(_add(centre[index], (offset, normals[index - 1]), (-cut, before)))
        else:
            # Outer side: a square cut, merged into one point when short.
            cut = abs(offset) * math.tan(abs(deviation) / 4)
            first = _add(centre[index], (offset, normals[index - 1]), (cut, before))
            second = _add(centre[index], (offset, normals[index]), (-cut, after))
            out += [second] if math.dist(first, second) < MERGE_BELOW_M else [first, second]
    out.append(_add(centre[-1], (offset, normals[-1])))
    return [(number(x, 6), number(y, 6)) for x, y in out]


def corners(positions):
    """(deviation radians, damping metres) at each interior waypoint: the
    change of great-circle heading there, and Pilot 2's turn damping, a third
    of the shorter neighbouring leg up to 10 m."""
    legs = [sphere.haversine_m(a, b) for a, b in zip(positions, positions[1:])]
    out = []
    for index in range(1, len(positions) - 1):
        before = sphere.bearing_deg(positions[index - 1], positions[index])
        after = sphere.bearing_deg(positions[index], positions[index + 1])
        deviation = abs((after - before + 540) % 360 - 180)
        out.append((math.radians(deviation), timing.turn_damping_m(legs[index - 1], legs[index])))
    return out


def _unit(a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    if length <= 0:
        raise PlanningError("invalid_geometry", "The centre line repeats a point.", "centre_line")
    return dx / length, dy / length


def _add(point, *terms):
    x, y = point
    for scale, (dx, dy) in terms:
        x += scale * dx
        y += scale * dy
    return x, y


def _route_rows(positions, passes):
    rows, strips, start = [], [], 0
    for index, points in enumerate(passes):
        strips.append({"index": index, "start_waypoint_index": start, "end_waypoint_index": start + len(points) - 1})
        start += len(points)
    starts = {strip["start_waypoint_index"] for strip in strips}
    ends = {strip["end_waypoint_index"] for strip in strips}
    for index, position in enumerate(positions):
        roles = set()
        if index in starts:
            roles.add("survey_strip_start")
        if index in ends:
            roles.add("survey_strip_end")
        if index == 0:
            roles.add("route_start")
        if index == len(positions) - 1:
            roles.add("route_end")
        rows.append({"index": index, "position": position, "roles": sorted(roles)})
    return rows, strips


def _prepare(request):
    if not isinstance(request, dict):
        raise PlanningError("invalid_request", "Planning request must be an object.")
    _keys(request, {
        "contract_version", "operation", "mapping_style", "source_mission_id", "centre_line",
        "left_extend_m", "right_extend_m", "drone_profile_id", "profile_version", "altitude_m",
        "speed_m_s", "side_overlap_ratio", "capture", "finish_action", "launch",
    }, "request")
    _version(request.get("contract_version"), 2, "contract_version")
    if request.get("operation") != OPERATION:
        raise PlanningError("unsupported_operation", f"Only {OPERATION} is supported.", "operation")
    if request.get("mapping_style", "corridor") != "corridor":
        raise PlanningError("unsupported_feature", "Only corridor mapping is supported.", "mapping_style")
    _version(request.get("profile_version"), PROFILE_VERSION, "profile_version")
    profile_id = request.get("drone_profile_id")
    try:
        profile_name, profile = drone_profile(profile_id)
    except (KeyError, TypeError):
        raise PlanningError("profile_not_found", "Drone profile is not available.", "drone_profile_id") from None
    if profile.get("category") != "enterprise":
        raise PlanningError("unsupported_drone", "DJI Pilot 2 linear routes need an enterprise drone.", "drone_profile_id")
    aircraft, camera = profile["aircraft"], profile["camera"]

    altitude = _number(request.get("altitude_m"), "altitude_m", minimum=0, maximum=MAX_ALTITUDE_M, exclusive=True)
    speed = _number(request.get("speed_m_s"), "speed_m_s", minimum=0, exclusive=True)
    if not aircraft["min_speed_ms"] <= speed <= aircraft["max_speed_ms"]:
        raise PlanningError("speed_out_of_profile_range", "Speed is outside the drone profile range.", "speed_m_s")
    side = _number(request.get("side_overlap_ratio"), "side_overlap_ratio", minimum=0, maximum=1, maximum_exclusive=True)
    left = _number(request.get("left_extend_m"), "left_extend_m", minimum=0, maximum=MAX_EXTEND_M)
    right = _number(request.get("right_extend_m"), "right_extend_m", minimum=0, maximum=MAX_EXTEND_M)
    if left + right <= 0:
        raise PlanningError("invalid_geometry", "The corridor needs a width.", "left_extend_m")

    shot = request.get("capture")
    if not isinstance(shot, dict) or shot.get("mode") != CAPTURE_MODE:
        raise PlanningError("invalid_capture_mode", f"Capture mode must be {CAPTURE_MODE}.", "capture.mode")
    _keys(shot, {"mode", "shoot_type", "front_overlap_ratio"}, "capture")
    shoot_type = shot.get("shoot_type", "time")
    if shoot_type not in SHOOT_TYPES:
        raise PlanningError("invalid_shoot_type", "Shoot type must be time or distance.", "capture.shoot_type")
    front = _number(shot.get("front_overlap_ratio"), "capture.front_overlap_ratio", minimum=0, maximum=1, maximum_exclusive=True)

    finish = request.get("finish_action", "return_to_home")
    if finish not in ("return_to_home", "return_to_first_waypoint", "hover", "land"):
        raise PlanningError("invalid_finish_action", "Finish action is not supported.", "finish_action")
    launch = request.get("launch")
    if launch is not None:
        launch = _position(launch, "launch")

    line = request.get("centre_line")
    if not isinstance(line, list) or len(line) < 2:
        raise PlanningError("invalid_geometry", "The centre line needs at least two positions.", "centre_line")
    line = [_position(point, f"centre_line.{index}") for index, point in enumerate(line)]
    return {
        "profile_id": profile_id, "profile_name": profile_name, "aircraft": aircraft, "camera": camera,
        "altitude": altitude, "speed": speed, "side_overlap": side, "front_overlap": front,
        "left": left, "right": right, "shoot_type": shoot_type, "finish": finish,
        "centre_line": line, "launch": launch,
    }
