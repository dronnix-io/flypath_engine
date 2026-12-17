"""DJI Pilot 2 area route (WPML mapping2d), as Pilot 2 lays it out itself.

Rules measured from native Pilot 2 area routes saved on an RC Plus 2:

* the route direction is the flight-line bearing, clockwise from true north;
* line spacing comes from the camera footprint and the side overlap;
* the number of lines is the polygon width across the lines divided by the
  spacing, rounded down, and the lines are centred in the polygon;
* lengths are on Pilot 2's sphere (see sphere.py): the plane, the spacing and
  the stored route distance;
* every line runs from polygon edge to polygon edge;
* the first and last waypoints stop, every other waypoint is a coordinated
  turn, and the photo interval runs from the first to the last waypoint.

Pilot 2 starts at the line end nearest the route's takeoff reference point
(WPML takeOffRefPoint), and flies the first line from there. Without one in the
request, the reference is the mean of the polygon vertices to 6 decimals, which
is what FlyPath writes. A reversed route flies the same lines from the other
end and moves the takeoff reference to its new start, so a Pilot 2 rebuild
starts there too.
"""

import math

from shapely import affinity
from shapely.geometry import LineString, Polygon
from shapely.ops import transform

from ..flight_accounting import mission_statistics
from ..measurements import survey_area_m2
from ..planning import (
    ENGINE_VERSION, MAX_ALTITUDE_M, MAX_MARGIN_M, PlanningError,
    _ensure_finite_json, _issue, _keys, _number, _optional_bool, _position, _version,
)
from ..precision import canonical_planning, geometry, number, result_numbers
from ..profiles import PROFILE_VERSION, drone_profile
from . import capture, sphere, timing

OPERATION = "plan_enterprise_area"
CAPTURE_MODE = "dji_interval"
DIRECTION_CONVENTION = "dji_clockwise_from_true_north"
SHOOT_TYPES = ("time", "distance")
MAX_ROUTE_WAYPOINTS = 4_000
GIMBAL_PITCH_DEG = -90


def plan_enterprise_area(request):
    """Return one deterministic, JSON-compatible Pilot 2 area-route result."""
    with canonical_planning():
        return result_numbers(_plan(request))


def _plan(request):
    common = _prepare(request)
    metric, forward, inverse = _metric(common["exterior"], common["margin"])
    reference = common["takeoff_reference"] or {
        "latitude_deg": round(sum(p["latitude_deg"] for p in common["exterior"]) / len(common["exterior"]), 6),
        "longitude_deg": round(sum(p["longitude_deg"] for p in common["exterior"]) / len(common["exterior"]), 6),
    }
    start_near = forward.transform(reference["longitude_deg"], reference["latitude_deg"])
    spacing = capture.line_spacing_m(common["camera"], common["altitude"], common["side_overlap"])
    photo_spacing = capture.photo_spacing_m(common["camera"], common["altitude"], common["front_overlap"])
    if spacing <= 0 or photo_spacing <= 0:
        raise PlanningError("invalid_geometry", "Overlap leaves no spacing between lines or photos.", "side_overlap_ratio")
    if common["automatic"]:
        direction = _best_direction(metric, spacing, common, start_near)
    else:
        direction = common["direction"]

    lines = _start_near(_layout(metric, direction, spacing), start_near)
    if common["reverse"]:
        lines = [line[::-1] for line in reversed(lines)]
    metric_points = [point for line in lines for point in line]
    if len(metric_points) > MAX_ROUTE_WAYPOINTS:
        raise _capacity_error()
    positions = []
    for x, y in metric_points:
        longitude, latitude = inverse.transform(x, y)
        positions.append({"latitude_deg": latitude, "longitude_deg": longitude})

    if common["reverse"]:
        # Pilot 2 starts at the line end nearest the takeoff reference point.
        reference = {"latitude_deg": round(positions[0]["latitude_deg"], 6),
                     "longitude_deg": round(positions[0]["longitude_deg"], 6)}

    distance = sphere.route_distance_m(positions)
    turns = max(0, len(positions) - 2)
    motion = timing.own_motion(common["aircraft"])
    duration = (timing.sphere_flown_seconds(positions, common["speed"], motion) if motion
                else timing.route_seconds(distance, common["speed"], turns))
    interval = photo_spacing / common["speed"]
    photos = capture.photo_count(common["shoot_type"], duration, distance, interval, photo_spacing)

    waypoints, strips = _route_rows(positions, lines)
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
    statistics = mission_statistics([flight], survey_area_m2({"exterior": common["exterior"]}),
                                    len(strips), len(positions))
    # Batteries: each one also climbs, flies to the route, flies home and lands.
    launch = common["launch"] or reference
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
        "mapping_style": "2d",
        "drone_profile_id": common["profile_id"],
        "drone_profile_name": common["profile_name"],
        "resolved_direction": {"convention": DIRECTION_CONVENTION, "value_deg": direction},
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
            "direction_deg": direction,
            "line_spacing_m": spacing,
            "line_count": len(lines),
            "distance_m": distance,
            "duration_s": duration,
            "coordinated_turns": turns,
            "takeoff_reference": reference,
            "reverse_route": common["reverse"],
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
            {"code": "dji_pilot2_rules", "message": "Layout, time and photos follow DJI Pilot 2's area-route rules."},
            {"code": "start_near_takeoff_reference", "message": "The route starts at the line end nearest the takeoff reference point, as in DJI Pilot 2."},
        ],
        "warnings": warnings,
        "validation": {"export_allowed": True, "errors": []},
    }
    _ensure_finite_json(result)
    return result


def _prepare(request):
    if not isinstance(request, dict):
        raise PlanningError("invalid_request", "Planning request must be an object.")
    _keys(request, {
        "contract_version", "operation", "mapping_style", "source_mission_id", "survey_area",
        "drone_profile_id", "profile_version", "altitude_m", "speed_m_s", "side_overlap_ratio",
        "margin_m", "direction", "capture", "finish_action", "takeoff_reference",
        "reverse_route", "launch",
    }, "request")
    _version(request.get("contract_version"), 2, "contract_version")
    if request.get("operation") != OPERATION:
        raise PlanningError("unsupported_operation", f"Only {OPERATION} is supported.", "operation")
    if request.get("mapping_style", "2d") != "2d":
        raise PlanningError("unsupported_feature", "Only 2d mapping is supported.", "mapping_style")
    _version(request.get("profile_version"), PROFILE_VERSION, "profile_version")
    profile_id = request.get("drone_profile_id")
    try:
        profile_name, profile = drone_profile(profile_id)
    except (KeyError, TypeError):
        raise PlanningError("profile_not_found", "Drone profile is not available.", "drone_profile_id") from None
    if profile.get("category") != "enterprise":
        raise PlanningError("unsupported_drone", "DJI Pilot 2 area routes need an enterprise drone.", "drone_profile_id")
    aircraft, camera = profile["aircraft"], profile["camera"]

    altitude = _number(request.get("altitude_m"), "altitude_m", minimum=0, maximum=MAX_ALTITUDE_M, exclusive=True)
    speed = _number(request.get("speed_m_s"), "speed_m_s", minimum=0, exclusive=True)
    if not aircraft["min_speed_ms"] <= speed <= aircraft["max_speed_ms"]:
        raise PlanningError("speed_out_of_profile_range", "Speed is outside the drone profile range.", "speed_m_s")
    side = _number(request.get("side_overlap_ratio"), "side_overlap_ratio", minimum=0, maximum=1, maximum_exclusive=True)
    margin = _number(request.get("margin_m", 0), "margin_m", minimum=0, maximum=MAX_MARGIN_M)

    shot = request.get("capture")
    if not isinstance(shot, dict) or shot.get("mode") != CAPTURE_MODE:
        raise PlanningError("invalid_capture_mode", f"Capture mode must be {CAPTURE_MODE}.", "capture.mode")
    _keys(shot, {"mode", "shoot_type", "front_overlap_ratio"}, "capture")
    shoot_type = shot.get("shoot_type", "time")
    if shoot_type not in SHOOT_TYPES:
        raise PlanningError("invalid_shoot_type", "Shoot type must be time or distance.", "capture.shoot_type")
    front = _number(shot.get("front_overlap_ratio"), "capture.front_overlap_ratio", minimum=0, maximum=1, maximum_exclusive=True)

    direction = request.get("direction")
    if not isinstance(direction, dict) or direction.get("mode") not in ("manual", "automatic"):
        raise PlanningError("invalid_direction", "Direction mode must be manual or automatic.", "direction.mode")
    _keys(direction, {"mode", "convention", "value_deg"}, "direction")
    if direction.get("convention", DIRECTION_CONVENTION) != DIRECTION_CONVENTION:
        raise PlanningError("unsupported_direction_convention", "Direction convention is not supported.", "direction.convention")
    automatic = direction["mode"] == "automatic"
    bearing = None
    if not automatic:
        # Pilot 2 stores whole degrees.
        bearing = int(math.floor(_number(direction.get("value_deg"), "direction.value_deg") + .5)) % 360

    finish = request.get("finish_action", "return_to_home")
    if finish not in ("return_to_home", "return_to_first_waypoint", "hover", "land"):
        raise PlanningError("invalid_finish_action", "Finish action is not supported.", "finish_action")
    reverse = _optional_bool(request.get("reverse_route", False), "reverse_route")
    launch = request.get("launch")
    if launch is not None:
        launch = _position(launch, "launch")
    reference = request.get("takeoff_reference")
    if reference is not None:
        reference = _position(reference, "takeoff_reference")

    area = request.get("survey_area")
    if not isinstance(area, dict) or "parts" in area or area.get("holes"):
        raise PlanningError("invalid_geometry", "A DJI Pilot 2 area route takes one polygon without holes.", "survey_area")
    _keys(area, {"exterior", "holes"}, "survey_area")
    exterior = area.get("exterior")
    if not isinstance(exterior, list) or len(exterior) < 3:
        raise PlanningError("invalid_geometry", "Polygon ring needs at least three positions.", "survey_area.exterior")
    exterior = [_position(point, f"survey_area.exterior.{index}") for index, point in enumerate(exterior)]
    return {
        "profile_id": profile_id, "profile_name": profile_name, "aircraft": aircraft, "camera": camera,
        "altitude": altitude, "speed": speed, "side_overlap": side, "front_overlap": front,
        "margin": margin, "shoot_type": shoot_type, "automatic": automatic, "direction": bearing,
        "finish": finish, "exterior": exterior,
        "takeoff_reference": reference, "reverse": reverse, "launch": launch,
    }


def _metric(exterior, margin):
    """The polygon in metres on a true-north plane of Pilot 2's sphere,
    centred on the area."""
    longitudes = [point["longitude_deg"] for point in exterior]
    latitudes = [point["latitude_deg"] for point in exterior]
    if max(longitudes) - min(longitudes) > 180:
        raise PlanningError("invalid_geometry", "The survey area cannot cross the antimeridian.", "survey_area")
    forward, inverse = sphere.plane(longitudes, latitudes)
    polygon = Polygon(zip(longitudes, latitudes))
    if polygon.is_empty or not polygon.is_valid:
        raise PlanningError("invalid_geometry", "Survey area must be a valid polygon.", "survey_area")
    metric = geometry(transform(forward.transform, polygon))
    if margin:
        metric = geometry(metric.buffer(margin, quad_segs=8))
    if metric.is_empty or metric.area <= 0:
        raise PlanningError("invalid_geometry", "Survey area became empty.", "survey_area")
    return metric, forward, inverse


def _layout(metric, bearing_deg, spacing):
    """Pilot 2's flight lines for one direction, as [(start, end)] in metres.

    In the turned frame x runs across the lines (left to right of the
    direction) and y along them."""
    turned = affinity.rotate(metric, bearing_deg, origin=(0, 0))
    min_x, min_y, max_x, max_y = turned.bounds
    width = max_x - min_x
    count = max(1, math.floor(width / spacing + 1e-9))
    # Two waypoints a line: refuse before laying out lines that cannot fit.
    if 2 * count > MAX_ROUTE_WAYPOINTS:
        raise _capacity_error()
    inset = (width - (count - 1) * spacing) / 2
    lines = []
    for index in range(count):
        x = number(min_x + inset + index * spacing, 6)
        cut = turned.intersection(LineString([(x, min_y - 1), (x, max_y + 1)]))
        if cut.is_empty:
            continue
        _, low, _, high = cut.bounds
        lines.append(((x, low), (x, high)) if len(lines) % 2 == 0 else ((x, high), (x, low)))
    if not lines:
        raise PlanningError("invalid_geometry", "The survey area is too small for a flight line.", "survey_area")
    angle = math.radians(bearing_deg)
    cos, sin = math.cos(angle), math.sin(angle)
    # Undo the turn: x = across*cos + along*sin, y = -across*sin + along*cos.
    return [tuple((number(a * cos + b * sin, 6), number(-a * sin + b * cos, 6)) for a, b in line)
            for line in lines]


def _orders(lines):
    """The four ways to fly the same lines: from either side, starting either way."""
    options = [lines, lines[::-1]]
    return options + [[line[::-1] for line in option] for option in options]


def _start_near(lines, point):
    """The order that starts at the line end nearest `point`, as Pilot 2 does
    with its takeoff reference point."""
    return min(_orders(lines), key=lambda option: math.dist(option[0][0], point))


def _route_length(lines):
    points = [point for line in lines for point in line]
    return sum(math.dist(points[index], points[index + 1]) for index in range(len(points) - 1)), len(points)


def _best_direction(metric, spacing, common, start_near):
    """Whole-degree direction with the shortest Pilot 2 flight time. A
    direction with more lines than the waypoint capacity is skipped without
    laying it out; capacity_exceeded when every direction is."""
    def seconds(bearing):
        try:
            lines = _layout(metric, bearing, spacing)
        except PlanningError as error:
            if error.code != "capacity_exceeded":
                raise
            return math.inf
        ordered = _start_near(lines, start_near)
        motion = timing.own_motion(common["aircraft"])
        if motion:
            return timing.plane_flown_seconds([point for line in ordered for point in line],
                                              common["speed"], motion)
        length, count = _route_length(ordered)
        return timing.route_seconds(length, common["speed"], max(0, count - 2))
    coarse = min(range(0, 180, 5), key=lambda bearing: (seconds(bearing), bearing))
    fine = sorted({(coarse + step) % 180 for step in range(-4, 5)})
    best = min(fine, key=lambda bearing: (seconds(bearing), bearing))
    if seconds(best) == math.inf:
        raise _capacity_error()
    return best


def _capacity_error():
    return PlanningError("capacity_exceeded", "Planned route exceeds the engine waypoint capacity.", "survey_area")


def _route_rows(positions, lines):
    rows, strips = [], []
    for index, line in enumerate(lines):
        start = 2 * index
        strips.append({"index": index, "start_waypoint_index": start, "end_waypoint_index": start + 1})
    for index, position in enumerate(positions):
        roles = {"survey_strip_start" if index % 2 == 0 else "survey_strip_end"}
        if index == 0:
            roles.add("route_start")
        if index == len(positions) - 1:
            roles.add("route_end")
        rows.append({"index": index, "position": position, "roles": sorted(roles)})
    return rows, strips
