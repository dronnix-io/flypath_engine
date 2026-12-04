"""DJI Pilot 2 Smart Oblique area route (WPML mapping2d, smartObliqueEnable 1).

Smart Oblique flies one grid while the gimbal cycles through up to five views:
nadir, and four obliques at the set pitch, forward and backward, turned 45
degrees to each side. Rules measured from native Pilot 2 Smart Oblique routes
saved on an RC Plus 2 (Matrice 4E, 32 routes):

* geometry on Pilot 2's sphere; the plane is turned so v runs along the route
  direction (bearing clockwise from true north) and u to its right;
* lines are centred on the polygon across the direction, at the nadir line
  spacing; their count covers the polygon width plus, each side,
  LINE_REACH_PER_M x height / tan|pitch| less LINE_REACH_SPACING x the line
  spacing (fitted on 29 Pilot 2 routes from 2026, all angles 10 to 45 degrees;
  one of them, at 60 m, has one line more than this gives);
* a view is on while its ground point lies inside the polygon grown by 2 m.
  An oblique view looks OBLIQUE_OFFSET forward or back and as far to the side,
  0.70711 x height / tan|pitch| plus a small extra Pilot 2 adds (measured 0.1
  to 6 m between routes; OBLIQUE_EXTRA_M is its typical value);
* each line runs over the union of its views, split wherever a view switches
  on or off (pieces shorter than MERGE_M join the one before), with 30 m
  lead-in and lead-out; lines are flown back and forth;
* on each piece the drone flies at most photo spacing / (0.6 s x views), and
  each view holds 0.6 s; when the route speed caps it, the last view takes
  the rest of the cycle;
* the route starts at the line end nearest the takeoff reference point.

Two constants are fitted, not exact: OBLIQUE_EXTRA_M (lines may sit up to a few
metres off Pilot 2's) and the line reach (a borderline area can get one line
more or fewer than Pilot 2).
"""

import math

from shapely.geometry import LineString, Polygon

from ..flight_accounting import mission_statistics
from ..measurements import survey_area_m2
from ..planning import ENGINE_VERSION, PlanningError, _ensure_finite_json, _issue, _number
from ..precision import canonical_planning, geometry, number, result_numbers
from ..profiles import PROFILE_VERSION
from . import area_route, capture, sphere, timing

OPERATION = "plan_enterprise_oblique"
GROWN_M = 2.0
LEAD_M = 30.0
VIEW_SECONDS = 0.6
MERGE_M = 3.0
OBLIQUE_EXTRA_M = 1.6
OBLIQUE_AXIS_PER_M = math.sqrt(0.5)
LINE_REACH_PER_M = 0.698
LINE_REACH_SPACING = 0.184
BACK_PITCH_LIMIT_DEG = -125.0
# Pilot 2 offers Smart Oblique angles of 10 to 45 degrees from vertical.
MIN_PITCH_DEG, MAX_PITCH_DEG = -80.0, -45.0
SPEED_CHANGE_S = -0.0688   # per (speed change)^2 / faster speed, fitted on flat routes
VIEW_ORDER = ("nadir", "front_left", "back_right", "back_left", "front_right")


def line_reach_m(reach_m, spacing_m):
    """How far past the polygon, each side, Pilot 2's lines may reach, for an
    oblique ground reach of height / tan|pitch| and the nadir line spacing."""
    return LINE_REACH_PER_M * reach_m - LINE_REACH_SPACING * spacing_m


def plan_enterprise_oblique(request):
    """Return one deterministic, JSON-compatible Pilot 2 Smart Oblique result."""
    with canonical_planning():
        return result_numbers(_plan(request))


def views(pitch_deg):
    """Gimbal (pitch, yaw) of each view, as Pilot 2 writes them: a backward view
    tilts past straight down, which also swaps its yaw side."""
    back = max(BACK_PITCH_LIMIT_DEG, -180.0 - pitch_deg)
    return {"nadir": (-90.0, 0.0), "front_left": (pitch_deg, -45.0), "front_right": (pitch_deg, 45.0),
            "back_right": (back, -45.0), "back_left": (back, 45.0)}


def _plan(request):
    if not isinstance(request, dict):
        raise PlanningError("invalid_request", "Planning request must be an object.")
    if request.get("operation") != OPERATION:
        raise PlanningError("unsupported_operation", f"Only {OPERATION} is supported.", "operation")
    pitch = _number(request.get("gimbal_pitch_deg"), "gimbal_pitch_deg", minimum=MIN_PITCH_DEG, maximum=MAX_PITCH_DEG)
    area_request = {key: value for key, value in request.items() if key != "gimbal_pitch_deg"}
    area_request["operation"] = area_route.OPERATION
    common = area_route._prepare(area_request)

    metric, forward, inverse = area_route._metric(common["exterior"], common["margin"])
    reference = common["takeoff_reference"] or {
        "latitude_deg": round(sum(p["latitude_deg"] for p in common["exterior"]) / len(common["exterior"]), 6),
        "longitude_deg": round(sum(p["longitude_deg"] for p in common["exterior"]) / len(common["exterior"]), 6),
    }
    spacing = capture.line_spacing_m(common["camera"], common["altitude"], common["side_overlap"])
    photo_spacing = capture.photo_spacing_m(common["camera"], common["altitude"], common["front_overlap"])
    if spacing <= 0 or photo_spacing <= 0:
        raise PlanningError("invalid_geometry", "Overlap leaves no spacing between lines or photos.", "side_overlap_ratio")
    start_near = forward.transform(reference["longitude_deg"], reference["latitude_deg"])
    if common["automatic"]:
        direction = area_route._best_direction(metric, spacing, common, start_near)
    else:
        direction = common["direction"]

    layout = _Layout(metric, direction, common["altitude"], pitch, spacing)
    route = layout.route(start_near)
    if common["reverse"]:
        end = layout.point(route[-1])
        route = layout.route(end)
    if not route:
        raise PlanningError("invalid_geometry", "The survey area is too small for a flight line.", "survey_area")
    if len(route) > area_route.MAX_ROUTE_WAYPOINTS:
        raise PlanningError("capacity_exceeded", "Planned route exceeds the engine waypoint capacity.", "survey_area")

    angles = views(pitch)
    positions, metric_points, rows = [], [], []
    for stop in route:
        x, y = layout.point(stop)
        metric_points.append((x, y))
        longitude, latitude = inverse.transform(x, y)
        positions.append({"latitude_deg": latitude, "longitude_deg": longitude})
    if common["reverse"]:
        reference = {"latitude_deg": round(positions[0]["latitude_deg"], 6),
                     "longitude_deg": round(positions[0]["longitude_deg"], 6)}

    speed = common["speed"]
    speeds, view_rows = [], []
    for stop in route:
        names = stop["views"] or []
        if names:
            pace = min(speed, photo_spacing / (VIEW_SECONDS * len(names)))
            cycle = photo_spacing / pace
            if len(names) == 1:
                stays = [cycle]
            elif cycle > VIEW_SECONDS * len(names) + 1e-3:
                stays = [0.0] * (len(names) - 1) + [cycle - VIEW_SECONDS * (len(names) - 1)]
            else:
                stays = [0.0] * len(names)
            view_rows.append([{"view": name, "pitch_deg": angles[name][0], "yaw_deg": angles[name][1],
                               "stay_s": stay} for name, stay in zip(names, stays)])
        else:
            pace = speed
            view_rows.append(None)
        speeds.append(pace)

    legs = [sphere.haversine_m(a, b) for a, b in zip(positions, positions[1:])]
    distance = sphere.float32(sum(legs))
    duration = timing.START_HOVER_S + sum(leg / speeds[index] for index, leg in enumerate(legs))
    for index, (deviation, damping) in enumerate(_corners(positions, legs), start=1):
        if math.degrees(deviation) > 0.5:
            duration += timing.corner_seconds(speeds[index], deviation, damping)
        before, after = speeds[index - 1], speeds[index]
        if abs(before - after) > 1e-3:
            duration += SPEED_CHANGE_S * (before - after) ** 2 / max(before, after)
    # Pilot 2 counts each piece's photos (views x length / photo spacing)
    # rounded up, and adds them up (matched on two routes, 273 and 268).
    photos = sum(math.ceil(len(view_rows[index]) * leg / photo_spacing - 1e-9)
                 for index, leg in enumerate(legs) if view_rows[index])

    for index, (stop, position) in enumerate(zip(route, positions)):
        roles = {stop["role"]}
        if index == 0:
            roles.add("route_start")
        if index == len(route) - 1:
            roles.add("route_end")
        rows.append({"index": index, "position": position, "roles": sorted(roles),
                     "speed_m_s": number(speeds[index], 6), "oblique_views": view_rows[index]})
    strips = []
    for index, stop in enumerate(route):
        if stop["role"] == "line_lead_in":
            strips.append({"index": len(strips), "start_waypoint_index": index})
        if stop["role"] == "line_lead_out":
            strips[-1]["end_waypoint_index"] = index

    finish_recovery = common["finish"] in ("return_to_home", "return_to_first_waypoint")
    budget = common["aircraft"]["battery_safe_min"] * 60
    flight = {
        "index": 0, "route_start_waypoint_index": 0, "route_end_waypoint_index": len(positions) - 1,
        "waypoint_count": len(positions),
        "actions": [{"type": "rotate_camera", "waypoint_index": 0, "pitch_deg": -90}],
        "route_distance_m": distance, "outbound_distance_m": None,
        "recovery_distance_m": None if finish_recovery else 0.0,
        "known_distance_m": distance, "total_distance_m": None,
        "capture_allowance_seconds": 0.0, "startup_wait_seconds": 0.0,
        "known_estimated_seconds": duration, "total_estimated_seconds": None,
        "usable_battery_seconds": budget, "estimates_complete": False,
        "photo_count": photos, "photo_count_kind": "estimate",
    }
    statistics = mission_statistics([flight], survey_area_m2({"exterior": common["exterior"]}),
                                    len(strips), len(positions))
    launch = common["launch"] or reference
    legs_battery = timing.battery_legs(
        metric_points, duration, forward.transform(launch["longitude_deg"], launch["latitude_deg"]),
        common["altitude"], speed, budget)
    warnings = [_issue("travel_estimate_incomplete", "Flight time is the route only, as in DJI Pilot 2; the battery estimate adds the trips to and from it."),
                _issue("smart_oblique_estimate", "Smart Oblique lines follow DJI Pilot 2's rules to within a few metres; an area can get one line more than Pilot 2.")]
    reachable = legs_battery is not None
    if not reachable:
        # From this takeoff point a battery cannot reach part of the route.
        # Pilot 2 resumes after a swap from wherever the pilot takes off, so
        # the route stays exportable: count the fewest batteries it needs.
        legs_battery = []
        statistics["batteries_needed"] = timing.minimum_batteries(duration, budget)
        warnings.append(_issue("launch_too_far", timing.LAUNCH_TOO_FAR))
    else:
        statistics["batteries_needed"] = len(legs_battery)
    if statistics["batteries_needed"] > 1:
        warnings.append(_issue("battery_swap_needed", "The route needs more than one battery; DJI Pilot 2 resumes it after a battery swap."))

    result = {
        "contract_version": 2,
        "engine_version": ENGINE_VERSION,
        "profile_version": PROFILE_VERSION,
        "operation": OPERATION,
        "mapping_style": "2d",
        "drone_profile_id": common["profile_id"],
        "drone_profile_name": common["profile_name"],
        "resolved_direction": {"convention": area_route.DIRECTION_CONVENTION, "value_deg": direction},
        "finish_action": common["finish"],
        "route": {"waypoints": rows, "strips": strips},
        "flights": [flight],
        "statistics": statistics,
        "capture": {
            "mode": area_route.CAPTURE_MODE,
            "shoot_type": "smart_oblique",
            "profile_interval_s": common["camera"]["min_shoot_interval_s"],
            "front_overlap_ratio": common["front_overlap"],
            "shot_spacing_m": photo_spacing,
            "view_seconds": VIEW_SECONDS,
        },
        "dji_route": {
            "direction_deg": direction,
            "gimbal_pitch_deg": pitch,
            "line_spacing_m": spacing,
            "line_count": len(strips),
            "distance_m": distance,
            "duration_s": duration,
            "takeoff_reference": reference,
            "reverse_route": common["reverse"],
            "battery_estimate": {
                "launch": launch, "ascent_speed_m_s": timing.ASCENT_M_S, "descent_speed_m_s": timing.DESCENT_M_S,
                "transit_speed_m_s": speed, "usable_battery_seconds": budget, "battery_seconds": legs_battery,
                "reachable_from_launch": reachable,
            },
        },
        "assumptions": [
            {"code": "dji_pilot2_rules", "message": "Layout, views, speeds, time and photos follow DJI Pilot 2's Smart Oblique rules."},
        ],
        "warnings": warnings,
        "validation": {"export_allowed": True, "errors": []},
    }
    _ensure_finite_json(result)
    return result


def _corners(positions, legs):
    for index in range(1, len(positions) - 1):
        before = sphere.bearing_deg(positions[index - 1], positions[index])
        after = sphere.bearing_deg(positions[index], positions[index + 1])
        deviation = abs((after - before + 540) % 360 - 180)
        yield math.radians(deviation), min(10.0, min(legs[index - 1], legs[index]) / 3)


class _Layout:
    """Smart Oblique lines on the turned plane: u across (to the right of the
    direction), v along it."""

    def __init__(self, metric, direction_deg, altitude, pitch_deg, spacing):
        angle = math.radians(direction_deg)
        self._cos, self._sin = math.cos(angle), math.sin(angle)
        turned = Polygon([self._to_uv(x, y) for x, y in metric.exterior.coords])
        self._grown = geometry(turned.buffer(GROWN_M, join_style="mitre"))
        reach = altitude / math.tan(math.radians(-pitch_deg))
        offset = OBLIQUE_AXIS_PER_M * reach + OBLIQUE_EXTRA_M
        # (forward, right) ground offset of each view's look point.
        self._offsets = {"nadir": (0.0, 0.0), "front_left": (offset, -offset), "front_right": (offset, offset),
                         "back_left": (-offset, -offset), "back_right": (-offset, offset)}
        min_u, _, max_u, _ = turned.bounds
        count = max(1, int(math.floor((max_u - min_u + 2 * line_reach_m(reach, spacing)) / spacing + 1e-9)) + 1)
        # Lines beyond the area may see nothing and be skipped, but at least
        # floor(width / spacing) lines cross it, each with four stops or more
        # (lead-in, start, end, lead-out): refuse before laying out lines
        # that cannot fit.
        crossing = int(math.floor(max(0.0, (max_u - min_u) / spacing - 1e-6)))
        if 4 * crossing > area_route.MAX_ROUTE_WAYPOINTS:
            raise area_route._capacity_error()
        middle = (min_u + max_u) / 2
        self._lines = [number(middle + (index - (count - 1) / 2) * spacing, 6) for index in range(count)]

    def _to_uv(self, x, y):
        return x * self._cos - y * self._sin, x * self._sin + y * self._cos

    def point(self, stop):
        u, v = stop["u"], stop["v"]
        return number(u * self._cos + v * self._sin, 6), number(-u * self._sin + v * self._cos, 6)

    def _cut(self, u):
        piece = self._grown.intersection(LineString([(u, -1e7), (u, 1e7)]))
        return None if piece.is_empty else (piece.bounds[1], piece.bounds[3])

    def _intervals(self, u, heading):
        """Each view's on-interval along the line, in flight distance s = heading x v."""
        out = {}
        for name, (ahead, right) in self._offsets.items():
            cut = self._cut(u + heading * right)
            if cut is None:
                continue
            low, high = cut[0] - heading * ahead, cut[1] - heading * ahead
            out[name] = (min(heading * low, heading * high), max(heading * low, heading * high))
        return out

    def _fly(self, lines, heading):
        stops = []
        for u in lines:
            intervals = self._intervals(u, heading)
            if not intervals:
                heading = -heading
                continue
            first = min(low for low, _ in intervals.values())
            last = max(high for _, high in intervals.values())
            marks = sorted({first, last} | {value for pair in intervals.values() for value in pair})
            pieces = []
            for low, high in zip(marks, marks[1:]):
                middle = (low + high) / 2
                on = [name for name in VIEW_ORDER
                      if name in intervals and intervals[name][0] <= middle <= intervals[name][1]]
                if high - low < MERGE_M:
                    if pieces:
                        pieces[-1][1] = high
                    continue
                pieces.append([low, high, on])
            if not pieces:
                heading = -heading
                continue
            stops.append({"u": u, "v": heading * (first - LEAD_M), "views": None, "role": "line_lead_in"})
            for low, _, on in pieces:
                stops.append({"u": u, "v": heading * low, "views": on or None, "role": "survey_strip_start"
                              if low == pieces[0][0] else "oblique_view_change"})
            stops.append({"u": u, "v": heading * pieces[-1][1], "views": None, "role": "survey_strip_end"})
            stops.append({"u": u, "v": heading * (last + LEAD_M), "views": None, "role": "line_lead_out"})
            heading = -heading
        return stops

    def route(self, near):
        """The order (of four) that starts nearest `near` (plane metres)."""
        options = [self._fly(lines, heading) for lines in (self._lines, self._lines[::-1]) for heading in (1, -1)]
        options = [option for option in options if option]
        if not options:
            return []
        return min(options, key=lambda option: math.dist(self.point(option[0]), near))
