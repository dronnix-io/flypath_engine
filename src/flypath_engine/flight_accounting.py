"""Internal flight records and mission totals for the planning operations."""

import math

# Full-auto missions stop at every photo waypoint. Fitted to the duration DJI
# Pilot 2 stores with waypoint missions on an RC Plus 2 (Matrice 4E, three of
# its own and a FlyPath 2D mission, 5 to 21 m/s; within 1 %, and 1.7 % for one
# made by the 2025 Pilot 2): each leg speeds up and brakes at 3.8 m/s2, and
# each stop adds 1.7 s. Hovers count at their length; photos add nothing more.
# Consumer drones (DJI Fly) use the same rule: DJI Fly stores no estimate to fit
# against, and it is far closer than the former 2.5 s a photo.
WAYPOINT_ACCELERATION_M_S2 = 3.8
WAYPOINT_STOP_S = 1.7
# Pilot 2 also counts at least this long at every photo point, the point's
# hover included: a panorama (2 to 5 m legs) and an orbit (9 to 19 m legs)
# fit within 1 %, and longer legs never reach it.
WAYPOINT_MIN_POINT_S = 5.85


def waypoint_leg_seconds(distance_m, speed_m_s):
    """Seconds one leg of a stop-at-every-waypoint mission takes, stop
    included. A leg too short to reach the set speed is flown speeding up
    then braking."""
    accel = WAYPOINT_ACCELERATION_M_S2
    if distance_m >= speed_m_s * speed_m_s / accel:
        moving = distance_m / speed_m_s + speed_m_s / accel
    else:
        moving = 2 * math.sqrt(max(0.0, distance_m) / accel)
    return moving + WAYPOINT_STOP_S


def waypoint_point_seconds(distance_m, speed_m_s, interval_s=0.0, hover_s=0.0):
    """Seconds a leg and the stop at its photo point take: never less than
    the camera's shot interval (the next photo waits for the camera), nor
    than WAYPOINT_MIN_POINT_S less the point's own hover, which the caller
    counts."""
    return max(waypoint_leg_seconds(distance_m, speed_m_s), interval_s, WAYPOINT_MIN_POINT_S - hover_s)


class WaypointStops:
    """Stop time of a full-auto route: what each leg adds to its
    distance / speed (waypoint_point_seconds). `pauses` adds seconds at given
    route point indices (an oblique pass start's hover); `hovers` names the
    hovers the planner counts itself. Both shorten that point's minimum. Both
    are keyed by index on the whole route's edges, or on from_index's."""

    def __init__(self, speed_m_s, interval_s=0.0, pauses=None, hovers=None):
        self.speed = float(speed_m_s)
        self.interval = float(interval_s)
        self.pauses = dict(pauses or {})
        self.hovers = dict(hovers or {})

    def from_index(self, start):
        """The same stops for the route from point `start` on (its edges[start:])."""
        def shifted(seconds):
            return {index - start: value for index, value in seconds.items() if index > start}
        return WaypointStops(self.speed, self.interval, shifted(self.pauses), shifted(self.hovers))

    def leg(self, distance_m, index=None):
        """Stop time of the leg arriving at route point `index`."""
        hover = self.pauses.get(index, 0.0) + self.hovers.get(index, 0.0)
        seconds = waypoint_point_seconds(distance_m, self.speed, self.interval, hover)
        return seconds - distance_m / self.speed

    def prefix(self, edges):
        """Running totals by route point: prefix[end] - prefix[start] is the
        stop time of the waypoints start to end."""
        totals = [0.0]
        for index, distance in enumerate(edges):
            pause = self.pauses.get(index + 1)
            totals.append(totals[-1] + self.leg(distance, index + 1) + pause if pause
                          else totals[-1] + self.leg(distance, index + 1))
        return totals


# Engines before 2.4.0 allowed a flat 2.5 s (or the camera interval, if
# longer) per photo waypoint. Their saved results replay with that rule.
LEGACY_STOP_S = 2.5
REPLAY_ENGINE_VERSIONS = ("0.4.0", "1.0.0", "1.1.0", "1.2.0", "1.3.0", "1.4.0", "1.4.1",
                          "2.0.0", "2.1.0", "2.2.0", "2.3.0", "2.4.0", "2.4.1", "2.4.2")
# Engines that plan with the per-leg stop rule.
STOP_RULE_ENGINE_VERSIONS = ("2.4.0", "2.4.1", "2.4.2")


def legacy_engine(engine_version):
    """True when replaying a result saved by an engine before 2.4.0."""
    return engine_version is not None and engine_version not in STOP_RULE_ENGINE_VERSIONS


def stop_allowance(speed, interval, engine_version=None):
    """Full-auto stop time: the per-leg rule (WaypointStops), or for a replay
    of an engine before 2.4.0 its flat allowance per photo waypoint."""
    if legacy_engine(engine_version):
        return max(LEGACY_STOP_S, interval)
    return WaypointStops(speed, interval)


def stop_seconds(stops, edges, start, end):
    """Stop time of route points start to end (edges[i] joins points i and
    i + 1): a flat allowance per photo waypoint, or the per-leg rule."""
    if isinstance(stops, (int, float)):
        return (end - start + 1) * stops
    seconds = math.fsum(stops.leg(edges[index], index + 1) for index in range(start, end))
    if stops.pauses:
        seconds += math.fsum(pause for index, pause in stops.pauses.items() if start < index <= end)
    return seconds


def stop_table(stops, edges):
    """Running per-leg stop totals by route point, or None for a flat
    allowance."""
    return None if isinstance(stops, (int, float)) else stops.prefix(edges)


def flight_record(index, start, end, actions, route_distance, outbound, recovery,
                  photo_count, capture_seconds, startup_seconds, speed, budget, mode):
    """Account for one inclusive route portion after its actions and travel are chosen."""
    complete = outbound is not None and recovery is not None
    known_distance = route_distance + (outbound or 0) + (recovery or 0)
    known_seconds = known_distance / speed + capture_seconds + startup_seconds
    return {
        "index": index,
        "route_start_waypoint_index": start,
        "route_end_waypoint_index": end,
        "waypoint_count": end - start + 1,
        "actions": actions,
        "route_distance_m": route_distance,
        "outbound_distance_m": outbound,
        "recovery_distance_m": recovery,
        "known_distance_m": known_distance,
        "total_distance_m": known_distance if complete else None,
        "capture_allowance_seconds": capture_seconds,
        "startup_wait_seconds": startup_seconds,
        "known_estimated_seconds": known_seconds,
        "total_estimated_seconds": known_seconds if complete else None,
        "usable_battery_seconds": budget,
        "estimates_complete": complete,
        "photo_count": photo_count,
        "photo_count_kind": "actions" if mode == "full_auto" else "estimate",
    }


def _complete_sum(values, add=sum):
    values = list(values)
    return add(values) if all(value is not None for value in values) else None


def mission_statistics(flights, survey_area, strip_count, waypoint_count, add=sum):
    """Aggregate flight records; panorama passes math.fsum for stable sums."""
    complete = all(flight["estimates_complete"] for flight in flights)
    return {
        "survey_area_m2": survey_area,
        "route_distance_m": add(flight["route_distance_m"] for flight in flights),
        "outbound_distance_m": _complete_sum((flight["outbound_distance_m"] for flight in flights), add),
        "recovery_distance_m": _complete_sum((flight["recovery_distance_m"] for flight in flights), add),
        "known_distance_m": add(flight["known_distance_m"] for flight in flights),
        "total_distance_m": add(flight["total_distance_m"] for flight in flights) if complete else None,
        "known_estimated_seconds": add(flight["known_estimated_seconds"] for flight in flights),
        "total_estimated_seconds": add(flight["total_estimated_seconds"] for flight in flights) if complete else None,
        "photo_count": sum(flight["photo_count"] for flight in flights),
        "photo_count_kind": flights[0]["photo_count_kind"],
        "strip_count": strip_count,
        "waypoint_count": waypoint_count,
        "battery_count": len(flights),
        "estimates_complete": complete,
    }
