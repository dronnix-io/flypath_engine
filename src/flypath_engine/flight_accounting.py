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


class WaypointStops:
    """Stop time of a full-auto route: what each leg adds to its
    distance / speed. A leg never takes less than the camera's shot interval,
    as the next photo waits for the camera."""

    def __init__(self, speed_m_s, interval_s=0.0):
        self.speed = float(speed_m_s)
        self.interval = float(interval_s)

    def leg(self, distance_m):
        seconds = max(waypoint_leg_seconds(distance_m, self.speed), self.interval)
        return seconds - distance_m / self.speed

    def prefix(self, edges):
        """Running totals by route point: prefix[end] - prefix[start] is the
        stop time of the waypoints start to end."""
        totals = [0.0]
        for distance in edges:
            totals.append(totals[-1] + self.leg(distance))
        return totals


def stop_seconds(stops, edges, start, end):
    """Stop time of route points start to end (edges[i] joins points i and
    i + 1)."""
    return math.fsum(stops.leg(distance) for distance in edges[start:end])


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
