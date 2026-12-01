"""DJI Pilot 2 flight time for a mapping route.

Fitted to the duration Pilot 2 stores with its own area routes (Matrice 4E,
5 to 15 m/s, about 30 routes, error under 1 % for routes longer than a few
minutes): the route length at the set speed, the two start hovers, and a
speed-dependent allowance per coordinated turn. At low speed the turn allowance
is negative because the drone cuts each corner."""

import bisect
import math

START_HOVER_S = 1.5            # the 0.5 s and 1 s hovers of the start action group
TURN_SECONDS_PER_MS = 0.3565   # per coordinated turn, per m/s of speed
TURN_SECONDS_OFFSET = -2.5448  # per coordinated turn


def turn_allowance_s(speed_m_s):
    return TURN_SECONDS_PER_MS * speed_m_s + TURN_SECONDS_OFFSET


def route_seconds(distance_m, speed_m_s, coordinated_turns):
    """Seconds Pilot 2 estimates from the first to the last waypoint."""
    return (distance_m / speed_m_s + START_HOVER_S
            + coordinated_turns * turn_allowance_s(speed_m_s))


# A coordinated turn of any angle (linear routes bend by any amount). Fitted to
# Pilot 2's linear routes together with the area-route law, which it matches
# within 0.1 s at 90 degrees: the drone slows to what its sideways acceleration
# allows on the turn's arc, and saves the corner it cuts.
CORNER_SLOWDOWN_S_PER_MS = 0.311
CORNER_LATERAL_M_S2 = 2.95


def corner_seconds(speed_m_s, deviation_rad, damping_m):
    """Seconds a coordinated turn adds to the straight-line time, for a heading
    change of `deviation_rad` with Pilot 2's damping distance."""
    if deviation_rad < 1e-9 or damping_m <= 0:
        return 0.0
    radius = damping_m / math.tan(deviation_rad / 2)
    turn_speed = min(speed_m_s, math.sqrt(CORNER_LATERAL_M_S2 * radius))
    return (CORNER_SLOWDOWN_S_PER_MS * (speed_m_s - turn_speed)
            - (2 * damping_m - radius * deviation_rad) / speed_m_s)


# Waypoint missions (enterprise Waypoint mode): the drone stops at every
# waypoint. Fitted to the duration Pilot 2 stores with waypoint missions on an
# RC Plus 2 (three of its own and a FlyPath 2D mission, 5 to 21 m/s; within
# 1 %, and 1.7 % for one made by the 2025 Pilot 2): each leg speeds up and
# brakes at 3.8 m/s2, and each stop adds 1.7 s.
# Hovers count at their length; photos add nothing more.
WAYPOINT_ACCELERATION_M_S2 = 3.8
WAYPOINT_STOP_S = 1.7


def waypoint_leg_seconds(distance_m, speed_m_s):
    """Seconds Pilot 2 gives one leg of a waypoint mission, stop included. A
    leg too short to reach the set speed is flown speeding up then braking."""
    accel = WAYPOINT_ACCELERATION_M_S2
    if distance_m >= speed_m_s * speed_m_s / accel:
        moving = distance_m / speed_m_s + speed_m_s / accel
    else:
        moving = 2 * math.sqrt(max(0.0, distance_m) / accel)
    return moving + WAYPOINT_STOP_S


class WaypointStops:
    """Stop time of a full-auto route as Pilot 2 estimates it: what each leg
    adds to its distance / speed. Planners use it for an enterprise drone in
    place of the fixed allowance per photo waypoint."""

    def __init__(self, speed_m_s):
        self.speed = float(speed_m_s)

    def leg(self, distance_m):
        return waypoint_leg_seconds(distance_m, self.speed) - distance_m / self.speed

    def prefix(self, edges):
        """Running totals by route point: prefix[end] - prefix[start] is the
        stop time of the waypoints start to end."""
        totals = [0.0]
        for distance in edges:
            totals.append(totals[-1] + self.leg(distance))
        return totals


# Battery estimate. A close estimate only: wind and temperature change real use.
# Climb and descent speeds are cautious values for a route flight (DJI lists the
# Matrice 4E maximums as about 10 m/s up and 8 m/s down); transit to the route
# and back home is flown at the route speed, the transitional speed FlyPath
# writes.
ASCENT_M_S = 5.0
DESCENT_M_S = 4.0


def battery_legs(points, route_seconds_total, launch, altitude_m, transit_m_s, budget_s,
                 ascent_m_s=ASCENT_M_S, descent_m_s=DESCENT_M_S):
    """Split a route into the parts each battery flies, as DJI Pilot 2 resumes a
    route after a battery swap: take off and climb, fly to the start or resume
    point, fly part of the route, fly home and descend, all within the usable
    battery time.

    `points` is the route in metres on a local plane, `launch` the takeoff point
    on the same plane. Route time is spread evenly along its length. Returns
    the seconds each battery flies, or None when one battery cannot reach the
    route and come back."""
    lengths = [0.0]
    for first, second in zip(points, points[1:]):
        lengths.append(lengths[-1] + math.dist(first, second))
    total = lengths[-1]
    if total <= 0:
        return [route_seconds_total + altitude_m / ascent_m_s + altitude_m / descent_m_s]
    rate = route_seconds_total / total
    vertical = altitude_m / ascent_m_s + altitude_m / descent_m_s

    def point_at(distance):
        index = max(0, min(len(points) - 2, bisect.bisect_right(lengths, distance) - 1))
        span = lengths[index + 1] - lengths[index]
        part = 0.0 if span <= 0 else (distance - lengths[index]) / span
        (x1, y1), (x2, y2) = points[index], points[index + 1]
        return x1 + (x2 - x1) * part, y1 + (y2 - y1) * part

    legs, start = [], 0.0
    while True:
        outbound = vertical + math.dist(launch, point_at(start)) / transit_m_s

        def seconds(end):
            return outbound + (end - start) * rate + math.dist(point_at(end), launch) / transit_m_s

        if seconds(total) <= budget_s:
            legs.append(seconds(total))
            return legs
        low, high = start, total
        for _ in range(60):
            middle = (low + high) / 2
            if seconds(middle) <= budget_s:
                low = middle
            else:
                high = middle
        if low - start < 1.0:
            return None
        legs.append(seconds(low))
        start = low
