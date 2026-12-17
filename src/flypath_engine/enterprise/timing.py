"""DJI Pilot 2 flight time for a mapping route.

Fitted to the duration Pilot 2 stores with its own area routes (Matrice 4E,
5 to 15 m/s, about 30 routes, error under 1 % for routes longer than a few
minutes): the route length at the set speed, the two start hovers, and a
speed-dependent allowance per coordinated turn. At low speed the turn allowance
is negative because the drone cuts each corner."""

import bisect
import math

from . import sphere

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


# Pilot 2 times the Matrice 30 and 30T otherwise (RC Plus 2, 2026-12-17, area
# routes at 3 to 15 m/s within 1 s): as a flight that starts and ends at rest,
# flies each straight part with the aircraft's acceleration, and on each
# coordinated turn's arc slows to what its sideways acceleration allows. Their
# profiles carry `pilot2_timing` (acceleration_m_s2, turn_lateral_m_s2,
# start_hover_s; waypoint_stop_s is for Waypoint missions); the other profiles
# keep the laws above.

def own_motion(aircraft):
    """The aircraft's `pilot2_timing` when it times area routes (it has an
    `acceleration_m_s2`), or None for the shared laws. The Matrice 4D and
    4TD carry Waypoint mission values only, so their area routes keep the
    shared laws."""
    motion = (aircraft or {}).get("pilot2_timing") or None
    return motion if motion and "acceleration_m_s2" in motion else None


def turn_damping_m(leg_before_m, leg_after_m):
    """Pilot 2's coordinated-turn damping distance at a waypoint: a third of
    the shorter neighbouring leg, up to 10 m."""
    return min(10.0, min(leg_before_m, leg_after_m) / 3)


def _straight_seconds(length_m, entry_m_s, exit_m_s, speed_m_s, acceleration):
    """A straight part from one speed to another, at most `speed_m_s`."""
    if length_m <= 0:
        return 0.0
    up = (speed_m_s ** 2 - entry_m_s ** 2) / (2 * acceleration)
    down = (speed_m_s ** 2 - exit_m_s ** 2) / (2 * acceleration)
    if up + down <= length_m:
        return ((speed_m_s - entry_m_s) + (speed_m_s - exit_m_s)) / acceleration + (length_m - up - down) / speed_m_s
    peak = math.sqrt(max(entry_m_s ** 2, exit_m_s ** 2,
                         (2 * acceleration * length_m + entry_m_s ** 2 + exit_m_s ** 2) / 2))
    return (max(0.0, peak - entry_m_s) + max(0.0, peak - exit_m_s)) / acceleration


def flown_seconds(legs, deviations, speed_m_s, motion):
    """Seconds to fly a route of straight `legs`, turning by `deviations`
    (radians, one per interior waypoint) on coordinated turns, from rest to
    rest, with the aircraft's `motion` (its pilot2_timing)."""
    acceleration = float(motion["acceleration_m_s2"])
    lateral = float(motion["turn_lateral_m_s2"])
    count = len(legs) + 1
    tangent, arc, turn_speed = [0.0] * count, [0.0] * count, [0.0] * count
    for index in range(1, count - 1):
        deviation = deviations[index - 1]
        turn_speed[index] = speed_m_s
        damping = turn_damping_m(legs[index - 1], legs[index])
        if deviation < 1e-9 or damping <= 0:
            continue
        radius = damping / math.tan(deviation / 2)
        tangent[index], arc[index] = damping, radius * deviation
        turn_speed[index] = min(speed_m_s, math.sqrt(lateral * radius))
    # No waypoint, a straight-through one included, is passed faster than
    # the aircraft can reach from the waypoint before or brake from for the
    # one after, over the straight parts between them.
    straight = [leg - tangent[index] - tangent[index + 1] for index, leg in enumerate(legs)]
    for index in range(1, count):
        turn_speed[index] = min(turn_speed[index], math.sqrt(
            turn_speed[index - 1] ** 2 + 2 * acceleration * max(0.0, straight[index - 1])))
    for index in range(count - 2, -1, -1):
        turn_speed[index] = min(turn_speed[index], math.sqrt(
            turn_speed[index + 1] ** 2 + 2 * acceleration * max(0.0, straight[index])))
    seconds = float(motion.get("start_hover_s", 0.0))
    for index, leg in enumerate(legs):
        seconds += _straight_seconds(leg - tangent[index] - tangent[index + 1],
                                     turn_speed[index], turn_speed[index + 1], speed_m_s, acceleration)
    return seconds + math.fsum(arc[index] / turn_speed[index]
                               for index in range(1, count - 1) if arc[index] and turn_speed[index] > 0)


def sphere_flown_seconds(positions, speed_m_s, motion):
    """flown_seconds for route positions on Pilot 2's sphere."""
    legs = [sphere.haversine_m(a, b) for a, b in zip(positions, positions[1:])]
    deviations = []
    for index in range(1, len(positions) - 1):
        before = sphere.bearing_deg(positions[index - 1], positions[index])
        after = sphere.bearing_deg(positions[index], positions[index + 1])
        deviations.append(math.radians(abs((after - before + 540) % 360 - 180)))
    return flown_seconds(legs, deviations, speed_m_s, motion)


def plane_flown_seconds(points, speed_m_s, motion):
    """flown_seconds for route points on a local metric plane."""
    legs = [math.dist(a, b) for a, b in zip(points, points[1:])]
    deviations = []
    for index in range(1, len(points) - 1):
        (x0, y0), (x1, y1), (x2, y2) = points[index - 1], points[index], points[index + 1]
        turn = math.atan2(y2 - y1, x2 - x1) - math.atan2(y1 - y0, x1 - x0)
        deviations.append(abs((turn + math.pi) % (2 * math.pi) - math.pi))
    return flown_seconds(legs, deviations, speed_m_s, motion)


# Battery estimate. A close estimate only: wind and temperature change real use.
# Climb and descent speeds are cautious values for a route flight (DJI lists the
# Matrice 4E maximums as about 10 m/s up and 8 m/s down); transit to the route
# and back home is flown at the route speed, the transitional speed FlyPath
# writes.
ASCENT_M_S = 5.0
DESCENT_M_S = 4.0


LAUNCH_TOO_FAR = ("From the planned takeoff point, one battery cannot reach part of the route "
                  "and come back. Pilot 2 resumes the route after a battery swap, so take off "
                  "closer to where it resumes for the later batteries.")


def minimum_batteries(route_seconds_total, budget_s):
    """The fewest batteries the route needs from ideal takeoff points: its
    flight time over one battery's usable time, rounded up."""
    return max(1, math.ceil(route_seconds_total / budget_s - 1e-9))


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
