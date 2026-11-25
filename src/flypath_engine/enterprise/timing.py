"""DJI Pilot 2 flight time for a mapping route.

Fitted to the duration Pilot 2 stores with its own area routes (Matrice 4E,
5 to 15 m/s, about 30 routes, error under 1 % for routes longer than a few
minutes): the route length at the set speed, the two start hovers, and a
speed-dependent allowance per coordinated turn. At low speed the turn allowance
is negative because the drone cuts each corner."""

START_HOVER_S = 1.5            # the 0.5 s and 1 s hovers of the start action group
TURN_SECONDS_PER_MS = 0.3565   # per coordinated turn, per m/s of speed
TURN_SECONDS_OFFSET = -2.5448  # per coordinated turn


def turn_allowance_s(speed_m_s):
    return TURN_SECONDS_PER_MS * speed_m_s + TURN_SECONDS_OFFSET


def route_seconds(distance_m, speed_m_s, coordinated_turns):
    """Seconds Pilot 2 estimates from the first to the last waypoint."""
    return (distance_m / speed_m_s + START_HOVER_S
            + coordinated_turns * turn_allowance_s(speed_m_s))
