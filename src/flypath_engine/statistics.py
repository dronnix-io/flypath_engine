"""Mission statistics shared by FlyPath clients."""

import math

from .flight_accounting import waypoint_leg_seconds


def mission_statistics(*, route_distance_m, speed_m_s, capture_mode,
                       photo_interval_s, battery_minutes, waypoint_count=0):
    """Return route-only time, capture, and battery estimates.

    Full auto stops at every photo waypoint: its legs are taken as equal
    (route distance / legs) and timed with the shared stop rule
    (flight_accounting.waypoint_leg_seconds), never shorter than the photo
    interval."""
    distance = float(route_distance_m)
    speed = float(speed_m_s)
    interval = float(photo_interval_s)
    battery_seconds = float(battery_minutes) * 60
    if distance < 0 or speed <= 0 or interval <= 0 or battery_seconds <= 0:
        raise ValueError("Distance cannot be negative; speed, interval, and battery time must be positive.")
    if capture_mode not in ("semi", "full"):
        raise ValueError("Capture mode must be 'semi' or 'full'.")

    photos = int(waypoint_count) if capture_mode == "full" else int(distance / (speed * interval))
    seconds = distance / speed
    if capture_mode == "full" and photos > 1:
        legs = photos - 1
        seconds = legs * max(waypoint_leg_seconds(distance / legs, speed), interval)
    return {
        "distance_m": distance,
        "flight_seconds": seconds,
        "photo_count": photos,
        "battery_count": math.ceil(seconds / battery_seconds) if seconds else 0,
    }
