"""DJI Pilot 2 camera footprint, photo spacing and photo count."""

import math


def footprint_m(camera, altitude_m):
    """(across-track, along-track) ground footprint of one photo in metres of
    Pilot 2's sphere.

    Pilot 2 flies with the long side of the image across the flight line. A
    camera calibrated to Pilot 2's own routes carries the footprint per metre
    of height it uses (`pilot2_footprint_per_m`); others use the sensor size
    over the focal length."""
    calibrated = camera.get("pilot2_footprint_per_m")
    if calibrated:
        return altitude_m * float(calibrated["across"]), altitude_m * float(calibrated["along"])
    focal = float(camera["focal_length_mm"])
    across = altitude_m * float(camera["sensor_width_mm"]) / focal
    along = altitude_m * float(camera["sensor_height_mm"]) / focal
    return across, along


def line_spacing_m(camera, altitude_m, side_overlap):
    """Distance between neighbouring flight lines."""
    return footprint_m(camera, altitude_m)[0] * (1 - side_overlap)


def photo_spacing_m(camera, altitude_m, front_overlap):
    """Ground distance between photos along a line."""
    return footprint_m(camera, altitude_m)[1] * (1 - front_overlap)


def photo_count(shoot_type, duration_s, distance_m, interval_s, spacing_m):
    """Photos Pilot 2 reports. A timed capture runs from the first to the last
    waypoint, turns included, so it counts duration / interval rounded up."""
    if shoot_type == "time":
        return math.ceil(duration_s / interval_s - 1e-9)
    return math.ceil(distance_m / spacing_m - 1e-9)
