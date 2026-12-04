"""DJI Pilot 2's geometry: a sphere of radius 6,371 km.

Pilot 2 lays out its mapping routes on a local plane of this sphere and stores
each route's distance as the sum of haversine legs between its waypoints,
rounded to a 32-bit float. Measured on native Pilot 2 routes saved on an RC
Plus 2: the stored distance matches that sum exactly, and line positions match
to centimetres, where the WGS84 ellipsoid is off by up to 0.3 %.
"""

import math
import struct

from ..precision import Projection, number

RADIUS_M = 6_371_000.0


def plane(longitudes, latitudes, places=3):
    """(forward, inverse) projections between WGS84 degrees and a local
    azimuthal equidistant plane of Pilot 2's sphere, centred on the points."""
    lat0 = number(sum(latitudes) / len(latitudes), 9)
    lon0 = number(sum(longitudes) / len(longitudes), 9)
    local = f"+proj=aeqd +lat_0={lat0!r} +lon_0={lon0!r} +R={RADIUS_M!r} +units=m +no_defs"
    return Projection("EPSG:4326", local, places), Projection(local, "EPSG:4326", 9)


def haversine_m(first, second):
    """Great-circle metres between two {"latitude_deg", "longitude_deg"} points."""
    phi1 = math.radians(first["latitude_deg"])
    phi2 = math.radians(second["latitude_deg"])
    dphi = phi2 - phi1
    dlambda = math.radians(second["longitude_deg"] - first["longitude_deg"])
    h = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2) ** 2
    return 2 * RADIUS_M * math.asin(math.sqrt(min(1.0, h)))


def float32(value):
    """`value` as Pilot 2 stores it, a 32-bit float."""
    return struct.unpack("f", struct.pack("f", value))[0]


def route_distance_m(positions):
    """The route distance Pilot 2 stores: haversine legs summed, as float32."""
    return float32(sum(haversine_m(a, b) for a, b in zip(positions, positions[1:])))


def bearing_deg(first, second):
    """Initial great-circle bearing from `first` to `second`, degrees from
    north in (-180, 180], as Pilot 2 writes waypoint headings."""
    phi1 = math.radians(first["latitude_deg"])
    phi2 = math.radians(second["latitude_deg"])
    dlambda = math.radians(second["longitude_deg"] - first["longitude_deg"])
    x = math.sin(dlambda) * math.cos(phi2)
    y = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(dlambda)
    return math.degrees(math.atan2(x, y))
