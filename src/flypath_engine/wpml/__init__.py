# SPDX-License-Identifier: GPL-3.0-only
"""In-memory DJI mission export. This optional module is GPL-3.0, see COPYING."""

from types import SimpleNamespace

from ..profiles import drone_profile
from . import consumer, enterprise
from .base import MissionSpec, package_kmz

EXPORT_VERSION = 1
__all__ = ("EXPORT_VERSION", "MissionSpec", "export_kmz", "package_kmz", "system_route")


def system_route(result):
    """Project a saved System plan into MissionSpec without regenerating the route."""
    operation = (result or {}).get("operation")
    if operation not in ("plan_enterprise_area", "plan_enterprise_strip", "plan_enterprise_oblique"):
        return None
    route = result["dji_route"]
    values = {
        "direction_deg": route.get("direction_deg"),
        "shoot_interval_s": result["capture"].get("shoot_interval_s"),
        "shot_spacing_m": result["capture"]["shot_spacing_m"],
        "distance_m": route["distance_m"],
        "duration_s": route["duration_s"],
        "takeoff_reference": route.get("takeoff_reference"),
    }
    if operation == "plan_enterprise_oblique":
        values["gimbal_pitch_deg"] = route["gimbal_pitch_deg"]
        values["oblique_points"] = [
            {"position": (point["position"]["longitude_deg"], point["position"]["latitude_deg"]),
             "speed_m_s": point["speed_m_s"],
             "views": [(view["pitch_deg"], view["yaw_deg"], view["stay_s"])
                       for view in point["oblique_views"] or ()],
             "line_end": "survey_strip_end" in point["roles"]}
            for point in result["route"]["waypoints"]
        ]
    return values


def export_kmz(profile_id: str, spec: MissionSpec, *, version: int = EXPORT_VERSION) -> bytes:
    """Serialize one prepared flight without planning it or writing files."""
    if version != EXPORT_VERSION:
        raise ValueError(f"Unsupported KMZ export version: {version}")
    if not isinstance(profile_id, str) or not profile_id:
        raise ValueError("A drone or sensor profile code is required.")
    try:
        _, profile = drone_profile(profile_id)
    except KeyError as exc:
        raise ValueError(f"Unknown drone or sensor profile: {profile_id}") from exc
    if spec.sensor_name and profile.get("sensors"):
        selected = next((sensor for sensor in profile.get("sensors", ())
                         if sensor["name"] == spec.sensor_name), None)
        if selected is None or profile.get("sensor", spec.sensor_name) != spec.sensor_name:
            raise ValueError(f"Invalid sensor for {profile_id}: {spec.sensor_name}")
        _, profile = drone_profile(selected["code"])
    elif spec.sensor_name and spec.sensor_name != profile["camera"].get("name", "Wide"):
        raise ValueError(f"Invalid sensor for {profile_id}: {spec.sensor_name}")
    aircraft = profile["aircraft"]
    drone = SimpleNamespace(drone_enum=aircraft["drone_enum"], drone_sub_enum=aircraft["drone_sub_enum"],
                            camera=SimpleNamespace(**profile["camera"]))
    if profile["category"] == "consumer":
        return consumer.build(drone, spec)
    if profile["category"] != "enterprise" or spec.enterprise_mode not in ("system", "waypoint"):
        raise ValueError("Unsupported aircraft category or enterprise mode.")
    if spec.shoot_type not in ("time", "distance") or spec.altitude_mode not in ("alt", "agl"):
        raise ValueError("Invalid enterprise trigger or altitude mode.")
    if spec.dsm is not None:
        name, data = spec.dsm
        if not name or name in (".", "..") or any(c in name for c in "/\\:\x00") or not isinstance(data, bytes):
            raise ValueError("Invalid DSM file name or data.")
    return enterprise.build(drone, spec)
