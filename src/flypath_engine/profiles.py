"""Versioned drone profiles shared by FlyPath clients."""

import json
from functools import lru_cache
from pathlib import Path


_PROFILE_FILE = Path(__file__).with_name("profiles") / "drones.json"


PROFILE_VERSION = 1


@lru_cache(maxsize=1)
def _profile_source():
    return _PROFILE_FILE.read_text(encoding="utf-8")


# Sensor entries carry these labels besides their camera fields.
_SENSOR_LABELS = ("name", "code", "max_speed_ms")


def load_drone_profiles():
    # Parse a fresh object so callers cannot mutate cached catalogue state.
    profiles = json.loads(_profile_source())
    if not isinstance(profiles, dict) or not profiles:
        raise ValueError("Drone profiles must be a non-empty object.")
    codes = [profile.get("website_code") for profile in profiles.values() if profile.get("website_code")]
    codes += [sensor.get("code") for profile in profiles.values()
              for sensor in profile.get("sensors", ()) if sensor.get("code")]
    if len(codes) != len(set(codes)):
        raise ValueError("Drone profile and sensor codes must be unique.")
    return profiles


def _with_sensor(profile, sensor):
    """The profile as seen through one of its sensors: that sensor's camera, and
    the aircraft speed capped by the sensor's own limit when it has one."""
    profile["camera"] = {key: value for key, value in sensor.items() if key not in _SENSOR_LABELS}
    if "max_speed_ms" in sensor:
        aircraft = profile["aircraft"]
        aircraft["max_speed_ms"] = min(aircraft["max_speed_ms"], sensor["max_speed_ms"])
    profile["sensor"] = sensor.get("name")
    return profile


def drone_profile(code):
    """(name, profile) for a drone code, or for a sensor code of a multi-sensor
    drone (such as matrice4t-ir), whose profile then uses that sensor's camera."""
    profiles = load_drone_profiles()
    for name, profile in profiles.items():
        if profile.get("website_code") == code:
            return name, profile
    for name, profile in profiles.items():
        for sensor in profile.get("sensors", ()):
            if sensor.get("code") == code:
                return name, _with_sensor(profile, sensor)
    raise KeyError(code)
