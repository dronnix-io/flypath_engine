"""Shared drone profiles are complete enough for both clients."""

from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from flypath_engine.profiles import drone_profile, load_drone_profiles  # noqa: E402


def test_shared_drone_profiles():
    profiles = load_drone_profiles()
    assert len(profiles) >= 7
    name, mini3 = drone_profile("mini3pro")
    assert name == "DJI Mini 3 Pro"
    assert mini3["camera"]["focal_length_mm"] == 6.9
    for profile in profiles.values():
        assert profile["aircraft"]["battery_time_min"] > 0
        assert profile["aircraft"]["battery_safe_min"] > 0
        assert profile["aircraft"]["default_speed_ms"] > 0
        assert profile["camera"]["sensor_width_mm"] > 0
        assert profile["camera"]["focal_length_mm"] > 0
        assert isinstance(profile["camera"]["continuous_trigger"], bool)

    name, lito = drone_profile("litox1")
    assert name == "DJI Lito X1"
    assert lito["aircraft"]["drone_enum"] == 68
    assert lito["camera"]["focal_length_mm"] == 6.7
    assert (lito["camera"]["image_width_px"], lito["camera"]["image_height_px"]) == (4032, 3024)

    # The Mavic 3 Pro maps with its 4/3 Hasselblad camera, as on the Mavic 3 Classic.
    name, mavic3pro = drone_profile("mavic3pro")
    assert name == "DJI Mavic 3 Pro"
    assert mavic3pro["category"] == "consumer" and mavic3pro["aircraft"]["drone_enum"] == 68
    assert mavic3pro["camera"] == drone_profile("mavic3classic")[1]["camera"]
    assert (mavic3pro["aircraft"]["battery_time_min"], mavic3pro["aircraft"]["signal_range_km"]) == (43, 15.0)

    profiles["DJI Mini 3 Pro"]["camera"]["focal_length_mm"] = -1
    assert drone_profile("mini3pro")[1]["camera"]["focal_length_mm"] == 6.9


def test_enterprise_sensor_profiles():
    profiles = load_drone_profiles()
    for name, profile in profiles.items():
        sensors = profile.get("sensors")
        if not sensors:
            continue
        # The default camera is the first sensor, so clients that only read
        # "camera" (the website) plan with the drone's default sensor.
        first = {k: v for k, v in sensors[0].items() if k not in ("name", "code", "max_speed_ms")}
        assert first == profile["camera"], name
        for sensor in sensors:
            assert sensor["name"] and sensor["code"] and sensor["image_format"], name

    name, m4t = drone_profile("matrice4t")
    assert name == "DJI Matrice 4T"
    assert m4t["camera"]["image_width_px"] == 4032
    assert (m4t["aircraft"]["drone_enum"], m4t["camera"]["payload_enum"]) == (99, 89)
    # Drone sub 1 is the Matrice 4T, as Pilot 2 writes on save; 0 is the 4E.
    assert m4t["aircraft"]["drone_sub_enum"] == 1
    assert drone_profile("matrice4e")[1]["aircraft"]["drone_sub_enum"] == 0

    name, ir = drone_profile("matrice4t-ir")
    assert name == "DJI Matrice 4T"
    assert ir["sensor"] == "IR"
    assert (ir["camera"]["image_width_px"], ir["camera"]["image_format"]) == (640, "ir")
    assert "code" not in ir["camera"] and "name" not in ir["camera"]
    assert ir["aircraft"]["max_speed_ms"] == 7.2      # capped by the thermal sensor

    assert drone_profile("matrice4t-wide")[1]["aircraft"]["max_speed_ms"] == 21.0
    assert drone_profile("matrice4e")[1]["camera"]["payload_enum"] == 88
    assert drone_profile("mavic3m-rgb-ms")[1]["camera"]["payload_sub_enum"] == 3

# DJI WPML codes: (drone enum, drone sub enum, payload enum) per drone code.
DJI_ENTERPRISE_CODES = {
    "matrice4d": (100, 0, 98), "matrice4td": (100, 1, 99),
    "mavic3e": (77, 0, 66), "mavic3t": (77, 1, 67),
    "matrice3d": (91, 0, 80), "matrice3td": (91, 1, 81),
    "matrice30": (67, 0, 52), "matrice30t": (67, 1, 53),
}


def test_more_enterprise_drones():
    for code, expected in DJI_ENTERPRISE_CODES.items():
        name, profile = drone_profile(code)
        assert profile["category"] == "enterprise", name
        codes = (profile["aircraft"]["drone_enum"], profile["aircraft"]["drone_sub_enum"],
                 profile["camera"]["payload_enum"])
        assert codes == expected, name
        for sensor in profile.get("sensors", ()):
            assert sensor["payload_enum"] == expected[2], (name, sensor["name"])
            assert drone_profile(sensor["code"])[0] == name
    thermal = [code for code in DJI_ENTERPRISE_CODES if drone_profile(code)[1].get("sensors")]
    assert thermal == ["matrice4td", "mavic3t", "matrice3td", "matrice30t"]
    assert drone_profile("matrice4td-ir")[1]["aircraft"]["max_speed_ms"] == 7.2
    assert drone_profile("matrice30t-wide-ir")[1]["camera"]["image_format"] == "wide,ir"



if __name__ == "__main__":
    test_shared_drone_profiles()
    print("PASS  test_shared_drone_profiles")
    test_enterprise_sensor_profiles()
    print("PASS  test_enterprise_sensor_profiles")
    test_more_enterprise_drones()
    print("PASS  test_more_enterprise_drones")
