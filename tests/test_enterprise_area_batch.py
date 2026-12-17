"""The Mavic 3E, 3T, 3M and Matrice 3D, 3TD, 30, 30T, checked against area
routes DJI Pilot 2 rebuilt from FlyPath routes on an RC Plus 2 (engine 2.5.1)."""

import json
from pathlib import Path

import pytest
from pyproj import Geod

from flypath_engine import plan_enterprise_area
from flypath_engine.enterprise import DIRECTION_CONVENTION
from flypath_engine.profiles import PROFILE_VERSION, drone_profile

FIXTURE = json.loads((Path(__file__).parent / "fixtures" / "pilot2_area_route_enterprise_batch.json")
                     .read_text(encoding="utf-8"))
GEOD = Geod(ellps="WGS84")
ROUTES = ("mavic3e", "matrice3d", "mavic3m-rgb", "mavic3m-rgb-ms", "mavic3t-wide",
          "matrice3td-wide", "matrice30", "matrice30t-wide")


def request(profile, altitude_m):
    settings = FIXTURE["settings"]
    return {
        "contract_version": 2,
        "operation": "plan_enterprise_area",
        "mapping_style": "2d",
        "survey_area": {"exterior": FIXTURE["exterior"], "holes": []},
        "drone_profile_id": profile,
        "profile_version": PROFILE_VERSION,
        "altitude_m": altitude_m,
        "speed_m_s": settings["speed_m_s"],
        "side_overlap_ratio": settings["side_overlap_ratio"],
        "margin_m": settings["margin_m"],
        "direction": {"mode": "manual", "convention": DIRECTION_CONVENTION,
                      "value_deg": settings["direction_deg"]},
        "capture": {"mode": "dji_interval", "shoot_type": settings["shoot_type"],
                    "front_overlap_ratio": settings["front_overlap_ratio"]},
        "finish_action": "return_to_home",
    }


def gsd_cm(camera, altitude_m=100):
    return altitude_m * camera["sensor_width_mm"] / camera["focal_length_mm"] / camera["image_width_px"] * 100


@pytest.mark.parametrize("code", ROUTES)
def test_lines_match_the_route_pilot2_rebuilt(code):
    pilot2 = FIXTURE["pilot2"][code]
    result = plan_enterprise_area(request(code, pilot2["altitude_m"]))
    native = [(point["longitude_deg"], point["latitude_deg"]) for point in pilot2["waypoints"]]
    planned = [(row["position"]["longitude_deg"], row["position"]["latitude_deg"])
               for row in result["route"]["waypoints"]]
    assert len(planned) == len(native)
    for point in planned:
        assert min(GEOD.inv(*point, *other)[2] for other in native) < 0.1
    assert result["statistics"]["route_distance_m"] == pytest.approx(pilot2["distance_m"], abs=0.5)


@pytest.mark.parametrize("code", ROUTES)
def test_gsd_and_codes_match_pilot2(code):
    pilot2 = FIXTURE["pilot2"][code]
    _, profile = drone_profile(code)
    camera = profile["camera"]
    assert round(gsd_cm(camera), 2) == pilot2["gsd_cm"]
    assert profile["aircraft"]["drone_sub_enum"] == pilot2["drone_sub_enum"]
    assert camera["payload_sub_enum"] == pilot2["payload_sub_enum"]
    assert camera["image_format"] == pilot2["image_format"]


def test_photo_counts_match_pilot2_on_the_mavic_3_series():
    # Pilot 2's flight time on the Matrice 30 route is about 5 s longer, one more photo.
    for code in ("mavic3e", "mavic3m-rgb", "mavic3m-rgb-ms", "mavic3t-wide"):
        pilot2 = FIXTURE["pilot2"][code]
        result = plan_enterprise_area(request(code, pilot2["altitude_m"]))
        assert result["statistics"]["photo_count"] == pilot2["photo_count"], code


def test_mavic_3e_matrice_3d_and_mavic_3m_rgb_use_the_matrice_4e_camera():
    keys = ("sensor_width_mm", "sensor_height_mm", "focal_length_mm", "image_width_px",
            "image_height_px", "pilot2_footprint_per_m")
    m4e = drone_profile("matrice4e")[1]["camera"]
    for code in ("mavic3e", "matrice3d", "mavic3m", "mavic3m-rgb"):
        camera = drone_profile(code)[1]["camera"]
        assert {key: camera[key] for key in keys} == {key: m4e[key] for key in keys}, code


def test_mavic_3t_and_matrice_3td_wide_map_with_12_mp_photos():
    for code in ("mavic3t", "mavic3t-wide", "matrice3td", "matrice3td-wide"):
        camera = drone_profile(code)[1]["camera"]
        assert (camera["image_width_px"], camera["image_height_px"]) == (4000, 3000), code
        assert camera["sensor_width_mm"] / camera["focal_length_mm"] == pytest.approx(6.4 / 4.55)


def test_pilot2_rebuilt_ir_routes_with_payload_sub_0_on_the_wide_layout():
    # Evidence for the open IR payload sub code: these IR routes came back with
    # the Wide lines, so sub 0 does not select the thermal camera in Pilot 2.
    for ir, wide in (("mavic3t-ir-payload-sub-0", "mavic3t-wide"),
                     ("matrice3td-ir-payload-sub-0", "matrice3td-wide"),
                     ("matrice30t-ir-payload-sub-0", "matrice30t-wide")):
        assert FIXTURE["pilot2"][ir]["image_format"] == "ir"
        assert FIXTURE["pilot2"][ir]["payload_sub_enum"] == 0
        assert FIXTURE["pilot2"][ir]["waypoints"] == FIXTURE["pilot2"][wide]["waypoints"]


if __name__ == "__main__":
    for name, test in list(globals().items()):
        if name.startswith("test_") and not hasattr(test, "pytestmark"):
            test()
            print("PASS ", name)
