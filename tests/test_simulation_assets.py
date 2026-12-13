"""Validation test suite for SUNGUR-D Gazebo SDF simulation assets."""

from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
SIM_DIR = REPO_ROOT / "simulation"
MODEL_CONFIG_PATH = SIM_DIR / "models" / "sungur_d" / "model.config"
MODEL_SDF_PATH = SIM_DIR / "models" / "sungur_d" / "model.sdf"
WORLD_SDF_PATH = SIM_DIR / "worlds" / "teknofest_ida_arena.sdf"
SIM_README_PATH = SIM_DIR / "README.md"


def _parse_xml(path: Path) -> ET.Element:
    assert path.exists(), f"Missing simulation asset: {path}"
    tree = ET.parse(path)
    return tree.getroot()


class TestModelConfig:
    """Validate simulation/models/sungur_d/model.config."""

    def test_model_config_valid_xml_and_metadata(self) -> None:
        root = _parse_xml(MODEL_CONFIG_PATH)
        assert root.tag == "model"

        name = root.findtext("name")
        assert name == "sungur_d"

        sdf_el = root.find("sdf")
        assert sdf_el is not None
        assert sdf_el.attrib.get("version") == "1.9"
        assert (sdf_el.text or "").strip() == "model.sdf"

        author_name = root.findtext("author/name")
        assert author_name and "Arat Dynamics" in author_name

        description = root.findtext("description")
        assert description and "SUNGUR-D" in description


class TestSungurDModelSdf:
    """Validate simulation/models/sungur_d/model.sdf."""

    @pytest.fixture(scope="class")
    def model_el(self) -> ET.Element:
        root = _parse_xml(MODEL_SDF_PATH)
        assert root.tag == "sdf"
        assert root.attrib.get("version") == "1.9"
        model = root.find("model")
        assert model is not None
        assert model.attrib.get("name") == "sungur_d"
        return model

    def test_catamaran_hull_links_and_mass(self, model_el: ET.Element) -> None:
        links = {el.attrib["name"]: el for el in model_el.findall("link")}
        for required_link in ("base_link", "left_pontoon_link", "right_pontoon_link"):
            assert required_link in links, f"Missing hull link: {required_link}"

        total_mass = 0.0
        for name, link in links.items():
            mass_text = link.findtext("inertial/mass")
            assert mass_text is not None, f"Link {name} missing inertial/mass"
            mass = float(mass_text)
            assert mass > 0.0
            total_mass += mass

            for axis in ("ixx", "iyy", "izz"):
                val = float(link.findtext(f"inertial/inertia/{axis}") or "0")
                assert val > 0.0, f"Link {name} has non-positive {axis}"

        # Realistic catamaran total mass (~18 kg)
        assert 15.0 <= total_mass <= 22.0, f"Unexpected total mass: {total_mass} kg"

        # Verify 1.2 m length and 0.85 m overall beam from pontoons
        left_size = [
            float(v)
            for v in (
                links["left_pontoon_link"]
                .findtext("collision/geometry/box/size")
                .split()
            )
        ]
        left_pose = [
            float(v) for v in links["left_pontoon_link"].findtext("pose").split()
        ]
        assert pytest.approx(left_size[0], abs=0.05) == 1.20
        overall_beam = 2.0 * (abs(left_pose[1]) + left_size[1] / 2.0)
        assert pytest.approx(overall_beam, abs=0.05) == 0.85

    def test_dual_t200_thrusters_and_plugins(self, model_el: ET.Element) -> None:
        joints = {el.attrib["name"]: el for el in model_el.findall("joint")}
        for thruster_joint in ("left_thruster_joint", "right_thruster_joint"):
            assert thruster_joint in joints, f"Missing thruster joint: {thruster_joint}"
            assert joints[thruster_joint].attrib.get("type") == "revolute"

        thruster_plugins = [
            p
            for p in model_el.findall("plugin")
            if "Thruster" in p.attrib.get("name", "")
            or "thruster" in p.attrib.get("filename", "")
        ]
        configured_joints = {
            (p.findtext("joint_name") or "").strip() for p in thruster_plugins
        }
        assert "left_thruster_joint" in configured_joints
        assert "right_thruster_joint" in configured_joints

    def test_required_sensors_present(self, model_el: ET.Element) -> None:
        links = {el.attrib["name"]: el for el in model_el.findall("link")}

        # ZED2i RGB-D Camera
        assert "zed2i_camera_link" in links
        zed_sensor = links["zed2i_camera_link"].find("sensor")
        assert zed_sensor is not None
        assert zed_sensor.attrib.get("type") == "rgbd_camera"

        # RPLidar A3 (360-deg, 25 m GPU LiDAR)
        assert "rplidar_a3_link" in links
        lidar_sensor = links["rplidar_a3_link"].find("sensor")
        assert lidar_sensor is not None
        assert lidar_sensor.attrib.get("type") == "gpu_lidar"
        min_angle = float(lidar_sensor.findtext("lidar/scan/horizontal/min_angle"))
        max_angle = float(lidar_sensor.findtext("lidar/scan/horizontal/max_angle"))
        assert (max_angle - min_angle) >= 6.20  # ~2*pi (360 degrees)
        max_range = float(lidar_sensor.findtext("lidar/range/max"))
        assert pytest.approx(max_range, abs=0.1) == 25.0

        # IMU sensor
        assert "imu_link" in links
        imu_sensor = links["imu_link"].find("sensor")
        assert imu_sensor is not None
        assert imu_sensor.attrib.get("type") == "imu"

        # GPS NavSat sensor
        assert "gps_link" in links
        gps_sensor = links["gps_link"].find("sensor")
        assert gps_sensor is not None
        assert gps_sensor.attrib.get("type") == "navsat"


class TestTeknofestArenaWorldSdf:
    """Validate simulation/worlds/teknofest_ida_arena.sdf."""

    @pytest.fixture(scope="class")
    def world_el(self) -> ET.Element:
        root = _parse_xml(WORLD_SDF_PATH)
        assert root.tag == "sdf"
        assert root.attrib.get("version") == "1.9"
        world = root.find("world")
        assert world is not None
        assert world.attrib.get("name") == "teknofest_ida_arena"
        return world

    def test_environment_physics_lighting_and_water(self, world_el: ET.Element) -> None:
        physics = world_el.find("physics")
        assert physics is not None
        max_step = float(physics.findtext("max_step_size") or "0")
        assert 0.0 < max_step <= 0.01

        lights = {el.attrib.get("name"): el for el in world_el.findall("light")}
        assert "sun" in lights

        models = {el.attrib.get("name"): el for el in world_el.findall("model")}
        assert "water_plane" in models

    def test_sungur_d_included_at_start_station(self, world_el: ET.Element) -> None:
        includes = world_el.findall("include")
        sungur_includes = [
            inc
            for inc in includes
            if "sungur_d" in (inc.findtext("uri") or "")
            or inc.findtext("name") == "sungur_d"
        ]
        assert len(sungur_includes) == 1
        pose = sungur_includes[0].findtext("pose")
        assert pose is not None and len(pose.split()) == 6

    def test_parkur1_gn1_buoy_gates(self, world_el: ET.Element) -> None:
        model_names = [m.attrib.get("name", "") for m in world_el.findall("model")]
        red_buoys = [n for n in model_names if "parkur1" in n and "red" in n]
        green_buoys = [n for n in model_names if "parkur1" in n and "green" in n]

        assert len(red_buoys) >= 3, f"Expected >=3 red port buoys, found {red_buoys}"
        assert len(green_buoys) >= 3, f"Expected >=3 green starboard buoys, found {green_buoys}"

    def test_parkur2_obstacle_field(self, world_el: ET.Element) -> None:
        models = {m.attrib.get("name", ""): m for m in world_el.findall("model")}
        yellow_obs = [n for n in models if "parkur2" in n and "yellow" in n]
        black_obs = [n for n in models if "parkur2" in n and "black" in n]

        assert len(yellow_obs) >= 2, f"Expected yellow obstacles, found {yellow_obs}"
        assert len(black_obs) >= 2, f"Expected black obstacles, found {black_obs}"

        for obs_name in yellow_obs + black_obs:
            assert (models[obs_name].findtext("static") or "").strip().lower() == "true"

    def test_parkur3_docking_station_and_marker_bays(self, world_el: ET.Element) -> None:
        models = {m.attrib.get("name", ""): m for m in world_el.findall("model")}
        assert "parkur3_docking_station" in models

        dock_links = [
            link.attrib.get("name", "")
            for link in models["parkur3_docking_station"].findall("link")
        ]
        marker_links = [name for name in dock_links if "marker" in name]
        assert len(marker_links) >= 3, f"Expected >=3 docking bay markers, found {marker_links}"


def test_simulation_readme_exists() -> None:
    assert SIM_README_PATH.exists()
    content = SIM_README_PATH.read_text(encoding="utf-8")
    assert "teknofest_ida_arena.sdf" in content
    assert "sungur_d" in content
