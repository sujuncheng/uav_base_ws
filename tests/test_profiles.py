"""No hardware, ROS master or running graph is needed for these checks."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from check_target import verify
from vehicle import MODELS, check, initialize, initialize_camera

SDK_KEYS = {"mid360": "MID360", "mid360s": "Mid360s", "mid360l": "Mid360l"}


class Profiles(unittest.TestCase):
    def test_add_camera_without_replacing_existing_configuration(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp) / "existing vehicle"
            directory.mkdir()
            with self.assertRaises(ValueError):
                initialize_camera(directory)
            original = directory / "vehicle.yaml"
            original.write_text("model: mid360l\n")
            initialize_camera(directory)
            camera = directory / "camera"
            self.assertEqual(original.read_text(), "model: mid360l\n")
            (camera / "intrinsics.yaml").write_text("specific to this camera")
            with self.assertRaises(FileExistsError):
                initialize_camera(directory)
            self.assertEqual((camera / "intrinsics.yaml").read_text(), "specific to this camera")

    def test_demo_environment(self):
        fake = Mock()
        fake.hasParam.return_value = True
        sim = "http://127.0.0.1:11321"
        physical = "http://127.0.0.1:11311"
        for target, uri, clock, role in (("--sim", sim, True, False),
                                         ("--physical", physical, False, True)):
            fake.getParam.side_effect = [clock, role]
            verify(target, fake, uri)
            for values in ([clock, not role], [not clock, role], [clock, "false"]):
                fake.getParam.side_effect = values
                with self.assertRaises(ValueError):
                    verify(target, fake, uri)
        with self.assertRaises(ValueError):
            verify("--physical", fake, sim)
        self.assertEqual(subprocess.call(["bash", "start_demo.sh", "--cpp"]), 2)

    def test_driver_defaults(self):
        for model, key in SDK_KEYS.items():
            with self.subTest(model=model), tempfile.TemporaryDirectory() as tmp:
                directory = Path(tmp) / "profile"
                initialize(directory, model)
                path = directory / "lidar.json"
                net = json.loads(path.read_text())
                self.assertEqual(set(net).intersection(SDK_KEYS.values()), {key})
                name = MODELS[model]
                params = yaml.safe_load(subprocess.check_output(
                    ["roslaunch", "--dump-params", "livox_ros_driver2", f"msg_{name}.launch"], timeout=10))
                default = Path(params["/user_config_path"])
                self.assertEqual(default.name, f"{name}_config.json")
                self.assertEqual(json.loads(default.read_text()), net)
                self.assertEqual(params["/xfer_format"], 1)
                self.assertEqual(params["/multi_topic"], 0)
                self.assertEqual(params["/publish_freq"], 10.0)
                self.assertEqual(params["/frame_id"], "livox_frame")
                rviz = yaml.safe_load(subprocess.check_output(
                    ["roslaunch", "--dump-params", "livox_ros_driver2", f"rviz_{name}.launch",
                     "config_file:=" + str(path)], timeout=10))
                self.assertEqual(rviz["/user_config_path"], str(path))
                self.assertEqual(rviz["/xfer_format"], 0)
                device = net.pop(key)
                for other in set(SDK_KEYS.values()) - {key}:
                    path.write_text(json.dumps({**net, other: device}))
                    with self.assertRaises(ValueError):
                        check(directory, "calib")
                    path.write_text(json.dumps({**net, key: device, other: device}))
                    with self.assertRaises(ValueError):
                        check(directory, "calib")

    def test_no_implicit_calibration(self):
        for model in SDK_KEYS:
            with self.subTest(model=model), tempfile.TemporaryDirectory() as tmp:
                directory = Path(tmp) / "local profile"
                initialize(directory, model)
                camera = directory / "camera"
                self.assertFalse((camera / "intrinsics.yaml").exists())
                self.assertEqual(yaml.safe_load((camera / "extrinsics.yaml").read_text())["mount_xyz_q"], [])
                params = yaml.safe_load(subprocess.check_output([
                    "roslaunch", "--dump-params", "uav_cam", "camera.launch", f"vehicle:={directory}",
                    "fps:=12", "publish_tf:=false", "exposure_ms:=0"], timeout=10))
                self.assertEqual(params["/uav_cam_node/config_file"], str(camera / "camera.yaml"))
                self.assertEqual(params["/uav_cam_node/width"], 1920)
                self.assertEqual(params["/uav_cam_node/fps"], 12)
                self.assertFalse(params["/uav_cam_node/publish_tf"])
                with self.assertRaises(FileExistsError):
                    initialize(directory, model)
                self.assertEqual(check(directory, "calib")[0], model)
                with self.assertRaises(ValueError):
                    check(directory, "lio")
                config = yaml.safe_load((directory / "mapping.yaml").read_text())
                config["common"]["time_offset_lidar_to_imu"] = 0
                config["mapping"].update(extrinsic_R=[1, 0, 0, 0, 1, 0, 0, 0, 1], extrinsic_T=[0, 0, 0])
                (directory / "mapping.yaml").write_text(yaml.safe_dump(config))
                self.assertEqual(check(directory, "platform")[0], model)
                for other in SDK_KEYS.keys() - {model}:
                    with self.assertRaises(ValueError):
                        check(directory, "lio", other)
                # Exercise the installed launch include chain without opening a device.
                for package, launch, arg, file, expected in [
                    ("uav_bringup", "localization.launch", "config_file", "mapping.yaml", "/mapping/extrinsic_R"),
                    ("uav_bringup", "communication.launch", "mavros_config", "mavros.yaml", "/mavros/fcu_url"),
                    ("lidar_imu_init", "livox_mid360.launch", "config_file", "calibration.yaml",
                     "/initialization/mean_acc_norm"),
                    ("livox_ros_driver2", "msg_" + MODELS[model] + ".launch",
                     "config_file", "lidar.json", "/user_config_path")]:
                    result = subprocess.check_output(["roslaunch", "--dump-params", package, launch,
                                                      arg + ":=" + str(directory / file)], timeout=10)
                    params = yaml.safe_load(result)
                    self.assertIn(expected, params)
                    if file == "mapping.yaml":
                        self.assertEqual(params[expected], config["mapping"]["extrinsic_R"])
                    if file == "lidar.json":
                        self.assertEqual(params[expected], str(directory / file))


if __name__ == "__main__":
    unittest.main()
