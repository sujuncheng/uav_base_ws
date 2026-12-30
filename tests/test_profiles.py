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
from vehicle import MODELS, check, initialize, initialize_camera, initialize_servo
from uav_bringup.profile import flight_connection
from uav_servo.configuration import load_servo_config, validate_servo

SDK_KEYS = {"mid360": "MID360", "mid360s": "Mid360s", "mid360l": "Mid360l"}


class Profiles(unittest.TestCase):
    def test_simulated_servo_is_never_a_physical_serial_profile(self):
        path = ROOT / "src/uav_servo/config/simulation.yaml"
        config = yaml.safe_load(path.read_text())
        self.assertEqual(validate_servo(config, simulated=True)["port"], "simulated")
        with self.assertRaisesRegex(ValueError, "port"):
            validate_servo(config)
        with self.assertRaisesRegex(ValueError, "simulated"):
            validate_servo(dict(config, port="/dev/ttyUSB0"), simulated=True)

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

    def test_servo_profile_creation_legacy_cli_and_serial_settings(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "airframe with spaces"
            with self.assertRaises(ValueError):
                initialize_servo(root)
            initialize(root, "mid360s")
            path = root / "servo/servo.yaml"
            self.assertEqual(path.read_bytes(), (ROOT/"config/vehicles/servo.yaml").read_bytes())
            with self.assertRaisesRegex(ValueError, "position_flu_m"):
                load_servo_config(root)
            config = yaml.safe_load(path.read_text())
            config.update(position_flu_m=[.04, -.03, 0], channel=4, port="/dev/serial/by-id/usb-example",
                          baud=115200, idle_deg=[90]*6)
            path.write_text(yaml.safe_dump(config))
            with self.assertRaises(FileExistsError):
                initialize_servo(root)
            self.assertEqual(load_servo_config(root), config)
            for extra, expected in ((["vehicle:="+str(root)], config),
                                    (["port:=/dev/ttyUSB8", "baud:=38400"],
                                     dict(port="/dev/ttyUSB8", baud=38400))):
                params = yaml.safe_load(subprocess.check_output(
                    ["roslaunch", "--dump-params", "uav_servo", "servo.launch", *extra], timeout=10))
                for key, value in expected.items():
                    self.assertEqual(params["/uav_servo_serial/"+key], value)
            for key, value in (("port", "simulated"), ("port", "/dev/../tmp/port"), ("channel", 6),
                               ("idle_deg", [5]*2), ("closed_deg", 0), ("position_flu_m", [0, 1, float("nan")]),
                               ("baud", True), ("open_deg", 181), ("ack_timeout_s", .0)):
                with self.subTest(key=key), self.assertRaises(ValueError):
                    validate_servo(dict(config, **{key: value}))
            path.write_text(path.read_text()+"channel: 2\n")
            with self.assertRaisesRegex(ValueError, "重复"):
                load_servo_config(root)

    def test_old_profile_can_add_servo_without_touching_camera_or_fcu(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root/"vehicle.yaml").write_text("fcu_url: /dev/ttyS0:115200\n")
            initialize_camera(root)
            files = {f: f.read_bytes() for f in root.rglob("*") if f.is_file()}
            initialize_servo(root)
            for f, before in files.items():
                self.assertEqual(f.read_bytes(), before)
            self.assertTrue((root/"servo/servo.yaml").is_file())

    def test_mavros_connection_preserves_legacy_default_and_rejects_conflicts(self):
        vehicle = {"fcu_url": "/dev/ttyACM3:921600"}
        self.assertEqual(flight_connection(vehicle, {})["target_system_id"], 1)
        self.assertEqual(flight_connection(vehicle, {"target_system_id": 77})["target_system_id"], 77)
        for bad in (None, True, "1", 0, -1, 256):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                flight_connection(vehicle, {"target_system_id": bad})
        with self.assertRaisesRegex(ValueError, "冲突"):
            flight_connection(dict(vehicle, target_system_id=1), {"target_system_id": 77})
        with self.assertRaisesRegex(ValueError, "冲突"):
            flight_connection(vehicle, {"fcu_url": "other"})
        params = yaml.safe_load(subprocess.check_output(
            ["roslaunch", "--dump-params", "uav_bringup", "communication.launch", "tgt_system:=77",
             "fcu_url:="+vehicle["fcu_url"]], timeout=10))
        self.assertEqual(params["/mavros/target_system_id"], 77)
        self.assertEqual(params["/mavros/fcu_url"], vehicle["fcu_url"])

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
                self.assertEqual(check(directory, "calib"), (model, "/dev/ttyACM0:921600"))
                self.assertEqual(check(directory, "calib", with_system_id=True)[2], 1)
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
