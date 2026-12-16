"""No hardware, ROS master or running graph is needed for these checks."""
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
from vehicle import MODELS, check, initialize


class Profiles(unittest.TestCase):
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

    def test_no_implicit_calibration(self):
        for model in ("mid360", "mid360s"):
            with tempfile.TemporaryDirectory() as tmp:
                directory = Path(tmp) / "local profile"
                initialize(directory, model)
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
                with self.assertRaises(ValueError):
                    check(directory, "lio", "mid360s" if model == "mid360" else "mid360")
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
