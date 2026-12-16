"""Offline checks. No device or ROS master is opened."""
import importlib.util
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np
import yaml
from std_msgs.msg import Int32
from uav_servo import console

spec = importlib.util.spec_from_file_location(
    "camera", Path(__file__).resolve().parents[1] / "src/uav_cam/scripts/camera_publisher.py")
camera = importlib.util.module_from_spec(spec)
spec.loader.exec_module(camera)


class Devices(unittest.TestCase):
    def test_calibration(self):
        self.assertEqual(camera.load_info("").K[0], 0)
        cfg = dict(image_width=640, image_height=480, distortion_model="plumb_bob",
                   camera_matrix={"data": [500, 0, 320, 0, 500, 240, 0, 0, 1]},
                   distortion_coefficients={"data": [0] * 5}, rectification_matrix={"data": [0] * 9},
                   projection_matrix={"data": [0] * 12})
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "intrinsics.yaml"
            path.write_text(yaml.safe_dump(cfg))
            self.assertEqual(camera.load_info(str(path)).K[0], 500)
            cfg["camera_matrix"]["data"].pop()
            path.write_text(yaml.safe_dump(cfg))
            with self.assertRaises(ValueError):
                camera.load_info(str(path))

    def test_single_frame(self):
        image, info = Mock(), Mock()
        with patch.object(camera, "rospy") as ros, patch.object(camera.cv2, "VideoCapture") as capture:
            ros.get_param.side_effect = lambda key, default: default
            ros.Publisher.side_effect = [image, info]
            ros.is_shutdown.side_effect = [False, False, True, True, True]
            capture.return_value.read.return_value = (True, np.zeros((48, 64, 3), dtype=np.uint8))
            camera.main()
            frame = image.publish.call_args.args[0]
            calibration = info.publish.call_args.args[0]
            self.assertEqual(frame.header, calibration.header)
            self.assertEqual(frame.header.frame_id, "camera_optical_frame")
            self.assertEqual((calibration.width, calibration.height), (64, 48))
            capture.return_value.release.assert_called_once()

    def test_servo_commands(self):
        for n in (3, 6):
            with patch.object(console, "rospy") as ros, patch("builtins.input") as read:
                read.side_effect = ["-10", " ".join(["90"] * n), "q"]
                publisher = ros.Publisher.return_value
                publisher.get_num_connections.return_value = 1
                ros.Subscriber.return_value.get_num_connections.return_value = 1
                ros.is_shutdown.return_value = False

                def receive(msg):
                    self.assertEqual(msg.data[1:], [90] * n)
                    ros.Subscriber.call_args.args[2](Int32(data=msg.data[0]))

                publisher.publish.side_effect = receive
                console.main(n)
                publisher.publish.assert_called_once()
                ros.loginfo.assert_called_once()


if __name__ == "__main__":
    unittest.main()
