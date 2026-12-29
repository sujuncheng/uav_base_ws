"""Offline checks. No device or ROS master is opened."""
import importlib.util
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, call, patch

import numpy as np
import yaml
from std_msgs.msg import Int32
from uav_cam import capture as camera_capture
from uav_servo import console

spec = importlib.util.spec_from_file_location(
    "camera", Path(__file__).resolve().parents[1] / "src/uav_cam/scripts/camera_publisher.py")
camera = importlib.util.module_from_spec(spec)
spec.loader.exec_module(camera)
cv = camera.cv2


def fake_camera():
    cap = Mock()
    cap.isOpened.return_value = True
    cap.getBackendName.return_value = "V4L2"
    controls = {cv.CAP_PROP_AUTO_EXPOSURE: 3, cv.CAP_PROP_EXPOSURE: 313}

    def set_property(prop, value):
        controls[prop] = value
        return True

    cap.set.side_effect = set_property
    cap.get.side_effect = controls.__getitem__
    return cap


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
            ros.get_param.return_value = {"device_id": "0", "fps": 20, "capture_fps": 30,
                                          "width": 1920, "height": 1080}
            ros.resolve_name.side_effect = lambda name: name
            ros.Publisher.side_effect = [image, info]
            ros.is_shutdown.side_effect = [False, False, True, True, True]
            cap = capture.return_value = fake_camera()
            cap.read.return_value = (True, np.zeros((48, 64, 3), dtype=np.uint8))
            camera.main()
            capture.assert_called_once_with(0, cv.CAP_V4L2)
            self.assertEqual(cap.set.call_args_list, [
                call(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*"MJPG")),
                call(cv.CAP_PROP_FRAME_WIDTH, 1920), call(cv.CAP_PROP_FRAME_HEIGHT, 1080),
                call(cv.CAP_PROP_BUFFERSIZE, 2), call(cv.CAP_PROP_FPS, 30)])
            ros.Rate.assert_called_once_with(20)
            frame = image.publish.call_args.args[0]
            calibration = info.publish.call_args.args[0]
            self.assertEqual(frame.header, calibration.header)
            self.assertEqual(frame.header.frame_id, "camera_optical_frame")
            self.assertEqual(frame.encoding, "bgr8")
            self.assertEqual((calibration.width, calibration.height), (64, 48))
            cap.release.assert_called_once()

    def test_exposure_restored_on_error(self):
        cap = fake_camera()
        with patch.object(cv, "VideoCapture", return_value=cap) as capture:
            with self.assertRaisesRegex(RuntimeError, "interrupted"):
                with camera.open_camera("/dev/video0", 1920, 1080, 30, "MJPG", 30):
                    self.assertEqual(cap.get(cv.CAP_PROP_AUTO_EXPOSURE), 1)
                    self.assertEqual(cap.get(cv.CAP_PROP_EXPOSURE), 300)
                    raise RuntimeError("interrupted")
            capture.assert_called_once_with("/dev/video0", cv.CAP_V4L2)
            self.assertEqual(cap.get(cv.CAP_PROP_EXPOSURE), 313)
            self.assertEqual(cap.get(cv.CAP_PROP_AUTO_EXPOSURE), 3)
            cap.release.assert_called_once()

    def test_reject_mismatched_calibration_before_publishing(self):
        calibration = camera.CameraInfo(width=640, height=480, K=[500, 0, 320, 0, 500, 240, 0, 0, 1])
        with patch.object(camera, "rospy") as ros, patch.object(camera, "load_info", return_value=calibration), \
                patch.object(cv, "VideoCapture") as capture:
            ros.get_param.return_value = {"device_id": 0, "width": 1920, "height": 1080}
            ros.resolve_name.side_effect = lambda name: name
            ros.is_shutdown.return_value = False
            cap = capture.return_value = fake_camera()
            cap.read.return_value = (True, np.zeros((1080, 1920, 3), dtype=np.uint8))
            with self.assertRaisesRegex(ValueError, "does not match calibration"):
                camera.main()
            ros.Publisher.return_value.publish.assert_not_called()
            cap.release.assert_called_once()

    def test_exposure_rejected_by_camera(self):
        cap = fake_camera()
        set_property = cap.set.side_effect

        def reject_30_ms(prop, value):
            return (prop, value) != (cv.CAP_PROP_EXPOSURE, 300) and set_property(prop, value)

        cap.set.side_effect = reject_30_ms
        with self.assertRaisesRegex(ValueError, "rejected"):
            with camera_capture.camera_exposure(cap, 30):
                self.fail("Manual exposure was not applied")
        self.assertEqual(cap.get(cv.CAP_PROP_AUTO_EXPOSURE), 3)
        self.assertEqual(cap.get(cv.CAP_PROP_EXPOSURE), 313)

    def test_driver_negotiation(self):
        cap = fake_camera()
        reported = {cv.CAP_PROP_FPS: 30, cv.CAP_PROP_FOURCC: cv.VideoWriter_fourcc(*"YUYV")}
        cap.get.side_effect = reported.__getitem__
        with patch.object(cv, "VideoCapture", return_value=cap), patch.object(camera_capture, "rospy") as ros:
            with camera.open_camera(0, 640, 480, 20, "MJPG", 0):
                self.assertEqual(ros.logwarn.call_count, 2)
                self.assertEqual(ros.logwarn.call_args_list[0].args[-1], "YUYV")
                self.assertEqual(ros.logwarn.call_args_list[1].args[-1], 30)

    def test_non_device_keeps_opencv_backend(self):
        cap = fake_camera()
        cap.get.side_effect = None
        cap.get.return_value = 0
        with patch.object(cv, "VideoCapture", return_value=cap) as capture:
            with camera.open_camera("video.avi", 640, 480, 30, "MJPG", 0):
                capture.assert_called_once_with("video.avi")
                self.assertNotIn(cv.CAP_PROP_BUFFERSIZE, [c.args[0] for c in cap.set.call_args_list])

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
