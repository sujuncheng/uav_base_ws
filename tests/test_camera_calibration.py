"""Offline camera checks using a synthetic lens, chessboard and airframe."""
import importlib.util
from pathlib import Path
import subprocess
import tempfile
import unittest

import cv2
import numpy as np
import yaml

from uav_cam.calibration import SteadyBoard, calibrate, new_view
from uav_cam.configuration import camera_file, load_camera_config, mount_pose, read_intrinsics

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("camera", ROOT / "src/uav_cam/scripts/camera_publisher.py")
camera = importlib.util.module_from_spec(spec)
spec.loader.exec_module(camera)


def write_views(directory, count=16, distorted=None):
    # Inner corners 9 x 6, 25 mm squares. Each source pixel is 0.5 mm.
    rows, cols = np.indices((350, 500))
    board = np.pad(np.uint8((rows // 50 + cols // 50) % 2 * 255), 30, constant_values=255)
    source = np.float32([[0, 0], [560, 0], [560, 410], [0, 410]]) - 0.5
    target = np.column_stack(((source + 0.5 - [280, 205]) / 2000, np.zeros(4)))
    k = np.float64([[600, 0, 480], [0, 605, 270], [0, 0, 1]])
    for i in range(count):
        theta = i * 2 * np.pi / 16
        rotation = np.array([0.42 * np.cos(theta), 0.32 * np.sin(theta), 0.18 * np.cos(3 * theta)])
        translation = np.array([0.14 * np.cos(3 * theta), 0.065 * np.sin(2 * theta), 0.51 + 0.05 * (i % 2)])
        points = cv2.projectPoints(target, rotation, translation, k, None)[0].reshape(-1, 2)
        warp = cv2.getPerspectiveTransform(source, np.float32(points))
        image = cv2.warpPerspective(board, warp, (960, 540), borderValue=160)
        image = cv2.GaussianBlur(image, (5, 5), 0.8)
        if i == distorted:
            # Still detectable, but not a projection of a flat checkerboard.
            y, x = np.indices(image.shape, dtype=np.float32)
            image = cv2.remap(image, x, y + 8 * np.sin(x / 28), cv2.INTER_LINEAR, borderValue=160)
        if not cv2.imwrite(str(directory / ("%02d.png" % i)), image):
            raise OSError("Could not create camera test image")
    return k


class CameraCalibration(unittest.TestCase):
    def test_airframe_and_raw_preview_parameter_resolution(self):
        with tempfile.TemporaryDirectory() as folder:
            source = Path(folder) / "camera/camera.yaml"
            source.parent.mkdir()
            source.write_bytes((ROOT / "config/vehicles/camera.yaml").read_bytes())
            config = load_camera_config(source)
            self.assertEqual(camera_file(config, "calibration_file", "intrinsics.yaml", for_write=True),
                             source.parent / "intrinsics.yaml")
            for raw in (False, True):
                cmd = ["roslaunch", "--dump-params", "uav_cam", "camera.launch",
                       "vehicle:=" + folder, "raw_only:=" + str(raw).lower()]
                params = yaml.safe_load(subprocess.check_output(cmd, text=True, timeout=15))
                self.assertEqual(params["/uav_cam_node/config_file"], str(source))
                self.assertEqual(params["/uav_cam_node/calibration_file"], "" if raw else "auto")
                self.assertEqual(params["/uav_cam_node/extrinsics_file"], "" if raw else "auto")
                self.assertIs(params["/uav_cam_node/publish_tf"], not raw)
                self.assertIs(params["/uav_cam_node/publish_rectified"], False)

    def test_wait_for_a_stationary_board(self):
        board = np.float32(np.mgrid[:9, :6].T.reshape(-1, 1, 2) * 60)
        steady = SteadyBoard((1920, 1080))
        # Only one pixel per frame, but more than four across the hold interval.
        for i in range(20):
            self.assertFalse(steady.update(board + [i, 0], i / 10))
        self.assertFalse(steady.update(None, 2.0))
        self.assertEqual(steady.progress, 0.0)
        self.assertFalse(steady.update(board, 2.1))
        self.assertFalse(steady.update(board, 2.5))
        self.assertFalse(steady.update(board, 2.8))  # three frames are insufficient
        self.assertTrue(steady.update(board[::-1] + 0.5, 2.9))
        self.assertFalse(steady.update(board, 3.8))  # stream paused
        self.assertFalse(steady.update(board + 30, 4.0))
        self.assertEqual(steady.progress, 0.0)

    def test_failed_fit_keeps_good_views_and_requires_a_replacement(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            images = folder / "views"
            images.mkdir()
            source = folder / "camera.yaml"
            source.write_text("width: 960\nheight: 540\n")
            output = folder / "intrinsics.yaml"
            cmd = ["rosrun", "uav_cam", "calibrate_camera.py", "--config", str(source),
                   "--images", str(images), "--samples", "12"]
            write_views(images, count=12, distorted=5)
            run = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
            self.assertNotEqual(run.returncode, 0)
            self.assertIn("已剔除 #06", run.stdout)
            self.assertIn("补拍未完成", run.stderr)
            self.assertFalse(output.exists())

            write_views(images, distorted=5)
            run = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
            self.assertEqual(run.returncode, 0, run.stdout + run.stderr)
            self.assertIn("保留 11 个视角", run.stdout)
            self.assertEqual(run.stdout.count("逐帧重投影"), 2)
            meta = yaml.safe_load(output.read_text())["calibration"]
            self.assertEqual(meta["sample_ids"], [i for i in range(1, 14) if i != 6])
            self.assertEqual(len(meta["per_view_rms_px"]), 12)
            self.assertLess(meta["rms_px"], 0.5)
            # All boards have the same number of corners.
            self.assertAlmostEqual(meta["rms_px"], np.sqrt(np.mean(np.square(meta["per_view_rms_px"]))))

    def test_offline_calibration_and_reload(self):
        with tempfile.TemporaryDirectory() as tmp:
            vehicle = Path(tmp) / "test vehicle"
            folder = vehicle / "camera"
            folder.mkdir(parents=True)
            config = yaml.safe_load((ROOT / "config/vehicles/camera.yaml").read_text())
            config.update(width=960, height=540)
            source = folder / "camera.yaml"
            source.write_text(yaml.safe_dump(config))
            config["config_file"] = str(source)
            self.assertIsNone(camera_file(config, "calibration_file", "intrinsics.yaml"))
            images = Path(tmp) / "views"
            images.mkdir()
            expected = write_views(images)
            cmd = ["rosrun", "uav_cam", "calibrate_camera.py", "--vehicle", str(vehicle),
                   "--images", str(images), "--samples", "12"]
            run = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
            self.assertEqual(run.returncode, 0, run.stdout + run.stderr)
            output = camera_file(config, "calibration_file", "intrinsics.yaml")
            self.assertEqual(output, folder / "intrinsics.yaml")
            saved = output.read_bytes()
            metadata = yaml.safe_load(saved)["calibration"]
            self.assertLess(metadata["rms_px"], 0.5)
            self.assertEqual(metadata["samples"], 12)
            info = camera.load_info(output)
            for field, value in read_intrinsics(output).items():
                self.assertEqual(getattr(info, field), value)
            self.assertEqual((info.width, info.height), (960, 540))
            self.assertEqual(len(info.D), 5)
            np.testing.assert_allclose(np.array(info.K).reshape(3, 3), expected, atol=5)
            maps = camera.rectification_maps(info)
            raw = cv2.imread(str(images / "00.png"))
            actual = cv2.remap(raw, *maps, interpolation=cv2.INTER_LINEAR)
            reference = cv2.undistort(raw, np.array(info.K).reshape(3, 3), np.array(info.D))
            self.assertLess(cv2.absdiff(reference, actual).mean(), 0.01)
            run = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
            self.assertNotEqual(run.returncode, 0)
            self.assertIn("--force", run.stderr)
            self.assertEqual(output.read_bytes(), saved)
            run = subprocess.run(cmd + ["--force", "--square-mm", "24.9"], capture_output=True,
                                 text=True, timeout=30)
            self.assertEqual(run.returncode, 0, run.stderr)
            self.assertEqual([p.read_bytes() for p in folder.glob("*.bak")], [saved])
            saved = output.read_bytes()
            self.assertEqual(yaml.safe_load(saved)["calibration"]["square_mm"], 24.9)
            # A failed recalibration must also leave the previous result intact.
            config["height"] = 480
            source.write_text(yaml.safe_dump({k: v for k, v in config.items() if k != "config_file"}))
            run = subprocess.run(cmd + ["--force"], capture_output=True, text=True, timeout=10)
            self.assertNotEqual(run.returncode, 0)
            self.assertIn("分辨率", run.stderr)
            self.assertEqual(output.read_bytes(), saved)

    def test_reject_repeated_and_degenerate_boards(self):
        view = np.float32(np.mgrid[:9, :6].T.reshape(-1, 1, 2) * 60)
        self.assertFalse(new_view(view[::-1], [view], (640, 480)))
        self.assertFalse(new_view(view + 1, [view], (640, 480)))
        self.assertTrue(new_view(view + 50, [view], (640, 480)))
        for views in ([view] * 4, [view * 0.2] * 10, [view + i * 5 for i in range(10)]):
            with self.assertRaises(ValueError):
                calibrate(views, (9, 6), 25.0, (640, 480), 1.0)
        with self.assertRaises(ValueError):
            camera.rectification_maps(camera.load_info(None))

    def test_mount_is_explicit_and_local(self):
        with tempfile.TemporaryDirectory() as tmp:
            config = {"config_file": str(Path(tmp) / "camera.yaml")}
            self.assertIsNone(mount_pose(config))
            path = Path(tmp) / "extrinsics.yaml"
            path.write_text("mount_xyz_q: []")
            self.assertIsNone(mount_pose(config))
            path.write_text("mount_xyz_q: [0.1, -0.2, 0.3, 0, 0, 0, 1]")
            self.assertEqual(mount_pose(config), [0.1, -0.2, 0.3, 0, 0, 0, 1])
            config["mount_xyz_q"] = "0 0 0 0 0 1 0"
            self.assertEqual(mount_pose(config), [0, 0, 0, 0, 0, 1, 0])
            for value in ("0 1", "0 0 0 0 0 0 0", "nan 0 0 0 0 0 1"):
                with self.assertRaises(ValueError):
                    mount_pose(dict(config, mount_xyz_q=value))
            self.assertIsNone(mount_pose(dict(config, publish_tf=False)))


if __name__ == "__main__":
    unittest.main()
