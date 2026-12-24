"""Use stub launchers only. No ROS master, SDK or physical serial port needed."""
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import time
import unittest


class Supervisor(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.ws = Path(self.tmp.name)
        for sub in ("scripts", "devel", "bin"):
            (self.ws / sub).mkdir()
        source = Path(__file__).resolve().parents[1]
        shutil.copy(source / "scripts/start_livox.sh", self.ws / "scripts")
        shutil.copy(source / "scripts/vehicle.py", self.ws / "scripts")
        (self.ws / "scripts/check_sensors.py").write_text("import sys; sys.exit(0)\n")
        (self.ws / "devel/setup.bash").write_text('export PATH="$PWD/bin"\n')
        for cmd in ("flock", "mkdir", "timeout", "grep", "seq", "date", "setsid", "sleep",
                    "python3", "tail"):
            (self.ws / "bin" / cmd).symlink_to(shutil.which(cmd))
        self.stub("rosnode", 'if [[ -f controller ]]; then echo /uav_ctrl_node; fi')
        self.stub("pgrep", "exit 1")
        self.stub("rosservice", 'echo /mavros/set_message_interval; echo "success: True"')
        self.stub("roslaunch", """
case "$*" in
    *communication.launch*) group=comm ;;
    *livox_ros_driver2*) group=driver ;;
    *localization.launch*) group=lio ;;
    *livox_mid360.launch*) group=calib ;;
    *) exit 2 ;;
esac
trap 'echo TERM > "$group.stopped"; exit 0' TERM
echo "$*" > "$group.args"
echo "$$" > "$group.pid"
while :; do sleep 0.05; done
""")
        self.log = (self.ws / "events").open("w")
        self.addCleanup(self.log.close)
        self.args = ["bash", "scripts/start_livox.sh", "lio", "--fcu", "fixture"]
        self.proc = subprocess.Popen(self.args, cwd=self.ws, stdout=self.log, stderr=subprocess.STDOUT)
        self.addCleanup(self.finish)
        self.wait_for("lio.pid")

    def stub(self, name, code):
        path = self.ws / "bin" / name
        path.write_text("#!/bin/bash\n" + code + "\n")
        path.chmod(0o755)

    def wait_for(self, filename):
        for _ in range(140):
            if (self.ws / filename).exists():
                return
            time.sleep(0.05)
        self.fail(filename + ": " + (self.ws / "events").read_text())

    def finish(self):
        (self.ws / "controller").unlink(missing_ok=True)
        if self.proc.poll() is None:
            self.proc.terminate()
            self.proc.wait(timeout=6)

    def fault(self, group, sibling):
        # Simulate a required node ending its launch group.
        os.kill(int((self.ws / (group + ".pid")).read_text()), signal.SIGTERM)
        self.wait_for(sibling + ".stopped")
        self.assertIsNone(self.proc.poll())
        self.assertFalse((self.ws / "comm.stopped").exists())
        self.finish()
        self.assertTrue((self.ws / "comm.stopped").exists())

    def test_vehicle(self):
        self.assertIn("msg_MID360s.launch", (self.ws / "driver.args").read_text())
        self.finish()
        for name in ("MID360", "MID360s", "MID360l"):
            with self.subTest(model=name):
                self.check_vehicle(name)
            self.finish()

    def check_vehicle(self, name):
        source = Path(__file__).resolve().parents[1]
        profile = self.ws / ("vehicle " + name)
        subprocess.run(["python3", str(source / "scripts/vehicle.py"), "init",
                        str(profile), "--model", name.lower()], check=True)
        args = self.args + ["--vehicle", str(profile)]
        self.assertNotEqual(subprocess.call(args, cwd=self.ws, stdout=self.log, timeout=3), 0)
        shutil.copyfile(source / "src/FAST_LIO/config/mid360.yaml", profile / "mapping.yaml")
        (self.ws / "lio.pid").unlink()
        self.proc = subprocess.Popen(args, cwd=self.ws, stdout=self.log, stderr=subprocess.STDOUT)
        self.wait_for("lio.pid")
        for group, file in (("comm", "mavros.yaml"), ("lio", "mapping.yaml"), ("driver", "lidar.json")):
            self.assertIn(str(profile / file), (self.ws / (group + ".args")).read_text())
        self.assertIn(f"msg_{name}.launch", (self.ws / "driver.args").read_text())
        self.assertIn("fcu_url:=fixture", (self.ws / "comm.args").read_text())

    def test_non_default_model_requires_calibration(self):
        self.finish()
        (self.ws / "comm.pid").unlink()
        for flag in ("--mid360", "--mid360l"):
            with self.subTest(flag=flag):
                self.proc = subprocess.Popen(self.args + [flag], cwd=self.ws, stdout=self.log,
                                             stderr=subprocess.STDOUT)
                self.assertEqual(self.proc.wait(timeout=3), 2)
                self.assertFalse((self.ws / "comm.pid").exists())
            self.finish()

    def test_mid360l_calibration(self):
        self.finish()
        args = ["bash", "scripts/start_livox.sh", "calib", "--mid360l", "--fcu", "fixture"]
        self.proc = subprocess.Popen(args, cwd=self.ws, stdout=self.log, stderr=subprocess.STDOUT)
        self.wait_for("calib.pid")
        self.assertIn("msg_MID360l.launch", (self.ws / "driver.args").read_text())

    def test_mapping_exit(self):
        second = subprocess.run(self.args, cwd=self.ws, stdout=self.log, timeout=3)
        self.assertNotEqual(second.returncode, 0)
        (self.ws / "controller").touch()
        self.proc.terminate()
        time.sleep(0.35)
        self.assertIsNone(self.proc.poll())
        self.assertFalse((self.ws / "lio.stopped").exists())
        self.fault("lio", "driver")

    def test_driver_exit(self):
        self.fault("driver", "lio")

    def test_mavros_exit(self):
        os.kill(int((self.ws / "comm.pid").read_text()), signal.SIGTERM)
        self.assertNotEqual(self.proc.wait(timeout=4), 0)
        self.assertTrue((self.ws / "lio.stopped").exists())
        self.assertTrue((self.ws / "driver.stopped").exists())


if __name__ == "__main__":
    unittest.main()
