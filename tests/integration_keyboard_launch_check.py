"""Run the real launch and terminal against a fake high-level flight client."""
import os
import pty
import select
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from tf2_msgs.msg import TFMessage
from rcl_interfaces.srv import GetParameters


FAKE = """
import os
import agrotechsimapi
class FakeFlight:
    def __init__(self, **kwargs):
        self.armed = False
        self._image_processing_timer = type("Timer", (), {"interval": 0.1})()
    def get_sim_kinematics(self):
        return {"location": [0.0, 0.0, 0.0], "orientation": [0.0, 0.0, 0.0, 1.0],
                "linear_velocity": [0.0, 0.0, 0.0], "angular_velocity": [0.0, 0.0, 0.0]}
    def getImage(self):
        assert self._image_processing_timer.interval == 1.0, "API sensor rate was not changed to 1 Hz"
        import numpy as np
        return np.zeros((480, 640, 3), dtype=np.uint8)
    def set_camera_id(self, camera_id): pass
    def connect(self, *args, **kwargs):
        path = os.environ.get("TEST_CLIENT_LOG")
        if path:
            with open(path, "a") as out: print("connect", file=out)
    def disconnect(self): pass
    def armDrone(self):
        if os.environ.get("TEST_ARM_FAIL") == "1": return False
        self.armed = True
        return True
    def getArm(self): return self.armed
    def takeoff(self): return True
    def boarding(self): return True
    def getOdomOpticflow(self): return [2.0, -3.0, 1.0]
    def getRPY(self): return [0.0, 0.0, 0.5]
    def go_to_xy(self, *args, **kwargs): return True
    def setHeight(self, value): return True
    def setYaw(self, value): return True
    def abort(self): pass
agrotechsimapi.HighLevelSimClient = FakeFlight
"""


def run_launch(fake_dir, domain, expected, exercise_keys, arm_fail=False, client_log=None,
               shared_owner=False, reverse_visual=False):
    pid, fd = pty.fork()
    if pid == 0:
        os.environ["ROS_DOMAIN_ID"] = str(domain)
        if arm_fail: os.environ["TEST_ARM_FAIL"] = "1"
        if client_log: os.environ["TEST_CLIENT_LOG"] = client_log
        os.environ["PYTHONPATH"] = fake_dir + os.pathsep + os.environ.get("PYTHONPATH", "")
        os.execvp("ros2", ["ros2", "launch", "computer_vision_functionality",
                           "keyboard_flight.launch.py", "rviz:=false"])
    output = ""
    def wait_for(needle, timeout=30):
        nonlocal output
        deadline = time.monotonic() + timeout
        while needle not in output and time.monotonic() < deadline:
            ready, _, _ = select.select([fd], [], [], 0.1)
            if ready:
                try:
                    output += os.read(fd, 65536).decode(errors="replace")
                except OSError:
                    break
        if needle not in output:
            raise AssertionError(f"Missing {needle!r} in launch output:\n{output[-6000:]}")
    try:
        wait_for(expected)
        if arm_fail:
            wait_for("arm failed: Arming failed")
            assert "takeoff: Takeoff complete" not in output
            print("PASS: failed arm prevents takeoff")
            return
        wait_for("takeoff: Takeoff complete")
        if reverse_visual:
            env = dict(os.environ)
            env["ROS_DOMAIN_ID"] = str(domain)
            env["PYTHONPATH"] = fake_dir + os.pathsep + env.get("PYTHONPATH", "")
            if client_log: env["TEST_CLIENT_LOG"] = client_log
            connections = Path(client_log).read_text().splitlines()
            visual = subprocess.run(
                ["ros2", "launch", "computer_vision_functionality",
                 "visualization.launch.py", "rviz:=false"],
                env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, timeout=25)
            assert visual.returncode == 0 and "Reusing existing teleop_control" in visual.stdout, visual.stdout
            assert Path(client_log).read_text().splitlines() == connections, "Reverse order created another client"
            print("PASS: visualization reuses client started by keyboard")
        if exercise_keys:
            for key, message in ((b"w", "Moving in base_link"), (b"z", "Setting height"),
                                 (b"q", "Turning by")):
                os.write(fd, key)
                if shared_owner:
                    time.sleep(0.5)
                else:
                    wait_for(message)
            os.write(fd, b"p")
            wait_for("land: Landing complete")
        print("PASS:", expected)
    finally:
        try:
            os.write(fd, b"\x03")
        except OSError:
            pass
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            result, _ = os.waitpid(pid, os.WNOHANG)
            if result:
                break
            time.sleep(0.1)
        else:
            os.kill(pid, signal.SIGKILL)
            os.waitpid(pid, 0)
        os.close(fd)


def main():
    assert os.environ.get("ROS_DOMAIN_ID") == "82"
    rclpy.init()
    probe = Node("shared_client_integration_probe")
    try:
        with tempfile.TemporaryDirectory(prefix="fake-flight-") as directory:
            Path(directory, "sitecustomize.py").write_text(FAKE)
            client_log = str(Path(directory, "connections.txt"))
            env = dict(os.environ)
            env["PYTHONPATH"] = directory + os.pathsep + env.get("PYTHONPATH", "")
            env["TEST_CLIENT_LOG"] = client_log
            with tempfile.TemporaryFile(mode="w+") as output:
                visual = subprocess.Popen(
                    ["ros2", "launch", "computer_vision_functionality",
                     "visualization.launch.py", "rviz:=false"],
                    env=env, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    deadline = time.monotonic() + 25
                    required = ("/drone_state/pose", "/drone_vision/image_from_sim",
                                "/drone_vision/camera_info", "/drone_sensors/point_cloud",
                                "/drone_vision/image_with_marks", "/tf")
                    while time.monotonic() < deadline:
                        rclpy.spin_once(probe, timeout_sec=0.1)
                        if all(probe.count_publishers(topic) for topic in required):
                            break
                        if visual.poll() is not None:
                            break
                    if not all(probe.count_publishers(topic) for topic in required):
                        output.seek(0)
                        raise AssertionError("Shared visualization did not start:\n" + output.read()[-6000:])
                    assert probe.count_publishers("/drone_state/pose") == 1
                    assert probe.count_publishers("/drone_vision/image_from_sim") == 1
                    for node_name, parameter, expected in (
                            ("point_cloud_from_sim", "rate_hz", 5.0),
                            ("image_from_sim", "rate_hz", 1.0),
                            ("teleop_control", "camera_rate_hz", 1.0)):
                        client = probe.create_client(GetParameters, f"/{node_name}/get_parameters")
                        assert client.wait_for_service(timeout_sec=5), node_name
                        request = GetParameters.Request()
                        request.names = [parameter]
                        future = client.call_async(request)
                        rclpy.spin_until_future_complete(probe, future, timeout_sec=5)
                        assert future.result() is not None, node_name
                        value = future.result().values[0].double_value
                        assert value == expected, (node_name, parameter, value)
                    assert Path(client_log).read_text().splitlines() == ["connect"]
                    run_launch(directory, 82, "Missing visualization components: none", True,
                               client_log=client_log, shared_owner=True)
                    output.seek(0)
                    logs = output.read()
                    for text in ("Moving in base_link", "Setting height", "Turning by"):
                        assert text in logs, f"Missing {text} in shared owner log"
                    assert Path(client_log).read_text().splitlines() == ["connect"], "Second API client connected"
                    mismatch = subprocess.run(
                        ["ros2", "launch", "computer_vision_functionality",
                         "keyboard_flight.launch.py", "rviz:=false", "drone_preset:=edu"],
                        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                        text=True, timeout=20)
                    assert mismatch.returncode != 0 and "settings differ" in mismatch.stdout, mismatch.stdout
                    assert Path(client_log).read_text().splitlines() == ["connect"], "Mismatch connected another client"
                    assert visual.poll() is None, "Keyboard shutdown stopped existing visualization"
                    assert probe.count_publishers("/drone_state/pose") == 1
                    assert probe.count_publishers("/drone_vision/image_from_sim") == 1
                    print("PASS: visualization and keyboard reuse one API connection")
                finally:
                    if visual.poll() is None:
                        os.killpg(visual.pid, signal.SIGINT)
                        try: visual.wait(timeout=8)
                        except subprocess.TimeoutExpired:
                            os.killpg(visual.pid, signal.SIGKILL)
                            visual.wait()
            # sensors.launch uses the same shared owner and can be reused by teleop.launch.
            deadline = time.monotonic() + 10
            while probe.count_publishers("/drone_state/pose") and time.monotonic() < deadline:
                rclpy.spin_once(probe, timeout_sec=0.1)
            with tempfile.TemporaryFile(mode="w+") as output:
                sensors = subprocess.Popen(
                    ["ros2", "launch", "computer_vision_functionality",
                     "sensors.launch.py", "lidar3d:=false"],
                    env=env, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    deadline = time.monotonic() + 20
                    while time.monotonic() < deadline:
                        rclpy.spin_once(probe, timeout_sec=0.1)
                        if (probe.count_publishers("/drone_state/pose")
                                and probe.count_publishers("/drone_vision/image_from_sim")):
                            break
                        if sensors.poll() is not None:
                            break
                    if not probe.count_publishers("/drone_state/pose"):
                        output.seek(0)
                        raise AssertionError("sensors.launch failed:\n" + output.read()[-6000:])
                    reuse = subprocess.run(
                        ["ros2", "launch", "computer_vision_functionality", "teleop.launch.py"],
                        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                        text=True, timeout=20)
                    assert reuse.returncode == 0 and "Reusing existing teleop_control" in reuse.stdout, reuse.stdout
                    assert Path(client_log).read_text().splitlines() == ["connect", "connect"]
                    assert probe.count_publishers("/drone_state/pose") == 1
                    print("PASS: sensors and teleop launch reuse one API connection")
                finally:
                    if sensors.poll() is None:
                        os.killpg(sensors.pid, signal.SIGINT)
                        try: sensors.wait(timeout=8)
                        except subprocess.TimeoutExpired:
                            os.killpg(sensors.pid, signal.SIGKILL)
                            sensors.wait()
            run_launch(directory, 83, "Missing visualization components: camera, lidar, kinematics, aruco",
                       True, client_log=client_log, reverse_visual=True)
            run_launch(directory, 83, "Missing visualization components: camera, lidar, kinematics, aruco",
                       False, arm_fail=True, client_log=client_log)
    finally:
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
