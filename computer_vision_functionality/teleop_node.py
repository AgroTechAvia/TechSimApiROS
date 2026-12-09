"""Discrete keyboard commands mapped to API go_to_xy goals in odometry."""
import math
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger


class StepControl:
    """Serialize flight operations; ignore extra movement commands while busy."""
    def __init__(self, client, step_size, max_speed, log, height_step=0.25, yaw_step_degrees=10.0, min_height=0.3, max_height=20.0):
        if not math.isfinite(step_size) or step_size <= 0:
            raise ValueError("step_size must be positive and finite")
        if not math.isfinite(max_speed) or max_speed <= 0:
            raise ValueError("max_speed must be positive and finite")
        if not all(math.isfinite(v) and v > 0 for v in (height_step, yaw_step_degrees)):
            raise ValueError("height and yaw steps must be positive and finite")
        if not all(math.isfinite(v) for v in (min_height, max_height)) or min_height < 0 or max_height <= min_height:
            raise ValueError("invalid height limits")
        self.height_step = height_step
        self.yaw_step = math.radians(yaw_step_degrees)
        self.min_height, self.max_height = min_height, max_height
        self.cancelled = threading.Event()
        self.client = client
        self.step_size = step_size
        self.max_speed = max_speed
        self.log = log
        self.lock = threading.Lock()
        self.busy = None
        self.ready = False
        self.worker = None

    def start_operation(self, name):
        with self.lock:
            if self.busy:
                return False
            self.busy = name
            return True

    def finish_operation(self):
        with self.lock:
            self.busy = None

    def arm(self):
        if not self.start_operation("arm"):
            return False, "Another operation is in progress"
        try:
            ok = bool(self.client.armDrone())
            return ok, "Armed" if ok else "Arming failed"
        finally:
            self.finish_operation()

    def takeoff(self):
        if not self.start_operation("takeoff"):
            return False, "Another operation is in progress"
        try:
            if not self.client.getArm():
                return False, "Arm the drone first"
            if self.ready:
                return False, "Already in flight"
            ok = bool(self.client.takeoff())
            self.ready = ok
            return ok, "Takeoff complete" if ok else "Takeoff failed"
        finally:
            self.finish_operation()

    def land(self):
        if not self.start_operation("land"):
            return False, "Another operation is in progress"
        try:
            if not self.ready:
                return False, "No active takeoff"
            ok = bool(self.client.boarding())
            if ok:
                self.ready = False
            return ok, "Landing complete" if ok else "Landing failed"
        finally:
            self.finish_operation()

    def command(self, msg):
        x, y = float(msg.linear.x), float(msg.linear.y)
        z, yaw = float(msg.linear.z), float(msg.angular.z)
        if not all(math.isfinite(v) for v in (x, y, z, yaw)):
            self.log.warning("Ignoring non-finite motion command")
            return
        xy_active = math.hypot(x, y) > 1e-9
        z_active, yaw_active = abs(z) > 1e-9, abs(yaw) > 1e-9
        if sum((xy_active, z_active, yaw_active)) > 1:
            self.log.warning("Use one motion type per step")
            return
        with self.lock:
            if not (xy_active or z_active or yaw_active):
                if self.busy in ("move", "height", "yaw"):
                    self.cancelled.set()
                    self.client.abort()
                return
            if not self.ready or self.busy:
                return
            kind = "move" if xy_active else ("height" if z_active else "yaw")
            self.busy = kind
            self.cancelled.clear()
            self.worker = threading.Thread(target=self._motion, args=(kind, x, y, z, yaw), daemon=True)
            self.worker.start()

    def _motion(self, kind, x, y, z, yaw):
        try:
            if kind == "move":
                # API converts a body-frame displacement to the current odom frame.
                scale = self.step_size / math.hypot(x, y)
                forward, left = x * scale, y * scale
                self.log.info(f"Moving in base_link ({forward:.2f}, {left:.2f})")
                ok = self.client.go_to_xy("base_link", forward, left, max_speed=self.max_speed)
            elif kind == "height":
                current = float(self.client.getOdomOpticflow()[2])
                if not math.isfinite(current):
                    raise ValueError("No valid height")
                target = max(self.min_height, min(self.max_height, current + math.copysign(self.height_step, z)))
                self.log.info(f"Setting height to {target:.2f} m")
                ok = self.client.setHeight(target)
                if self.cancelled.is_set() or not ok:
                    self.client.set_target_height(max(0.0, float(self.client.getOdomOpticflow()[2])))
            else:
                current_ccw = float(self.client.getRPY()[2])
                if not math.isfinite(current_ccw):
                    raise ValueError("No valid yaw")
                target_cw = -current_ccw - math.copysign(self.yaw_step, yaw)
                self.log.info(f"Turning by {math.degrees(math.copysign(self.yaw_step, yaw)):.1f} degrees (ROS)")
                ok = self.client.setYaw(target_cw)
                if self.cancelled.is_set() or not ok:
                    self.client.setYaw(-float(self.client.getRPY()[2]))
            if not ok:
                if kind == "move":
                    self.client.set_velocity_xy(0.0, 0.0)
                    self.client.set_position_mode()
                self.log.warning(f"{kind} did not reach its target")
        except Exception as exc:
            self.log.error(f"{kind} failed: {exc}")
            if kind == "move":
                try:
                    self.client.set_velocity_xy(0.0, 0.0)
                    self.client.set_position_mode()
                except Exception as stop_exc:
                    self.log.error(f"Could not enter position hold: {stop_exc}")
        finally:
            self.finish_operation()

    def close(self):
        with self.lock:
            if self.busy in ("move", "height", "yaw"):
                self.cancelled.set()
                self.client.abort()
            worker = self.worker
        if worker is not None:
            worker.join(timeout=3.0)


class TeleopNode(Node):
    def __init__(self):
        super().__init__("teleop_control")
        for name, value in (("host_ip", "127.0.0.1"), ("port", 8080),
                            ("msp_port", 5762), ("step_size", 0.25),
                            ("max_speed", 0.5), ("drone_name", "EDU_EXTENDED"),
                            ("calibration", "edu-ext"), ("height_step", 0.25),
                            ("yaw_step_degrees", 10.0), ("min_height", 0.3),
                            ("max_height", 20.0), ("publish_camera", True),
                            ("publish_kinematics", True), ("camera_rate_hz", 1.0),
                            ("camera_id", 0), ("capture_type", "color")):
            self.declare_parameter(name, value)
        from agrotechsimapi import HighLevelSimClient, CaptureType
        capture_name = self.get_parameter("capture_type").value
        try:
            capture_type = CaptureType[capture_name]
        except KeyError as exc:
            raise ValueError(f"Unknown capture_type: {capture_name}") from exc
        self.client = HighLevelSimClient(
            drone_name=self.get_parameter("drone_name").value,
            calibration=self.get_parameter("calibration").value)
        self.control = StepControl(self.client, float(self.get_parameter("step_size").value),
                                   float(self.get_parameter("max_speed").value), self.get_logger(),
                                   height_step=float(self.get_parameter("height_step").value),
                                   yaw_step_degrees=float(self.get_parameter("yaw_step_degrees").value),
                                   min_height=float(self.get_parameter("min_height").value),
                                   max_height=float(self.get_parameter("max_height").value))
        profile = getattr(self.client, "calibration", None)
        status = profile.get("status", "unknown") if isinstance(profile, dict) else "unknown"
        self.get_logger().info(f"PID calibration: {self.get_parameter('calibration').value}; status={status}; "
                               f"drone_name={self.get_parameter('drone_name').value} (takeoff height preset)")
        if status == "needs_review":
            self.get_logger().warning("The selected API calibration is marked needs_review")
        camera_rate = float(self.get_parameter("camera_rate_hz").value)
        if not math.isfinite(camera_rate) or camera_rate <= 0:
            raise ValueError("camera_rate_hz must be positive and finite")
        self.get_logger().warning("Connecting flight control resets/disarms API RC state")
        self.client.connect(self.get_parameter("host_ip").value,
                            int(self.get_parameter("msp_port").value),
                            sim_port=int(self.get_parameter("port").value))
        # TechSimApi 1.2.0 starts this internal sensor timer at 10 Hz. Its
        # LoopingTimer exposes interval; pinning API 1.2.0 makes this explicit.
        timer = getattr(self.client, "_image_processing_timer", None)
        if timer is None or not hasattr(timer, "interval"):
            self.client.disconnect()
            raise RuntimeError("TechSimApi sensor timer is unavailable")
        timer.interval = 1.0 / camera_rate
        self.client._ros_camera_rate_hz = camera_rate
        if capture_name != "color":
            sensor_client = self.client._sensors_client
            capture = sensor_client.get_camera_capture
            def capture_mode(camera_id=0):
                return capture(camera_id=camera_id, type=capture_type)
            sensor_client.get_camera_capture = capture_mode
        self.create_subscription(Twist, "/cmd_vel", self.control.command, 10)
        self.create_service(Trigger, "/teleop/arm", self._service(self.control.arm))
        self.create_service(Trigger, "/teleop/takeoff", self._service(self.control.takeoff))
        self.create_service(Trigger, "/teleop/land", self._service(self.control.land))
        self.get_logger().info("Teleop ready; arm and take off with ROS services")

    def _service(self, operation):
        def callback(request, response):
            try:
                response.success, response.message = operation()
            except Exception as exc:
                response.success, response.message = False, str(exc)
                self.get_logger().error(f"Flight operation failed: {exc}")
            return response
        return callback

    def destroy_node(self):
        self.control.close()
        self.client.disconnect()
        return super().destroy_node()


def main(args=None):
    from rclpy.executors import MultiThreadedExecutor
    from .cached_publishers import CachedCameraNode, CachedKinematicsNode

    rclpy.init(args=args)
    node = None
    cached = []
    executor = None
    try:
        node = TeleopNode()
        if node.get_parameter("publish_kinematics").value:
            cached.append(CachedKinematicsNode(node.client))
        if node.get_parameter("publish_camera").value:
            cached.append(CachedCameraNode(node.client))
        executor = MultiThreadedExecutor(num_threads=3)
        for instance in [node] + cached:
            executor.add_node(instance)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        for instance in cached:
            instance.destroy_node()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
