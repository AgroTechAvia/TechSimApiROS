"""Plan missing visualization components using live ROS publisher discovery."""

CAMERA = ("/drone_vision/image_from_sim", "/drone_vision/camera_info")
COMPONENT_TOPICS = {
    "lidar": "/drone_sensors/point_cloud",
    "kinematics": "/drone_state/pose",
    "aruco": "/drone_vision/image_with_marks",
}
REQUIRED_TOPICS = CAMERA + tuple(COMPONENT_TOPICS.values()) + ("/tf",)


def missing_components(publishers):
    camera_count = sum(bool(publishers.get(topic)) for topic in CAMERA)
    if camera_count == 1:
        raise RuntimeError("Camera is partially published; restart its node before teleop")
    missing = [] if camera_count == 2 else ["camera"]
    missing.extend(name for name, topic in COMPONENT_TOPICS.items()
                   if not publishers.get(topic))
    if not publishers.get("/tf") and "lidar" not in missing and "kinematics" not in missing:
        raise RuntimeError("Sensor topics exist but no TF publisher is available")
    return missing


def validate_shared_client(probe, requested, require_camera=False, require_kinematics=True):
    """Ensure a running owner matches the requested drone and connection."""
    import rclpy
    from rcl_interfaces.srv import GetParameters

    client = probe.create_client(GetParameters, "/teleop_control/get_parameters")
    if not client.wait_for_service(timeout_sec=10.0):
        raise RuntimeError("Shared API client exists but parameter service is unavailable")
    names = list(requested) + ["publish_camera", "publish_kinematics"]
    request = GetParameters.Request()
    request.names = names
    future = client.call_async(request)
    rclpy.spin_until_future_complete(probe, future, timeout_sec=10.0)
    if not future.done() or future.result() is None:
        raise RuntimeError("Shared API client did not return its connection settings")
    values = future.result().values
    actual = {name: (value.integer_value if name in ("port", "msp_port", "camera_id")
                     else value.bool_value if name in ("publish_camera", "publish_kinematics")
                     else value.double_value if name in ("camera_rate_hz", "step_size", "height_step", "yaw_step_degrees", "max_speed", "min_height", "max_height")
                     else value.string_value) for name, value in zip(names, values)}
    mismatches = [f"{name}: running={actual.get(name)!r}, requested={value!r}"
                  for name, value in requested.items() if actual.get(name) != value]
    if require_camera and not actual.get("publish_camera"):
        mismatches.append("shared client has camera publication disabled")
    if require_kinematics and not actual.get("publish_kinematics"):
        mismatches.append("shared client has kinematics publication disabled")
    if mismatches:
        raise RuntimeError("Shared API client settings differ; restart it or use matching parameters: "
                           + "; ".join(mismatches))
