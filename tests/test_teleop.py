"""Checks for step control without sending flight commands."""
import math
import threading
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import Twist
from computer_vision_functionality.teleop_node import StepControl


def setup_control():
    client = SimpleNamespace(
        getArm=Mock(return_value=True), armDrone=Mock(return_value=True),
        takeoff=Mock(return_value=True), boarding=Mock(return_value=True),
        getOdomOpticflow=Mock(return_value=[2.0, -3.0, 1.0]),
        go_to_xy=Mock(return_value=True), abort=Mock(),
        set_velocity_xy=Mock(), set_position_mode=Mock(),
        setHeight=Mock(return_value=True), set_target_height=Mock(),
        getRPY=Mock(return_value=[0.0, 0.0, 0.5]), setYaw=Mock(return_value=True))
    log = SimpleNamespace(info=Mock(), warning=Mock(), error=Mock())
    return StepControl(client, 0.5, 0.4, log), client


def twist(x=0.0, y=0.0):
    msg = Twist()
    msg.linear.x, msg.linear.y = float(x), float(y)
    return msg


def test_flight_lifecycle_and_body_relative_goal():
    control, client = setup_control()
    control.command(twist(1, 0))
    assert not client.go_to_xy.called
    assert control.arm()[0]
    assert control.takeoff()[0]
    control.command(twist(1, 1))
    control.worker.join(timeout=2)
    dx = 0.5 / math.sqrt(2)
    client.go_to_xy.assert_called_once_with("base_link", dx, dx, max_speed=0.4)
    assert control.land()[0]
    assert not control.ready


def test_busy_moves_are_not_queued_and_zero_aborts():
    control, client = setup_control()
    control.ready = True
    entered, released = threading.Event(), threading.Event()

    def move(*args, **kwargs):
        entered.set()
        return released.wait(timeout=2)

    client.go_to_xy.side_effect = move
    client.abort.side_effect = released.set
    control.command(twist(1, 0))
    assert entered.wait(1)
    control.command(twist(0, 1))
    control.command(twist())
    control.worker.join(timeout=2)
    assert client.go_to_xy.call_count == 1
    client.abort.assert_called_once()
    assert control.busy is None


def test_nonfinite_and_takeoff_while_disarmed():
    control, client = setup_control()
    client.getArm.return_value = False
    assert not control.takeoff()[0]
    control.ready = True
    control.command(twist(float("nan"), 1))
    assert not client.go_to_xy.called


def test_height_and_yaw_steps_use_api_conventions():
    control, client = setup_control()
    control.ready = True
    up = Twist()
    up.linear.z = 0.5
    control.command(up)
    control.worker.join(timeout=2)
    client.setHeight.assert_called_once_with(1.25)
    turn_left = Twist()
    turn_left.angular.z = 1.0
    control.command(turn_left)
    control.worker.join(timeout=2)
    client.setYaw.assert_called_once_with(-0.5 - math.radians(10))


def test_combined_axes_are_rejected():
    control, client = setup_control()
    control.ready = True
    msg = twist(1, 0)
    msg.angular.z = 1.0
    control.command(msg)
    assert not client.go_to_xy.called
    assert not client.setYaw.called


def test_failed_goal_switches_to_position_hold():
    control, client = setup_control()
    control.ready = True
    client.go_to_xy.return_value = False
    control.command(twist(1, 0))
    control.worker.join(timeout=2)
    client.set_velocity_xy.assert_called_once_with(0.0, 0.0)
    client.set_position_mode.assert_called_once()


def test_forward_is_a_body_relative_step_even_after_turn():
    control, client = setup_control()
    control.ready = True
    client.getRPY.return_value = [0.0, 0.0, -math.pi / 2]
    control.command(twist(1, 0))
    control.worker.join(timeout=2)
    client.go_to_xy.assert_called_once_with("base_link", 0.5, 0.0, max_speed=0.4)
