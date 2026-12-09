"""Verify the installed API transforms local displacements at 90-degree yaw."""
import math
from types import SimpleNamespace
from agrotechsimapi import HighLevelSimClient

for yaw_ccw in (0.0, -math.pi / 2, math.pi / 2):
    dummy = SimpleNamespace(
        _control_mode="position", _yaw_mode="position",
        get_sim_kinematics=lambda: {"location": [2.0, 3.0, 1.0]},
        _get_yaw_cw=lambda: -yaw_ccw,
        _pid_pos_x=SimpleNamespace(max_control=0.0),
        _pid_pos_y=SimpleNamespace(max_control=0.0),
        _max_velocity=1.0,
        _cascade=SimpleNamespace(pid_configs={"pid_pos_x": {"max_control": 1.0},
                                              "pid_pos_y": {"max_control": 1.0}}),
        _simulator_alive=True, _is_abort=True)
    HighLevelSimClient.go_to_xy(dummy, "base_link", 0.25, 0.0, max_speed=0.5)
    x, y = dummy._target_position
    assert math.isclose(x, 2.0 + 0.25 * math.cos(yaw_ccw), abs_tol=1e-8)
    assert math.isclose(y, 3.0 + 0.25 * math.sin(yaw_ccw), abs_tol=1e-8)
print("PASS: installed API maps forward to local heading at 0 and +/-90 degrees")
