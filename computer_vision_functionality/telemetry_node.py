"""Publish simulator kinematics as pose and velocity in the initial frame."""
import math
from geometry_msgs.msg import PoseStamped, TwistStamped, TransformStamped
from tf2_ros import TransformBroadcaster
from .common import SimulatorNode, run_node


def finite_vector(data, name, size):
    values = data[name]
    if len(values) != size:
        raise ValueError(f"{name} must have {size} values")
    result = [float(value) for value in values]
    if not all(math.isfinite(value) for value in result):
        raise ValueError(f"{name} contains a non-finite value")
    return result


class KinematicsNode(SimulatorNode):
    def __init__(self):
        super().__init__("kinematics_from_sim")
        self.declare_parameter("frame_id", "odom")
        self.declare_parameter("child_frame_id", "base_link")
        self.declare_parameter("publish_tf", False)
        self.broadcaster = TransformBroadcaster(self) if self.get_parameter("publish_tf").value else None
        self.declare_parameter("pose_topic", "/drone_state/pose")
        self.declare_parameter("velocity_topic", "/drone_state/velocity")
        self.pose_pub = self.create_publisher(PoseStamped, self.get_parameter("pose_topic").value, 10)
        self.velocity_pub = self.create_publisher(TwistStamped, self.get_parameter("velocity_topic").value, 10)
        self.create_timer(self.period, self.poll)

    def publish_data(self):
        publish_kinematics(self, self.client.get_kinametics_data())


def publish_kinematics(self, data):
    location = finite_vector(data, "location", 3)
    orientation = finite_vector(data, "orientation", 4)
    norm = math.sqrt(sum(x * x for x in orientation))
    if norm < 1e-12:
        raise ValueError("orientation quaternion has zero length")
    orientation = [v / norm for v in orientation]
    linear = finite_vector(data, "linear_velocity", 3)
    angular = finite_vector(data, "angular_velocity", 3)
    pose = PoseStamped()
    pose.header.stamp = self.get_clock().now().to_msg()
    pose.header.frame_id = self.get_parameter("frame_id").value
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = location
    (pose.pose.orientation.x, pose.pose.orientation.y,
     pose.pose.orientation.z, pose.pose.orientation.w) = orientation
    velocity = TwistStamped()
    velocity.header = pose.header
    velocity.twist.linear.x, velocity.twist.linear.y, velocity.twist.linear.z = linear
    velocity.twist.angular.x, velocity.twist.angular.y, velocity.twist.angular.z = angular
    if self.broadcaster is not None:
        transform = TransformStamped()
        transform.header = pose.header
        transform.child_frame_id = self.get_parameter("child_frame_id").value
        transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = location
        transform.transform.rotation = pose.pose.orientation
        self.broadcaster.sendTransform(transform)
    self.pose_pub.publish(pose)
    self.velocity_pub.publish(velocity)


def main(args=None):
    run_node(KinematicsNode, args)