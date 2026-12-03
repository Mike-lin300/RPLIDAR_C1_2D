"""Publish experimental planar odometry and TF from LaserScan messages."""

from math import cos, sin

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

from scan_matching import ScanOdometry, rotation


class ScanOdometryNode(Node):
    def __init__(self):
        super().__init__("c1_scan_odometry")
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.laser_frame = self.declare_parameter("laser_frame", "laser").value
        self.publish_tf = self.declare_parameter("publish_tf", True).value
        if not self.odom_frame or not self.laser_frame or self.odom_frame == self.laser_frame:
            raise ValueError("odom_frame and laser_frame must be nonempty and distinct")
        self.estimator = ScanOdometry()
        self.previous_status = None
        self.last_scan_at = None
        self.odom = self.create_publisher(Odometry, "odom", 10)
        self.status = self.create_publisher(DiagnosticArray, "diagnostics", 10)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None
        self.scan = self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.5, self.check_scan_timeout)

    def check_scan_timeout(self):
        if self.last_scan_at is None:
            return
        if (self.get_clock().now() - self.last_scan_at).nanoseconds > 750_000_000:
            self.report("scan_timeout", self.get_clock().now().to_msg())

    def report(self, status, stamp, details=None):
        diagnostic = DiagnosticStatus()
        diagnostic.name = "c1_scan_odometry"
        diagnostic.hardware_id = self.laser_frame
        diagnostic.level = {
            "initial": DiagnosticStatus.OK, "matched": DiagnosticStatus.OK,
            "lost": DiagnosticStatus.ERROR, "scan_timeout": DiagnosticStatus.STALE,
        }.get(status, DiagnosticStatus.WARN)
        diagnostic.message = status
        if details is not None:
            diagnostic.values = [
                KeyValue(key="matches", value=str(details.matches)),
                KeyValue(key="median_residual_m", value=str(details.residual)),
            ]
        message = DiagnosticArray()
        message.header.stamp = stamp
        message.status = [diagnostic]
        self.status.publish(message)
        if status != self.previous_status and status not in ("initial", "matched"):
            self.get_logger().warning(f"Scan odometry: {status}")
        self.previous_status = status

    def on_scan(self, scan):
        self.last_scan_at = self.get_clock().now()
        stamp = scan.header.stamp
        if scan.header.frame_id != self.laser_frame:
            self.report("unexpected_scan_frame", stamp)
            return
        result = self.estimator.update(scan, stamp.sec * 1_000_000_000 + stamp.nanosec)
        self.report(result.status, stamp, result)
        if result.status not in ("initial", "matched"):
            return

        x, y, yaw = self.estimator.pose
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = self.odom_frame
        message.child_frame_id = self.laser_frame
        message.pose.pose.position.x = float(x)
        message.pose.pose.position.y = float(y)
        orientation = message.pose.pose.orientation
        orientation.z = sin(yaw / 2)
        orientation.w = cos(yaw / 2)
        if result.step is not None:
            velocity = rotation(-result.step[2]) @ result.step[:2] / result.elapsed
            message.twist.twist.linear.x = float(velocity[0])
            message.twist.twist.linear.y = float(velocity[1])
            message.twist.twist.angular.z = float(result.step[2] / result.elapsed)

        # Placeholder variances. The estimator does not calculate calibrated uncertainty.
        for i in range(6):
            message.pose.covariance[i * 7] = 1_000_000.0
            message.twist.covariance[i * 7] = 1_000_000.0
        self.odom.publish(message)

        if self.tf is not None:
            transform = TransformStamped()
            transform.header = message.header
            transform.child_frame_id = message.child_frame_id
            transform.transform.translation.x = float(x)
            transform.transform.translation.y = float(y)
            transform.transform.rotation = orientation
            self.tf.sendTransform(transform)


def main():
    rclpy.init()
    node = None
    try:
        node = ScanOdometryNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
