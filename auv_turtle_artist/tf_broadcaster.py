#!/usr/bin/env python3
import math
from typing import Optional

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from turtlesim.msg import Pose
from turtlesim.srv import Spawn


def yaw_to_quaternion(yaw: float) -> tuple:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


class TurtleTfBroadcaster(Node):
    def __init__(self) -> None:
        super().__init__("tf_broadcaster")

        self.declare_parameter("tf_rate_hz", 30.0)
        rate_hz = float(self.get_parameter("tf_rate_hz").value)
        if rate_hz <= 0.0:
            rate_hz = 30.0

        self._broadcaster = TransformBroadcaster(self)
        self._turtle1_pose: Optional[Pose] = None
        self._turtle2_pose: Optional[Pose] = None
        self._turtle2_spawned = False

        self.create_subscription(Pose, "/turtle1/pose", self._on_t1_pose, 10)
        self.create_subscription(Pose, "/turtle2/pose", self._on_t2_pose, 10)
        self._spawn_client = self.create_client(Spawn, "/spawn")

        self._timer = self.create_timer(1.0 / rate_hz, self._broadcast_transforms)
        self._spawn_timer = self.create_timer(1.0, self._ensure_turtle2_spawned)
        self.get_logger().info("tf_broadcaster broadcasting world -> turtle1 and world -> turtle2.")

    def _ensure_turtle2_spawned(self) -> None:
        if self._turtle2_spawned or self._turtle2_pose is not None:
            self._turtle2_spawned = True
            self._spawn_timer.cancel()
            return

        if not self._spawn_client.service_is_ready():
            return

        req = Spawn.Request()
        req.x = 3.0
        req.y = 3.0
        req.theta = 0.0
        req.name = "turtle2"
        future = self._spawn_client.call_async(req)
        future.add_done_callback(self._on_spawn_done)
        self._spawn_timer.cancel()

    def _on_spawn_done(self, future) -> None:
        try:
            resp = future.result()
            if resp is not None:
                self._turtle2_spawned = True
                self.get_logger().info(f"Spawned follower turtle '{resp.name}'.")
        except Exception as exc:
            self.get_logger().warn(f"Failed to spawn turtle2 (may already exist): {exc}")

    def _on_t1_pose(self, msg: Pose) -> None:
        self._turtle1_pose = msg

    def _on_t2_pose(self, msg: Pose) -> None:
        self._turtle2_pose = msg

    def _publish_pose_tf(self, child_frame: str, pose: Pose, stamp) -> None:
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = "world"
        t.child_frame_id = child_frame
        t.transform.translation.x = float(pose.x)
        t.transform.translation.y = float(pose.y)
        t.transform.translation.z = 0.0
        qx, qy, qz, qw = yaw_to_quaternion(float(pose.theta))
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self._broadcaster.sendTransform(t)

    def _broadcast_transforms(self) -> None:
        now = self.get_clock().now().to_msg()
        if self._turtle1_pose is not None:
            self._publish_pose_tf("turtle1", self._turtle1_pose, now)
        if self._turtle2_pose is not None:
            self._publish_pose_tf("turtle2", self._turtle2_pose, now)


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = TurtleTfBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()