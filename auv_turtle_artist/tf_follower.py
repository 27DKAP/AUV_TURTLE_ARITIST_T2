#!/usr/bin/env python3
from typing import Optional

from geometry_msgs.msg import Twist
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener

from geometry import clamp_follower_command


class TurtleTfFollower(Node):
    def __init__(self) -> None:
        super().__init__("tf_follower")

        self.declare_parameter("standoff_distance", 1.5)
        self.declare_parameter("follow_kp_linear", 1.5)
        self.declare_parameter("follow_kp_angular", 4.0)
        self.declare_parameter("max_follow_linear_speed", 3.0)
        self.declare_parameter("max_follow_angular_speed", 4.0)
        self.declare_parameter("control_rate_hz", 30.0)

        self._standoff = float(self.get_parameter("standoff_distance").value)
        self._kp_lin = float(self.get_parameter("follow_kp_linear").value)
        self._kp_ang = float(self.get_parameter("follow_kp_angular").value)
        self._max_lin = float(self.get_parameter("max_follow_linear_speed").value)
        self._max_ang = float(self.get_parameter("max_follow_angular_speed").value)
        rate_hz = float(self.get_parameter("control_rate_hz").value)
        if rate_hz <= 0.0:
            rate_hz = 30.0

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._cmd_pub = self.create_publisher(Twist, "/turtle2/cmd_vel", 10)
        self._timer = self.create_timer(1.0 / rate_hz, self._control_step)

        self.get_logger().info(
            f"tf_follower tracking 'turtle1' from 'turtle2' with standoff={self._standoff}m."
        )

    def _control_step(self) -> None:
        try:
            trans = self._tf_buffer.lookup_transform(
                "turtle2",
                "turtle1",
                rclpy.time.Time(),
                timeout=Duration(seconds=0.1),
            )
        except TransformException:
            return

        dx = float(trans.transform.translation.x)
        dy = float(trans.transform.translation.y)

        lin_cmd, ang_cmd, _ = clamp_follower_command(
            dx=dx,
            dy=dy,
            standoff=self._standoff,
            kp_linear=self._kp_lin,
            kp_angular=self._kp_ang,
            max_linear=self._max_lin,
            max_angular=self._max_ang,
        )

        cmd = Twist()
        cmd.linear.x = lin_cmd
        cmd.angular.z = ang_cmd
        self._cmd_pub.publish(cmd)


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = TurtleTfFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()