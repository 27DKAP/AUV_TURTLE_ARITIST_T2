#!/usr/bin/env python3
import math
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String
from turtlesim.msg import Pose

from auv_turtle_artist.srv import GetStats


class StatsNode(Node):
    def __init__(self) -> None:
        super().__init__("stats_node")

        self._total_distance = 0.0
        self._shapes_completed = 0
        self._last_pose: Optional[Pose] = None

        self._dist_pub = self.create_publisher(Float64, "/distance_travelled", 10)
        self._pose_sub = self.create_subscription(Pose, "/turtle1/pose", self._on_pose, 10)
        self._shape_sub = self.create_subscription(String, "/shape_completed", self._on_shape_completed, 10)
        self._srv = self.create_service(GetStats, "get_stats", self._handle_get_stats)

        self.get_logger().info("stats_node started: publishing /distance_travelled and serving 'get_stats'.")

    def _on_pose(self, msg: Pose) -> None:
        if self._last_pose is not None:
            step_dist = math.hypot(msg.x - self._last_pose.x, msg.y - self._last_pose.y)
            if math.isfinite(step_dist) and step_dist >= 0.0:
                self._total_distance += step_dist
        self._last_pose = msg

        out = Float64()
        out.data = float(self._total_distance)
        self._dist_pub.publish(out)

    def _on_shape_completed(self, msg: String) -> None:
        self._shapes_completed += 1
        self.get_logger().info(
            f"Recorded completed shape '{msg.data}'. Total shapes={self._shapes_completed}, "
            f"total_distance={self._total_distance:.3f}"
        )

    def _handle_get_stats(self, request: GetStats.Request, response: GetStats.Response) -> GetStats.Response:
        del request
        response.total_distance = float(self._total_distance)
        response.shapes_completed = int(self._shapes_completed)
        return response


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = StatsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()