#!/usr/bin/env python3
import math
import time
from typing import Optional

from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from turtlesim.srv import SetPen

from auv_turtle_artist.action import DrawShape
from geometry import (
    compute_percent_complete,
    compute_travel_duration,
    get_shape_spec,
)


class ShapeServerNode(Node):
    def __init__(self) -> None:
        super().__init__("shape_server")

        self.declare_parameter("linear_speed", 2.0)
        self.declare_parameter("angular_speed", 1.5)
        self.declare_parameter("pen_r", 255)
        self.declare_parameter("pen_g", 255)
        self.declare_parameter("pen_b", 255)
        self.declare_parameter("pen_width", 3)

        self._linear_speed = float(self.get_parameter("linear_speed").value)
        self._angular_speed = float(self.get_parameter("angular_speed").value)
        self._pen_r = int(self.get_parameter("pen_r").value)
        self._pen_g = int(self.get_parameter("pen_g").value)
        self._pen_b = int(self.get_parameter("pen_b").value)
        self._pen_width = int(self.get_parameter("pen_width").value)

        self._validate_initial_params()

        self.add_on_set_parameters_callback(self._on_param_change)

        self._cb_group = ReentrantCallbackGroup()
        self._cmd_pub = self.create_publisher(Twist, "/turtle1/cmd_vel", 10)
        self._completed_pub = self.create_publisher(String, "/shape_completed", 10)
        self._pen_client = self.create_client(SetPen, "/turtle1/set_pen", callback_group=self._cb_group)

        self._action_server = ActionServer(
            self,
            DrawShape,
            "draw_shape",
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cb_group,
        )

        self._apply_pen_async()
        self.get_logger().info("shape_server action server ready on 'draw_shape'.")

    def _validate_initial_params(self) -> None:
        if self._linear_speed <= 0.0:
            self.get_logger().warn(f"Invalid initial linear_speed {self._linear_speed}; clamping to 1.0")
            self._linear_speed = 1.0
        if self._angular_speed <= 0.0:
            self.get_logger().warn(f"Invalid initial angular_speed {self._angular_speed}; clamping to 1.0")
            self._angular_speed = 1.0
        for name, val in [("pen_r", self._pen_r), ("pen_g", self._pen_g), ("pen_b", self._pen_b)]:
            if not (0 <= val <= 255):
                self.get_logger().warn(f"Invalid initial {name}={val}; clamping to [0, 255]")
                setattr(self, f"_{name}", max(0, min(255, val)))

    def _on_param_change(self, params) -> SetParametersResult:
        new_lin = self._linear_speed
        new_ang = self._angular_speed
        new_r = self._pen_r
        new_g = self._pen_g
        new_b = self._pen_b
        new_width = self._pen_width
        pen_changed = False

        for p in params:
            if p.name == "linear_speed":
                val = float(p.value)
                if val <= 0.0:
                    msg = f"Rejected linear_speed={val}: must be > 0.0"
                    self.get_logger().warn(msg)
                    return SetParametersResult(successful=False, reason=msg)
                new_lin = val
            elif p.name == "angular_speed":
                val = float(p.value)
                if val <= 0.0:
                    msg = f"Rejected angular_speed={val}: must be > 0.0"
                    self.get_logger().warn(msg)
                    return SetParametersResult(successful=False, reason=msg)
                new_ang = val
            elif p.name in ("pen_r", "pen_g", "pen_b"):
                val = int(p.value)
                if not (0 <= val <= 255):
                    msg = f"Rejected {p.name}={val}: must be in range 0..255"
                    self.get_logger().warn(msg)
                    return SetParametersResult(successful=False, reason=msg)
                if p.name == "pen_r":
                    new_r = val
                elif p.name == "pen_g":
                    new_g = val
                elif p.name == "pen_b":
                    new_b = val
                pen_changed = True
            elif p.name == "pen_width":
                val = int(p.value)
                if val <= 0:
                    msg = f"Rejected pen_width={val}: must be > 0"
                    self.get_logger().warn(msg)
                    return SetParametersResult(successful=False, reason=msg)
                new_width = val
                pen_changed = True

        self._linear_speed = new_lin
        self._angular_speed = new_ang
        self._pen_r = new_r
        self._pen_g = new_g
        self._pen_b = new_b
        self._pen_width = new_width

        if pen_changed:
            self._apply_pen_async()

        self.get_logger().info(
            f"Updated parameters: linear_speed={self._linear_speed}, angular_speed={self._angular_speed}, "
            f"pen=({self._pen_r}, {self._pen_g}, {self._pen_b})"
        )
        return SetParametersResult(successful=True)

    def _apply_pen_async(self) -> None:
        if not self._pen_client.service_is_ready():
            return
        req = SetPen.Request()
        req.r = int(self._pen_r)
        req.g = int(self._pen_g)
        req.b = int(self._pen_b)
        req.width = int(self._pen_width)
        req.off = 0
        self._pen_client.call_async(req)

    def _stop_turtle(self) -> None:
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        for _ in range(3):
            self._cmd_pub.publish(twist)

    def _goal_callback(self, goal_request: DrawShape.Goal) -> GoalResponse:
        shape_raw = goal_request.shape_type
        size = float(goal_request.size)

        try:
            shape_key, _ = get_shape_spec(shape_raw)
        except ValueError as exc:
            self.get_logger().error(f"Invalid shape '{shape_raw}': {exc}")
            return GoalResponse.REJECT

        if size <= 0.0 or math.isnan(size) or math.isinf(size):
            self.get_logger().error(f"Invalid size {size} for shape '{shape_key}': must be > 0.")
            return GoalResponse.REJECT

        self.get_logger().info(f"Goal accepted: shape='{shape_key}', size={size}")
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().warn("Goal cancellation requested; stopping turtle immediately.")
        self._stop_turtle()
        return CancelResponse.ACCEPT

    def _execute_callback(self, goal_handle) -> DrawShape.Result:
        shape_key, turn_angle = get_shape_spec(goal_handle.request.shape_type)
        side_length = float(goal_handle.request.size)
        num_sides = 4 if shape_key == "square" else 3

        self._apply_pen_async()

        dt = 0.05
        for side_idx in range(num_sides):
            side_number = side_idx + 1

            traveled = 0.0
            last_t = time.monotonic()
            while traveled < side_length:
                if goal_handle.is_cancel_requested:
                    self._stop_turtle()
                    goal_handle.canceled()
                    self.get_logger().warn(f"Goal cancelled during side {side_number} of '{shape_key}'.")
                    return DrawShape.Result(
                        success=False,
                        shape_name=shape_key,
                        message="Goal cancelled by client.",
                    )

                now = time.monotonic()
                elapsed = max(0.0, min(now - last_t, 0.25))
                last_t = now

                speed = max(0.05, self._linear_speed)
                step_dist = min(speed * elapsed, side_length - traveled)
                traveled += step_dist

                cmd = Twist()
                cmd.linear.x = speed if step_dist > 0.0 else 0.0
                self._cmd_pub.publish(cmd)

                side_frac = min(1.0, traveled / side_length)
                pct = compute_percent_complete(side_idx, side_frac, num_sides)
                goal_handle.publish_feedback(
                    DrawShape.Feedback(side_number=side_number, percent_complete=pct)
                )
                time.sleep(dt)

            self._cmd_pub.publish(Twist())

            ang_speed = max(0.05, self._angular_speed)
            turn_duration = compute_travel_duration(turn_angle, ang_speed)
            turn_elapsed = 0.0
            last_t = time.monotonic()

            while turn_elapsed < turn_duration:
                if goal_handle.is_cancel_requested:
                    self._stop_turtle()
                    goal_handle.canceled()
                    self.get_logger().warn(
                        f"Goal cancelled while turning after side {side_number} of '{shape_key}'."
                    )
                    return DrawShape.Result(
                        success=False,
                        shape_name=shape_key,
                        message="Goal cancelled by client.",
                    )

                now = time.monotonic()
                step_t = max(0.0, min(now - last_t, 0.25))
                last_t = now
                turn_elapsed += min(step_t, turn_duration - turn_elapsed)

                ang_cmd = Twist()
                ang_cmd.angular.z = max(0.05, self._angular_speed)
                self._cmd_pub.publish(ang_cmd)

                pct = compute_percent_complete(side_number, 0.0, num_sides)
                goal_handle.publish_feedback(
                    DrawShape.Feedback(side_number=side_number, percent_complete=pct)
                )
                time.sleep(dt)

            self._stop_turtle()

        goal_handle.publish_feedback(
            DrawShape.Feedback(side_number=num_sides, percent_complete=100.0)
        )
        goal_handle.succeed()

        done_msg = String()
        done_msg.data = shape_key
        self._completed_pub.publish(done_msg)

        self.get_logger().info(f"Shape completed: '{shape_key}' (size={side_length}).")
        return DrawShape.Result(
            success=True,
            shape_name=shape_key,
            message=f"Successfully drew {shape_key} of size {side_length}.",
        )


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = ShapeServerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_turtle()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()