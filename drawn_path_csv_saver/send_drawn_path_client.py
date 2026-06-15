#!/usr/bin/env python3

#RVIZ2で書いたPathを受取、そのままactionにPathを投げる最小構成

import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus

from nav_msgs.msg import Path

from path_follower_interfaces.action import SendPath  # 実際のパッケージ名に合わせる


def quaternion_from_euler(roll, pitch, yaw):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy

    return qx, qy, qz, qw

class SendDrawnPathClient(Node):

    def __init__(self):
        super().__init__('send_path_client')
        # Fixed Frame がmapである前提のため
        # self.declare_parameter('frame_id', 'map')
        # self.frame_id = self.get_parameter('frame_id').value

        drawn_path_topic = "/drawn_path"
        self.drawn_path_sub = self.create_subscription(
            Path,
            drawn_path_topic,
            self.drawn_path_cb,
            10
        )

        self.client = ActionClient(self, SendPath, 'send_path')

        if not self.client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Action server not available after waiting')
            rclpy.shutdown()
            return

        self.get_logger().info(
            'Send Path Client Node start'
        )


    def drawn_path_cb(self, path_msg):
        if len(path_msg.poses) == 0:
            self.get_logger().warn('Received empty Path')
            return

        self.get_logger().info(
            f'Received Path with {len(path_msg.poses)} poses'
        )

        goal_msg = SendPath.Goal()
        goal_msg.path = self.sanitize_path(path_msg)

        self.get_logger().info('Sending Path to action server...')

        self.send_goal_future = self.client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        self.send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected')
            rclpy.shutdown()
            return

        self.get_logger().info('Goal accepted')

        self.result_future = goal_handle.get_result_async()
        self.result_future.add_done_callback(self.result_callback)

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(
            f'Elapsed time: {feedback.elapsed_time:.2f} s'
        )

    def result_callback(self, future):
        result = future.result().result
        status = future.result().status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(
                f"Result: {result.message}"
            )

        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().error(
                "Goal was canceled"
            )

        elif status == GoalStatus.STATUS_ABORTED:
            self.get_logger().error(
                "Goal was aborted"
            )
    def sanitize_path(self, path_msg):
        now = self.get_clock().now().to_msg()

        if path_msg.header.frame_id == "":
            path_msg.header.frame_id = "map"
        path_msg.header.stamp = now

        poses = path_msg.poses

        for i, pose in enumerate(poses):
            pose.header.frame_id = path_msg.header.frame_id
            pose.header.stamp = now

            q = pose.pose.orientation
            norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w

            if norm < 1e-6:
                if i < len(poses) - 1:
                    dx = poses[i+1].pose.position.x - pose.pose.position.x
                    dy = poses[i+1].pose.position.y - pose.pose.position.y
                elif i > 0:
                    dx = pose.pose.position.x - poses[i-1].pose.position.x
                    dy = pose.pose.position.y - poses[i-1].pose.position.y
                else:
                    dx, dy = 1.0, 0.0

                yaw = math.atan2(dy, dx)
                qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, yaw)
                q.x = qx
                q.y = qy
                q.z = qz
                q.w = qw

        return path_msg

def main(args=None):
    rclpy.init(args=args)

    node = SendDrawnPathClient()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()