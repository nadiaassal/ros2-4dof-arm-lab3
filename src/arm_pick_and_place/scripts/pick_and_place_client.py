#!/usr/bin/env python3
import sys
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import Pose
from arm_pick_and_place.action import PickAndPlace

class PickAndPlaceClient(Node):
    def __init__(self):
        super().__init__('pick_and_place_client')
        self._client = ActionClient(self, PickAndPlace, '/pick_and_place')

    def send_goal(self, pick_xyz, drop_xyz):
        self.get_logger().info('Waiting for /pick_and_place action server...')
        self._client.wait_for_server()
        goal = PickAndPlace.Goal()
        goal.pick_pose = Pose()
        goal.pick_pose.position.x, goal.pick_pose.position.y, goal.pick_pose.position.z = [float(v) for v in pick_xyz]
        goal.pick_pose.orientation.w = 1.0
        goal.drop_pose = Pose()
        goal.drop_pose.position.x, goal.drop_pose.position.y, goal.drop_pose.position.z = [float(v) for v in drop_xyz]
        goal.drop_pose.orientation.w = 1.0
        self.get_logger().info(f'Sending Pick={pick_xyz} -> Drop={drop_xyz}')
        send_future = self._client.send_goal_async(goal, feedback_callback=self.fb_cb)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected!')
            return
        res_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_future)
        res = res_future.result().result
        self.get_logger().info(f'Final result success={res.success}')

    def fb_cb(self, feedback_msg):
        fb = feedback_msg.feedback
        self.get_logger().info(f'Feedback -> status={fb.status}, distance={fb.distance} mm')

def main(args=None):
    rclpy.init(args=args)
    raw_args = [a for a in sys.argv[1:] if not a.startswith('--ros-args') and ':=' not in a]
    if len(raw_args) >= 6:
        pick_xyz = tuple(float(x) for x in raw_args[0:3])
        drop_xyz = tuple(float(x) for x in raw_args[3:6])
    else:
        pick_xyz = (0.16, 0.0, 0.18)
        drop_xyz = (0.12, 0.08, 0.16)
    node = PickAndPlaceClient()
    try:
        node.send_goal(pick_xyz, drop_xyz)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
