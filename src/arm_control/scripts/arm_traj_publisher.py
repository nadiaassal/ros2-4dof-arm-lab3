#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class ArmTrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('arm_trajectory_publisher')
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.timer = self.create_timer(3.0, self.send_trajectory)
        self.step = 0
        self.get_logger().info('ArmTrajectoryPublisher started on /arm_controller/joint_trajectory')

    def send_trajectory(self):
        msg = JointTrajectory()
        msg.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']

        targets = [
            [0.4, -0.3, 0.4, -0.1],
            [-0.4, -0.5, 0.6, -0.1],
            [0.0, 0.0, 0.0, 0.0],
        ]
        pos = targets[self.step % len(targets)]
        self.step += 1

        pt = JointTrajectoryPoint()
        pt.positions = pos
        pt.time_from_start = Duration(sec=2, nanosec=0)
        msg.points.append(pt)

        self.pub.publish(msg)
        self.get_logger().info(f'Published positions: {pos}')


def main(args=None):
    rclpy.init(args=args)
    node = ArmTrajectoryPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
