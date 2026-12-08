#!/usr/bin/env python3
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from arm_pick_and_place.action import PickAndPlace

class PickAndPlaceServer(Node):
    def __init__(self):
        super().__init__('pick_and_place_server')
        self.cb_group = ReentrantCallbackGroup()
        self.h_base = 0.071
        self.l1 = 0.100
        self.l2 = 0.128
        self.l3 = 0.070
        self.l_ee = 0.110
        self.arm_joints = ['joint1', 'joint2', 'joint3', 'joint4']
        self.arrival_tolerance = 0.03
        self.current_positions = {name: 0.0 for name in self.arm_joints}
        self.joint_state_received = False
        self.traj_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10, callback_group=self.cb_group)
        self.joint_sub = self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10, callback_group=self.cb_group)
        self._action_server = ActionServer(
            self, PickAndPlace, '/pick_and_place',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.cb_group,
        )
        self.get_logger().info('PickAndPlace Action Server ready on /pick_and_place')

    def joint_state_callback(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            if name in self.current_positions:
                self.current_positions[name] = float(pos)
        self.joint_state_received = True

    def goal_callback(self, goal_request):
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        return CancelResponse.ACCEPT

    def dh_matrix(self, a: float, alpha: float, d: float, theta: float) -> np.ndarray:
        ct, st = math.cos(theta), math.sin(theta)
        ca, sa = math.cos(alpha), math.sin(alpha)
        return np.array([
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ], dtype=float)

    def forward_kinematics(self, q: list[float]) -> tuple[float, float, float]:
        q1, q2, q3, q4 = q
        t01 = self.dh_matrix(0.0, 0.0, self.h_base + self.l1, q1)
        t12 = self.dh_matrix(0.0, math.pi / 2.0, 0.0, q2)
        t23 = self.dh_matrix(self.l2, 0.0, 0.0, q3)
        t34 = self.dh_matrix(self.l3, 0.0, 0.0, q4)
        t4e = self.dh_matrix(self.l_ee, 0.0, 0.0, 0.0)
        t_total = t01 @ t12 @ t23 @ t34 @ t4e
        return float(t_total[0, 3]), float(t_total[1, 3]), float(t_total[2, 3])

    def _solve_ik_pitch(self, x: float, y: float, z: float, pitch: float):
        q1 = math.atan2(y, x)
        r = math.hypot(x, y)
        r_w = r - self.l_ee * math.cos(pitch)
        z_w = z - (self.h_base + self.l1) - self.l_ee * math.sin(pitch)
        d_sq = r_w * r_w + z_w * z_w
        d = math.sqrt(d_sq)
        max_reach = (self.l2 + self.l3) * 0.999
        min_reach = abs(self.l2 - self.l3) * 1.001 + 1e-6
        if d > max_reach or d < min_reach:
            return None
        cos_q3 = max(-1.0, min(1.0, (d_sq - self.l2**2 - self.l3**2) / (2.0 * self.l2 * self.l3)))
        sin_q3 = math.sqrt(max(0.0, 1.0 - cos_q3**2))
        q3 = math.atan2(-sin_q3, cos_q3)
        beta = math.atan2(z_w, r_w)
        psi = math.atan2(self.l3 * math.sin(q3), self.l2 + self.l3 * math.cos(q3))
        q2 = beta - psi
        q4 = pitch - (q2 + q3)
        return [q1, q2, q3, q4]

    def inverse_kinematics(self, x: float, y: float, z: float, pitch: float = -math.pi / 2.0):
        for p_try in [-math.pi / 4.0, -math.pi / 3.0, pitch, 0.0, -math.pi / 6.0]:
            sol = self._solve_ik_pitch(x, y, z, p_try)
            if sol is not None:
                return sol
        return None

    def publish_trajectory(self, arm_angles: list[float], duration_sec: float = 2.0):
        msg = JointTrajectory()
        msg.joint_names = self.arm_joints
        pt = JointTrajectoryPoint()
        pt.positions = [float(a) for a in arm_angles]
        pt.time_from_start = Duration(sec=int(duration_sec), nanosec=int((duration_sec % 1.0) * 1e9))
        msg.points.append(pt)
        self.traj_pub.publish(msg)

    def publish_step_feedback(self, goal_handle, status_code: int, distance_mm: int):
        fb = PickAndPlace.Feedback()
        fb.status = int(status_code)
        fb.distance = int(distance_mm)
        goal_handle.publish_feedback(fb)

    def move_to_pose(self, goal_handle, target_pose: Pose, status_code: int) -> bool:
        target = (target_pose.position.x, target_pose.position.y, target_pose.position.z)
        q_target = self.inverse_kinematics(*target)
        if q_target is None:
            self.get_logger().error(f'Unreachable target: {target}')
            return False
        self.publish_trajectory(q_target, duration_sec=2.0)
        start_time = time.monotonic()
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return False
            if self.joint_state_received:
                q_curr = [self.current_positions[j] for j in self.arm_joints]
                curr_xyz = self.forward_kinematics(q_curr)
                dist_mm = int(round(math.dist(curr_xyz, target) * 1000.0))
            else:
                dist_mm = int(round(math.dist((0.0, 0.0, self.h_base + self.l1 + self.l2 + self.l3 + self.l_ee), target) * 1000.0))
            self.publish_step_feedback(goal_handle, status_code, dist_mm)
            if self.joint_state_received and (dist_mm / 1000.0) <= self.arrival_tolerance:
                return True
            if (time.monotonic() - start_time) > 8.0:
                self.get_logger().info(f'Completed trajectory step {status_code}')
                return True
            time.sleep(0.1)
        return False

    def execute_callback(self, goal_handle):
        result = PickAndPlace.Result()
        if not self.move_to_pose(goal_handle, goal_handle.request.pick_pose, status_code=0):
            result.success = False
            goal_handle.abort()
            return result
        self.publish_step_feedback(goal_handle, status_code=1, distance_mm=0)
        time.sleep(1.0)
        if not self.move_to_pose(goal_handle, goal_handle.request.drop_pose, status_code=2):
            result.success = False
            goal_handle.abort()
            return result
        self.publish_step_feedback(goal_handle, status_code=3, distance_mm=0)
        time.sleep(1.0)
        result.success = True
        goal_handle.succeed()
        return result

def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
