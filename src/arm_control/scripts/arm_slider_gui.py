#!/usr/bin/env python3
import math, threading, tkinter as tk
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

class ArmSliderGui(Node):
    def __init__(self):
        super().__init__('arm_slider_gui')
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
    def send(self, rads):
        msg = JointTrajectory()
        msg.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
        pt = JointTrajectoryPoint()
        pt.positions = rads
        pt.time_from_start = Duration(sec=1, nanosec=0)
        msg.points.append(pt)
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = ArmSliderGui()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    root = tk.Tk()
    root.title('Lab 2 Arm Sliders')
    scales = []
    for i, (lo, hi) in enumerate([(-180,180),(-90,90),(-135,135),(-90,90)], 1):
        tk.Label(root, text=f'joint{i} (deg)').pack()
        s = tk.Scale(root, from_=lo, to=hi, orient=tk.HORIZONTAL, length=320,
                     command=lambda _v: node.send([math.radians(x.get()) for x in scales]))
        s.pack()
        scales.append(s)
    root.mainloop()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
