#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory

try:
    import serial
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False


class ServoSerialBridge(Node):
    def __init__(self):
        super().__init__('servo_serial_bridge')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        port = self.get_parameter('port').value
        baud = self.get_parameter('baudrate').value
        self.ser = None
        if HAS_SERIAL:
            try:
                self.ser = serial.Serial(port, baud, timeout=0.1)
                self.get_logger().info(f'Connected to {port} @ {baud}')
            except Exception as e:
                self.get_logger().warn(f'Dry-run mode ({port}): {e}')
        else:
            self.get_logger().warn('pyserial missing; dry-run mode.')
        self.sub = self.create_subscription(
            JointTrajectory, '/arm_controller/joint_trajectory', self.traj_callback, 10
        )
        self.get_logger().info('ServoSerialBridge ready on /arm_controller/joint_trajectory')

    @staticmethod
    def rad_to_deg_clamped(rad: float) -> int:
        deg = int(round(math.degrees(rad) + 90.0))
        return max(0, min(180, deg))

    def traj_callback(self, msg: JointTrajectory):
        if not msg.points:
            return
        pos = msg.points[-1].positions
        degs = [self.rad_to_deg_clamped(p) for p in pos[:4]]
        while len(degs) < 4:
            degs.append(90)
        line = ','.join(str(d) for d in degs) + chr(10)
        if self.ser is not None and self.ser.is_open:
            try:
                self.ser.write(line.encode('utf-8'))
            except Exception as e:
                self.get_logger().error(f'Serial write error: {e}')
        self.get_logger().info(f'Degs: {degs} -> {line.strip()}')


def main(args=None):
    rclpy.init(args=args)
    node = ServoSerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser is not None and node.ser.is_open:
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
