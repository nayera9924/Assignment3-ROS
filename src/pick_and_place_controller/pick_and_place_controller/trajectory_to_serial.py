import math
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory

try:
    import serial
except ImportError:
    serial = None


class TrajectoryToSerial(Node):

    def __init__(self):
        super().__init__('trajectory_to_serial')

        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('topic', '/arm_controller/joint_trajectory')
        self.declare_parameter('dry_run', False)
        # إزاحة الصفر بالدرجات لكل سيرفو من السيرفوهين
        self.declare_parameter('offsets_deg', [90.0, 90.0])

        port = self.get_parameter('port').value
        baudrate = int(self.get_parameter('baudrate').value)
        topic = self.get_parameter('topic').value
        self.dry_run = bool(self.get_parameter('dry_run').value)
        self.offsets_deg = [float(x) for x in self.get_parameter('offsets_deg').value]

        # هنستخدم أول مفصلين فقط (joint1 و joint2)
        self.joint_order = ['joint1', 'joint2']
        self.ser = None

        if not self.dry_run:
            if serial is None:
                self.get_logger().error('pyserial not installed! Install python3-serial or set dry_run:=true.')
            else:
                try:
                    self.ser = serial.Serial(port, baudrate, timeout=0.1)
                    self.get_logger().info(f'Connected to Arduino on {port} @ {baudrate}')
                except Exception as e:
                    self.get_logger().error(f'Failed to open serial port {port}: {e}')
                    self.get_logger().warn('Falling back to dry_run mode.')
                    self.dry_run = True

        self.sub = self.create_subscription(
            JointTrajectory,
            topic,
            self.trajectory_callback,
            10
        )
        self.get_logger().info(f'Listening on {topic} (2 servos: joint1, joint2)...')

    @staticmethod
    def clamp_deg(val):
        return max(0.0, min(180.0, val))

    def trajectory_callback(self, msg: JointTrajectory):
        if not msg.points:
            return

        point = msg.points[-1]
        if len(point.positions) < 2:
            return

        name_to_pos = dict(zip(msg.joint_names, point.positions))
        angles_deg = []

        for idx, jname in enumerate(self.joint_order):
            rad = name_to_pos.get(jname, point.positions[idx])
            offset = self.offsets_deg[idx] if idx < len(self.offsets_deg) else 90.0
            deg = self.clamp_deg(math.degrees(rad) + offset)
            angles_deg.append(int(round(deg)))

        line = f'J1:{angles_deg[0]},J2:{angles_deg[1]}\n'

        if self.dry_run or self.ser is None:
            self.get_logger().info(f'[DRY_RUN] -> {line.strip()}')
        else:
            try:
                self.ser.write(line.encode('utf-8'))
                self.get_logger().info(f'Sent -> {line.strip()}')
            except Exception as e:
                self.get_logger().error(f'Serial write error: {e}')

    def destroy_node(self):
        if self.ser is not None and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryToSerial()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()