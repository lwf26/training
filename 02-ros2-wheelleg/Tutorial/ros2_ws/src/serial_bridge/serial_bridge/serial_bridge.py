import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import serial


class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')
        # 参数：串口设备、波特率
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        port = self.get_parameter('port').value
        baud = self.get_parameter('baudrate').value

        self.ser = serial.Serial(port, baud, timeout=0.1)

        # 话题：rx = 收自电控板，tx = 发往电控板
        self.rx_pub = self.create_publisher(String, 'serial/rx', 10)
        self.create_subscription(String, 'serial/tx', self.on_tx, 10)

        # 后台读串口线程
        self.thread = threading.Thread(target=self.read_loop, daemon=True)
        self.thread.start()
        self.get_logger().info(f'串口已打开: {port} @ {baud}')

    def read_loop(self):
        """持续读串口，按行/帧切分后发布。"""
        buf = b''
        while rclpy.ok():
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except Exception as e:
                self.get_logger().error(f'读串口失败: {e}')
                break
            if not data:
                continue
            buf += data
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                msg = String()
                msg.data = line.decode('utf-8', errors='ignore')
                self.rx_pub.publish(msg)

    def on_tx(self, msg):
        """收到要发送的消息，写进串口。"""
        try:
            self.ser.write((msg.data + '\n').encode('utf-8'))
        except Exception as e:
            self.get_logger().error(f'写串口失败: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
