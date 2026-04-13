import time
from pathlib import Path
from typing import Optional

import rclpy
from rclpy.node import Node
import serial
from std_msgs.msg import Float32MultiArray, Bool
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensing_data_manager.data_manager import DataManager

RES_S2_ALKANES = 1.0
RES_S3_VOC = 1.0
RES_S5_O2 = 0.1
RES_S7_CO2 = 1.0

READ_CMD = bytes([0xFF, 0x01, 0x86, 0x00, 0x00, 0x00, 0x00, 0x00, 0x79])


def calculate_checksum(data: bytes) -> bool:
    if len(data) < 15:
        return False
    sum_val = sum(data[1:14])
    checksum = (((~sum_val) & 0xFF) + 1) & 0xFF
    return checksum == data[14]


def format_value(high: int, low: int, resolution: float) -> Optional[float]:
    raw = (high << 8) | low
    if raw == 0xFF00:
        return None
    return raw * resolution


class GasSensorsNode(Node):
    def __init__(self):
        super().__init__('gas_sensors_node')
        self.declare_parameter('port', '/dev/gas_sensor')
        self.declare_parameter('baudrate', 9600)
        self.declare_parameter('frame_rate', 1.0)
        self.declare_parameter('gas_names', ['Alkanes', 'VOC', 'CO2', 'O2'])
        self.declare_parameter('topic_concentration', 'gas_sensor/concentration')
        self.declare_parameter('topic_alive', 'gas_sensor/alive')
        self.declare_parameter('topic_diag', 'gas_sensor/diagnostics')
        self.declare_parameter('data_root', '~/.ros/sensing_data/gas_sensor')
        self.declare_parameter('session_prefix', 'gas')
        self.declare_parameter('log_to_file', True)

        self.port = self.get_parameter('port').value
        self.baudrate = self.get_parameter('baudrate').value
        self.timer_period = 1.0 / max(0.1, self.get_parameter('frame_rate').value)
        root = self.get_parameter('data_root').value
        sess_prefix = self.get_parameter('session_prefix').value
        self.log_to_file = self.get_parameter('log_to_file').value
        self.gas_names = list(self.get_parameter('gas_names').value)
        self.data_mgr = DataManager(Path(root), name='gas_sensor', session_prefix=sess_prefix)

        self.pub_conc = self.create_publisher(Float32MultiArray, self.get_parameter('topic_concentration').value, 10)
        self.pub_alive = self.create_publisher(Bool, self.get_parameter('topic_alive').value, 10)
        self.pub_diag = self.create_publisher(DiagnosticArray, self.get_parameter('topic_diag').value, 10)
        self.ser: Optional[serial.Serial] = None
        self.connect_serial()
        self.timer = self.create_timer(self.timer_period, self.read_once)

    def connect_serial(self):
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=1)
            self.get_logger().info(f'Opened serial {self.port} at {self.baudrate}')
        except Exception as exc:
            self.get_logger().error(f'Failed to open serial port {self.port}: {exc}')
            self.ser = None

    def read_once(self):
        if self.ser is None or not self.ser.is_open:
            self.connect_serial()
            return
        try:
            self.ser.reset_input_buffer()
            self.ser.write(READ_CMD)
            time.sleep(0.2)
            if self.ser.in_waiting >= 15:
                packet = self.ser.read(15)
                if packet[0] == 0xFF and packet[1] == 0x86 and calculate_checksum(packet):
                    s2_val = format_value(packet[2], packet[3], RES_S2_ALKANES)
                    s3_val = format_value(packet[4], packet[5], RES_S3_VOC)
                    s7_val = format_value(packet[6], packet[7], RES_S7_CO2)
                    s5_val = format_value(packet[8], packet[9], RES_S5_O2)

                    gas_names = ['Alkanes', 'VOC', 'CO2', 'O2']
                    gas_values = [v if v is not None else float('nan') for v in [s2_val, s3_val, s7_val, s5_val]]

                    # publish concentration array
                    conc_msg = Float32MultiArray()
                    conc_msg.data = [float(v) for v in gas_values]
                    conc_msg.layout.dim = []
                    self.pub_conc.publish(conc_msg)

                    # publish diagnostics with names
                    diag = DiagnosticArray()
                    diag.header.stamp = self.get_clock().now().to_msg()
                    status = DiagnosticStatus()
                    status.name = 'gas_sensor'
                    status.level = DiagnosticStatus.OK
                    status.message = 'ok'
                    status.values = [KeyValue(key=name, value=str(val)) for name, val in zip(self.gas_names, gas_values)]
                    diag.status = [status]
                    self.pub_diag.publish(diag)

                    # alive flag
                    self.pub_alive.publish(Bool(data=True))

                    if self.log_to_file:
                        self.data_mgr.log_event('gas_reading', {
                            'names': self.gas_names,
                            'values': gas_values,
                            'packet_hex': ' '.join([f'{b:02X}' for b in packet])
                        })
                else:
                    self.get_logger().warning('Invalid packet or checksum')
            else:
                self.get_logger().debug('No data available from sensor')
        except Exception as exc:
            self.get_logger().error(f'Error reading sensor: {exc}')
            try:
                if self.ser:
                    self.ser.close()
            finally:
                self.ser = None


def main():
    rclpy.init()
    node = GasSensorsNode()
    try:
        rclpy.spin(node)
    finally:
        if node.ser and node.ser.is_open:
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
