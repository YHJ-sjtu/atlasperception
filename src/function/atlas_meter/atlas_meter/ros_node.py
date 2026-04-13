import json
import sys
import tempfile
import threading
from pathlib import Path
import subprocess
from typing import Optional

import cv2
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from geometry_msgs.msg import PoseStamped
from sensing_msgs.msg import ThermalCameraStatus
from cv_bridge import CvBridge
from sensing_data_manager.data_manager import DataManager


class AtlasMeterNode(Node):
    def __init__(self):
        super().__init__('atlas_meter_node')
        base_dir = Path(__file__).resolve().parent.parent
        self.declare_parameter('pipeline_script', str(base_dir / 'pipeline.py'))
        self.declare_parameter('output_dir', '')
        self.declare_parameter('device_id', 0)
        self.declare_parameter('meter_model', str(base_dir / 'models_om' / 'meter_detect.om'))
        self.declare_parameter('trigger_topic', 'meter_task_flag')
        self.declare_parameter('pose_topic', 'robot_pose')
        self.declare_parameter('camera_topic', 'thermal_camera/status')
        self.declare_parameter('data_root', '~/.ros/sensing_data/atlas_meter')
        self.declare_parameter('session_prefix', 'meter')

        self.pipeline_script = Path(self.get_parameter('pipeline_script').value)
        root = Path(self.get_parameter('data_root').value)
        sess_prefix = self.get_parameter('session_prefix').value
        self.data_mgr = DataManager(root, name='atlas_meter', session_prefix=sess_prefix)
        output_param = self.get_parameter('output_dir').value
        self.output_dir = Path(output_param) if output_param else self.data_mgr.child('outputs')
        self.device_id = int(self.get_parameter('device_id').value)
        self.meter_model = Path(self.get_parameter('meter_model').value)
        self.bridge = CvBridge()

        self.latest_image = None
        self.latest_pose: Optional[PoseStamped] = None
        self.lock = threading.Lock()

        self.create_subscription(Bool, self.get_parameter('trigger_topic').value, self.trigger_cb, 10)
        self.create_subscription(PoseStamped, self.get_parameter('pose_topic').value, self.pose_cb, 10)
        self.create_subscription(ThermalCameraStatus, self.get_parameter('camera_topic').value, self.image_cb, 10)

        self.result_pub = self.create_publisher(String, 'meter_detection/result', 10)
        self.status_pub = self.create_publisher(String, 'meter_detection/status', 10)

        self.get_logger().info('AtlasMeterNode ready. Awaiting trigger flag...')

    def pose_cb(self, msg: PoseStamped):
        with self.lock:
            self.latest_pose = msg

    def image_cb(self, msg: ThermalCameraStatus):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg.visible_image, desired_encoding='bgr8')
            with self.lock:
                self.latest_image = cv_img
        except Exception as exc:
            self.get_logger().error(f'Failed to convert image: {exc}')

    def trigger_cb(self, msg: Bool):
        if not msg.data:
            return
        self.get_logger().info('Received meter detection trigger')
        threading.Thread(target=self.run_pipeline_once, daemon=True).start()

    def run_pipeline_once(self):
        with self.lock:
            img = None if self.latest_image is None else self.latest_image.copy()
            pose = self.latest_pose
        if img is None:
            self.get_logger().error('No latest image available to run pipeline')
            return

        self.output_dir.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(suffix='.jpg', delete=False, dir=self.output_dir) as tmp_img:
            cv2.imwrite(tmp_img.name, img)
            img_path = Path(tmp_img.name)

        cmd = [sys.executable, str(self.pipeline_script), '--input', str(img_path), '--output', str(self.output_dir), '--device-id', str(self.device_id), '--meter-model', str(self.meter_model)]
        try:
            self.status_pub.publish(String(data='running'))
            subprocess.run(cmd, check=True)
        except Exception as exc:
            self.get_logger().error(f'Pipeline execution failed: {exc}')
            self.status_pub.publish(String(data='failed'))
            return

        result_file = self.output_dir / 'results.json'
        if not result_file.exists():
            self.get_logger().error('results.json not produced by pipeline')
            self.status_pub.publish(String(data='failed'))
            return

        try:
            results = json.loads(result_file.read_text(encoding='utf-8'))
        except Exception as exc:
            self.get_logger().error(f'Failed to read results.json: {exc}')
            self.status_pub.publish(String(data='failed'))
            return

        augmented = {
            'time': self.get_clock().now().to_msg().sec,
            'pose': {
                'position': {
                    'x': pose.pose.position.x if pose else None,
                    'y': pose.pose.position.y if pose else None,
                    'z': pose.pose.position.z if pose else None,
                } if pose else None,
                'orientation': {
                    'x': pose.pose.orientation.x if pose else None,
                    'y': pose.pose.orientation.y if pose else None,
                    'z': pose.pose.orientation.z if pose else None,
                    'w': pose.pose.orientation.w if pose else None,
                } if pose else None,
            },
            'results': results,
            'input_image': str(img_path)
        }
        self.result_pub.publish(String(data=json.dumps(augmented, ensure_ascii=False)))
        self.status_pub.publish(String(data='finished'))
        self.data_mgr.log_event('meter_result', {
            'result_file': str(result_file),
            'pose': augmented.get('pose'),
            'input_image': str(img_path)
        })
        self.get_logger().info('Meter detection finished and result published')


def main():
    rclpy.init()
    node = AtlasMeterNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
