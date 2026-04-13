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


class AbnormalDetectNode(Node):
    """Visible-light abnormal detection wrapper.

    仅使用可见光图像调用 atlas_abnormal_detect_photo 管线。多模态融合由
    atlas_abnormal_detect 包负责，此节点保持轻量单模态。"""

    def __init__(self):
        super().__init__('abnormal_detect_photo_node')
        base_dir = Path(__file__).resolve().parent.parent
        self.declare_parameter('pipeline_script', str(base_dir / 'main.py'))
        self.declare_parameter('model_path', str(base_dir / 'abnormal_detect.om'))
        self.declare_parameter('data_root', str(Path.home() / '.ros' / 'sensing_data'))
        self.declare_parameter('session_prefix', 'abnormal_photo')
        self.declare_parameter('output_dir', '')
        self.declare_parameter('device_id', 0)
        self.declare_parameter('trigger_topic', 'abnormal_photo_task_flag')
        self.declare_parameter('pose_topic', 'robot_pose')
        self.declare_parameter('camera_topic', 'thermal_camera/status')

        self.pipeline_script = Path(self.get_parameter('pipeline_script').value)
        self.model_path = Path(self.get_parameter('model_path').value)
        root = Path(self.get_parameter('data_root').value)
        sess_prefix = self.get_parameter('session_prefix').value
        requested_output = self.get_parameter('output_dir').value
        self.data_mgr = DataManager(root, name='atlas_abnormal_detect_photo', session_prefix=sess_prefix)
        self.output_dir = Path(requested_output) if requested_output else self.data_mgr.child('outputs')
        self.device_id = int(self.get_parameter('device_id').value)
        self.bridge = CvBridge()

        self.latest_image = None
        self.latest_pose: Optional[PoseStamped] = None
        self.lock = threading.Lock()

        self.create_subscription(Bool, self.get_parameter('trigger_topic').value, self.trigger_cb, 10)
        self.create_subscription(PoseStamped, self.get_parameter('pose_topic').value, self.pose_cb, 10)
        self.create_subscription(ThermalCameraStatus, self.get_parameter('camera_topic').value, self.image_cb, 10)

        self.result_pub = self.create_publisher(String, 'anomaly_detection/photo_result', 10)
        self.status_pub = self.create_publisher(String, 'anomaly_detection/photo_status', 10)

        self.get_logger().info('AbnormalDetectPhotoNode ready. Awaiting trigger flag...')
        self.data_mgr.log_event('node_started', {'output_dir': str(self.output_dir)})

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
        self.get_logger().info('Received abnormal detection (photo) trigger')
        threading.Thread(target=self.run_pipeline_once, daemon=True).start()

    def run_pipeline_once(self):
        with self.lock:
            img = None if self.latest_image is None else self.latest_image.copy()
            pose = self.latest_pose
        if img is None:
            self.get_logger().error('No latest image available for abnormal detection')
            return

        self.output_dir.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(suffix='.jpg', delete=False, dir=self.output_dir) as tmp_img:
            cv2.imwrite(tmp_img.name, img)
            img_path = Path(tmp_img.name)
        self.data_mgr.log_event('save_raw_image', {'path': str(img_path)})

        cmd = [
            sys.executable,
            str(self.pipeline_script),
            '--img', str(img_path),
            '--output', str(self.output_dir),
            '--model', str(self.model_path),
            '--conf', '0.5',
            '--iou', '0.45'
        ]
        try:
            self.status_pub.publish(String(data='running'))
            subprocess.run(cmd, check=True)
        except Exception as exc:
            self.get_logger().error(f'Abnormal pipeline failed: {exc}')
            self.status_pub.publish(String(data='failed'))
            return

        result_json = self.output_dir / 'fusion_result.json'
        fusion_data = None
        if not result_json.exists():
            self.get_logger().warning('fusion_result.json not produced, falling back to detector output if any')

        try:
            fusion_data = json.loads(result_json.read_text(encoding='utf-8')) if result_json.exists() else None
        except Exception as exc:
            self.get_logger().error(f'Failed to read fusion_result.json: {exc}')
            self.data_mgr.log_event('read_result_failed', {'error': str(exc)})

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
            'fusion': fusion_data,
            'input_image': str(img_path)
        }
        self.data_mgr.log_event('publish_result', {'result': augmented})
        self.result_pub.publish(String(data=json.dumps(augmented, ensure_ascii=False)))
        self.status_pub.publish(String(data='finished'))
        self.get_logger().info('Abnormal detection (photo) finished and result published')


def main():
    rclpy.init()
    node = AbnormalDetectNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
