import json
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from geometry_msgs.msg import PoseStamped
from sensing_msgs.msg import ThermalCameraStatus, AcousticImaging, GasState
from cv_bridge import CvBridge
from sensing_data_manager.data_manager import DataManager
import subprocess


class MultiModalAbnormalNode(Node):
    """Multi-modal abnormal detection fusion.

    - 可见光检测：调用 atlas_abnormal_detect_photo.main (OM 模型) 处理最新可见光图。
    - 热成像：读取 thermal_raw 计算统计值。
    - 声像仪：读取声强矩阵/分贝。
    - 气体：读取气体浓度。
    - 结果：生成 fusion_result.json 并发布到 anomaly_detection/result。

    注意：检测算法仍基于可见光模型，融合规则为启发式（占位），可按需要替换为更高级的多模态模型。
    """

    def __init__(self):
        super().__init__('abnormal_detect_node')
        base = Path(__file__).parent
        default_model = base.parent / 'atlas_abnormal_detect_photo' / 'abnormal_detect.om'
        default_script = base.parent / 'atlas_abnormal_detect_photo' / 'main.py'

        self.declare_parameter('pipeline_script', str(default_script))
        self.declare_parameter('model_path', str(default_model))
        self.declare_parameter('data_root', str(Path.home() / '.ros' / 'sensing_data'))
        self.declare_parameter('session_prefix', 'abnormal_mm')
        self.declare_parameter('output_dir', '')
        self.declare_parameter('device_id', 0)
        self.declare_parameter('trigger_topic', 'abnormal_task_flag')
        self.declare_parameter('pose_topic', 'robot_pose')
        self.declare_parameter('camera_topic', 'thermal_camera/status')
        self.declare_parameter('acoustic_topic', 'acoustic_imaging')
        self.declare_parameter('gas_topic', 'gas_state')

        self.pipeline_script = Path(self.get_parameter('pipeline_script').value)
        self.model_path = Path(self.get_parameter('model_path').value)
        root = Path(self.get_parameter('data_root').value)
        sess_prefix = self.get_parameter('session_prefix').value
        requested_output = self.get_parameter('output_dir').value
        self.data_mgr = DataManager(root, name='atlas_abnormal_detect', session_prefix=sess_prefix)
        self.output_dir = Path(requested_output) if requested_output else self.data_mgr.child('outputs')
        self.device_id = int(self.get_parameter('device_id').value)

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.latest_pose: Optional[PoseStamped] = None
        self.latest_camera: Optional[ThermalCameraStatus] = None
        self.latest_acoustic: Optional[AcousticImaging] = None
        self.latest_gas: Optional[GasState] = None
        self.latest_visible_cv: Optional[np.ndarray] = None
        self.latest_thermal_raw: Optional[np.ndarray] = None

        self.create_subscription(Bool, self.get_parameter('trigger_topic').value, self.trigger_cb, 10)
        self.create_subscription(PoseStamped, self.get_parameter('pose_topic').value, self.pose_cb, 10)
        self.create_subscription(ThermalCameraStatus, self.get_parameter('camera_topic').value, self.camera_cb, 10)
        self.create_subscription(AcousticImaging, self.get_parameter('acoustic_topic').value, self.acoustic_cb, 10)
        self.create_subscription(GasState, self.get_parameter('gas_topic').value, self.gas_cb, 10)

        self.result_pub = self.create_publisher(String, 'anomaly_detection/result', 10)
        self.status_pub = self.create_publisher(String, 'anomaly_detection/status', 10)

        self.get_logger().info('Multi-modal AbnormalDetectNode ready. Waiting for trigger...')
        self.data_mgr.log_event('node_started', {'output_dir': str(self.output_dir)})

    # region subscriptions
    def pose_cb(self, msg: PoseStamped):
        with self.lock:
            self.latest_pose = msg

    def camera_cb(self, msg: ThermalCameraStatus):
        try:
            visible = self.bridge.imgmsg_to_cv2(msg.visible_image, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().error(f'Failed to convert visible image: {exc}')
            return
        thermal_raw = None
        if msg.thermal_raw.data:
            try:
                thermal_raw = self.bridge.imgmsg_to_cv2(msg.thermal_raw, desired_encoding='passthrough')
            except Exception as exc:
                self.get_logger().warn(f'Failed to convert thermal_raw: {exc}')
        with self.lock:
            self.latest_camera = msg
            self.latest_visible_cv = visible
            self.latest_thermal_raw = thermal_raw

    def acoustic_cb(self, msg: AcousticImaging):
        with self.lock:
            self.latest_acoustic = msg

    def gas_cb(self, msg: GasState):
        with self.lock:
            self.latest_gas = msg

    # endregion

    def trigger_cb(self, msg: Bool):
        if not msg.data:
            return
        self.get_logger().info('Received multi-modal abnormal detection trigger')
        threading.Thread(target=self.run_once, daemon=True).start()

    def run_once(self):
        with self.lock:
            img = None if self.latest_visible_cv is None else self.latest_visible_cv.copy()
            pose = self.latest_pose
            acoustic = self.latest_acoustic
            gas = self.latest_gas
            thermal_raw = None if self.latest_thermal_raw is None else self.latest_thermal_raw.copy()
        if img is None:
            self.get_logger().error('No visible image available for detection')
            return

        self.output_dir.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(suffix='.jpg', delete=False, dir=self.output_dir) as tmp_img:
            cv2.imwrite(tmp_img.name, img)
            img_path = Path(tmp_img.name)
        self.data_mgr.log_event('save_raw_image', {'path': str(img_path)})

        # Visible inference using existing photo pipeline
        detections = []
        visual_output = None
        try:
            cmd = [
                sys.executable,
                str(self.pipeline_script),
                '--img', str(img_path),
                '--output', str(self.output_dir),
                '--model', str(self.model_path),
                '--conf', '0.5',
                '--iou', '0.45'
            ]
            self.status_pub.publish(String(data='running'))
            subprocess.run(cmd, check=True)
            result_json = self.output_dir / 'fusion_result.json'
            if result_json.exists():
                visual_output = json.loads(result_json.read_text(encoding='utf-8'))
                detections = visual_output if isinstance(visual_output, list) else []
        except Exception as exc:
            self.get_logger().error(f'Visual pipeline failed: {exc}')
            self.data_mgr.log_event('visual_pipeline_failed', {'error': str(exc)})

        fusion = self.build_fusion(detections, thermal_raw, acoustic, gas)
        fusion_path = self.output_dir / 'fusion_result.json'
        fusion_path.write_text(json.dumps(fusion, ensure_ascii=False, indent=2), encoding='utf-8')
        self.data_mgr.log_event('fusion_written', {'path': str(fusion_path)})

        payload = {
            'time': int(time.time()),
            'pose': self.pose_to_dict(pose),
            'fusion': fusion,
            'input_image': str(img_path)
        }
        self.data_mgr.log_event('publish_result', {'payload': payload})
        self.result_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        self.status_pub.publish(String(data='finished'))
        self.get_logger().info('Multi-modal fusion finished and published')

    def pose_to_dict(self, pose: Optional[PoseStamped]) -> Optional[Dict[str, Any]]:
        if pose is None:
            return None
        return {
            'position': {
                'x': pose.pose.position.x,
                'y': pose.pose.position.y,
                'z': pose.pose.position.z,
            },
            'orientation': {
                'x': pose.pose.orientation.x,
                'y': pose.pose.orientation.y,
                'z': pose.pose.orientation.z,
                'w': pose.pose.orientation.w,
            }
        }

    # Fusion helpers
    def thermal_stats(self, thermal_raw: Optional[np.ndarray]) -> Optional[Dict[str, float]]:
        if thermal_raw is None:
            return None
        data = thermal_raw.astype(np.float32)
        return {
            'min': float(np.min(data)),
            'max': float(np.max(data)),
            'mean': float(np.mean(data))
        }

    def acoustic_stats(self, msg: Optional[AcousticImaging]) -> Optional[Dict[str, float]]:
        if msg is None:
            return None
        return {
            'max_db': msg.max_db,
            'min_db': msg.min_db,
            'max_freq': msg.max_freq,
            'alive': msg.alive
        }

    def gas_stats(self, msg: Optional[GasState]) -> Optional[Dict[str, Any]]:
        if msg is None:
            return None
        return {
            'data': [
                {'name': n, 'value': float(v), 'state': True}
                for n, v in zip(msg.gas_names, msg.gas_values)
            ],
            'alive': msg.alive
        }

    def build_fusion(
        self,
        detections: Any,
        thermal_raw: Optional[np.ndarray],
        acoustic: Optional[AcousticImaging],
        gas: Optional[GasState],
    ) -> Dict[str, Any]:
        thermal_info = self.thermal_stats(thermal_raw)
        acoustic_info = self.acoustic_stats(acoustic)
        gas_info = self.gas_stats(gas)

        decision, type_id = self.heuristic_decision(detections, thermal_info, acoustic_info, gas_info)

        return {
            'decision': decision,
            'type_id': type_id,
            'visual_detections': detections,
            'thermal': thermal_info,
            'acoustic': acoustic_info,
            'gas': gas_info,
        }

    def heuristic_decision(
        self,
        detections: Any,
        thermal_info: Optional[Dict[str, float]],
        acoustic_info: Optional[Dict[str, float]],
        gas_info: Optional[Dict[str, Any]],
    ) -> Tuple[str, str]:
        """Simple rule-based placeholder for fusion decision.

        Returns (description, type_id). type_id follows API spec: 1 temperature, 2 noise,
        8 gas leak, 3/4/5/6/7 reserved. Default '0' for unknown.
        """
        type_id = '0'
        reasons = []

        if gas_info and gas_info.get('data'):
            high_gas = [g for g in gas_info['data'] if g['value'] > 100.0]
            if high_gas:
                type_id = '8'
                reasons.append(f"Gas high: {high_gas}")

        if thermal_info and thermal_info.get('max', 0) > 80.0:
            type_id = '1'
            reasons.append(f"Thermal high max={thermal_info['max']:.2f}")

        if acoustic_info and acoustic_info.get('max_db', 0) > 80.0:
            if type_id == '0':
                type_id = '2'
            reasons.append(f"Acoustic high dB={acoustic_info['max_db']:.2f}")

        if detections and isinstance(detections, list) and len(detections) > 0:
            reasons.append(f"Visual detections={len(detections)}")
            if type_id == '0':
                type_id = '3'  # generic visual anomaly placeholder

        decision = '; '.join(reasons) if reasons else 'No strong anomaly detected'
        return decision, type_id


def main():
    rclpy.init()
    node = MultiModalAbnormalNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
