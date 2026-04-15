import json
import os
import sys
import tempfile
import threading
from pathlib import Path
import subprocess
from typing import Any, Optional, Tuple

import cv2
import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from sensing_data_manager.data_manager import DataManager
from sensing_msgs.action import PipelineTask


class AbnormalDetectNode(Node):
    """Visible-light abnormal detection wrapper.

    仅使用可见光图像调用 atlas_abnormal_detect_photo 管线。多模态融合由
    atlas_abnormal_detect 包负责，此节点保持轻量单模态。"""

    def __init__(self):
        super().__init__('abnormal_detect_photo_node')
        share_dir = Path(get_package_share_directory('atlas_abnormal_detect_photo'))
        self.declare_parameter('pipeline_script', str(share_dir / 'main.py'))
        self.declare_parameter('model_path', str(share_dir / 'abnormal_detect.om'))
        self.declare_parameter('data_root', str(Path.home() / '.ros' / 'sensing_data'))
        self.declare_parameter('session_prefix', 'abnormal_photo')
        self.declare_parameter('output_dir', '')
        self.declare_parameter('device_id', 0)
        self.declare_parameter('trigger_topic', 'abnormal_photo_task_flag')
        self.declare_parameter('action_name', 'atlas_abnormal_detect_photo/run')
        self.declare_parameter('pose_topic', 'robot_pose')
        self.declare_parameter('camera_topic', 'thermal_camera/visible_image')
        self.declare_parameter('use_compressed', True)
        self.declare_parameter('compressed_suffix', 'compressed')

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

        self.callback_group = ReentrantCallbackGroup()

        self.create_subscription(Bool, self.get_parameter('trigger_topic').value, self.trigger_cb, 10,
                                 callback_group=self.callback_group)
        self.create_subscription(PoseStamped, self.get_parameter('pose_topic').value, self.pose_cb, 10,
                                 callback_group=self.callback_group)
        self.use_compressed = bool(self.get_parameter('use_compressed').value)
        self.compressed_suffix = str(self.get_parameter('compressed_suffix').value).strip('/')
        camera_topic = self.get_parameter('camera_topic').value
        if self.use_compressed:
            self.create_subscription(
                CompressedImage,
                self._compressed_topic(camera_topic),
                self.image_compressed_cb,
                qos_profile_sensor_data,
                callback_group=self.callback_group
            )
        else:
            self.create_subscription(
                Image,
                camera_topic,
                self.image_cb,
                qos_profile_sensor_data,
                callback_group=self.callback_group
            )

        self.result_pub = self.create_publisher(String, 'anomaly_detection/photo_result', 10)
        self.status_pub = self.create_publisher(String, 'anomaly_detection/photo_status', 10)

        self.action_name = self.get_parameter('action_name').value
        self.action_server = ActionServer(
            self,
            PipelineTask,
            self.action_name,
            execute_callback=self.execute_action,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.callback_group
        )

        self.get_logger().info('AbnormalDetectPhotoNode ready. Awaiting trigger flag or action goal...')
        self.data_mgr.log_event('node_started', {'output_dir': str(self.output_dir)})

    def pose_cb(self, msg: PoseStamped):
        with self.lock:
            self.latest_pose = msg

    def image_cb(self, msg: Image):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            with self.lock:
                self.latest_image = cv_img
        except Exception as exc:
            self.get_logger().error(f'Failed to convert image: {exc}')

    def image_compressed_cb(self, msg: CompressedImage):
        try:
            np_arr = np.frombuffer(msg.data, np.uint8)
            cv_img = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            if cv_img is None:
                raise ValueError('imdecode failed')
            with self.lock:
                self.latest_image = cv_img
        except Exception as exc:
            self.get_logger().error(f'Failed to decode compressed image: {exc}')

    def _compressed_topic(self, base: str) -> str:
        return f"{base.rstrip('/')}/{self.compressed_suffix}"

    def trigger_cb(self, msg: Bool):
        if not msg.data:
            return
        self.get_logger().info('Received abnormal detection (photo) trigger (legacy flag)')
        threading.Thread(target=self.run_pipeline_once, daemon=True).start()

    def goal_callback(self, goal_request: PipelineTask.Goal) -> GoalResponse:
        task_name = goal_request.task_name or 'abnormal_photo'
        self.get_logger().info(
            f"Received action goal for task={task_name}, task_id={goal_request.task_id}, minitask_id={goal_request.minitask_id}"
        )
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().warning('Cancel requested but not supported for abnormal photo pipeline')
        return CancelResponse.REJECT

    def execute_action(self, goal_handle):
        goal = goal_handle.request
        feedback = PipelineTask.Feedback(stage='preparing', progress=0.05)
        goal_handle.publish_feedback(feedback)
        task_id = self.normalize_task_id(goal.task_id)
        minitask_id = self.normalize_minitask_id(goal.minitask_id)

        with self.lock:
            pose = self.latest_pose

        output_dir = Path(goal.output_dir) if goal.output_dir else self.output_dir
        device_id = int(goal.device_id) if goal.device_id is not None else self.device_id
        model_path = Path(goal.model_path) if goal.model_path else self.model_path

        conf, iou = self.parse_thresholds(goal.extra_json)

        self.status_pub.publish(String(data='running'))
        success, message, fusion_data, result_path, input_image_path = self.run_pipeline(
            input_image_path=goal.input_image_path,
            use_latest=goal.use_latest,
            output_dir=output_dir,
            task_id=task_id,
            minitask_id=minitask_id,
            device_id=device_id,
            model_path=model_path,
            conf=conf,
            iou=iou
        )

        if not success:
            self.status_pub.publish(String(data='failed'))
            goal_handle.abort()
        else:
            self.publish_results(fusion_data, pose, input_image_path, task_id, minitask_id, result_path)
            self.status_pub.publish(String(data='finished'))
            goal_handle.succeed()

        result = PipelineTask.Result(
            success=success,
            message=message,
            result_json=json.dumps(fusion_data, ensure_ascii=False) if fusion_data is not None else '',
            result_path=str(result_path) if result_path else '',
            input_image_path=input_image_path or '',
            task_id=task_id,
            minitask_id=minitask_id
        )
        feedback.stage = 'done' if success else 'failed'
        feedback.progress = 1.0 if success else 0.0
        goal_handle.publish_feedback(feedback)
        return result

    def run_pipeline_once(self):
        with self.lock:
            pose = self.latest_pose

        self.status_pub.publish(String(data='running'))
        task_id = self.normalize_task_id('legacy')
        minitask_id = self.normalize_minitask_id('legacy')
        success, message, fusion_data, result_path, input_image_path = self.run_pipeline(
            input_image_path=None,
            use_latest=True,
            output_dir=self.output_dir,
            task_id=task_id,
            minitask_id=minitask_id,
            device_id=self.device_id,
            model_path=self.model_path,
            conf=0.5,
            iou=0.45
        )
        if not success:
            self.get_logger().error(message)
            self.status_pub.publish(String(data='failed'))
            return

        self.publish_results(fusion_data, pose, input_image_path, task_id, minitask_id, result_path)
        self.status_pub.publish(String(data='finished'))
        self.get_logger().info('Abnormal detection (photo) finished and result published')

    def run_pipeline(
        self,
        input_image_path: Optional[str],
        use_latest: bool,
        output_dir: Path,
        task_id: str,
        minitask_id: str,
        device_id: int,
        model_path: Path,
        conf: float,
        iou: float
    ) -> Tuple[bool, str, Optional[Any], Optional[Path], Optional[str]]:
        img, resolved_input_path, error = self.resolve_input_image(input_image_path, use_latest)
        if img is None:
            return False, error or 'No latest image available for abnormal detection', None, None, None

        output_dir = output_dir / task_id / minitask_id
        output_dir.mkdir(parents=True, exist_ok=True)
        img_path = Path(resolved_input_path) if resolved_input_path else None
        if img_path is None:
            with tempfile.NamedTemporaryFile(suffix='.jpg', delete=False, dir=output_dir) as tmp_img:
                cv2.imwrite(tmp_img.name, img)
                img_path = Path(tmp_img.name)
        self.data_mgr.log_event('save_raw_image', {'path': str(img_path)})

        cmd = [
            sys.executable,
            str(self.pipeline_script),
            '--img', str(img_path),
            '--output', str(output_dir),
            '--model', str(model_path),
            '--conf', str(conf),
            '--iou', str(iou)
        ]
        try:
            env = os.environ.copy()
            prefix = Path(get_package_prefix('atlas_abnormal_detect_photo'))
            site_packages = prefix / 'lib' / f'python{sys.version_info.major}.{sys.version_info.minor}' / 'site-packages'
            install_site = prefix.parent / 'lib' / f'python{sys.version_info.major}.{sys.version_info.minor}' / 'site-packages'
            install_root = prefix.parent
            src_root = install_root / 'src' / 'function' / 'atlas_abnormal_detect_photo'
            pipeline_root = self.pipeline_script.parent
            paths = []
            if pipeline_root.exists():
                paths.append(str(pipeline_root))
            if site_packages.exists():
                paths.append(str(site_packages))
            if install_site.exists() and str(install_site) not in paths:
                paths.append(str(install_site))
            if src_root.exists() and str(src_root) not in paths:
                paths.append(str(src_root))
            if paths:
                existing = env.get('PYTHONPATH', '')
                merged = os.pathsep.join(paths)
                env['PYTHONPATH'] = f'{merged}{os.pathsep}{existing}' if existing else merged
            subprocess.run(cmd, check=True, env=env, cwd=str(self.pipeline_script.parent))
        except Exception as exc:
            return False, f'Abnormal pipeline failed: {exc}', None, None, str(img_path)

        result_json = output_dir / 'fusion_result.json'
        fusion_data = None
        message = 'ok'
        if not result_json.exists():
            message = 'fusion_result.json not produced'
            self.get_logger().warning(message)
        try:
            fusion_data = json.loads(result_json.read_text(encoding='utf-8')) if result_json.exists() else None
        except Exception as exc:
            self.get_logger().error(f'Failed to read fusion_result.json: {exc}')
            self.data_mgr.log_event('read_result_failed', {'error': str(exc)})

        return True, message, fusion_data, result_json if result_json.exists() else None, str(img_path)

    def resolve_input_image(
        self,
        input_image_path: Optional[str],
        use_latest: bool
    ) -> Tuple[Optional[Any], Optional[str], Optional[str]]:
        if input_image_path:
            path = Path(input_image_path)
            if not path.exists():
                return None, None, f'Input image path not found: {path}'
            img = cv2.imread(str(path))
            if img is None:
                return None, None, f'Failed to read input image: {path}'
            return img, str(path), None

        if use_latest:
            with self.lock:
                img = None if self.latest_image is None else self.latest_image.copy()
            if img is None:
                return None, None, 'No latest image available for abnormal detection'
            return img, None, None

        return None, None, 'No input image provided and use_latest is false'

    def parse_thresholds(self, extra_json: str) -> Tuple[float, float]:
        if not extra_json:
            return 0.5, 0.45
        try:
            payload = json.loads(extra_json)
        except json.JSONDecodeError:
            return 0.5, 0.45
        conf = float(payload.get('conf', 0.5))
        iou = float(payload.get('iou', 0.45))
        return conf, iou

    def publish_results(
        self,
        fusion_data: Optional[Any],
        pose: Optional[PoseStamped],
        input_image_path: Optional[str],
        task_id: str,
        minitask_id: str,
        result_path: Optional[Path],
    ):
        augmented = {
            'time': self.get_clock().now().to_msg().sec,
            'task_id': task_id,
            'minitask_id': minitask_id,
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
            'input_image': input_image_path,
            'anomaly_path': str(result_path.parent) if result_path else ''
        }
        self.data_mgr.log_event('publish_result', {'result': augmented})
        self.result_pub.publish(String(data=json.dumps(augmented, ensure_ascii=False)))

    def normalize_task_id(self, task_id: Optional[str]) -> str:
        value = (task_id or '').strip().replace('/', '_')
        return value or 'default_task'

    def normalize_minitask_id(self, minitask_id: Optional[str]) -> str:
        value = (minitask_id or '').strip().replace('/', '_')
        return value or f"mini_{self.get_clock().now().to_msg().sec}"


def main():
    rclpy.init()
    node = AbnormalDetectNode()
    try:
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
