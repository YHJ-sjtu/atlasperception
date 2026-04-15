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
from ament_index_python.packages import get_package_share_directory
from sensing_data_manager.data_manager import DataManager
from sensing_msgs.action import PipelineTask


class AtlasMeterNode(Node):
    def __init__(self):
        super().__init__('atlas_meter_node')
        share_dir = Path(get_package_share_directory('atlas_meter'))
        self.declare_parameter('pipeline_script', str(share_dir / 'pipeline.py'))
        self.declare_parameter('output_dir', '')
        self.declare_parameter('device_id', 0)
        self.declare_parameter('meter_model', str(share_dir / 'models_om' / 'meter_detect.om'))
        self.declare_parameter('trigger_topic', 'meter_task_flag')
        self.declare_parameter('action_name', 'atlas_meter/run')
        self.declare_parameter('pose_topic', 'robot_pose')
        self.declare_parameter('camera_topic', 'thermal_camera/visible_image')
        self.declare_parameter('use_compressed', True)
        self.declare_parameter('compressed_suffix', 'compressed')
        self.declare_parameter('data_root', '~/.ros/sensing_data/atlas_meter')
        self.declare_parameter('session_prefix', 'meter')

        requested_script = Path(self.get_parameter('pipeline_script').value)
        self.pipeline_script = self.resolve_pipeline_script(requested_script)
        requested_model = Path(self.get_parameter('meter_model').value)
        self.meter_model = self.resolve_meter_model(requested_model)
        root = Path(self.get_parameter('data_root').value)
        sess_prefix = self.get_parameter('session_prefix').value
        self.data_mgr = DataManager(root, name='atlas_meter', session_prefix=sess_prefix)
        output_param = self.get_parameter('output_dir').value
        self.output_dir = Path(output_param) if output_param else self.data_mgr.child('outputs')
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

        self.result_pub = self.create_publisher(String, 'meter_detection/result', 10)
        self.status_pub = self.create_publisher(String, 'meter_detection/status', 10)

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

        self.get_logger().info('AtlasMeterNode ready. Awaiting trigger flag or action goal...')

    def resolve_pipeline_script(self, requested: Path) -> Path:
        if requested.exists():
            if (requested.parent / 'angle_reading_fit').exists():
                return requested

            share_dir = Path(get_package_share_directory('atlas_meter'))
            for parent in share_dir.parents:
                candidate = parent / 'src' / 'function' / 'atlas_meter' / 'pipeline.py'
                if candidate.exists():
                    self.get_logger().warning(
                        f'Pipeline script at {requested} missing modules, using {candidate}'
                    )
                    return candidate

            return requested

        share_dir = Path(get_package_share_directory('atlas_meter'))
        share_candidate = share_dir / 'pipeline.py'
        if share_candidate.exists():
            self.get_logger().warning(
                f'Pipeline script not found at {requested}, using {share_candidate}'
            )
            return share_candidate

        for parent in share_dir.parents:
            candidate = parent / 'src' / 'function' / 'atlas_meter' / 'pipeline.py'
            if candidate.exists():
                self.get_logger().warning(
                    f'Pipeline script not found at {requested}, using {candidate}'
                )
                return candidate

        self.get_logger().error(
            f'Pipeline script not found at {requested} or fallback locations'
        )
        return requested

    def resolve_meter_model(self, requested: Path) -> Path:
        if requested.exists():
            return requested

        share_dir = Path(get_package_share_directory('atlas_meter'))
        share_candidate = share_dir / 'models_om' / 'meter_detect.om'
        if share_candidate.exists():
            self.get_logger().warning(
                f'Model not found at {requested}, using {share_candidate}'
            )
            return share_candidate

        for parent in share_dir.parents:
            candidate = parent / 'src' / 'function' / 'atlas_meter' / 'models_om' / 'meter_detect.om'
            if candidate.exists():
                self.get_logger().warning(
                    f'Model not found at {requested}, using {candidate}'
                )
                return candidate

        self.get_logger().error(
            f'Model not found at {requested} or fallback locations'
        )
        return requested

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
        self.get_logger().info('Received meter detection trigger (legacy flag)')
        threading.Thread(target=self.run_pipeline_once, daemon=True).start()

    def goal_callback(self, goal_request: PipelineTask.Goal) -> GoalResponse:
        task_name = goal_request.task_name or 'atlas_meter'
        self.get_logger().info(
            f"Received action goal for task={task_name}, task_id={goal_request.task_id}, minitask_id={goal_request.minitask_id}"
        )
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().warning('Cancel requested but not supported for atlas meter pipeline')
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
        if goal.model_path:
            meter_model = self.resolve_meter_model(Path(goal.model_path))
        else:
            meter_model = self.meter_model

        self.status_pub.publish(String(data='running'))
        success, message, results, result_path, input_image_path = self.run_pipeline(
            input_image_path=goal.input_image_path,
            use_latest=goal.use_latest,
            output_dir=output_dir,
            task_id=task_id,
            minitask_id=minitask_id,
            device_id=device_id,
            meter_model=meter_model
        )

        if not success:
            self.status_pub.publish(String(data='failed'))
            goal_handle.abort()
        else:
            self.publish_results(results, pose, input_image_path, task_id, minitask_id, result_path)
            self.status_pub.publish(String(data='finished'))
            goal_handle.succeed()

        result = PipelineTask.Result(
            success=success,
            message=message,
            result_json=json.dumps(results, ensure_ascii=False) if results is not None else '',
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
        success, message, results, result_path, input_image_path = self.run_pipeline(
            input_image_path=None,
            use_latest=True,
            output_dir=self.output_dir,
            task_id=task_id,
            minitask_id=minitask_id,
            device_id=self.device_id,
            meter_model=self.meter_model
        )
        if not success:
            self.get_logger().error(message)
            self.status_pub.publish(String(data='failed'))
            return

        self.publish_results(results, pose, input_image_path, task_id, minitask_id, result_path)
        self.status_pub.publish(String(data='finished'))
        self.get_logger().info('Meter detection finished and result published')

    def run_pipeline(
        self,
        input_image_path: Optional[str],
        use_latest: bool,
        output_dir: Path,
        task_id: str,
        minitask_id: str,
        device_id: int,
        meter_model: Path
    ) -> Tuple[bool, str, Optional[dict], Optional[Path], Optional[str]]:
        img, resolved_input_path, error = self.resolve_input_image(input_image_path, use_latest)
        if img is None:
            return False, error or 'No input image available', None, None, None

        output_dir = output_dir / task_id / minitask_id
        output_dir.mkdir(parents=True, exist_ok=True)
        img_path = Path(resolved_input_path) if resolved_input_path else None
        if img_path is None:
            with tempfile.NamedTemporaryFile(suffix='.jpg', delete=False, dir=output_dir) as tmp_img:
                cv2.imwrite(tmp_img.name, img)
                img_path = Path(tmp_img.name)

        cmd = [
            sys.executable,
            str(self.pipeline_script),
            '--input', str(img_path),
            '--output', str(output_dir),
            '--device-id', str(device_id),
            '--meter-model', str(meter_model)
        ]
        try:
            env = os.environ.copy()
            pipeline_root = self.pipeline_script.parent
            existing = env.get('PYTHONPATH', '')
            env['PYTHONPATH'] = f'{pipeline_root}{os.pathsep}{existing}' if existing else str(pipeline_root)
            subprocess.run(cmd, check=True, cwd=str(pipeline_root), env=env)
        except Exception as exc:
            return False, f'Pipeline execution failed: {exc}', None, None, str(img_path)

        result_file = output_dir / 'results.json'
        if not result_file.exists():
            return False, 'results.json not produced by pipeline', None, None, str(img_path)

        try:
            results = json.loads(result_file.read_text(encoding='utf-8'))
        except Exception as exc:
            return False, f'Failed to read results.json: {exc}', None, result_file, str(img_path)

        return True, 'ok', results, result_file, str(img_path)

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
                return None, None, 'No latest image available to run pipeline'
            return img, None, None

        return None, None, 'No input image provided and use_latest is false'

    def publish_results(
        self,
        results: dict,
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
            'results': results,
            'input_image': input_image_path,
            'anomaly_path': str(result_path.parent) if result_path else ''
        }
        self.result_pub.publish(String(data=json.dumps(augmented, ensure_ascii=False)))
        self.data_mgr.log_event('meter_result', {
            'result_file': str(result_path) if result_path else '',
            'pose': augmented.get('pose'),
            'input_image': input_image_path
        })

    def normalize_task_id(self, task_id: Optional[str]) -> str:
        value = (task_id or '').strip().replace('/', '_')
        return value or 'default_task'

    def normalize_minitask_id(self, minitask_id: Optional[str]) -> str:
        value = (minitask_id or '').strip().replace('/', '_')
        return value or f"mini_{self.get_clock().now().to_msg().sec}"


def main():
    rclpy.init()
    node = AtlasMeterNode()
    try:
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
