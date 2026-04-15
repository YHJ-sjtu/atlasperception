import json
import os
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import cv2
import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String, Float32MultiArray
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image, CompressedImage
from sensing_msgs.msg import AcousticImaging, GasState
from cv_bridge import CvBridge
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from sensing_data_manager.data_manager import DataManager
from sensing_msgs.action import PipelineTask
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
        photo_share = Path(get_package_share_directory('atlas_abnormal_detect_photo'))
        default_model = photo_share / 'abnormal_detect.om'
        default_script = photo_share / 'main.py'

        self.declare_parameter('pipeline_script', str(default_script))
        self.declare_parameter('model_path', str(default_model))
        self.declare_parameter('data_root', str(Path.home() / '.ros' / 'sensing_data'))
        self.declare_parameter('session_prefix', 'abnormal_mm')
        self.declare_parameter('output_dir', '')
        self.declare_parameter('device_id', 0)
        self.declare_parameter('trigger_topic', 'abnormal_task_flag')
        self.declare_parameter('action_name', 'atlas_abnormal_detect/run')
        self.declare_parameter('pose_topic', 'robot_pose')
        self.declare_parameter('camera_topic', 'thermal_camera/visible_image')
        self.declare_parameter('thermal_topic', 'thermal_camera/thermal_image')
        self.declare_parameter('thermal_raw_topic', 'thermal_camera/raw')
        self.declare_parameter('acoustic_topic', 'acoustic_imaging')
        self.declare_parameter('acoustic_stats_topic', 'acoustic_imaging/stats')
        self.declare_parameter('acoustic_intensity_topic', 'acoustic_imaging/intensity')
        self.declare_parameter('acoustic_image_topic', 'acoustic_imaging/image')
        self.declare_parameter('gas_topic', 'gas_state')
        self.declare_parameter('gas_concentration_topic', 'gas_sensor/concentration')
        self.declare_parameter('gas_diag_topic', 'gas_sensor/diagnostics')
        self.declare_parameter('gas_alive_topic', 'gas_sensor/alive')
        self.declare_parameter('gas_names', ['Alkanes', 'VOC', 'CO2', 'O2'])
        self.declare_parameter('thermal_high_threshold', 80.0)
        self.declare_parameter('acoustic_high_db_threshold', 80.0)
        self.declare_parameter('gas_high_threshold', 100.0)
        # Optional per-gas thresholds (list aligned with gas_names or JSON dict string)
        '''
        即默认阈值：

        Alkanes: 50.0
        VOC: 10.0
        CO2: 5.0
        O2: 23.5
        '''
        self.declare_parameter('gas_thresholds', [10.0, 10.0, 800.0, 23.5])
        self.declare_parameter('use_compressed', True)
        self.declare_parameter('compressed_suffix', 'compressed')

        self.pipeline_script = Path(self.get_parameter('pipeline_script').value)
        self.model_path = Path(self.get_parameter('model_path').value)
        root = Path(self.get_parameter('data_root').value)
        sess_prefix = self.get_parameter('session_prefix').value
        requested_output = self.get_parameter('output_dir').value
        self.data_mgr = DataManager(root, name='atlas_abnormal_detect', session_prefix=sess_prefix)
        self.output_dir = Path(requested_output) if requested_output else self.data_mgr.child('outputs')
        self.device_id = int(self.get_parameter('device_id').value)
        self.gas_names = list(self.get_parameter('gas_names').value)
        self.thermal_high_threshold = float(self.get_parameter('thermal_high_threshold').value)
        self.acoustic_high_db_threshold = float(self.get_parameter('acoustic_high_db_threshold').value)
        self.gas_high_threshold = float(self.get_parameter('gas_high_threshold').value)
        self.gas_thresholds = self.parse_gas_thresholds(self.get_parameter('gas_thresholds').value)

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.latest_pose: Optional[PoseStamped] = None
        self.latest_acoustic: Optional[AcousticImaging] = None
        self.latest_gas: Optional[GasState] = None
        self.latest_visible_cv: Optional[np.ndarray] = None
        self.latest_thermal_raw: Optional[np.ndarray] = None
        self.latest_thermal_matrix: Optional[np.ndarray] = None
        self.latest_gas_concentration: Optional[list] = None
        self.latest_gas_diag: Dict[str, Any] = {}
        self.latest_gas_alive: Optional[bool] = None
        self.latest_acoustic_stats: Optional[list] = None
        self.latest_acoustic_intensity: Optional[list] = None
        self.latest_acoustic_image: Optional[np.ndarray] = None

        self.callback_group = ReentrantCallbackGroup()

        self.create_subscription(Bool, self.get_parameter('trigger_topic').value, self.trigger_cb, 10,
                                 callback_group=self.callback_group)
        self.create_subscription(PoseStamped, self.get_parameter('pose_topic').value, self.pose_cb, 10,
                                 callback_group=self.callback_group)
        self.use_compressed = bool(self.get_parameter('use_compressed').value)
        self.compressed_suffix = str(self.get_parameter('compressed_suffix').value).strip('/')
        camera_topic = self.get_parameter('camera_topic').value
        thermal_topic = self.get_parameter('thermal_topic').value
        if self.use_compressed:
            self.create_subscription(
                CompressedImage,
                self._compressed_topic(camera_topic),
                self.camera_compressed_cb,
                qos_profile_sensor_data,
                callback_group=self.callback_group
            )
            self.create_subscription(
                CompressedImage,
                self._compressed_topic(thermal_topic),
                self.thermal_compressed_cb,
                qos_profile_sensor_data,
                callback_group=self.callback_group
            )
        else:
            self.create_subscription(
                Image,
                camera_topic,
                self.camera_cb,
                qos_profile_sensor_data,
                callback_group=self.callback_group
            )
            self.create_subscription(
                Image,
                thermal_topic,
                self.thermal_cb,
                qos_profile_sensor_data,
                callback_group=self.callback_group
            )
        self.create_subscription(
            Float32MultiArray,
            self.get_parameter('thermal_raw_topic').value,
            self.thermal_raw_matrix_cb,
            qos_profile_sensor_data,
            callback_group=self.callback_group
        )
        self.create_subscription(AcousticImaging, self.get_parameter('acoustic_topic').value, self.acoustic_cb, 10,
                                 callback_group=self.callback_group)
        self.create_subscription(
            Float32MultiArray,
            self.get_parameter('acoustic_stats_topic').value,
            self.acoustic_stats_cb,
            qos_profile_sensor_data,
            callback_group=self.callback_group
        )
        self.create_subscription(
            Float32MultiArray,
            self.get_parameter('acoustic_intensity_topic').value,
            self.acoustic_intensity_cb,
            qos_profile_sensor_data,
            callback_group=self.callback_group
        )
        self.create_subscription(
            Image,
            self.get_parameter('acoustic_image_topic').value,
            self.acoustic_image_cb,
            qos_profile_sensor_data,
            callback_group=self.callback_group
        )
        self.create_subscription(GasState, self.get_parameter('gas_topic').value, self.gas_cb, 10,
                                 callback_group=self.callback_group)
        self.create_subscription(
            Float32MultiArray,
            self.get_parameter('gas_concentration_topic').value,
            self.gas_concentration_cb,
            qos_profile_sensor_data,
            callback_group=self.callback_group
        )
        self.create_subscription(
            DiagnosticArray,
            self.get_parameter('gas_diag_topic').value,
            self.gas_diag_cb,
            qos_profile_sensor_data,
            callback_group=self.callback_group
        )
        self.create_subscription(
            Bool,
            self.get_parameter('gas_alive_topic').value,
            self.gas_alive_cb,
            qos_profile_sensor_data,
            callback_group=self.callback_group
        )

        self.result_pub = self.create_publisher(String, 'anomaly_detection/result', 10)
        self.status_pub = self.create_publisher(String, 'anomaly_detection/status', 10)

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

        self.get_logger().info('Multi-modal AbnormalDetectNode ready. Waiting for trigger or action goal...')
        self.data_mgr.log_event('node_started', {'output_dir': str(self.output_dir)})

    # region subscriptions
    def pose_cb(self, msg: PoseStamped):
        with self.lock:
            self.latest_pose = msg

    def camera_cb(self, msg: Image):
        try:
            visible = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().error(f'Failed to convert visible image: {exc}')
            return
        with self.lock:
            self.latest_visible_cv = visible

    def camera_compressed_cb(self, msg: CompressedImage):
        try:
            np_arr = np.frombuffer(msg.data, np.uint8)
            visible = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            if visible is None:
                raise ValueError('imdecode failed')
        except Exception as exc:
            self.get_logger().error(f'Failed to decode visible image: {exc}')
            return
        with self.lock:
            self.latest_visible_cv = visible

    def thermal_cb(self, msg: Image):
        try:
            thermal_raw = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as exc:
            self.get_logger().warn(f'Failed to convert thermal image: {exc}')
            return
        with self.lock:
            self.latest_thermal_raw = thermal_raw

    def thermal_compressed_cb(self, msg: CompressedImage):
        try:
            np_arr = np.frombuffer(msg.data, np.uint8)
            thermal_raw = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            if thermal_raw is None:
                raise ValueError('imdecode failed')
        except Exception as exc:
            self.get_logger().warn(f'Failed to decode thermal image: {exc}')
            return
        with self.lock:
            self.latest_thermal_raw = thermal_raw

    def thermal_raw_matrix_cb(self, msg: Float32MultiArray):
        try:
            arr = np.array(list(msg.data), dtype=np.float32)
            dims = [int(d.size) for d in msg.layout.dim] if msg.layout and msg.layout.dim else []
            if len(dims) >= 2 and dims[0] > 0 and dims[1] > 0 and dims[0] * dims[1] <= arr.size:
                arr = arr[:dims[0] * dims[1]].reshape((dims[0], dims[1]))
            with self.lock:
                self.latest_thermal_matrix = arr
        except Exception as exc:
            self.get_logger().warn(f'Failed to parse thermal raw matrix: {exc}')

    def _compressed_topic(self, base: str) -> str:
        return f"{base.rstrip('/')}/{self.compressed_suffix}"

    def acoustic_cb(self, msg: AcousticImaging):
        with self.lock:
            self.latest_acoustic = msg

    def acoustic_stats_cb(self, msg: Float32MultiArray):
        with self.lock:
            self.latest_acoustic_stats = list(msg.data)

    def acoustic_intensity_cb(self, msg: Float32MultiArray):
        with self.lock:
            self.latest_acoustic_intensity = list(msg.data)

    def acoustic_image_cb(self, msg: Image):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception:
            return
        with self.lock:
            self.latest_acoustic_image = img

    def gas_cb(self, msg: GasState):
        with self.lock:
            self.latest_gas = msg

    def gas_concentration_cb(self, msg: Float32MultiArray):
        with self.lock:
            self.latest_gas_concentration = list(msg.data)

    def gas_diag_cb(self, msg: DiagnosticArray):
        if not msg.status:
            return
        try:
            kv = {v.key: v.value for v in msg.status[0].values}
            for k, v in list(kv.items()):
                try:
                    kv[k] = float(v)
                except Exception:
                    pass
            with self.lock:
                self.latest_gas_diag = kv
        except Exception:
            pass

    def gas_alive_cb(self, msg: Bool):
        with self.lock:
            self.latest_gas_alive = bool(msg.data)

    # endregion

    def trigger_cb(self, msg: Bool):
        if not msg.data:
            return
        self.get_logger().info('Received multi-modal abnormal detection trigger (legacy flag)')
        threading.Thread(target=self.run_once, daemon=True).start()

    def goal_callback(self, goal_request: PipelineTask.Goal) -> GoalResponse:
        task_name = goal_request.task_name or 'abnormal_mm'
        self.get_logger().info(
            f"Received action goal for task={task_name}, task_id={goal_request.task_id}, minitask_id={goal_request.minitask_id}"
        )
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().warning('Cancel requested but not supported for multi-modal pipeline')
        return CancelResponse.REJECT

    def execute_action(self, goal_handle):
        goal = goal_handle.request
        feedback = PipelineTask.Feedback(stage='preparing', progress=0.05)
        goal_handle.publish_feedback(feedback)
        task_id = self.normalize_task_id(goal.task_id)
        minitask_id = self.normalize_minitask_id(goal.minitask_id)

        with self.lock:
            pose = self.latest_pose
            acoustic = self.latest_acoustic
            gas = self.latest_gas
            thermal_raw = None if self.latest_thermal_raw is None else self.latest_thermal_raw.copy()
            thermal_matrix = None if self.latest_thermal_matrix is None else self.latest_thermal_matrix.copy()
            gas_concentration = None if self.latest_gas_concentration is None else list(self.latest_gas_concentration)
            gas_diag = dict(self.latest_gas_diag)
            gas_alive = self.latest_gas_alive
            acoustic_stats = None if self.latest_acoustic_stats is None else list(self.latest_acoustic_stats)
            acoustic_intensity = None if self.latest_acoustic_intensity is None else list(self.latest_acoustic_intensity)
            acoustic_image = None if self.latest_acoustic_image is None else self.latest_acoustic_image.copy()

        output_dir = Path(goal.output_dir) if goal.output_dir else self.output_dir
        device_id = int(goal.device_id) if goal.device_id is not None else self.device_id
        model_path = Path(goal.model_path) if goal.model_path else self.model_path
        conf, iou = self.parse_thresholds(goal.extra_json)

        self.status_pub.publish(String(data='running'))
        success, message, fusion, fusion_path, input_image_path = self.run_pipeline(
            input_image_path=goal.input_image_path,
            use_latest=goal.use_latest,
            output_dir=output_dir,
            task_id=task_id,
            minitask_id=minitask_id,
            device_id=device_id,
            model_path=model_path,
            conf=conf,
            iou=iou,
            thermal_raw=thermal_raw,
            thermal_matrix=thermal_matrix,
            acoustic=acoustic,
            acoustic_stats=acoustic_stats,
            acoustic_intensity=acoustic_intensity,
            acoustic_image=acoustic_image,
            gas=gas,
            gas_concentration=gas_concentration,
            gas_diag=gas_diag,
            gas_alive=gas_alive,
            pose=pose
        )

        if not success:
            self.status_pub.publish(String(data='failed'))
            goal_handle.abort()
        else:
            self.status_pub.publish(String(data='finished'))
            goal_handle.succeed()

        result = PipelineTask.Result(
            success=success,
            message=message,
            result_json=json.dumps(fusion, ensure_ascii=False) if fusion is not None else '',
            result_path=str(fusion_path) if fusion_path else '',
            input_image_path=input_image_path or '',
            task_id=task_id,
            minitask_id=minitask_id
        )
        feedback.stage = 'done' if success else 'failed'
        feedback.progress = 1.0 if success else 0.0
        goal_handle.publish_feedback(feedback)
        return result

    def run_once(self):
        with self.lock:
            pose = self.latest_pose
            acoustic = self.latest_acoustic
            gas = self.latest_gas
            thermal_raw = None if self.latest_thermal_raw is None else self.latest_thermal_raw.copy()
            thermal_matrix = None if self.latest_thermal_matrix is None else self.latest_thermal_matrix.copy()
            gas_concentration = None if self.latest_gas_concentration is None else list(self.latest_gas_concentration)
            gas_diag = dict(self.latest_gas_diag)
            gas_alive = self.latest_gas_alive
            acoustic_stats = None if self.latest_acoustic_stats is None else list(self.latest_acoustic_stats)
            acoustic_intensity = None if self.latest_acoustic_intensity is None else list(self.latest_acoustic_intensity)
            acoustic_image = None if self.latest_acoustic_image is None else self.latest_acoustic_image.copy()

        self.status_pub.publish(String(data='running'))
        task_id = self.normalize_task_id('legacy')
        minitask_id = self.normalize_minitask_id('legacy')
        success, message, fusion, fusion_path, input_image_path = self.run_pipeline(
            input_image_path=None,
            use_latest=True,
            output_dir=self.output_dir,
            task_id=task_id,
            minitask_id=minitask_id,
            device_id=self.device_id,
            model_path=self.model_path,
            conf=0.5,
            iou=0.45,
            thermal_raw=thermal_raw,
            thermal_matrix=thermal_matrix,
            acoustic=acoustic,
            acoustic_stats=acoustic_stats,
            acoustic_intensity=acoustic_intensity,
            acoustic_image=acoustic_image,
            gas=gas,
            gas_concentration=gas_concentration,
            gas_diag=gas_diag,
            gas_alive=gas_alive,
            pose=pose
        )
        if not success:
            self.get_logger().error(message)
            self.status_pub.publish(String(data='failed'))
            return

        self.status_pub.publish(String(data='finished'))
        self.get_logger().info('Multi-modal fusion finished and published')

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
        iou: float,
        thermal_raw: Optional[np.ndarray],
        thermal_matrix: Optional[np.ndarray],
        acoustic: Optional[AcousticImaging],
        acoustic_stats: Optional[list],
        acoustic_intensity: Optional[list],
        acoustic_image: Optional[np.ndarray],
        gas: Optional[GasState],
        gas_concentration: Optional[list],
        gas_diag: Dict[str, Any],
        gas_alive: Optional[bool],
        pose: Optional[PoseStamped]
    ) -> Tuple[bool, str, Optional[Dict[str, Any]], Optional[Path], Optional[str]]:
        img, resolved_input_path, error = self.resolve_visible_image(input_image_path, use_latest)
        if img is None:
            return False, error or 'No visible image available for detection', None, None, None

        task_output_dir = output_dir / task_id / minitask_id
        task_output_dir.mkdir(parents=True, exist_ok=True)
        run_id = time.strftime('%Y%m%d_%H%M%S')
        anomaly_dir = task_output_dir / f'anomaly_{run_id}'
        raw_dir = anomaly_dir / 'raw'
        result_dir = anomaly_dir / 'result'
        raw_dir.mkdir(parents=True, exist_ok=True)
        result_dir.mkdir(parents=True, exist_ok=True)

        img_path = Path(resolved_input_path) if resolved_input_path else None
        if img_path is None:
            with tempfile.NamedTemporaryFile(suffix='.jpg', delete=False, dir=raw_dir) as tmp_img:
                cv2.imwrite(tmp_img.name, img)
                img_path = Path(tmp_img.name)
        self.data_mgr.log_event('save_raw_image', {'path': str(img_path)})

        detections = []
        visual_output = None
        try:
            cmd = [
                sys.executable,
                str(self.pipeline_script),
                '--img', str(img_path),
                '--output', str(result_dir),
                '--model', str(model_path),
                '--conf', str(conf),
                '--iou', str(iou)
            ]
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
            result_json = result_dir / 'fusion_result.json'
            if result_json.exists():
                visual_output = json.loads(result_json.read_text(encoding='utf-8'))
                detections = visual_output if isinstance(visual_output, list) else []
        except Exception as exc:
            self.get_logger().error(f'Visual pipeline failed: {exc}')
            self.data_mgr.log_event('visual_pipeline_failed', {'error': str(exc)})

        fusion = self.build_fusion(
            detections,
            thermal_raw,
            thermal_matrix,
            acoustic,
            acoustic_stats,
            acoustic_intensity,
            gas,
            gas_concentration,
            gas_diag,
            gas_alive
        )
        fusion_path = result_dir / 'fusion_result.json'
        fusion_path.write_text(json.dumps(fusion, ensure_ascii=False, indent=2), encoding='utf-8')
        self.data_mgr.log_event('fusion_written', {'path': str(fusion_path)})

        # --- Persist full raw sensor data (gas / thermal / acoustic) for audit/debug ---
        try:
            ts = run_id

            # Gas: write full message contents as JSON (names, values, alive, header if present)
            if gas is not None or gas_concentration is not None or gas_diag:
                try:
                    gas_payload = self.gas_stats(gas, gas_concentration, gas_diag, gas_alive)
                    gas_file = raw_dir / f'gas_{ts}.json'
                    gas_file.write_text(json.dumps(gas_payload, ensure_ascii=False, indent=2), encoding='utf-8')
                    self.data_mgr.log_event('raw_gas_saved', {'path': str(gas_file)})
                except Exception as _exc:
                    self.get_logger().warning(f'Failed to save raw gas data: {_exc}')

            # Thermal: save absolute matrix preferred, image fallback saved as supplementary data.
            thermal_source = thermal_matrix if thermal_matrix is not None else thermal_raw
            if thermal_source is not None:
                try:
                    # save raw numpy array
                    thermal_npy = raw_dir / f'thermal_{ts}.npy'
                    try:
                        # use numpy save to preserve full array
                        import numpy as _np
                        _np.save(str(thermal_npy), thermal_source)
                    except Exception:
                        # fallback: write as JSON of flattened values (may be large)
                        thermal_npy.write_text(json.dumps({'shape': list(thermal_source.shape), 'data': thermal_source.flatten().tolist()}), encoding='utf-8')

                    # save a scaled PNG for quick viewing
                    try:
                        norm = cv2.normalize(thermal_source, None, 0, 255, cv2.NORM_MINMAX)
                        vis = norm.astype('uint8')
                        png_path = raw_dir / f'thermal_{ts}.png'
                        cv2.imwrite(str(png_path), vis)
                    except Exception:
                        png_path = None

                    # metadata
                    meta = {
                        'time': int(time.time()),
                        'shape': list(thermal_source.shape),
                        'dtype': str(thermal_source.dtype),
                        'source': 'thermal_camera/raw' if thermal_matrix is not None else 'thermal_camera/thermal_image',
                        'png_preview': str(png_path) if png_path is not None else None,
                        'stats': self.thermal_stats(thermal_source)
                    }
                    meta_file = raw_dir / f'thermal_{ts}.json'
                    meta_file.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding='utf-8')
                    self.data_mgr.log_event('raw_thermal_saved', {'path': str(meta_file)})
                except Exception as _exc:
                    self.get_logger().warning(f'Failed to save raw thermal data: {_exc}')

            # Acoustic: save intensity + stats from either AcousticImaging or split topics.
            if acoustic is not None or acoustic_stats is not None or acoustic_intensity is not None:
                try:
                    # intensity matrix (Float32MultiArray) -> numpy
                    try:
                        import numpy as _np
                        if acoustic is not None and hasattr(acoustic, 'intensity_matrix') and getattr(acoustic.intensity_matrix, 'data', None) is not None:
                            mat = _np.array(list(acoustic.intensity_matrix.data), dtype=_np.float32)
                            # attempt to get dims from layout
                            dims = []
                            try:
                                for d in acoustic.intensity_matrix.layout.dim:
                                    dims.append(int(d.size))
                            except Exception:
                                dims = []
                            if dims and _np.prod(dims) == mat.size:
                                mat = mat.reshape(tuple(dims))
                            mat_file = raw_dir / f'acoustic_matrix_{ts}.npy'
                            _np.save(str(mat_file), mat)
                        elif acoustic_intensity is not None:
                            mat = _np.array(list(acoustic_intensity), dtype=_np.float32)
                            mat_file = raw_dir / f'acoustic_matrix_{ts}.npy'
                            _np.save(str(mat_file), mat)
                        else:
                            mat_file = None
                    except Exception:
                        mat_file = None

                    # acoustic image preview
                    try:
                        img_preview = None
                        if acoustic is not None and hasattr(acoustic, 'image') and acoustic.image is not None:
                            try:
                                img_cv = self.bridge.imgmsg_to_cv2(acoustic.image, desired_encoding='passthrough')
                                img_path = raw_dir / f'acoustic_{ts}.png'
                                cv2.imwrite(str(img_path), img_cv)
                                img_preview = str(img_path)
                            except Exception:
                                img_preview = None
                        elif acoustic_image is not None:
                            img_path = raw_dir / f'acoustic_{ts}.png'
                            cv2.imwrite(str(img_path), acoustic_image)
                            img_preview = str(img_path)
                        else:
                            img_preview = None
                    except Exception:
                        img_preview = None

                    acoustic_meta = {
                        'time': int(time.time()),
                        'max_db': float(acoustic_stats[0]) if acoustic_stats and len(acoustic_stats) > 0 else float(getattr(acoustic, 'max_db', 0.0)) if acoustic is not None else 0.0,
                        'min_db': float(acoustic_stats[1]) if acoustic_stats and len(acoustic_stats) > 1 else float(getattr(acoustic, 'min_db', 0.0)) if acoustic is not None else 0.0,
                        'max_freq': float(acoustic_stats[2]) if acoustic_stats and len(acoustic_stats) > 2 else float(getattr(acoustic, 'max_freq', 0.0)) if acoustic is not None else 0.0,
                        'alive': bool(getattr(acoustic, 'alive', True)) if acoustic is not None else True,
                        'matrix_path': str(mat_file) if mat_file is not None else None,
                        'image_preview': img_preview,
                    }
                    acoustic_meta_file = raw_dir / f'acoustic_{ts}.json'
                    acoustic_meta_file.write_text(json.dumps(acoustic_meta, ensure_ascii=False, indent=2), encoding='utf-8')
                    self.data_mgr.log_event('raw_acoustic_saved', {'path': str(acoustic_meta_file)})
                except Exception as _exc:
                    self.get_logger().warning(f'Failed to save raw acoustic data: {_exc}')

        except Exception as _exc:
            self.get_logger().warning(f'Failed to persist raw sensor data: {_exc}')
        description = fusion.get('decision', '')
        payload = {
            'time': time.strftime('%Y-%m-%d %H:%M:%S'),
            'task_id': task_id,
            'minitask_id': minitask_id,
            'type_id': str(fusion.get('type_id', '0')),
            'pose': self.pose_to_dict(pose),
            'description': description,
            'anomaly_path': str(anomaly_dir),
            'fusion': fusion,
            'input_image': str(img_path)
        }
        (result_dir / 'anomaly_result.json').write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding='utf-8')
        self.data_mgr.log_event('publish_result', {'payload': payload})
        self.result_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        return True, 'ok', fusion, fusion_path, str(img_path)

    def resolve_visible_image(
        self,
        input_image_path: Optional[str],
        use_latest: bool
    ) -> Tuple[Optional[np.ndarray], Optional[str], Optional[str]]:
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
                img = None if self.latest_visible_cv is None else self.latest_visible_cv.copy()
            if img is None:
                return None, None, 'No visible image available for detection'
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

    def parse_gas_thresholds(self, raw: Any) -> Dict[str, float]:
        if raw is None:
            return {}
        if isinstance(raw, str) and raw.strip():
            try:
                raw = json.loads(raw)
            except Exception:
                return {}
        if isinstance(raw, dict):
            return {str(k): float(v) for k, v in raw.items()}
        if isinstance(raw, (list, tuple)):
            thresholds = {}
            for name, value in zip(self.gas_names, raw):
                try:
                    thresholds[str(name)] = float(value)
                except Exception:
                    continue
            return thresholds
        return {}

    def extract_visual_labels(self, detections: Any) -> Tuple[Dict[str, list], list]:
        if not detections or not isinstance(detections, list):
            return {}, []

        class_names = [
            'crack',
            'fire',
            'gas_leakage',
            'liquid_drip_leakage',
            'liquid_jet_leakage',
            'oil_puddle',
            'smoke',
            'spark',
            'water'
        ]
        class_names_zh = [
            '裂缝', '火灾', '气体泄漏', '液体滴漏',
            '液体喷射泄漏', '油池', '烟雾', '火花', '水渍'
        ]
        visual_map = {
            'fire': '3',
            'smoke': '3',
            'spark': '3',
            'water': '4',
            'liquid_drip_leakage': '7',
            'liquid_jet_leakage': '7',
            'gas_leakage': '8',
        }
        visual_map_zh = {
            '火灾': '3',
            '烟雾': '3',
            '火花': '3',
            '水渍': '4',
            '液体滴漏': '7',
            '液体喷射泄漏': '7',
            '气体泄漏': '8',
        }

        found: Dict[str, list] = {}
        labels: list = []
        for det in detections:
            label = None
            if isinstance(det, dict):
                label = det.get('class_name') or det.get('label') or det.get('name') or det.get('category')
                if isinstance(label, str) and ':' in label:
                    label = label.split(':', 1)[0].strip()
            elif isinstance(det, (list, tuple)) and len(det) >= 6:
                try:
                    cls_id = int(det[5])
                    if 0 <= cls_id < len(class_names):
                        label = class_names[cls_id]
                        label_zh = class_names_zh[cls_id] if cls_id < len(class_names_zh) else None
                        if label_zh:
                            labels.append(label_zh)
                except Exception:
                    label = None

            if isinstance(label, str):
                label = label.strip()
                labels.append(label)
                type_id = visual_map.get(label) or visual_map_zh.get(label)
                if type_id:
                    found.setdefault(type_id, []).append(label)

        return found, labels

    def normalize_task_id(self, task_id: Optional[str]) -> str:
        value = (task_id or '').strip().replace('/', '_')
        return value or 'default_task'

    def normalize_minitask_id(self, minitask_id: Optional[str]) -> str:
        value = (minitask_id or '').strip().replace('/', '_')
        return value or time.strftime('mini_%Y%m%d_%H%M%S')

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

    def acoustic_stats(self, msg: Optional[AcousticImaging], stats: Optional[list]) -> Optional[Dict[str, float]]:
        if stats:
            return {
                'max_db': float(stats[0]) if len(stats) > 0 else 0.0,
                'min_db': float(stats[1]) if len(stats) > 1 else 0.0,
                'max_freq': float(stats[2]) if len(stats) > 2 else 0.0,
                'alive': bool(getattr(msg, 'alive', True)) if msg is not None else True,
                'source': 'acoustic_imaging/stats'
            }
        if msg is None:
            return None
        return {
            'max_db': msg.max_db,
            'min_db': msg.min_db,
            'max_freq': msg.max_freq,
            'alive': msg.alive,
            'source': 'acoustic_imaging'
        }

    def gas_stats(
        self,
        msg: Optional[GasState],
        concentration: Optional[list],
        diag: Optional[Dict[str, Any]],
        alive: Optional[bool],
    ) -> Optional[Dict[str, Any]]:
        if msg is None and concentration is None and not diag:
            return None

        if msg is not None:
            data = [
                {'name': n, 'value': float(v), 'state': True}
                for n, v in zip(msg.gas_names, msg.gas_values)
            ]
            return {
                'data': data,
                'alive': bool(msg.alive),
                'diagnostics': diag or {},
                'source': 'gas_state'
            }

        names = self.gas_names if concentration is not None and len(concentration) == len(self.gas_names) else [f'gas_{i}' for i in range(len(concentration or []))]
        data = [
            {'name': n, 'value': float(v), 'state': True}
            for n, v in zip(names, concentration or [])
        ]
        return {
            'data': data,
            'alive': bool(alive) if alive is not None else True,
            'diagnostics': diag or {},
            'source': 'gas_sensor/concentration'
        }

    def build_fusion(
        self,
        detections: Any,
        thermal_raw: Optional[np.ndarray],
        thermal_matrix: Optional[np.ndarray],
        acoustic: Optional[AcousticImaging],
        acoustic_stats: Optional[list],
        acoustic_intensity: Optional[list],
        gas: Optional[GasState],
        gas_concentration: Optional[list],
        gas_diag: Optional[Dict[str, Any]],
        gas_alive: Optional[bool],
    ) -> Dict[str, Any]:
        thermal_source = thermal_matrix if thermal_matrix is not None else thermal_raw
        thermal_info = self.thermal_stats(thermal_source)
        if thermal_info is not None:
            thermal_info['source'] = 'thermal_camera/raw' if thermal_matrix is not None else 'thermal_camera/thermal_image'
        acoustic_info = self.acoustic_stats(acoustic, acoustic_stats)
        gas_info = self.gas_stats(gas, gas_concentration, gas_diag, gas_alive)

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
        candidates = {}

        if gas_info and gas_info.get('data'):
            high_gas = []
            high_gas_names = set()
            for g in gas_info['data']:
                name = g.get('name')
                value = g.get('value', 0.0)
                threshold = self.gas_thresholds.get(name, self.gas_high_threshold)
                if value > threshold:
                    high_gas.append((name, value, threshold))
                    if name:
                        high_gas_names.add(str(name))
            if high_gas:
                reason = '; '.join([
                    f"{name} {value:.2f} > {thr:.2f}"
                    for name, value, thr in high_gas
                ])
                candidates['8'] = f"Gas high: {reason}"
        else:
            high_gas_names = set()

        if thermal_info and thermal_info.get('max', 0) > self.thermal_high_threshold:
            candidates['1'] = (
                f"Thermal high max={thermal_info['max']:.2f} > {self.thermal_high_threshold:.2f}"
            )
        thermal_high = '1' in candidates

        if acoustic_info and acoustic_info.get('max_db', 0) > self.acoustic_high_db_threshold:
            candidates['2'] = (
                f"Acoustic high dB={acoustic_info['max_db']:.2f} > {self.acoustic_high_db_threshold:.2f}"
            )

        visual_types, visual_labels = self.extract_visual_labels(detections)
        if visual_labels:
            reasons.append(f"Visual detections={len(visual_labels)}: {', '.join(visual_labels)}")

        fire_like_labels = visual_types.get('3', [])
        if fire_like_labels:
            if thermal_high:
                candidates.setdefault('3', f"Fire confirmed: visual fire-like + thermal high ({', '.join(fire_like_labels)})")
            else:
                candidates.setdefault(
                    '3',
                    f"Fire alert (visual-only): {', '.join(fire_like_labels)}; thermal below threshold {self.thermal_high_threshold:.2f}"
                )

        for visual_type, labels in visual_types.items():
            if visual_type == '3':
                continue
            candidates.setdefault(visual_type, f"Visual: {', '.join(labels)}")

        if any(label in ('oil_puddle', '油池') for label in visual_labels):
            fuel_markers = {'VOC', 'Alkanes'}
            if high_gas_names.intersection(fuel_markers):
                candidates.setdefault('5', 'Visual oil_puddle with VOC/Alkanes high (fuel leak)')
            else:
                candidates.setdefault('6', 'Visual oil_puddle without VOC/Alkanes rise (lube leak)')

        priority = ['3', '4', '5', '6', '7', '8', '1', '2']
        for pid in priority:
            if pid in candidates:
                type_id = pid
                reasons.append(candidates[pid])
                break
        if type_id == '0' and candidates:
            type_id = next(iter(candidates.keys()))
            reasons.append(candidates[type_id])

        decision = '; '.join(reasons) if reasons else 'No strong anomaly detected'
        return decision, type_id


def main():
    rclpy.init()
    node = MultiModalAbnormalNode()
    try:
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
