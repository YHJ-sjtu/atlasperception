import json
import threading
from datetime import datetime
from typing import Any, Dict, List
from pathlib import Path

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String, Bool, Float32MultiArray
from diagnostic_msgs.msg import DiagnosticArray
from fastapi import FastAPI
from fastapi.middleware.cors import CORSMiddleware
import uvicorn
from sensing_data_manager.data_manager import DataManager


def now_str():
    return datetime.now().strftime('%Y-%m-%d-%H-%M-%S')


class StateStore:
    def __init__(self):
        self.lock = threading.Lock()
        self.pose: Dict[str, Any] = {}
        self.sensors_state: Dict[str, bool] = {
            'thermal_visible_camera': False,
            'acoustic_visible_camera': False,
            'gas_sensor': False,
        }
        self.gas: Dict[str, Any] = {}
        self.anomaly: Dict[str, Any] = {}
        self.task_status: Dict[str, Any] = {
            'task_ID': None,
            'task_command': None,
            'task_finishTime': None,
            'task_result': None,
        }
        self.task_command: Dict[str, Any] = {}

    def update_pose(self, pose: PoseStamped):
        with self.lock:
            self.pose = {
                'time': now_str(),
                'cabin_id': 'unknown',
                'pose': [pose.pose.position.x, pose.pose.position.y, pose.pose.position.z],
            }

    def update_sensor_state(self, name: str, alive: bool):
        with self.lock:
            self.sensors_state[name] = alive

    def update_gas(self, names: List[str], values: List[float]):
        with self.lock:
            self.gas = {
                'time': now_str(),
                'data': [
                    {'name': n, 'value': float(v), 'state': True}
                    for n, v in zip(names, values)
                ],
            }

    def update_anomaly(self, data: Dict[str, Any]):
        with self.lock:
            self.anomaly = data

    def update_task_status(self, status: Dict[str, Any]):
        with self.lock:
            self.task_status.update(status)

    def set_task_command(self, cmd: Dict[str, Any]):
        with self.lock:
            self.task_command = cmd
            self.task_status['task_command'] = cmd.get('message')
            self.task_status['task_ID'] = cmd.get('task_ID')

    def snapshot(self):
        with self.lock:
            return {
                'pose': dict(self.pose),
                'sensors_state': dict(self.sensors_state),
                'gas': dict(self.gas),
                'anomaly': dict(self.anomaly),
                'task_status': dict(self.task_status),
                'task_command': dict(self.task_command),
            }


class ApiBridgeNode(Node):
    def __init__(self):
        super().__init__('api_bridge_node')
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 8080)
        self.declare_parameter('data_root', str(Path.home() / '.ros' / 'sensing_data'))
        self.declare_parameter('session_prefix', 'api_bridge')
        self.declare_parameter('gas_names', ['Alkanes', 'VOC', 'CO2', 'O2'])
        root = Path(self.get_parameter('data_root').value)
        sess_prefix = self.get_parameter('session_prefix').value
        self.data_mgr = DataManager(root, name='api_bridge', session_prefix=sess_prefix)
        self.state = StateStore()
        self.gas_names = list(self.get_parameter('gas_names').value)

        self.create_subscription(PoseStamped, 'robot_pose', self.pose_cb, 10)
        self.create_subscription(Bool, 'thermal_camera/alive', self.thermal_alive_cb, 10)
        self.create_subscription(Bool, 'acoustic_imaging/alive', self.acoustic_alive_cb, 10)
        self.create_subscription(Bool, 'gas_sensor/alive', self.gas_alive_cb, 10)
        self.create_subscription(Float32MultiArray, 'gas_sensor/concentration', self.gas_cb, 10)
        self.create_subscription(DiagnosticArray, 'gas_sensor/diagnostics', self.gas_diag_cb, 10)
        self.create_subscription(String, 'anomaly_detection/result', self.anomaly_cb, 10)
        self.create_subscription(String, 'meter_detection/result', self.meter_cb, 10)

        self.app = FastAPI()
        self.app.add_middleware(
            CORSMiddleware,
            allow_origins=['*'],
            allow_credentials=True,
            allow_methods=['*'],
            allow_headers=['*'],
        )
        self._setup_routes()
        self._start_server()
        self.get_logger().info('API bridge started')
        self.data_mgr.log_event('node_started', {
            'host': self.get_parameter('host').value,
            'port': int(self.get_parameter('port').value)
        })

    def _setup_routes(self):
        @self.app.post('/api/v1/task_command')
        async def task_command(payload: Dict[str, Any]):
            payload = dict(payload)
            payload.setdefault('time', now_str())
            self.state.set_task_command(payload)
            self.data_mgr.log_event('task_command', payload)
            return payload

        @self.app.get('/api/v1/robots/{robot_id}/pose')
        async def get_pose(robot_id: str):
            snap = self.state.snapshot()
            return snap.get('pose', {})

        @self.app.get('/api/v1/robots/{robot_id}/sensors_on_state')
        async def sensors_on_state(robot_id: str):
            snap = self.state.snapshot()
            info = [
                {'name': name, 'state': 1 if alive else 0}
                for name, alive in snap.get('sensors_state', {}).items()
            ]
            return {'time': now_str(), 'info': info}

        @self.app.get('/api/v1/robots/{robot_id}/gas_state')
        async def gas_state(robot_id: str):
            snap = self.state.snapshot()
            return snap.get('gas', {'time': now_str(), 'data': []})

        @self.app.get('/api/v1/robots/{robot_id}/anomaly_detection_results')
        async def anomaly_detection_results(robot_id: str):
            snap = self.state.snapshot()
            return snap.get('anomaly', {'time': now_str()})

        @self.app.get('/api/v1/robots/{robot_id}/task_execution_status')
        async def task_execution_status(robot_id: str):
            snap = self.state.snapshot()
            status = snap.get('task_status', {})
            status.setdefault('time', now_str())
            return status

        @self.app.get('/api/v1/robots/{robot_id}/device_status')
        async def device_status(robot_id: str):
            return {
                'time': now_str(),
                'robot_batteryPercentage': 'unknown',
                'robot_batteryTemperature': 'unknown',
                'robot_isDocked': 'unknown',
                'communicationStatus': 'normal',
                'info': [
                    {'name': 'robot', 'status': 'normal'},
                ]
            }

    def _start_server(self):
        host = self.get_parameter('host').value
        port = int(self.get_parameter('port').value)
        thread = threading.Thread(target=self._run_uvicorn, args=(host, port), daemon=True)
        thread.start()

    def _run_uvicorn(self, host: str, port: int):
        uvicorn.run(self.app, host=host, port=port, log_level='info')

    def pose_cb(self, msg: PoseStamped):
        self.state.update_pose(msg)
        # Pose is frequent; skip event logging to avoid file bloat

    def thermal_alive_cb(self, msg: Bool):
        self.state.update_sensor_state('thermal_visible_camera', msg.data)

    def acoustic_alive_cb(self, msg: Bool):
        self.state.update_sensor_state('acoustic_visible_camera', msg.data)

    def gas_alive_cb(self, msg: Bool):
        self.state.update_sensor_state('gas_sensor', msg.data)
        if msg.data:
            self.data_mgr.log_event('gas_alive', {'alive': True})

    def gas_cb(self, msg: Float32MultiArray):
        values = list(msg.data)
        names = self.gas_names if len(values) == len(self.gas_names) else [f'gas_{i}' for i in range(len(values))]
        self.state.update_sensor_state('gas_sensor', True)
        self.state.update_gas(names, values)
        self.data_mgr.log_event('gas_update', {'values': values})

    def gas_diag_cb(self, msg: DiagnosticArray):
        if msg.status:
            self.state.update_sensor_state('gas_sensor', msg.status[0].level == 0)

    def anomaly_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.state.update_anomaly(data)
            self.data_mgr.log_event('anomaly_result', data)
        except Exception:
            pass

    def meter_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.state.update_task_status({'task_result': 'meter_finished', 'task_finishTime': now_str()})
            self.data_mgr.log_event('meter_result', data)
        except Exception:
            pass


def main():
    rclpy.init()
    node = ApiBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
