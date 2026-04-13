# Sensing ROS2 Stack

基于 ROS 2 Humble 的传感/功能/API 框架，支持 colcon build。一键启动见 `sensing_bringup/launch/sensing.launch.py`。

## 包结构
- `sensing_msgs`: 公共消息（CameraStatus, ThermalCameraStatus, AcousticImaging, GasState）。
- `sensors/`
  - `acoustic_imaging_driver`: 声像仪报警流 -> `AcousticImaging`。
  - `gas_sensors_driver`: ZEHS10 串口 -> `GasState`。
  - `nir_camera_driver`: 双光相机采集（可见光+热成像+原始热矩阵）-> `ThermalCameraStatus`，支持 `data_root`/会话化数据管理和 `NIR_OUTPUT_DIR`。
- `function/`
  - `atlas_meter`: 仪表读数。触发后用最新可见光图跑 `pipeline.py`，发布 `meter_detection/result`。
  - `atlas_abnormal_detect_photo`: **可见光单模态**异常检测，调用 `abnormal_detect.om`，触发标志 `abnormal_photo_task_flag`。
  - `atlas_abnormal_detect`: **多模态融合**（可见光检测 + 热/声像/气体启发式融合），触发标志 `abnormal_task_flag`。
- `api/api_bridge`: FastAPI REST 桥接，接口与 `api/readme.md` 对齐。
- `sensing_bringup`: 启动文件。

## 话题与接口
### 传感器发布
- `acoustic_imaging` (`sensing_msgs/AcousticImaging`): image, intensity_matrix, max_db/min_db/max_freq, alive。
- `gas_state` (`sensing_msgs/GasState`): gas_names[], gas_values[], alive。
- `thermal_camera/status` (`sensing_msgs/ThermalCameraStatus`): visible_image, thermal_image, thermal_raw(32FC1), alive；文件写入 `data_root`/会话目录，或通过 `NIR_OUTPUT_DIR` 指定。

### 功能触发与输出
- 仪表读数：
  - 触发：`meter_task_flag` (`std_msgs/Bool`, true 执行)
  - 输出：`meter_detection/status`，`meter_detection/result` (JSON 字符串，包含结果、位姿、输入图路径)
- 异常检测（多模态）：
  - 触发：`abnormal_task_flag`
  - 输入：最新 `thermal_camera/status`（取可见光+热原始统计）、`acoustic_imaging`、`gas_state`、`robot_pose`
  - 输出：`anomaly_detection/status`，`anomaly_detection/result` (JSON 包含融合决策、type_id、各模态快照、位姿、输入图)
- 异常检测（可见光单模态）：
  - 触发：`abnormal_photo_task_flag`
  - 输入：最新 `thermal_camera/status`（仅用 visible_image）
  - 输出：`anomaly_detection/photo_status`，`anomaly_detection/photo_result`

### API 桥接 (FastAPI)
- POST `/api/v1/task_command`：记录任务指令，更新内部 task 状态。
- GET `/api/v1/robots/{id}/pose`：`robot_pose` 最近一次。
- GET `/api/v1/robots/{id}/sensors_on_state`：来自各 alive 字段。
- GET `/api/v1/robots/{id}/gas_state`：来自 `gas_state`。
- GET `/api/v1/robots/{id}/anomaly_detection_results`：来自 `anomaly_detection/result`。
- GET `/api/v1/robots/{id}/task_execution_status`：由仪表/异常结果更新。
- GET `/api/v1/robots/{id}/device_status`：占位信息，可按需扩展。

## 数据管路概览
1) 设备驱动发布原始数据 -> `sensing_msgs` 话题。
2) 功能包订阅原始话题与位姿：
   - 仪表：可见光图 -> pipeline -> 读数结果。
   - 异常（多模态）：可见光检测结果 + 热统计 + 声像/气体启发式融合 -> `fusion_result.json` + ROS topic。
   - 异常（photo）：仅可见光检测 -> 结果。
3) API 桥接订阅功能与传感话题 -> 提供 REST/HTTP。

## 关键输入/输出格式
- `fusion_result.json` (多模态)：
```json
{
  "decision": "Gas high: [...] ; Visual detections=2",
  "type_id": "8",
  "visual_detections": [...],
  "thermal": {"min": 20.1, "max": 85.3, "mean": 40.2},
  "acoustic": {"max_db": 82.0, "min_db": 10.0, "max_freq": 0.0, "alive": true},
  "gas": {"data": [{"name": "VOC", "value": 120.0, "state": true}], "alive": true}
}
```
- `meter_detection/result`：包含 `results.json` 内容 + 位姿 + 输入图路径。
- `anomaly_detection/result`：包含上方 fusion 对象 + 位姿 + 输入图路径。

## 节点参数摘要
- `acoustic_imaging_driver`：`dev_ip`, `username`, `password`, `topic`, `save_raw_images`, `save_dir`。
- `gas_sensors_driver`：`port`, `baudrate`, `frame_rate`。
- `nir_camera_driver`：`binary_path`, `capture_interval`, `frame_id`。
- `atlas_meter`：`pipeline_script`, `output_dir`, `device_id`, `meter_model`, `trigger_topic`, `pose_topic`, `camera_topic`。
- `atlas_abnormal_detect_photo`：`pipeline_script`, `model_path`, `output_dir`, `trigger_topic`, `pose_topic`, `camera_topic`。
- `atlas_abnormal_detect`：`pipeline_script`, `model_path`, `output_dir`, `trigger_topic`, `pose_topic`, `camera_topic`, `acoustic_topic`, `gas_topic`。
- `api_bridge`：`host`, `port`。

## 启动与运行
```bash
cd /home/hh/project/777000111/project_sensing/ros_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch sensing_bringup sensing.launch.py
```
触发示例：
```bash
ros2 topic pub /abnormal_task_flag std_msgs/Bool "data: true" -1
ros2 topic pub /meter_task_flag std_msgs/Bool "data: true" -1
```

## 说明
- 未在当前环境实机测试；需在 Atlas 200i A2 + ROS 2 Humble 上验证并按硬件 IP/串口调整参数。
- 多模态融合当前为启发式占位，可替换为真实模型或规则。
- 可见光节点与多模态节点使用不同触发标志，避免互相干扰。
