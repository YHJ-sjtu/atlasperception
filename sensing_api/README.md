# 机器 B（API only）

该工作空间只运行 **API 桥接包**（`api`），不再运行传感器驱动。传感器与算法全部放在机器 A。

## 需要的包
- `api/api_bridge`
- `sensing_msgs`
- `sensing_data_manager`
- `sensing_bringup`（本目录下提供）

## 启动说明
使用 `sensing_bringup` 包中的 `sensing_api.launch.py` 启动。
默认 namespace 为 `robot_1`，可通过启动参数覆盖，但必须与机器 A 一致。

```bash
ros2 launch sensing_bringup sensing_api.launch.py namespace:=robot_1
```

## 对外 API（FastAPI）

默认地址：`http://<host>:8080`（可通过参数 `host/port` 修改）。

### GET `/api/v1/robots/{robot_id}/pose`
机器人位姿。

### GET `/api/v1/robots/{robot_id}/sensors_on_state`
传感器在线状态（由 ROS alive 话题驱动）。

### GET `/api/v1/robots/{robot_id}/gas_state`
气体传感器状态与浓度（包含 diagnostics 诊断字段）。

### GET `/api/v1/robots/{robot_id}/anomaly_detection_results`
最新异常检测结果（从 ROS `anomaly_detection/result` 或 `anomaly_detection/photo_result` 缓存）。

返回字段示例：

```json
{
	"time": "2026-04-11 21:36:00",
	"taskID": "TASK20260606",
	"minitaskID": "MINI0001",
	"type_id": "1",
	"pose": {"position": {"x": 0.0, "y": 0.0, "z": 0.0}},
	"description": "Thermal high max=83.1",
	"anomaly_path": "/data/anomaly/TASK20260606/MINI0001/anomaly_2026-06-06-16-30",
	"fusion": {"decision": "...", "type_id": "1"}
}
```

### GET `/api/v1/robots/{robot_id}/task_execution_status`
任务执行状态（供外部系统轮询任务状态）。

### GET `/api/v1/robots/{robot_id}/device_status`
设备状态（当前为占位结构）。

### POST `/api/v1/task_command`
透传任务请求给 API 侧日志（不触发实际算法，仅记录）。

请求/返回建议包含：`taskID`、`minitaskID`（兼容字段：`task_ID`）。

## 异常类型 ID 说明

| type_id | 含义 |
| --- | --- |
| 0 | 无异常 |
| 1 | 温度异常 |
| 2 | 噪声异常 |
| 3 | 火灾异常 |
| 4 | 浸水异常 |
| 5 | 燃油泄漏异常 |
| 6 | 滑油泄漏异常 |
| 7 | 海水管泄漏异常 |
| 8 | 气体泄漏异常 |

> 说明：当前算法中只有温度/噪声/气体具备启发式判据，其余类型由视觉识别占位，后续可逐步细化。
