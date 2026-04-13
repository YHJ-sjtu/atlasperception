# nir_camera_driver

双光（可见光+热成像）相机采集驱动，使用海康 SDK 抓图并通过 ROS2 发布 `ThermalCameraStatus`。

## 数据管理
- 采集二进制 `main` 支持环境变量 `NIR_OUTPUT_DIR`，所有抓取文件写入此目录。
- ROS 节点参数 `data_root`（默认 `~/.ros/sensing_data/nir_camera`）会创建按会话时间戳的子目录，并以环境变量传入二进制。
- 输出文件命名：`CH1_Visible_<ts>.jpg`、`CH2_Thermal_<ts>.jpg`、`Thermometry_ThermalPic_<ts>.jpg`、`Thermometry_P2PData_<ts>.data`、`Thermometry_ParsedResult_<ts>.csv`。

## 主要参数（ros2 run ... --ros-args -p）
- `binary_path`: 捕获二进制路径（默认包内 `main`）。
- `capture_interval`: 采集周期秒数。
- `frame_id`: 发布帧 ID。
- `data_root`: 数据根目录。
- `session_prefix`: 会话目录前缀。

## 构建二进制
```bash
cd sensors/nir_camera_driver
make clean && make   # 需 g++, opencv4, 海康 SDK 位于 linux64/lib
```

## 运行（ROS2 节点）
```bash
ros2 run nir_camera_driver nir_camera_node --ros-args -p capture_interval:=10.0
```
