# 机器 A（sensors + function）

该工作空间运行 **传感器驱动 + 功能算法包**，即把 `sensors` 和 `function` 放在同一台机器上，通过统一 namespace 与机器 B 的 API 对接。

## 需要的包
- `sensors/acoustic_imaging_driver`
- `sensors/gas_sensors_driver`
- `sensors/nir_camera_driver`
- `function/atlas_meter`
- `function/atlas_abnormal_detect`
- `function/atlas_abnormal_detect_photo`
- `sensing_msgs`
- `sensing_data_manager`
- `sensing_bringup`（本目录下提供）

## 启动说明
使用 `sensing_bringup` 包中的 `sensing_core.launch.py` 启动。
默认 namespace 为 `robot_1`，可通过启动参数覆盖，但必须与机器 B 一致。
