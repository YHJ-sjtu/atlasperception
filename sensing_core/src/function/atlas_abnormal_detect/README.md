# atlas_abnormal_detect（多模态异常识别）

> 说明：本 README 以“当前实现”为准，描述输入输出、融合判据、降级策略和外部配置参数。无异常时 `type_id=0`。

## 外部配置（建议优先阅读）

可通过 ROS2 参数配置（launch 或命令行传参）。核心参数如下：

- `trigger_topic`：触发检测（`abnormal_task_flag`）
- `action_name`：Action 名称（`atlas_abnormal_detect/run`）
- `pose_topic`：位姿话题（`robot_pose`）
- `camera_topic`：可见光图像（`thermal_camera/visible_image`）
- `thermal_raw_topic`：**绝对温度矩阵（推荐）**（`thermal_camera/raw`）
- `thermal_topic`：热像图像（fallback）（`thermal_camera/thermal_image`）
- `acoustic_topic`：兼容 AcousticImaging（可能无发布）
- `acoustic_stats_topic`：声像统计（`acoustic_imaging/stats`）
- `acoustic_intensity_topic`：声强矩阵（`acoustic_imaging/intensity`）
- `acoustic_image_topic`：声像图像（`acoustic_imaging/image`）
- `gas_topic`：兼容 GasState（可能无发布）
- `gas_concentration_topic`：气体浓度（`gas_sensor/concentration`）
- `gas_diag_topic`：气体诊断（`gas_sensor/diagnostics`）
- `gas_alive_topic`：气体 alive（`gas_sensor/alive`）
- `gas_names`：气体名称顺序（默认 `['Alkanes','VOC','CO2','O2']`）
- `thermal_high_threshold`：温度异常阈值（默认 80.0）
- `acoustic_high_db_threshold`：噪声异常阈值（默认 80.0）
- `gas_high_threshold`：气体异常默认阈值（默认 100.0）
- `gas_thresholds`：**按气体名称配置阈值**（list 或 JSON 字符串，默认 `[50.0, 10.0, 5.0, 23.5]`）
   - list 形式按 `gas_names` 顺序匹配
   - JSON 形式示例：`{"O2": 25.0, "CO2": 5.0}`

## 输入与输出

### 输入（ROS 话题）

| 类别 | 话题 | 类型 | 说明 |
| --- | --- | --- | --- |
| 可见光 | `thermal_camera/visible_image` | `sensor_msgs/Image` | YOLO 视觉检测输入 |
| 热数据（主） | `thermal_camera/raw` | `std_msgs/Float32MultiArray` | 绝对温度矩阵，**温度异常判据主输入** |
| 热数据（备） | `thermal_camera/thermal_image` | `sensor_msgs/Image` | 仅用于备份/可视化 |
| 声像（主） | `acoustic_imaging/stats` | `std_msgs/Float32MultiArray` | [max_db, min_db, max_freq] |
| 声像（辅） | `acoustic_imaging/intensity` | `std_msgs/Float32MultiArray` | 声强矩阵 |
| 声像（辅） | `acoustic_imaging/image` | `sensor_msgs/Image` | 声像图像 |
| 气体（主） | `gas_sensor/concentration` | `std_msgs/Float32MultiArray` | 气体浓度 |
| 气体诊断 | `gas_sensor/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 温湿度等诊断 |
| 位姿 | `robot_pose` | `geometry_msgs/PoseStamped` | 机器人位姿 |

> 兼容输入：`gas_state`、`acoustic_imaging`（若有发布则优先使用其中的字段）。

### 输出（ROS 话题）

- `anomaly_detection/result`（`std_msgs/String` JSON）
- `anomaly_detection/status`（`std_msgs/String`）

### 输出字段规范（与 API 对齐）

- `time`：采集时间（字符串）
- `type_id`：异常类型 ID（无异常为 `0`）
- `pose`：机器人位姿
- `description`：异常描述（包含辅助判据与异常位置线索）
- `anomaly_path`：本次异常保存路径（含 `raw/` 与 `result/` 子目录）
- `fusion`：融合结果（内部判据详情）

## 识别判据与融合逻辑（当前实现）

当前实现为启发式融合（占位版本），与 `function_readme.md` 中的完整算法目标一致，但不等价于完整 D-S 证据融合：

1. **视觉检测（火灾/液体/水渍等）**
   - 调用 `atlas_abnormal_detect_photo` 的 YOLO/OM 模型
   - 若检测结果非空，**作为可疑异常**并影响 `type_id` 的默认判定
    - 火灾异常（`type_id=3`）：视觉检测到 `fire/smoke/spark` 即报警
       - 若同时温度异常（`max > thermal_high_threshold`），`description` 标记为“Fire confirmed（视觉+温度）”
       - 若温度未超阈，`description` 标记为“Fire alert (visual-only)”用于提示需进一步复核
   - `oil_puddle/油池`：结合气体 VOC/烷烃是否升高，判定为燃油泄漏(5)或滑油泄漏(6)
   - `liquid_drip_leakage`/`liquid_jet_leakage` -> 海水管泄漏(7)

2. **温度异常（type_id=1）**
   - 使用 `thermal_camera/raw` 的绝对温度矩阵计算 `max`
   - 若 `max > thermal_high_threshold` 判定温度异常

3. **噪声异常（type_id=2）**
   - 使用 `acoustic_imaging/stats` 中 `max_db`
   - 若 `max_db > acoustic_high_db_threshold` 判定噪声异常

4. **气体异常（type_id=8）**
   - 使用 `gas_sensor/concentration` 或 `gas_state`
   - 若任意气体值 `> gas_thresholds[气体名]` 或默认 `gas_high_threshold` 判定气体异常
   - `description` 会列出超阈值的气体名称与阈值对比

5. **无异常（type_id=0）**
   - 所有判据均不触发时返回 `type_id=0`

> 当前代码中 `type_id=3/4/5/6/7` 仅在视觉检测存在时做占位输出，后续可扩展具体判据。

## 数据缺失时的降级策略

- **无声像仪**：`acoustic_*` 话题为空时，噪声异常判据不执行；流程不中断。
- **无气体传感器**：`gas_*` 话题为空时，气体异常判据不执行；流程不中断。
- **无 thermal/raw**：自动回退到 `thermal_image` 统计（仅可视化/粗略参考）。
- **无可见光图像**：直接返回失败（该模式依赖可见光模型）。

## 定位逻辑（当前实现）

- 当前版本仅输出融合结果与原始数据路径；
- 3D 精确定位（射线投影 + Octomap/几何推演）尚未实现，后续可在 `result/` 中补充定位结果文件。

## 保存目录结构

每次检测创建目录：

```
<output_dir>/anomaly_YYYYmmdd_HHMMSS/
  ├── raw/
  │   ├── gas_*.json
  │   ├── thermal_*.npy / thermal_*.png / thermal_*.json
  │   └── acoustic_*.npy / acoustic_*.png / acoustic_*.json
  └── result/
      ├── fusion_result.json
      └── anomaly_result.json
```

## 异常类型 ID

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

## 备注

- 该 README 对应当前仓库实现；若后续更新 D-S 证据融合或 3D 定位，请补充对应章节。
