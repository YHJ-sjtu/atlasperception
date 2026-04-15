# Function Action Client 示例

这个目录提供三个 function 包的 **Action 调用示例**。它们不是 ROS 包，仅作为参考脚本。

## 前置条件

- 已构建并 source 工作空间（确保 `sensing_msgs` 的 action 可用）
- 对应的 function 节点已启动（Action Server 在运行）

## 示例脚本

- `atlas_meter_client.py` → 对应 `atlas_meter/run`
- `atlas_abnormal_detect_client.py` → 对应 `atlas_abnormal_detect/run`
- `atlas_abnormal_detect_photo_client.py` → 对应 `atlas_abnormal_detect_photo/run`

## 运行示例

### 1) atlas_meter

- 读取**最新相机图像**（和 legacy flag 一样）：

```bash
python src/client/atlas_meter_client.py --use-latest
```

- 指定命名空间（例如机器人 1）：

```bash
python src/client/atlas_meter_client.py --use-latest --namespace /robot_1
```

- 使用**已有图片路径**：

```bash
python src/client/atlas_meter_client.py --input /path/to/image.jpg
```

### 2) atlas_abnormal_detect (多模态)

```bash
python src/client/atlas_abnormal_detect_client.py --use-latest
```

### 3) atlas_abnormal_detect_photo (可见光)

```bash
python src/client/atlas_abnormal_detect_photo_client.py --use-latest
```

## 参数说明

通用参数：

- `--action-name`：Action 名称（默认与节点一致）
- `--namespace`：ROS namespace（例如 `/robot_1`，会影响 action 名称解析）
- `--input`：指定图片路径（如果不指定可配合 `--use-latest`）
- `--use-latest`：使用节点缓存的最新图片
- `--output-dir`：输出目录（为空则使用节点默认）
- `--device-id`：Atlas 设备 ID
- `--model-path`：模型路径（各节点默认不同）
- `--extra-json`：JSON 字符串，传递 pipeline 扩展参数

- `--task-id`：任务 ID（可选），会随 Goal 发送到 Action Server 并被写入结果与保存路径
- `--minitask-id`：子任务 ID（可选），用于在同一任务下区分多个子执行（会用于保存路径）

示例：

```bash
python src/client/atlas_abnormal_detect_photo_client.py \
  --use-latest \
  --extra-json '{"conf":0.6,"iou":0.4}' \
  --task-id TASK20260413 --minitask-id MINI0001
```

## 不借助 Python 脚本的调用方式

可以直接用 ROS 2 CLI 调用 action（注意 action 名称要带 namespace）：

```bash
ros2 action send_goal /robot_1/atlas_meter/run sensing_msgs/action/PipelineTask \
  "{task_name: 'atlas_meter', input_image_path: '', use_latest: true, output_dir: '', device_id: 0, model_path: '', extra_json: '', task_id: 'TASK20260413', minitask_id: 'MINI0001'}"
```

```bash
ros2 action send_goal /robot_1/atlas_abnormal_detect/run sensing_msgs/action/PipelineTask \
  "{task_name: 'atlas_abnormal_detect', input_image_path: '', use_latest: true, output_dir: '', device_id: 0, model_path: '', extra_json: '{\"conf\":0.6,\"iou\":0.4}', task_id: 'TASK20260413', minitask_id: 'MINI0001'}"
```

```bash
ros2 action send_goal /robot_1/atlas_abnormal_detect_photo/run sensing_msgs/action/PipelineTask \
  "{task_name: 'atlas_abnormal_detect_photo', input_image_path: '', use_latest: true, output_dir: '', device_id: 0, model_path: '', extra_json: '{\"conf\":0.6,\"iou\":0.4}', task_id: 'TASK20260413', minitask_id: 'MINI0001'}"

注意：ROS Action 字段名必须使用 `task_id`/`minitask_id`；API 返回同样使用 `task_id`/`minitask_id`。

## 保存路径约定

当你通过 Goal 指定 `--output-dir` 或使用节点默认输出目录时，函数节点会在该目录下创建以任务分层的子目录：

  {output_dir}/{task_id}/{minitask_id}/<anomaly_YYYYmmdd_HHMMSS>/...

示例：

  ~/.ros/sensing_data/atlas_abnormal_detect/outputs/TASK20260413/MINI0001/anomaly_20260413_153012/result/fusion_result.json

如果未提供 `task_id`/`minitask_id`，节点会用默认占位符（`default_task` / 自动生成的 mini id）。
```

## 注意

- 这些脚本只是 **Action 客户端示例**。
- 如果 Action 服务器未启动，脚本会等待超时退出。
