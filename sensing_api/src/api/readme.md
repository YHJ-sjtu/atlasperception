1. 软件概述介绍
自主维护维修系统主界面为自主运维执行设备状态综合展现，集中展示各机器人设备状态核心数据及任务完成情况，并进行机器人任务指令下发。

2. 软件接口概述
IP：192.168.1.6（可修改）
端口号：8080（可修改）
序号
接口名称
接口描述
接口类型
一
控制指令类接口


1
POST api/v1/task_command
设定机器人设备任务指令
Restful API接口
二
获取状态类接口


2
GET api/v1/robots/{id}/pose
获取指定机器人设备的位置姿态
Restful API接口
3
GET api/v1/robots/{id}/sensors_on_state
获取指定机器人设备上的传感器在线状态
Restful API接口
4
GET api/v1/robots/{id}/gas_state
获取指定机器人设备上检测的气体浓度
Restful API接口
5
GET api/v1/robots/{id}/anomaly_detection_results
获取指定机器人设备上的异常识别结果
Restful API接口
6
GET api/v1/robots/{id}/task_execution_status
获取当前任务的执行状态
Restful API接口
7

GET api/v1/robots/{id}/device_status
硬件设备状态信息
Restful API接口
三
数据发布类接口





DDS
四
视频推流类接口


6
rtsp://{ip}:{port}/{id}_thermal_visible_stream
获取指定机器人设备的红外/可见光融合视频流/图像
RTSP
7
rtsp://{ip}:{port}/{id}_acoustic_visible_stream
获取指定机器人设备的声像/可见光融合视频流/图像
RTSP

3. Restful API接口定义
3.1 控制指令类接口
3.1.1 设定机器人设备任务指令
- 服务描述：发送健康管理系统/远程指令给机器人设备
- URL：http://192.168.1.6:8080/api/v1/task_command
- HTTP请求方式：POST
- HTTP请求Header参数：
参数
必须
类型
说明
Content-Type
Y
string
application/json
- 请求参数：
参数
必须
类型
说明
- 请求样例：
POST http://192.168.1.6:8080/api/v1/task_command
- 返回参数：
返回值字段
字段类型
字段说明
time
string
任务时间
task_id
string
任务ID
minitask_id
string
子任务ID
message
string
任务指令
- 返回样例：
{
  "time": "2026-06-06-16-30",
  "task_id": "TASK20260606",
  "minitask_id": "MINI0001",
  "message"："XXXX-1-STR-01-AA-01-01-DE"
}
- 任务指令message说明
message以字符-为间隔形成格式化字符串，可能出现以下2种格式：
1. 包含机器人ID
格式
{字段1}-STR-{字段2}-{字段3}-{字段4}-{字段5}-DE
字段1
机器人ID
字段2
舱室名称
字段3
设备名称
字段4
部件名称
字段5
动作指令
2. 不包含机器人ID
格式
STR-{字段1}-{字段2}-{字段3}-{字段4}-DE
字段1
舱室名称
字段2
设备名称
字段3
部件名称
字段4
动作指令
3. 保存路径规则（新增）
异常识别与算法结果保存路径统一放在：`{output_root}/{task_id}/{minitask_id}/...`。
同一个task_id下允许存在多个minitask_id。
3.2 获取状态类接口
3.2.1 获取指定机器人设备的位置姿态
- 服务描述：获取指定ID机器人设备的本体位置姿态
- URL：http://192.168.1.6:8080/api/v1/robots/{id}/pose
- HTTP请求方式：GET
- HTTP请求Header参数：
参数
必须
类型
说明
Content-Type
Y
string
application/json
- 请求参数：
参数
必须
类型
说明
id
Y
string
机器人id
- 请求样例：
GET http://192.168.1.6:8080/api/v1/robots/{id}/pose
- 返回参数：
返回值字段
字段类型
字段说明
time
string
采集时间
cabin_id
string
机器人所在舱室
pose
list
机器人定位三维坐标数据，[x, y, z]
task_id
string
当前关联任务ID
minitask_id
string
当前关联子任务ID
- 返回样例：
{
  "time": "2026-06-06-16-30",
  "cabin_id": "1",
  "pose": "[11, 23, 0]",
  "task_id": "TASK20260606",
  "minitask_id": "MINI0001"
}
3.2.2 获取指定机器人设备上的传感器在线状态
- 服务描述：获取指定ID机器人设备上的传感器在线状态，包括激光雷达、可见光相机、气体传感器等。
- URL：http://192.168.1.6:8080/api/v1/robots/{id}/sensors_on_state
- HTTP请求方式：GET
- HTTP请求Header参数：
参数
必须
类型
说明
Content-Type
Y
string
application/json
- 请求参数：
参数
必须
类型
说明
id
Y
string
机器人id
- 请求样例：
GET http://192.168.1.6:8080/api/v1/robots/{id}/sensors_on_state
- 返回参数：
返回值字段
字段类型
字段说明
time
string
采集时间
info
array[object]
传感器在线状态
task_id
string
当前关联任务ID
minitask_id
string
当前关联子任务ID
- 返回样例：
{
  "time": "2026-06-06-16-30",
  "task_id": "TASK20260606",
  "minitask_id": "MINI0001",
  "info"：[
     {"name": "thermal_visible_camera", "state":1},
     {"name": "acoustic_visible_camera", "state":0},
     {"name": "gas_sensor", "state":1}
  ]
}
- info详细说明：
name
传感器名称
state（在线状态）
thermal_visible_camera
热成像双光相机
1：在线
0：离线
acoustic_visible_camera
声像仪

gas_sensor
气体传感器

3.2.3 获取指定机器人设备上检测的气体浓度
- 服务描述：获取指定ID机器人设备上检测的气体浓度，包括O2，CO2，VOC等。
- URL：http://192.168.1.6:8080/api/v1/robots/{id}/gas_state
- HTTP请求方式：GET
- HTTP请求Header参数：
参数
必须
类型
说明
Content-Type
Y
string
application/json
- 请求参数：
参数
必须
类型
说明
id
Y
string
机器人id
- 请求样例：
GET http://192.168.1.6:8080/api/v1/robots/{id}/gas_state
- 返回参数：
返回值字段
字段类型
字段说明
time
string
采集时间
data
array[object]
机器人采集气体数据
task_id
string
当前关联任务ID
minitask_id
string
当前关联子任务ID
- 返回样例：
{
  "time": "2026-06-06-16-30",
  "task_id": "TASK20260606",
  "minitask_id": "MINI0001",
  "data"：[
     {"name": "O2", "value": 26.6, "state":true},
     {"name": "VOC", "value": 6.6, "state":true},
     {"name": "CO2", "value": 3.6, "state":false},
     {"name": "C3H8", "value": 2.6, "state":true}
  ]
}
3.2.4 获取指定机器人设备上的异常识别结果
- 服务描述：获取指定ID机器人设备上的异常识别结果。
- URL：http://192.168.1.6:8080/api/v1/robots/{id}/anomaly_detection_results
- HTTP请求方式：GET
- HTTP请求Header参数：
参数
必须
类型
说明
Content-Type
Y
string
application/json
- 请求参数：
参数
必须
类型
说明
id
Y
string
机器人id
- 请求样例：
GET http://192.168.1.6:8080/api/v1/robots/{id}/anomaly_detection_results
- 返回参数：
返回值字段
字段类型
字段说明
time
string
采集时间
type_id
string

taskID
string
任务ID（新增）
minitaskID
string
子任务ID（新增）

机器人异常识别类型，ID范围及对应描述如下：
1：温度异常
2：噪声异常
3：火灾异常
4：浸水异常
5：燃油泄漏异常
6：滑油泄漏异常
7：海水管泄漏异常
8：气体泄漏异常
cabin_id
string
机器人所在舱室
pose
string
机器人位置
description
string
异常态势分析描述
advise
string
运维决策建议描述
anomaly_path
string
异常识别结果保存路径，包括异常图片
- 返回样例：
{
  "time": "2026-06-06-16-30",
  "taskID": "TASK20260606",
  "minitaskID": "MINI0001",
  "type_id"："1",
  "cabin_id": "1",
  "pose":"[11, 23, 0]",
  "description": "XXXXXX",
  "advise": "XXXXXX",
  "anomaly_path"："/data/anomaly/TASK20260606/MINI0001/anomaly_2026-06-06-16-30"
}
3.2.5 获取当前任务的执行状态
- 服务描述：获取当前任务的执行状态。
- URL：http://192.168.1.6:8080/api/v1/robots/{id}/task_execution_status
- HTTP请求方式：GET
- HTTP请求Header参数：
参数
必须
类型
说明
Content-Type
Y
string
application/json
- 请求参数：
参数
必须
类型
说明
id
Y
string
机器人id
- 请求样例：
GET http://192.168.1.6:8080/api/v1/robots/{id}/task_execution_status
- 返回参数：
返回值字段
字段类型
字段说明
time
string
当前时间
task_ID
string
任务ID
task_id
string
任务ID
minitask_id
string
子任务ID
task_command
string
任务指令
task_finishTime
string
任务完成时间
task_result
string
任务结果
- 返回样例：
{
  "time": "2026-06-06-16-30",
  "task_id"："TASK20260606",
  "minitask_id"："MINI0001",
  "task_command"："XXXX-1-STR-01-AA-01-01-DE"
  "task_finishTime"："2026/06/06 17:01:55",
  "task_result"："finished"
}
3.2.6 获取硬件设备状态信息
- 服务描述：获取硬件设备状态信息
- URL：http://192.168.1.6:8080/api/v1/robots/{id}/device_status
- HTTP请求方式：GET
- HTTP请求Header参数：
参数
必须
类型
说明
Content-Type
Y
string
application/json
- 请求参数：
参数
必须
类型
说明
id
Y
string
机器人id
- 请求样例：
GET  http://192.168.1.6:8080/api/v1/robots/{id}/device_status
- 返回参数：
返回值字段
字段类型
字段说明
time
string
当前时间
robot_batteryPercentage
string
机器人剩余电量
robot_batteryTemperature
string
机器人电池温度
robot_isDocked
string
机器人是否在舱
communicationStatus
string
通讯状态
info
array[object]
设备名称-设备状态
- 返回样例：
{
  "time": "2026-06-06-16-30",
  "robot_batteryPercentage": "75";
  "robot_batteryTemperature": "32.5";
  "robot_isDocked": "true";
  "communicationStatus": "normal";
  "info"：[
     {"name": "robot", "status":normal},
     {"name": "charging station", "status":abnormal},
     {"name": "material station", "status":normal}
  ]
}
3.3 视频推流类接口
3.3.1 获取指定机器人设备的红外/可见光融合视频流/图像
rtsp://192.168.1.6:8080/{id}_thermal_visible_stream

3.3.2 获取指定机器人设备的声像/可见光融合视频流/图像
rtsp://192.168.1.6:8080/{id}_acoustic_visible_stream

4. 补充意见回复
4.1 2025.03.10
[图片]
回复：
接口
需要补充点
回复
3.1.1 设定机器⼈设备任务指令
缺少请求参数的详细描述：如对应控制的机器人id以及指令字段
已在3.1.1中补充
- 任务指令message说明
3.2.1 获取指定机器⼈设备的位置姿态
返回参数中每个项目能否给出详细的中文描述
已在3.2.1中补充
- 返回参数：
字段说明
3.2.2 获取指定机器⼈设备上的传感器在线状态
缺少原型上的声场信息及热成像信号等数据
已在3.2.2中补充
- info详细说明
3.2.4 获取指定机器⼈设备上的异常识别结果

缺少返回的异常识别类型的数值的对应描述
已在3.2.4中补充
- 返回参数：
type_id字段说明
3.2.5 获取当前任务的执⾏状态
缺少原型上对应的任务执行详情信息
已在3.2.5中补充
- 返回参数：
task_ID; task_command; task_finishTime; task_result
3.2.6 获取硬件设备状态信息
缺少原型上的剩余电量、通信延迟、电池温度等数据，以及机器人是否在舱/离舱
已在3.2.5中补充
- 返回参数：
robot_batteryPercentage; robot_batteryTemperature; robot_isDocked; communicationStatus （上次讨论决定将“通信延迟”改为“通讯状态”）

缺少异常智能分析接口
已在3.2.4中补充
包括：
description 异常态势分析描述
Advise 运维决策建议描述

缺少运维指令校验接口
和佳豪确认，运维指令校验是你们那边生成的