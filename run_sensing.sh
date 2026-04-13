#!/bin/bash

# 1. 激活系统 ROS 环境
source /opt/ros/humble/setup.bash

# 2. 激活 Conda 环境
source /usr/local/miniconda3/etc/profile.d/conda.sh
conda activate base

# 3. 强行修正 PYTHONPATH 顺序
# 顺序：工作空间 > Conda 库 > 系统库
export PYTHONPATH=/home/HwHiAiUser/project/sensing_ros_ws/install/sensing_msgs/lib/python3.9/site-packages:$PYTHONPATH
export PYTHONPATH=$(python -c "import site; print(site.getsitepackages()[0])"):$PYTHONPATH
export PYTHONPATH=$PYTHONPATH:/opt/ros/humble/local/lib/python3.10/dist-packages

# 4. 解决 numpy 冲突：屏蔽系统级的 numpy，强制使用 conda 的
export PYTHONNOUSERSITE=1

# 5. 加载工作空间
source install/setup.bash

# 6. 使用 conda 的 python 启动
python3 $(which ros2) launch sensing_bringup sensing.launch.py data_root:=/data/sensing_data/
