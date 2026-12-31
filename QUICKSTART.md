# DUCO 人形双臂 ROS2 Driver 快速使用指南

本文用于编译、启动和验证步骤。架构和接口细节请阅读根目录 [README.md](README.md)。

> 首次建议使用离线模式。连接真机前确认机器人型号、IP、左右臂端口和安装关系正确，清空运动区域并保持示教器急停可用。首次执行应降低速度，不要直接执行未经核对的关节位置或 TCP 目标。

## 1. 编译

在 `duco_humanoid_ros2_driver/` 工作空间根目录运行：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build
source install/setup.bash
```

新终端需要重新加载。先进入实际的 `duco_humanoid_ros2_driver/` 工作空间根目录，再运行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

每个新终端都要重新加载 ROS 2 和本工作空间的 `install/setup.bash`。请用独立终端运行，不要叠加其他工作空间。

## 2. 启动

### 2.1 离线查看和规划

```bash
ros2 launch duco_r73_p_moveit_config demo.launch.py offline:=true
```

此时忽略左右臂 IP 和端口，不启动 RPC 驱动，由 `joint_state_publisher` 提供关节状态。可以看模型、切换规划组和点击 **Plan**，不能执行轨迹。省略 `offline` 默认进入在线模式。

### 2.2 连接 RC 或真机

把下文示例地址换成现场机械臂的IP。左右臂共用控制器时 IP 相同、端口不同；若两侧使用不同地址，分别填入。

```bash
ros2 launch duco_r73_p_moveit_config demo.launch.py offline:=false \
  left_arm_ip:=192.168.120.44 right_arm_ip:=192.168.120.44 \
  left_arm_port:=7003 right_arm_port:=7004 arm_domain:=1
```

固定使用同一台设备时，也可以在源码 [demo.launch.py](src/duco_r73_p_moveit_config/launch/demo.launch.py) 中修改左右臂默认地址和端口，重新构建并加载工作空间后，启动时即可省略这些参数。

台架安装位姿与默认示例不同时，附加 `mounts_file:=/path/to/mounts.yaml`；无图形界面时附加 `launch_rviz:=false`。

## 3. 启动后检查

```bash
ros2 node list
ros2 topic info /joint_states -v
ros2 topic echo /joint_states --once
ros2 topic echo /duco_robot_1/left_arm/robot_state --once
ros2 topic echo /duco_robot_1/right_arm/robot_state --once
ros2 service list -t
ros2 action list -t
```

在线模式应看到 `DucoDriver` 及左右臂状态。左右臂的七项关节状态分条发布，按 `name` 区分。确认两侧 `robot_state=6` 再尝试双臂执行；`5` 是上电未使能，`4` 是下电。在线模式下不应再启动另一个节点给同一组关节发布位姿。

## 4. MoveIt 规划和执行

1. 在 RViz MotionPlanning 面板选择 `left_arm`、`right_arm` 或 `both_arms`。
2. 将 **Start State** 设为 `<current>`，设置目标，点击 **Plan**。
3. 检查规划结果和模型中的环境，再点击 **Execute**。单臂执行期间不要移动另一条臂。
4. 执行中要停止，使用 RViz 的 **Stop** 或下文的 Stop Service。MoveIt 显示 `TIMED_OUT` 不能证明 RC 已停。

## 5. ROS 接口示例

以下使用默认接口前缀 `/duco_robot_1`。消息与 Service 中 `arm_num: 0` 是左臂，`arm_num: 1` 是右臂。

### 5.1 关节 Move

先从关节状态确认左臂当前的七个关节角。示例要求输入已核对过的近邻目标，以 YAML 列表 `[q1, q2, q3, q4, q5, q6, q7]` 的形式填写，单位为 rad。

```bash
read -r -p '已确认的左臂近邻目标 q（7 个弧度值）: ' Q_LEFT

ros2 service call /duco_robot_1/robot_move duco_msg/srv/RobotMove \
  "{command: movej2, arm_num: 0, q: ${Q_LEFT}, v: 0.05, a: 0.12, r: 0.0, block: true}"
```

`movej2` 的速度单位是 rad/s，关节角加速度单位是 rad/s^2。
`movej` 的速度/关节角加速度单位是百分比参数。
若指定 `block: false`，记录返回的任务 ID，并用相同的 `arm_num` 查询：

```bash
read -r -p '左臂 RC 任务 ID: ' TASK_ID
ros2 service call /duco_robot_1/robot_task_state_request duco_msg/srv/RobotTaskStateRquest \
  "{arm_num: 0, id: '${TASK_ID}'}"
```

常见任务状态：`1` 运行、`2` 暂停、`3` 停止、`4` 完成、`6` 错误

### 5.2 停止、暂停和恢复

```bash
ros2 service call /duco_robot_1/robot_control duco_msg/srv/RobotControl \
  '{command: stop, arm_num: 0, block: true}'
```

阻塞调用会等待确认调用结果；如果联动了两侧，等待两侧都确认。改为 `block: false` 非阻塞调用时，正常返回请求所选手臂的任务 ID，而不是停止完成结果。若返回 `-2`，表示已有阻塞 Stop 正在执行，没有可返回的任务 ID；不要为了拿到 ID 连续重发。默认 2 秒告警只是说明仍在等待，不能把它当作停机或放行信号。

将 `command` 换成 `pause` 或 `resume` 可操作受支持的单臂 Move。Servo 和联合双臂轨迹不使用这两个命令。

### 5.3 ServoJ Topic

示例仅用于验证单点接收。重新核对当前关节位置后，输入连续且有效的七轴目标。

```bash
read -r -p '已确认的左臂 Servo 目标 q（7 个弧度值）: ' Q_LEFT
ros2 topic pub --once /duco_robot_1/servo_joint_command duco_msg/msg/ServoJointCommand \
  "{arm_num: 0, q: ${Q_LEFT}, v: 0.05, a: 0.12}"
```

连续控制应由上位机发送平滑的点列，不能用一条消息代表一段轨迹。停止时先结束发布，再调用 Stop 并确认；意外断流时由 watchdog 处理。四种 Topic 的字段见 [README.md](README.md#11-servo-流式-topic)。

### 5.4 读取工具数字输入

```bash
ros2 service call /duco_robot_1/robot_io_control duco_msg/srv/RobotIoControl \
  '{command: getIo, arm_num: 0, type: 1, port: 1, block: true}'
```

`getIo` 读取工具输入，不是输出回读。工具输出使用 `setIo`；有实际外设时，先确认该端口的接线和动作影响。

## 6. 常见问题

| 现象 | 先检查什么 |
| --- | --- |
| 可以规划但不能执行 | 是否离线启动、两侧 IP 和端口是否正确、目标臂是否已使能、是否仍有任务或停止确认 |
| MoveIt 提示轨迹起点与当前状态不一致 | 等机器人稳定后从 `<current>` 重规划； |
| MoveIt 显示 `TIMED_OUT` | RC 按自身轨迹速度执行。先确认旧任务已结束或显式 Stop，再发下一条运动 |
| 笛卡尔命令报目标位姿或逆解错误 | 检查当前构型、工具／工件坐标系和七轴参考关节；绝对目标和 TCP 偏移不能混用 |
| 修改配置后未生效或接口找不到 | 检查 `ros2 pkg prefix duco_r73_p_moveit_config`、`ros2 pkg prefix duco_msg` 是否指向本工作空间；需要时重编译并重新 `source` |

退出前，确认运动已停止、Servo 发布端已经关闭，再在启动终端按 `Ctrl+C`。
