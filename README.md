# DUCO 人形双臂 ROS 2 Driver

DUCO 人形双臂 ROS 2 驱动与 MoveIt 2 配置，支持单臂与双臂规划、轨迹执行、机器人状态发布、Move/Servo 运动接口和工具数字 IO。

本工作空间采用 **DUCO RPC 驱动架构**。在线模式通过控制器（RC）读状态和执行运动；离线模式只提供模型显示和规划。首次使用可从 [QUICKSTART.md](QUICKSTART.md) 开始。

> **安全提示**
>
> `demo.launch.py` 默认尝试连接 Robot。首次查看模型请显式使用 `offline:=true`。连接实际设备前，应检查左右臂端口、安装位姿和运动区域，并保持急停可用。Move Service 和 Servo Topic 不经过 MoveIt 的路径规划及碰撞检查；ROS Stop 不能替代急停和控制器安全保护。

## 1. 项目介绍与版本

所有 ROS 2 功能包位于 `src/` 下，仓库根目录作为 colcon 工作空间使用。

| 功能包 | 用途 |
| --- | --- |
| `duco_msg` | 自定义状态、运动 Service 和 Servo 消息 |
| `duco_humanoid_description` | 左右臂 URDF、双臂组装 Xacro、外观和碰撞模型 |
| `duco_humanoid_driver` | DUCO RPC 通信、状态发布、轨迹 Action、运动和 IO 接口 |
| `duco_r73_p_moveit_config` | R73-P 双臂的规划组、安装位姿、RViz 和启动配置 |

## 2. 支持机型

| 型号 | 机械臂 | MoveIt 配置包 |
| --- | --- | --- |
| R73-P | 左、右臂各 7 轴 | `duco_r73_p_moveit_config` |

当前配置是纯双臂模型。左右臂保留独立的安装基座和固定关节 J0，由外层 Xacro 将两侧分别挂到公共 `base_link`。默认安装关系仅用于示例；接入实际台架或机身时，须使用现场安装尺寸。

## 3. 系统架构

### 3.1 DUCO RPC 驱动架构

```text
MoveIt ── FollowJointTrajectory──┐
  上位机 ── Service / Servo Topic─┴──> DucoDriver ── DUCO RPC──> 左 / 右臂 RC 端点

左 / 右臂 RC 端点 ── DUCO RPC ──> DucoDriver
    ├── 发布各臂 robot_state
    └── 发布 /joint_states
        ├──> MoveIt
        └──> robot_state_publisher ── TF ──> RViz
```

状态、轨迹 Action、Move/Control Service 和 Servo Topic 由同一个 `DucoDriver` 节点提供。左右臂分别配置 RPC 端点，状态读取、运动、常规控制和 Stop 使用各自的连接。等待一个阻塞 Move 的结果时，Stop 仍可通过独立连接发出；同一个 Move Service 的后续请求可能排队。

### 3.2 离线查看与规划

离线模式使用 `joint_state_publisher` 发布模型关节状态，由 `robot_state_publisher` 发布 TF。MoveIt 可以规划，但关闭轨迹执行；此模式不启动 `DucoDriver`，也不提供 RPC 运动和状态接口。

## 4. 环境与依赖安装

目标环境：Ubuntu 22.04、ROS 2 Humble、MoveIt 2、colcon。C++ 驱动使用 C++17。

已安装 ROS 2 Humble 并配置软件源后，可安装常用依赖：

```bash
sudo apt update
sudo apt install ros-humble-desktop ros-humble-moveit ros-humble-joint-state-publisher \
  python3-colcon-common-extensions python3-rosdep
```

## 5. 编译工作空间

在 `duco_humanoid_ros2_driver/` 根目录执行：

```bash
source /opt/ros/humble/setup.bash

# 系统尚未初始化 rosdep 时执行一次
sudo rosdep init
rosdep update

rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build
source install/setup.bash
```

每次打开新终端，先进入该工作空间根目录，再加载 ROS 2 和 `install/setup.bash`。

## 6. 快速启动

### 6.1 启动前检查

- 确认型号为 R73-P，左右臂安装位姿与实际台架一致，所需避让物已加入模型或 MoveIt Planning Scene。
- 在线使用时，确认两侧 IP 和 TCP 端口对应正确、网络可达，没有其他应用同时发送运动指令。
- 发送第一个 Servo 目标前，核对当前关节位置和构型，避免目标跳变。

### 6.2 离线查看与规划

```bash
ros2 launch duco_r73_p_moveit_config demo.launch.py offline:=true
```

离线模式忽略左右 IP 和端口，无需清空参数。可在 RViz 查看模型、选择规划组并点击 **Plan**，不能执行轨迹。

### 6.3 启动 DUCO RPC 驱动和 MoveIt

把示例地址换成现场机械臂的IP。左右臂共用一个控制器时，使用相同 IP 和不同端口。

```bash
ros2 launch duco_r73_p_moveit_config demo.launch.py offline:=false \
  left_arm_ip:=192.168.120.44 right_arm_ip:=192.168.120.44 \
  left_arm_port:=7003 right_arm_port:=7004
```

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `offline` | `false` | `true` 时只查看和规划 |
| `left_arm_ip`、`right_arm_ip` | 启动文件中的机械臂地址 | 仅在线使用，接入现场设备请明确指定 |
| `left_arm_port`、`right_arm_port` | `7003`、`7004` | 左、右臂 RPC 端口 |
| `arm_domain` | `1` | 接口前缀编号，例如 `/duco_robot_1` |
| `launch_rviz` | `true` | 是否启动 RViz |
| `dump_robot_status` | `false` | 是否打印 机械臂 原始状态，调试时按需开启 |
| `mounts_file` | 包内 `config/mounts.yaml` | 左右臂安装位姿 YAML 文件路径 |

可通过 `ros2 launch duco_r73_p_moveit_config demo.launch.py --show-args` 查看当前启动参数。也可以修改源码 [demo.launch.py](src/duco_r73_p_moveit_config/launch/demo.launch.py) 的默认地址和端口，重建配置包并加载工作空间后使用。在线连接失败不会自动切换到离线。

## 7. 启动后检查

在已加载工作空间的新终端执行：

```bash
ros2 node list
ros2 topic info /joint_states -v
ros2 topic echo /joint_states --once
ros2 action list -t
ros2 service list -t
```

离线模式应由 `joint_state_publisher` 提供状态。在线模式应看到 `DucoDriver`；在默认前缀下，还可分别检查：

```bash
ros2 topic echo /duco_robot_1/left_arm/robot_state --once
ros2 topic echo /duco_robot_1/right_arm/robot_state --once
```

- `/joint_states` 左右臂分条发布。在线的 `position` 是 机械臂 的**目标关节位置**，供 TF 和 MoveIt 使用。同一关节不要同时有两个状态来源。
- 每侧的 `robot_state` 使用 `duco_msg/msg/HumanoidRobotState`，提供实际及目标关节数据、关节温度、电流、伺服错误和 TCP 状态。缺失或无效的数组为空，不用零值补齐。
- TCP 状态向量有七项，位姿的第七项是 R73-P 的臂型角，与 J3 对应；下发 TCP 命令仍用六项。
- 节点和 Service 存在不代表 RPC 已连接。发送运动前应确认状态持续更新，目标臂的 `robot_state=6`（已使能）；双臂任务需要两侧均可运动。

## 8. MoveIt 规划与执行

1. 在 RViz 的 MotionPlanning 面板选择 `left_arm`、`right_arm` 或 `both_arms`。
2. 将 Start State 设为 `<current>`，设置目标并点击 **Plan**。
3. 检查轨迹和环境，确认安全后在线点击 **Execute**。

| 规划组 | 执行 Action（`control_msgs/action/FollowJointTrajectory`） |
| --- | --- |
| `left_arm` | `/left_arm_controller/follow_joint_trajectory` |
| `right_arm` | `/right_arm_controller/follow_joint_trajectory` |
| `both_arms` | `/both_arms_controller/follow_joint_trajectory` |

规划本身不占用手臂。单臂轨迹执行时应保持另一臂静止；需要一起规划时选择 `both_arms`。双臂执行要求两侧都已使能、且未被其他任务占用。轨迹按关节拆到两侧机械臂。

驱动将轨迹的关节位置点交给底层根据 `track_velocity` 和 `track_acceleration` 执行，底层不按 MoveIt 的 time_from_start 逐点执行。MoveIt 超时触发的 Action Cancel 不会直接停止已下发的 RC 运动。要主动停止，使用 RViz 的 **Stop** 或 `robot_control` 的 `stop`。超时后，应先确认原任务已结束，或显式 Stop 并确认，再从当前状态重新规划。

## 9. RobotMove Service

默认接口为 `/duco_robot_1/robot_move`，类型为 `duco_msg/srv/RobotMove`。以下所有 Service 与 Servo 消息中的 `arm_num` 都是零起始下标：`0` 左臂、`1` 右臂。

| command | 目标及运动方式 | `v`、`a` 的主要单位 |
| --- | --- | --- |
| `movej` | `q`：绝对关节角，关节运动 | 系统设定值的百分比 |
| `movej2` | `q`：绝对关节角，关节运动 | rad/s、rad/s² |
| `movejpose` | `p`：TCP 绝对位姿，关节运动 | 系统设定值的百分比 |
| `movejpose2` | `p`：TCP 绝对位姿，关节运动 | rad/s、rad/s² |
| `movel` | `p`：TCP 绝对位姿，笛卡尔直线 | m/s、m/s² |
| `movetcp` | `p`：工具坐标系位姿增量，直线增量 | m/s、m/s²；纯旋转遵循 SDK 语义 |

- `q` 是七轴关节目标或逆解参考关节，单位 rad。绝对 TCP 位姿命令的逆解参考可留空；`movetcp` 不要求 `q`。
- `p` 为六项 `[x, y, z, rx, ry, rz]`，平移单位 m、旋转单位 rad。绝对位姿应按 机械臂 的工具和工件坐标系给出。使用的 `tool`、`wobj` 留空时使用机械臂当前配置。
- `r` 为融合参数，具体单位取决于sdk接口命令。尽量不要在不同类型接口的百分比接口和物理量接口之间复用同一组速度／加速度数值。
- `block=true` 等待任务结果；`block=false` 返回 任务 ID，可查询任务状态。Service 的 `response` 是结果或任务 ID 转换后的字符串。
- 同一 Service 也支持单次 `servoj`、`servojpose`、`servol`、`servotcp`，不使用流式 Topic 的断流 watchdog。

用 `ros2 interface show duco_msg/srv/RobotMove` 查看字段，调用示例见 [QUICKSTART.md](QUICKSTART.md#51-关节-move)。

## 10. RobotControl Service

默认接口为 `/duco_robot_1/robot_control`，类型为 `duco_msg/srv/RobotControl`，支持 `poweron`、`poweroff`、`enable`、`disable`、`stop`、`pause` 和 `resume`。

```bash
ros2 service call /duco_robot_1/robot_control duco_msg/srv/RobotControl \
  '{command: stop, arm_num: 0, block: true}'
```

- 显式 Stop 将 `block` 传给 机械臂。`false` 返回指定手臂的 Stop 任务 ID，不等待完成；`true` 等待需停止的各侧确认后返回结果。
- 重叠的 Stop 不重复下发。若正在执行非阻塞 Stop，后续 `false` 复用原 ID；若已经在执行阻塞 Stop，后续 `false` 返回 `-2`，表示没有可返回的任务 ID。后续 `true` 可等待已有请求。
- 一侧进入停止确认时，两侧都拒绝新运动和 `resume`。另一侧有活动任务时也会发 Stop；空闲侧不额外发。等需停止的各侧和已知旧任务确认退出后，才重新接收新运动，不会恢复旧轨迹或补发旧 Servo 点。
- 运行中检测到外部断使能，驱动会主动收尾并发 Stop。默认 2 秒未确认只告警，不是超时放行条件。
- `pause`、`resume` 用于单臂 Move 等受支持的任务；不支持 Servo 或 `both_arms` 联合轨迹。

机器人状态 `4` 是下电、`5` 是上电未使能、`6` 是已使能；任务结果 `4` 则是完成（`ST_Finished`），两者不是同一组状态码。

## 11. Servo 流式 Topic

| Topic | 消息类型 | 目标 |
| --- | --- | --- |
| `/duco_robot_1/servo_joint_command` | `duco_msg/msg/ServoJointCommand` | `q`：七个关节角，单位 rad |
| `/duco_robot_1/servo_joint_pose_command` | `duco_msg/msg/ServoJointPoseCommand` | `p`：TCP 绝对位姿，可选七轴 `q_near` |
| `/duco_robot_1/servo_linear_command` | `duco_msg/msg/ServoLinearCommand` | `p`：TCP 绝对位姿，直线运动，可选七轴 `q_near` |
| `/duco_robot_1/servo_tcp_command` | `duco_msg/msg/ServoTcpCommand` | `p`：六项 TCP 相对偏移 |

绝对位姿按 机械臂 选定的工具和工件坐标系给出。ServoTCP 使用相对偏移，不要持续把同一个累计偏移当作每条消息的增量发送。笛卡尔数据的平移和旋转单位分别为 m、rad。

驱动对每侧只缓存最新待发送点，不重复发送旧点；上位机必须生成连续、平滑的目标，并负责双臂协调与碰撞检查。同一条臂的 Servo 会话只能使用一种模式，不能和同臂 Move 或轨迹执行并用。正常停止时先停止发布，再调用 Stop 并确认；切换模式也是如此。断流时由 watchdog 触发 Stop。

`servo_send_period_ms` 默认 `8 ms`，是驱动的定时调度周期；`servo_watchdog_timeout_ms` 默认 `100 ms`，必须大于调度周期。

## 12. IO 与任务状态

### 12.1 工具数字 IO

默认接口为 `/duco_robot_1/robot_io_control`，类型为 `duco_msg/srv/RobotIoControl`。使用 `type=1`，端口为 `1` 或 `2`。`getIo` 读取数字输入，不是输出回读；`setIo` 设置数字输出。写入前确认外设接线及动作影响。

```bash
ros2 service call /duco_robot_1/robot_io_control duco_msg/srv/RobotIoControl \
  '{command: getIo, arm_num: 0, type: 1, port: 1, block: true}'
```

### 12.2 查询非阻塞任务状态

默认接口为 `/duco_robot_1/robot_task_state_request`，类型为 `duco_msg/srv/RobotTaskStateRquest`。使用任务 ID 和提交时相同的 `arm_num`；以下 ID 是示例。

```bash
ros2 service call /duco_robot_1/robot_task_state_request duco_msg/srv/RobotTaskStateRquest \
  "{id: '123', arm_num: 0}"
```

常见状态：`1` 运行、`2` 暂停、`3` 停止、`4` 完成、`6` 错误。若一次 Stop 联动两侧，非阻塞请求返回的单侧 ID 不能用来证明两侧都已停止。

## 13. 配置文件

| 文件 | 用途 |
| --- | --- |
| [mounts.yaml](src/duco_r73_p_moveit_config/config/mounts.yaml) | 左右臂安装基座相对公共 `base_link` 的位姿，`xyz` 为 m、`rpy` 为 rad |
| [duco_robot_control.yaml](src/duco_r73_p_moveit_config/config/duco_robot_control.yaml) | RPC 关节顺序、轨迹执行参数、Servo 周期、watchdog 和 Stop 告警 |
| [r73_p.srdf](src/duco_r73_p_moveit_config/config/r73_p.srdf) | 规划组和自碰撞配置 |
| [moveit_controllers.yaml](src/duco_r73_p_moveit_config/config/moveit_controllers.yaml) | MoveIt 的 `FollowJointTrajectory` Action 映射 |
| [joint_limits.yaml](src/duco_r73_p_moveit_config/config/joint_limits.yaml)、[kinematics.yaml](src/duco_r73_p_moveit_config/config/kinematics.yaml) | MoveIt 规划限制和运动学求解器 |

更换台架或机身可在启动时传入自己的 `mounts_file`，并将需要避让的台架或机身写入模型或加入 MoveIt Planning Scene。修改模型时，保持 URDF、SRDF、MoveIt Controller 和 RPC 关节名映射一致。修改源码中的启动文件或配置后，确认安装空间已更新，并重启 launch。

## 14. 常见问题

### 14.1 找不到包、接口或编译依赖

确认已加载 ROS 2 Humble 和本工作空间，再用 `ros2 pkg prefix duco_r73_p_moveit_config`、`ros2 pkg prefix duco_msg` 检查路径；不要误加载其他工作空间。缺少依赖时按第 4、5 节安装并重编译。

### 14.2 在线模式连不上 机械臂，或 RViz 状态不更新

确认不是离线启动，检查两侧 IP、端口、网络和 `DucoDriver` 的日志。如果 `/joint_states` 已有数据，再核对关节名，并排查是否有其他节点给同一关节发布状态。

### 14.3 可以规划但不能执行，或执行超时

先确认在线启动、目标臂已使能、没有未确认的 Stop 或活动任务，再核对对应的轨迹 Action。若起点与当前状态不一致，等手臂稳定后用 `<current>` 重规划。若 MoveIt 显示超时，先确认 机械臂 原任务是否仍在运行，不能把超时当作停机。

### 14.4 Service 返回 `-1` 或 Servo 没有运动

结合驱动日志检查命令名、`arm_domain`、左右臂下标、使能状态、数组长度和当前任务占用。若笛卡尔命令逆解失败，检查起始构型、工具和工件坐标系，或选取更近的连续目标。切换 Servo 模式前，先停止发布，再 Stop 并确认。

## 15. 当前功能边界

- 当前只覆盖 R73-P 纯双臂，不包含半身／全身整机配置、头部和腰部状态或控制。
- 两侧执行通路独立，双臂联合规划不意味着硬件级严格同步。
- Move Service 和 Servo Topic 不经过 MoveIt；上位机负责目标生成、运动限制和碰撞检查。
- 离线模式只用于显示和规划；

## 16. 代码结构

```text
.
├── README.md
├── QUICKSTART.md
└── src/
    ├── duco_msg/                    # ROS 消息与 Service 定义
    ├── duco_humanoid_description/   # 左右臂 URDF、双臂组装 Xacro、网格
    ├── duco_humanoid_driver/        # DucoDriver、状态、轨迹 Action、运动控制与 RPC SDK
    └── duco_r73_p_moveit_config/    # 启动文件、安装位姿、SRDF、MoveIt 配置
```
