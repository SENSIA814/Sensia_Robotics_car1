# HT 底盘厂家 ROS 2 话题参考

厂家节点 `/ht_can_ros2_node` 订阅 **17 个控制话题**，发布 **25 个反馈话题**。下表列出 `ht_can_ros2 V1.0.7` 默认名称、ROS 2 类型和回调的实际行为。方向以厂家节点为准。数据依据随包的 `ht_can_ros2/src/ht_can_control.cpp`、`include/ht_can_ros2/ht_can_control.hpp`、两套 ROS 2 消息定义及包内说明静态核对。ROS 2 自带的日志、参数事件及服务不计入这 42 个底盘业务话题。

[运动指令](#运动指令6-个) · [辅助指令](#辅助指令11-个) · [反馈与诊断](#反馈与诊断25-个) · [现场核对](#现场核对)

## 运动指令（6 个）

四轮独立转向（FTFD）导航若输出车体速度 `vx, vy, wz`，可直接向 **`/ht/ftfd_ctrl`** 发布 `geometry_msgs/msg/Twist`。转向舵角单位为 **rad**，车体偏航角速度单位为 **rad/s**，二者在不同话题中占用同一个 `Twist.angular.z` 字段。

| 发布到厂家节点的话题 | 消息类型 | 字段与实际动作 |
| --- | --- | --- |
| `/ht/ftfd_ctrl` | `geometry_msgs/msg/Twist` | 固定四轮独立转向（模式 1）。`linear.x`、`linear.y` 分别为纵向、横向速度（m/s），`angular.z` 为偏航角速度（rad/s）。 |
| `/ht/velocity_ctrl` | `geometry_msgs/msg/Twist` | 自动选模式，使用上述三个速度字段。仅当两项平移均为零且角速度非零时选模式 0 原地旋转，其余组合（含全零）选模式 1。此版本的模式 1 横移编码有缺陷，见下文。 |
| `/ht/ackermann_ctrl` | `geometry_msgs/msg/Twist` | 单阿克曼（模式 0）。`linear.x` 为车速（m/s），**`angular.z` 为舵角（rad）**。车体旋转速度字段填零。 |
| `/ht/double_ackermann_ctrl` | `geometry_msgs/msg/Twist` | 双阿克曼（模式 2）。使用 `linear.x` 车速（m/s）和 `angular.z` 舵角（rad），车体旋转速度字段填零。 |
| `/ht/rotate_ctrl` | `geometry_msgs/msg/Twist` | 模式 0 原地旋转，仅使用 `angular.z`（rad/s），车速和舵角均填零。 |
| `/ht/motion_ctrl` | `robot_ros2_msgs/msg/FourWheelSteerMotion` | 显式设置 `motion_mode`。0 / 2 使用 `linear`（m/s）、`steering`（rad）、`angular`（rad/s）。1 使用 `linear_x`、`linear_y`（m/s）、`angular_z`（rad/s）。其他模式值不会发帧。 |

**横移的一个具体差别。** 当目标 `vy = +0.05 m/s` 时，协议数值为 50，正确的小端字节为 `32 00`。V1.0.7 的 `pkgSetVelocity` 在 `Data[4]`、`Data[5]` 都写了高字节，此例会得到 `00 00`。负的小速度也可能被编码成 `FF FF`。`/ht/ftfd_ctrl` 走 `pkgSetMotion`，分别写入低、高字节，且原地旋转继续使用模式 1。

这些回调每收到一条有效运动指令就向标准 CAN ID `0x001` 发送一帧运动请求，首字节为 `0x01`，第二字节为模式号，余下为三组有符号 16 位小端数。线速度与角速度按输入乘 1000 编码，舵角由弧度转成度后乘 100 编码。上游应按本机额定值给定速度。此厂家节点的回调未实现速度限幅、加减速曲线或 ROS 指令超时归零。导航结束时应显式发布零速度。停车、断流及固件响应应按实际底盘验收。

## 辅助指令（11 个）

| 发布到厂家节点的话题 | 消息类型 | 回调功能 |
| --- | --- | --- |
| `/ht/auto_charge_ctrl` | `std_msgs/msg/UInt8` | `data=0` 关闭回充，1 请求红外回充，2 请求激光回充。其他值忽略。CAN 子命令 `0x02`。 |
| `/ht/collision_clean` | `std_msgs/msg/Empty` | 请求清除碰撞状态，发送 CAN 子命令 `0x20`，参数为 1。通过碰撞反馈核对结果。 |
| `/ht/lamp_ctrl` | `std_msgs/msg/Bool` | `data=true/false` 请求开灯/关灯，CAN 子命令 `0x40`。 |
| `/ht/odom_clean` | `std_msgs/msg/Empty` | 重置厂家 ROS 节点本地积分的 x、y、yaw 和积分时钟。该回调不发 CAN 命令，轮编码器继续按底盘回传。 |
| `/ht/std_stop_ctrl` | `std_msgs/msg/Bool` | **占位订阅。** 回调忽略输入，不会执行软件急停。 |
| `/ht/std_all_collision_clean` | `std_msgs/msg/Empty` | 调用与 `/ht/collision_clean` 相同的碰撞清除函数。 |
| `/ht/std_front_collision_clean` | `std_msgs/msg/Empty` | 同样调用公共碰撞清除函数，发出的帧与上项完全相同，没有前后选择字段。 |
| `/ht/std_rear_collision_clean` | `std_msgs/msg/Empty` | **占位订阅。** 后碰撞清除回调为空。 |
| `/ht/std_all_lamp_ctrl` | `std_msgs/msg/Bool` | 使用与 `/ht/lamp_ctrl` 相同的开关灯命令。 |
| `/ht/std_front_lamp_ctrl` | `std_msgs/msg/Bool` | 调用公共灯光开关函数，发出的帧与上项相同。 |
| `/ht/std_rear_lamp_ctrl` | `std_msgs/msg/Bool` | **占位订阅。** 后灯回调忽略输入。 |

## 反馈与诊断（25 个）

四轮字段按左前 `front_left`、右前 `front_right`、左后 `rear_left`、右后 `rear_right` 标识。收到一个关联 CAN 帧时通常就发布一次，合并消息的其他字段可能仍是前一帧的值。各轮更新是否齐全、是否新鲜，需要结合接收时序判断。

### 底盘、遥控与电源（13 个）

| 从厂家节点订阅的话题 | 消息类型 | 信息与单位 |
| --- | --- | --- |
| `/ht/motion_info` | `robot_ros2_msgs/msg/FourWheelSteerMotion` | `0x10` 车体运动反馈。按 `motion_mode` 读取与运动指令表相同的字段和单位。 |
| `/ht/odom_info` | `nav_msgs/msg/Odometry` | 由 `0x10` 车体速度积分。父帧 `odom`，子帧 `base_link`。模式 1 积分 vx、vy、wz。模式 0 / 2 只积分偏航，平移速度按零传入。须开启 `ht_odom_enable` 才发消息。厂家节点自身没有广播对应 TF。 |
| `/ht/speed_info` | `robot_ros2_msgs/msg/FourWheelSteerSpeed` | `0x12` 四个驱动轮的线速度，单位 **mm/s**。每帧按轮号更新一个轮。 |
| `/ht/encoder_count_info` | `robot_ros2_msgs/msg/FourWheelSteerEncoder` | `0x12` 四轮驱动编码器累计计数，按每轮无符号 32 位原值发布。 |
| `/ht/angle_info` | `robot_ros2_msgs/msg/FourWheelSteerAngle` | `0x13` 四个转向轮的舵角（rad），CAN 原值按 0.01° 解码后转为弧度。 |
| `/ht/current_info` | `robot_ros2_msgs/msg/FourWheelSteerCurrent` | 八路电流（A），`0x40` 更新四个转向电机（字段含 `steering`），`0x41` 更新四个驱动电机。 |
| `/ht/state_info` | `robot_ros2_msgs/msg/ChassisState` | `0x11` 更新控制来源、遥控在线、物理/遥控/软件急停、电机驱动及编码器故障。`0x30` 更新前后碰撞、灯状态、驱动在线。`control_mode` 厂家定义为 0 空闲、1 遥控、2 通讯、3 外部。消息中的 `auto_charge_enable` 在本版接收代码中没有赋值，请从回充话题读取。 |
| `/ht/remote_control_info` | `robot_ros2_msgs/msg/RemoteControl` | `0x15` 更新左右摇杆 x/y 原始量，`0x16` 更新 VRA/VRB 旋钮、SWA–SWD 档位和在线标志。 |
| `/ht/auto_charge_info` | `robot_ros2_msgs/msg/AutoCharge` | `0x14` 回充模块在线、回充状态（0 空闲、1 红外、2 激光）、行程开关、继电器、回充头电压检测位（布尔）和红外流程状态码。 |
| `/ht/battery_info` | `robot_ros2_msgs/msg/BatteryState` | `0x11` 底盘摘要，`voltage`（V）、`percent`（整数百分数）。 |
| `/ht/bms_info` | `robot_ros2_msgs/msg/Bms` | `0x50` 返回在线/告警标志、充放电 MOS、`state`（0 静止、1 充电、2 放电）、电压 V、电流 A、`soc`（%）。`0x51` 返回剩余容量 Ah、最高/最低温度 °C。`0x52` 更新 `warning` 八个原始告警字节，具体位义取决于 BMS 协议。 |
| `/ht/battery_state` | `sensor_msgs/msg/BatteryState` | `0x50` / `0x51` 转换为 ROS 标准电池消息，`percentage` 是 **0–1 比例**，`temperature` 取最高温度。该驱动将 `charge`、`capacity`、`design_capacity` 初始化为 NaN。 |
| `/ht/frame_info` | `ht_can_ros2/msg/Frame` | 厂家解码的 15 类 CAN ID 的最近一帧载荷快照，收到任一已处理 ID 就更新对应的 8 字节数组并发布。各数组按 ID 保留最新值，未收到的数组为空。 |

### 独立急停与碰撞标志（4 个）

| 从厂家节点订阅的话题 | 消息类型 | 信息 |
| --- | --- | --- |
| `/ht/std_stop_button_info` | `std_msgs/msg/Bool` | `0x11` 物理急停按钮，按下为 true。 |
| `/ht/std_software_stop_info` | `std_msgs/msg/Bool` | `0x11` 软件停止状态。 |
| `/ht/std_front_collision_info` | `std_msgs/msg/Bool` | `0x30` 前碰撞标志。 |
| `/ht/std_rear_collision_info` | `std_msgs/msg/Bool` | `0x30` 后碰撞标志。 |

### 逐轮电机故障（8 个）

| 从厂家节点订阅的话题 | 消息类型 | 信息 |
| --- | --- | --- |
| `/ht/drive_steer_front_left_error_info` | `std_msgs/msg/UInt16` | `0x42` 左前转向电机故障原始字。 |
| `/ht/drive_steer_front_right_error_info` | `std_msgs/msg/UInt16` | `0x42` 右前转向电机故障原始字。 |
| `/ht/drive_steer_rear_left_error_info` | `std_msgs/msg/UInt16` | `0x42` 左后转向电机故障原始字。 |
| `/ht/drive_steer_rear_right_error_info` | `std_msgs/msg/UInt16` | `0x42` 右后转向电机故障原始字。 |
| `/ht/drive_front_left_error_info` | `ht_can_ros2/msg/DriveSdfzError` | `0x43` 左前驱动电机，16 位故障字拆为布尔字段。 |
| `/ht/drive_front_right_error_info` | `ht_can_ros2/msg/DriveSdfzError` | `0x43` 右前驱动电机，字段同左前。 |
| `/ht/drive_rear_left_error_info` | `ht_can_ros2/msg/DriveSdfzError` | `0x43` 左后驱动电机，字段同左前。 |
| `/ht/drive_rear_right_error_info` | `ht_can_ros2/msg/DriveSdfzError` | `0x43` 右后驱动电机，字段同左前。 |

驱动电机故障字从位 0 到位 15 依次为内部错误、ABZ 编码器、UVW 编码器、编码器计数、驱动器过温、母线过压、母线欠压、短路、制动过温、跟随误差、保留位、I²t、速度跟随误差、电机过温、编码器通信、通信中断。可运行 `ros2 interface show ht_can_ros2/msg/DriveSdfzError` 查看精确字段名。

## 现场核对

以下按厂家原始 launch 的默认名称查询。若使用本仓库的[导航启动文件](../launch/ht_navigation.launch.xml)，将第二条命令的 `/ht/ftfd_ctrl` 换为 `/cmd_vel` 或所选的自定义话题名。

启动厂家节点并加载同一 ROS 工作空间后，以下命令仅查询节点、订阅关系、消息定义和反馈，不向运动话题发布指令。

```bash
ros2 node info /ht_can_ros2_node
ros2 topic info /ht/ftfd_ctrl --verbose
ros2 interface show robot_ros2_msgs/msg/FourWheelSteerMotion
ros2 topic echo /ht/state_info --once
ros2 topic echo /ht/motion_info --once
```

节点构造时读取四个布尔参数。`ht_odom_enable=true` 开启里程计，`ht_log_display=true` 开启日志，`ht_original_display=false` 默认关闭原始 CAN 日志，`ht_skip_find=true` 允许枚举数为零时尝试打开设备。随包 `launch/ht_can_ros2.launch.py` 中列出的 remap 只覆盖部分话题。以节点实际注册清单核对完整接口。

在 ROS 2 Humble 的 x86_64 PC 上，用本仓库的导航启动文件加载 V1.0.7 节点，以模拟 USB2CAN 库检查 ROS 图。运行时的 17 个订阅和 25 个发布与表中类型及方向逐项匹配，FTFD 订阅显示为 `/cmd_vel`。本次检查覆盖 ROS 接口，实车动作和底盘固件行为需单独验证。[导航接入步骤](navigation.md)
