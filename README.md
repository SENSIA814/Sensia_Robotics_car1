# Sensia Terra（陆行）底盘控制台

用 PC 键盘通过 Wi-Fi 操作 Sensia Terra（陆行）四轮转向、四轮驱动底盘（4WS-4WD），在同一窗口对照**按键目标、S600 发出的速度指令和底盘实际反馈**。地瓜派 S600 负责 USB2CAN 收发与运动保护，PC 负责操作界面、ROS 2 话题和实验报告。

[![PC、S600 与 Sensia Terra（陆行）底盘之间的指令和反馈链路](assets/readme/control-link.png)](docs/showcase.md)

**[查看项目展示 →](docs/showcase.md)** · [离线演练](#离线键盘演练) · [真机部署](#部署到-s600) · [参数与日志](#运动参数) · [导航 ROS 2 入口](docs/navigation.md) · [厂家全部话题](docs/vendor-topics.md)

实机调试中，现场操作者已确认键盘运控、平滑起停和原地转向可用。只读预检曾在发送 **0 帧**控制报文的情况下，从 ROS 2 读到 BMS 电量 **65.3%**、底盘摘要电量 **65%**。这两个值来自同一次采样，分别对应 `/ht/bms_info` 与 `/ht/battery_info`。

## 离线键盘演练

在 Linux 的 X11 桌面上准备 Python 3、Tk 和 libX11。以 Ubuntu 22.04 为例，在 PC 终端执行以下命令。

```bash
sudo apt install git python3-tk libx11-6
git clone https://github.com/SENSIA814/Sensia_Robotics_car1.git
cd Sensia_Robotics_car1
bash 启动底盘控制台.sh demo
```

在“键盘控制”页勾选现场确认，点击“模拟使能”。按住 `空格 + W`，观察目标线速度升至 `0.05 m/s`，模拟输出按曲线跟随。松开 `W` 后目标立即归零，默认约 `0.4 s` 后输出归零。切换到“运动参数”页，可分别调整平移和转向的时间。离线演练在本机生成模拟反馈。

![离线键盘控制台中按住空格和 W，此时平移目标、模拟输出和反馈均为 0.05 m/s](assets/readme/console-demo.png)

## 部署到 S600

| 位置 | 准备项 |
| --- | --- |
| PC | Ubuntu 22.04、ROS 2 Humble、`rclpy`、Tk/X11、OpenSSH 客户端。用 `colcon` 构建厂家提供的 `robot_ros2_msgs`，或使用已构建的消息环境。 |
| S600 | Python 3、`sha256sum`、`fuser`（`psmisc` 包），以及厂商为该平台提供的 ARM64 `libcontrolcan.so` 和其运行依赖。 |
| 底盘 | Sensia Terra（陆行），四轮转向、四轮驱动，已验证 CANalyst-II 兼容 USB2CAN，设备类型 `4`、索引 `0`、第一个 CAN 通道、`500 kbit/s`。运行网关的账户需要有该 USB 设备的读写权限。 |

**1. 建立 SSH 连接。** 让 PC 和 S600 接入同一局域网。把下面的值换成自己的 SSH 目标和适配器序列号。首次连接时核对 S600 主机指纹。

```bash
export HT_SSH_TARGET='your-user@your-s600-host'
export HT_CAN_SERIAL='your-adapter-serial'
ssh "$HT_SSH_TARGET" true
```

**2. 安装网关和 SDK。** 在仓库根目录运行。更新已有安装前先结束正在使用 USB2CAN 的控制会话。

```bash
ssh "$HT_SSH_TARGET" 'mkdir -p ~/sensia-car1/runtime/ht_experiment ~/sensia-car1/vendor'
scp ht_experiment/*.py "$HT_SSH_TARGET:sensia-car1/runtime/ht_experiment/"
scp /path/to/libcontrolcan.so "$HT_SSH_TARGET:sensia-car1/vendor/"
```

**3. 准备消息包并做只读预检。** 在 PC 上把 `HT_MSG_SRC` 指向厂家 ROS 2 消息包中包含 `package.xml` 的目录。预检成功时终端应显示 `communication_preflight_passed: true` 和 `CAN_TX: 0`。按下物理急停也可以做这项检查。

```bash
source /opt/ros/humble/setup.bash
export HT_MSG_SRC='/path/to/robot_ros2_msgs'
bash 启动底盘控制台.sh check
```

## 真机键盘控制

断开充电器、确认场地和急停可用后，由现场操作者启动 `drive`，在窗口内确认并使能。只想查看电量或轮角时，用 `monitor` 打开只读窗口。

```bash
bash 启动底盘控制台.sh drive --seconds 900
```

| 按键 | 动作 |
| --- | --- |
| `空格 + W / S` | 持续前进或后退。松开方向键或空格时，按当前减速时间停车。 |
| `空格 + A / D` | 左转或右转。原地转向先等待停稳，再以最高 `0.10 rad/s` 准备。四轮轮角稳定、车体反馈确认同向低速起转后，才提高角速度。 |
| `空格 + W/S + A/D` | 平移和转向组合成弧线行驶。 |
| `空格 + Q / E` | 左右横移，需在参数页单独开启，横移上限 `0.05 m/s`。 |
| `Esc` | 请求零速度并撤销使能。物理急停由现场操作者操作。 |

失焦或进入参数页会请求停车。回到键盘页后，松开空格并重新按下即可继续。运动过程中按下急停、出现电机故障或反馈速度超限，S600 会请求零速度并撤销使能。

## 运动参数

在“运动参数”页修改数值并点击“应用参数”，以 S600 回传的生效值为准。下表的时间描述速度**指令**的变化，实车停稳时间可以和速度反馈一同在日志中查看。

| 参数 | 默认 | 可调范围 |
| --- | ---: | ---: |
| 前后速度 `max_linear` | 0.05 m/s | 0.05–0.50 m/s |
| 转向角速度 `max_yaw` | 0.10 rad/s | 0.10–1.00 rad/s |
| 平移提速 / 减速 `ramp_up_time` / `ramp_down_time` | 0.8 / 0.4 s | 0.2–2.0 / 0.1–0.8 s |
| 转向提速 / 减速 `yaw_ramp_up_time` / `yaw_ramp_down_time` | 1.2 / 0.4 s | 0.4–3.0 / 0.1–0.8 s |

## 导航或自编 ROS 2 节点接入

在连接 USB2CAN 的 S600 上运行厂家 `ht_can_ros2` 驱动后，导航可以用 `geometry_msgs/msg/Twist` 直接控制底盘。仓库提供独立的 ROS 2 启动文件，默认把厂家的 `/ht/ftfd_ctrl` 订阅映射到 `/cmd_vel`。`linear.x`、`linear.y`、`angular.z` 分别对应前后、横移和转向。键盘控制台无需启动。

- [导航接入步骤](docs/navigation.md)涵盖厂家包构建、Wi-Fi 下的 ROS 2 发现、话题映射和只读核验。
- [厂家 42 个话题的完整参考](docs/vendor-topics.md)逐项列出 **17 个控制订阅**与 **25 个反馈发布**的消息类型及功能，包括 V1.0.7 已注册但没有动作的回调。

## ROS 2 话题与实验记录

本节对应 PC 键盘控制台的 ROS 桥。它发布下列 12 个反馈及诊断话题。厂家独立驱动提供的控制订阅见上面的完整参考。在控制台运行期间，从 PC 的第二个终端订阅电量。下面使用启动器自动构建的工作空间。使用已有工作空间时，将第二行换成对应的 `install/setup.bash` 路径。

```bash
source /opt/ros/humble/setup.bash
source "${HT_ROS_WS:-${XDG_CACHE_HOME:-$HOME/.cache}/sensia-car1/ros2_ws}/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
ros2 topic echo /ht/bms_info --once
```

| 控制台发布的话题 | 消息类型 | 功能 |
| --- | --- | --- |
| `/ht/state_info` | `robot_ros2_msgs/msg/ChassisState` | 急停、碰撞、电机在线和控制状态 |
| `/ht/motion_info` | `robot_ros2_msgs/msg/FourWheelSteerMotion` | 运动模式与车体速度反馈 |
| `/ht/speed_info` | `robot_ros2_msgs/msg/FourWheelSteerSpeed` | 四轮驱动速度 |
| `/ht/angle_info` | `robot_ros2_msgs/msg/FourWheelSteerAngle` | 四个车轮的转向角 |
| `/ht/encoder_count_info` | `robot_ros2_msgs/msg/FourWheelSteerEncoder` | 四轮编码器计数 |
| `/ht/current_info` | `robot_ros2_msgs/msg/FourWheelSteerCurrent` | 转向和驱动电机电流 |
| `/ht/battery_info` | `robot_ros2_msgs/msg/BatteryState` | 底盘摘要电量、电压 |
| `/ht/bms_info` | `robot_ros2_msgs/msg/Bms` | BMS 荷电量、充放电状态、电流、温度及告警 |
| `/ht/remote_control_info` | `robot_ros2_msgs/msg/RemoteControl` | 遥控器在线、摇杆与开关状态 |
| `/ht/auto_charge_info` | `robot_ros2_msgs/msg/AutoCharge` | 自动充电模块的在线、接触及相关反馈 |
| `/ht/experiment/status` | `std_msgs/msg/String`（JSON） | 目标与输出、转向阶段、保护原因、反馈时效和发送计数 |
| `/ht/experiment/motor_errors` | `std_msgs/msg/String`（JSON） | 各转向、驱动电机的原始错误字 |

关闭真机窗口后，在 `experiments/runs/<本次会话>/实验报告.txt` 查看结果。`转向协调记录.json` 给出从摆轮到起转确认的过程，`使能中断分析.json` 给出暂停和失能的原因。对照 `remote_gateway.jsonl` 中的 `velocity_target`、`tx` 与 `snapshot`，可以区分键盘目标已变、网关已发指令、底盘速度已变这三个时刻。[ROS 话题映射](ht_experiment/ros_support.py) · [控制逻辑](ht_experiment/control.py)

| 现象 | 检查位置 |
| --- | --- |
| 缺少 `robot_ros2_msgs` | 确认消息包适用于 ROS 2 Humble，`HT_MSG_SRC` 指向包根目录，或已加载正确的工作空间。 |
| 网关拒绝打开适配器 | 在 S600 上检查 `lsusb`、设备权限、占用进程和 `HT_CAN_SERIAL`。 |
| 转向等待后停车 | 查看四个轮角是否持续更新，以及 `/ht/motion_info` 是否出现同向低速起转反馈。 |
| 无法使能 | 查看界面中的具体阻止原因，以及 `/ht/state_info`、`/ht/bms_info`。充电、急停或硬件故障需要现场排查。 |

在仓库根目录运行软件回归测试。公开版自带样本可运行 76 项，另有 2 项历史对照需要原始实验日志和旧版基线。

```bash
python3 -m unittest discover -s tests -p 'test_*.py'
```
