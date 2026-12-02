# 用导航节点直接驱动 HT 底盘

导航或自编 ROS 2 节点发布 `geometry_msgs/msg/Twist`，厂家 `ht_can_ros2_node` 订阅速度并通过本机 USB2CAN 发送给底盘。此路径独立于 PC 键盘控制台。仓库提供[导航启动文件](../launch/ht_navigation.launch.xml)和[全部厂家话题参考](vendor-topics.md)。

## 在 USB2CAN 所在主机准备厂家驱动

本项目的接线是导航 PC 与 S600 在同一局域网，USB2CAN 插在 S600 上。因此以下构建与启动步骤在 **S600** 执行，并要求该机已安装兼容的 ROS 2 环境。示例采用 ROS 2 Humble。PC 上的键盘控制台经 SSH 连接的 Python 网关属于另一种部署方式。开始前结束占用该适配器的控制台、只读监视器或其他 CAN 进程。

从厂家取得 `ht_can_ros2 V1.0.7` ROS 2 压缩包。把其中的 `ht_can_ros2/` **和** `robot_ros2_msgs/` 解压到同一工作空间的 `src/` 下，保留驱动自带的 `lib/arm/64bit/libcontrolcan.so` 布局。CMake 会按构建主机架构选库。复制本仓库到 S600 后，记下其中 `launch/ht_navigation.launch.xml` 的绝对路径。

```bash
source /opt/ros/humble/setup.bash
cd ~/ht_vendor_ws
colcon build --packages-up-to ht_can_ros2 --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ros2 pkg executables ht_can_ros2
```

输出应包含 `ht_can_ros2 ht_can_ros2_node`。网关账户需要能读写对应的 CANalyst-II USB 设备。厂家驱动按索引选择适配器，使用设备类型 `4`、索引 `0`、第一个 CAN 通道和 `500 kbit/s`。

## 选择导航速度话题

在导航 PC 和 S600 的相关 ROS 2 进程启动前，设置相同的 `ROS_DOMAIN_ID`，让两机的 DDS 可以通过局域网发现彼此。例如在专用测试网络上，两端均执行下列命令。PC 需要加载 ROS 环境，若要解析厂家自定义反馈，还需加载对应消息工作空间。

```bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
```

| 启动方式 | 导航发布到 | 厂家订阅回调 |
| --- | --- | --- |
| 本仓库导航启动文件，默认参数 | `/cmd_vel` | `/ht/ftfd_ctrl` 重映射到 `/cmd_vel` |
| 本仓库导航启动文件，自定义 `cmd_vel_topic:=/nav/cmd_vel` | `/nav/cmd_vel` | 同一 FTFD 回调 |
| 厂家原始启动文件 `ros2 launch ht_can_ros2 ht_can_ros2.launch.py` | `/ht/ftfd_ctrl` | 原始话题名 |

在 S600 已加载厂家包的终端，从**本仓库根目录**运行。以下两条分别用于检查配置和启动网关。

```bash
ros2 launch ./launch/ht_navigation.launch.xml --show-args
ros2 launch ./launch/ht_navigation.launch.xml
```

导航启动文件只改一个订阅的名字，其余厂家话题继续使用原名。自定义导航输出时选一个独立话题名，避免与已有的 `/ht/*_ctrl` 回调重名。`linear.x` 和 `linear.y` 表示前后和横向速度，单位 m/s，`angular.z` 表示偏航角速度，单位 rad/s。发布器使用 `geometry_msgs/msg/Twist` 和兼容的可靠 QoS。如果导航栈发布 `TwistStamped`，需将它配置为输出 `Twist` 或在上游做类型转换。重映射只改变名字。

厂家 V1.0.7 的 `/ht/velocity_ctrl` 在纯旋转时会切换模式，横移时会把 `linear.y` 的高字节同时写入两个字节。因此这里选择 `/ht/ftfd_ctrl`，该回调固定使用四轮独立转向模式，按有符号数编码三项速度。导航发送停止请求时应显式发布全零 `Twist`。厂家节点的速度回调没有实现命令超时停车，发布器消失与收到零速度命令是两种不同情况。

## 在导航 PC 核对接入

```bash
ros2 node info /ht_can_ros2_node
ros2 topic info /cmd_vel --verbose
ros2 topic hz /ht/motion_info
ros2 topic echo /ht/state_info --once
```

`/cmd_vel` 应显示类型 `geometry_msgs/msg/Twist`、订阅节点 `ht_can_ros2_node` 和导航发布端。持续更新的 `/ht/motion_info` 说明收到了底盘的运动反馈。只有订阅端而无持续反馈时，在 S600 检查设备权限、适配器占用、CAN 接线及驱动日志。以上检查均无需发布速度。

如果导航需要里程计，厂家节点可发布 `/ht/odom_info`（`nav_msgs/msg/Odometry`），由 `ht_odom_enable` 控制。该版本只发布里程计消息，导航系统需另行提供所需的 `odom → base_link` TF。不同运动模式下的积分行为见[话题参考](vendor-topics.md)。
