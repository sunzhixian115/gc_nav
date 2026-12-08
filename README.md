# 智能搬运机器人导航工作空间（nav_ws）

本工作区用于 2027 工程实践与创新能力大赛智能搬运机器人。

主要软件链路如下：

```text
Livox Mid360 / Mid360S
    ↓
livox_ros_driver2
    ↓ /livox/lidar + /livox/imu
FAST-LIO2
    ↓ /Odometry + /cloud_registered
lio_odom_bridge
    ↓ /odom + map→odom→base_link
loam_interface
    ↓ /registered_scan + /lidar_odometry
terrain_analysis / terrain_analysis_ext
    ↓ /terrain_map + /terrain_map_ext
persistent_terrain_memory
    ↓ /persistent_terrain_map
Nav2 costmap
    ↓
SmacPlanner2D + MPPI + bt_navigator
    ↓ /cmd_vel
carry_serial
    ↓
STM32 麦轮底盘
```

导航栈和串口通信是两个独立进程。导航栈不自动打开 STM32 串口，串口由 `carry_serial` 单独启动。

## 1. 编译工作区

```bash
cd /home/szx/nav_ws

source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble

source install/setup.bash
```

如果使用了 conda，先执行：

```bash
conda deactivate
```

否则可能出现 `No module named rclpy` 或 `No module named nav2_msgs`。

串口权限只需配置一次：

```bash
sudo usermod -aG dialout $USER
```

执行后重新登录系统。

## 2. 启动方式总表

| 场景 | 启动命令 |
|---|---|
| Mid360S 一键启动实车导航 | `ros2 launch carry_nav bringup_mid360s.launch.py` |
| 普通 Mid360 一键启动实车导航 | `ros2 launch carry_nav bringup.launch.py` |
| 已经单独启动雷达和 FAST-LIO2 | 对应导航 launch 加 `sensors:=false` |
| 不运行比赛点位流程 | 对应导航 launch 加 `runner:=false` |
| 不启动导航 RViz | 对应导航 launch 加 `rviz:=false` |
| 单独启动 STM32 串口 | `ros2 launch carry_serial serial.launch.py` |
| 只看 FAST-LIO2 点云 | 单独启动 FAST-LIO2 时加 `rviz:=true` |
| 无硬件测试 FAST-LIO2 输入链路 | `ros2 launch carry_nav sensor_sim.launch.py rviz:=false` |
| 无硬件测试 Livox 输入和 FAST-LIO2 | `ros2 launch carry_nav radar_sim.launch.py` |

`bringup_mid360s.launch.py` 和 `bringup.launch.py` 都是实车导航入口，不启动 `fake_lio`、`fake_livox` 或 `fake_mcu`。

## 3. Mid360S 实车导航

Mid360S 配置来自 `/home/szx/works/xmcc/`：

```text
主机有线网卡：192.168.1.50
Mid360S：192.168.1.107
```

配置文件：

```text
src/livox_ros_driver2/config/MID360s_nav_config.json
```

专用 Livox 启动文件：

```text
src/livox_ros_driver2/launch_ROS2/msg_MID360s_nav_launch.py
```

### 3.1 一键启动 Mid360S 导航

```bash
cd /home/szx/nav_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch carry_nav bringup_mid360s.launch.py
```

默认启动：

```text
Mid360S 驱动
FAST-LIO2
lio_odom_bridge
loam_interface
terrain_analysis
terrain_analysis_ext
persistent_terrain_memory
map_server
planner_server
controller_server
bt_navigator
导航 RViz
```

### 3.2 Mid360S 只启动导航，不执行比赛流程

```bash
ros2 launch carry_nav bringup_mid360s.launch.py \
  runner:=false
```

### 3.3 Mid360S 不启动导航 RViz

```bash
ros2 launch carry_nav bringup_mid360s.launch.py \
  rviz:=false \
  runner:=false
```

### 3.4 分开启动 Mid360S 驱动、FAST-LIO2 和导航

先启动驱动：

```bash
ros2 launch livox_ros_driver2 msg_MID360s_nav_launch.py
```

再启动 FAST-LIO2：

```bash
ros2 launch fast_lio mapping.launch.py \
  config_file:=mid360.yaml \
  rviz:=false
```

最后启动导航下游：

```bash
ros2 launch carry_nav bringup_mid360s.launch.py \
  sensors:=false \
  rviz:=true \
  runner:=false
```

`sensors:=false` 的含义是导航 launch 不再重复启动 Livox 和 FAST-LIO2。

## 4. 普通 Mid360 实车导航

普通 Mid360 使用：

```text
src/livox_ros_driver2/config/MID360_config.json
src/livox_ros_driver2/launch_ROS2/msg_MID360_launch.py
```

一键启动：

```bash
ros2 launch carry_nav bringup.launch.py
```

只启动导航，不跑比赛流程：

```bash
ros2 launch carry_nav bringup.launch.py \
  runner:=false
```

已经单独启动传感器时：

```bash
ros2 launch carry_nav bringup.launch.py \
  sensors:=false \
  runner:=false
```

## 5. RViz 怎么开

### 5.1 导航 RViz

导航 RViz 显示：

```text
field.pgm
全局代价地图
局部代价地图
TF
机器人位姿
规划路径
```

启动：

```bash
ros2 launch carry_nav bringup_mid360s.launch.py \
  rviz:=true \
  runner:=false
```

配置文件：

```text
src/carry_nav/rviz/nav.rviz
```

### 5.2 FAST-LIO2 点云 RViz

FAST-LIO2 RViz 显示：

```text
/Odometry
/cloud_registered
/cloud_effected
/Laser_map
```

如果驱动和 FAST-LIO2 已经启动，只需要单独启动 RViz 配置：

```bash
rviz2 -d /home/szx/nav_ws/src/fast_lio_ros2/rviz/fastlio.rviz
```

如果还没有启动 FAST-LIO2，可以分开运行：

```bash
ros2 launch livox_ros_driver2 msg_MID360s_nav_launch.py
ros2 launch fast_lio mapping.launch.py \
  config_file:=mid360.yaml \
  rviz:=true
```

FAST-LIO2 RViz 的 Fixed Frame 默认是：

```text
camera_init
```

导航 RViz 的 Fixed Frame 默认是：

```text
map
```

## 6. 串口通信单独启动

串口包：

```text
src/carry_serial/
```

启动命令没有参数：

```bash
ros2 launch carry_serial serial.launch.py
```

串口路径固定在：

```text
src/carry_serial/src/chassis_serial.cpp
```

当前源码常量：

```cpp
static constexpr const char * kSerialPort = "/dev/ttyUSB0";
```

串口 launch 不支持：

```bash
ros2 launch carry_serial serial.launch.py
```

如果换串口设备，需要修改源码中的 `kSerialPort`，然后重新编译。

串口节点：

```text
订阅 /cmd_vel
订阅 /nav_cmd
发布 /mcu_status
```

协议：

```text
115200 8N1
50 Hz
NavToMcu：17字节
McuToNav：5字节
DJI CRC16
速度指令 200 ms 超时自动发零速
```

联调启动顺序：

```bash
# 终端1
ros2 launch carry_nav bringup_mid360s.launch.py runner:=false

# 终端2
ros2 launch carry_serial serial.launch.py
```

查看通信：

```bash
ros2 topic echo /cmd_vel
ros2 topic echo /nav_cmd
ros2 topic echo /mcu_status
```

## 7. 地形分析和持久障碍物

导航栈会自动启动：

```text
loam_interface
terrain_analysis
terrain_analysis_ext
persistent_terrain_memory
```

地形分析参数已经设置为：

```text
decayTime：600 s
clearDyObs：false
```

持久障碍物节点将当前地形分析结果和历史确认障碍物合并后发布：

```text
/persistent_terrain_map
```

即使 Mid360 转弯后暂时看不到原来的障碍物，历史障碍物仍然会继续发布给 Nav2。

查看相关话题：

```bash
ros2 topic hz /terrain_map
ros2 topic hz /terrain_map_ext
ros2 topic hz /persistent_terrain_map
ros2 topic echo /persistent_terrain_map
```

当前固定场地地图仍然使用：

```text
src/carry_nav/maps/field.pgm
```

随机障碍物通过持久点云进入 costmap，不需要重新加载 PGM。

## 8. 传感器和定位检查

### 8.1 网络检查

Mid360S：

```bash
ip -br addr
ip route get 192.168.1.107
ping -c 3 192.168.1.107
```

如果主机有线网卡是 `192.168.1.50`，应该能收到雷达回应。

### 8.2 Livox 话题

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
```

预期：

```text
/livox/lidar 约 10 Hz
/livox/imu   约 200 Hz
```

### 8.3 FAST-LIO2 话题

```bash
ros2 topic hz /Odometry
ros2 topic hz /cloud_registered
ros2 topic echo /Odometry --once
```

应看到：

```text
frame_id: camera_init
child_frame_id: body
```

### 8.4 TF

```bash
ros2 run tf2_ros tf2_echo map base_link
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_tools view_frames
```

目标 TF 链：

```text
map → odom → base_link
```

FAST-LIO2 分支：

```text
odom → camera_init → body
```

## 9. 仅测试规划器和地图

这个测试不启动真实雷达，使用已有测试节点：

```bash
ros2 launch carry_nav planner_test.launch.py
```

RViz 中使用 `2D Goal Pose` 发布目标，查看：

```text
/plan
```

注意：`planner_test.launch.py` 是开发测试入口，不是实车启动入口。

## 10. 没有雷达时测试 FAST-LIO2 输入

### 10.1 fake_livox → FAST-LIO2 → lio_odom_bridge

```bash
ros2 launch carry_nav sensor_sim.launch.py rviz:=false
```

检查：

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic hz /Odometry
ros2 run tf2_ros tf2_echo odom base_link
```

### 10.2 只启动模拟雷达和 FAST-LIO2

```bash
ros2 launch carry_nav radar_sim.launch.py
```

这两个模拟入口不用于真实机器人，也不会启动完整 Nav2。

## 11. 常见问题

| 现象 | 原因和处理 |
|---|---|
| 没有 RViz 窗口 | 启动时用了 `rviz:=false`，改成 `rviz:=true` |
| 想看 FAST-LIO2 点云但只看到导航地图 | 单独启动 `rviz2 -d /home/szx/nav_ws/src/fast_lio_ros2/rviz/fastlio.rviz` |
| `/livox/lidar` 没数据 | 检查有线网卡、雷达 IP、Mid360 配置和网线 |
| `/Odometry` 没数据 | 检查 FAST-LIO2 是否启动，确认 `/livox/lidar` 和 `/livox/imu` 都有数据 |
| `Starting point in lethal space` | 检查起点、地图原点、footprint 和 `base_link` TF |
| `Optimizer fail to compute path` | 检查局部代价地图、TF、起点是否落在障碍区，以及 MPPI CPU 负载 |
| `/persistent_terrain_map` 没数据 | 检查 `/terrain_map`、`/terrain_map_ext` 是否有数据 |
| `/mcu_status` 没数据 | 单独启动 `ros2 launch carry_serial serial.launch.py`，检查 `/dev/ttyUSB0` |
| 串口打开失败 | 检查设备路径、dialout 权限和源码中的 `kSerialPort` |
| 车不动 | 检查 `/cmd_vel`、`/mcu_status`、电控 state 和串口连接 |
| 点云和地图位置不一致 | 检查 `map→odom` 初始位姿和 FAST-LIO2 外参 |

## 12. 关闭程序

如果是不同终端分别启动的，按启动反向关闭：

```text
1. 关闭 carry_serial
2. 关闭 carry_nav bringup
3. 关闭 FAST-LIO2
4. 关闭 Livox 驱动
```

检查残留进程：

```bash
ps -eo pid,args | rg 'livox_ros_driver2|fastlio_mapping|nav2|terrainAnalysis|carry_serial' | rg -v rg
```

## 13. 重要文件

```text
/home/szx/nav_ws/src/carry_nav/launch/bringup.launch.py
/home/szx/nav_ws/src/carry_nav/launch/bringup_mid360s.launch.py
/home/szx/nav_ws/src/carry_nav/config/nav2_params.yaml
/home/szx/nav_ws/src/carry_nav/config/carry_nav.yaml
/home/szx/nav_ws/src/carry_nav/maps/field.pgm
/home/szx/nav_ws/src/carry_serial/src/chassis_serial.cpp
/home/szx/nav_ws/src/carry_serial/launch/serial.launch.py
/home/szx/nav_ws/src/livox_ros_driver2/config/MID360s_nav_config.json
/home/szx/nav_ws/src/livox_ros_driver2/launch_ROS2/msg_MID360s_nav_launch.py
/home/szx/nav_ws/src/fast_lio_ros2/config/mid360.yaml
```

## 14. 场地导航仿真（Humble / Gazebo Fortress）

仿真包 `carry_gazebo` 在 Ubuntu 22.04 上直接运行。参考工程的场地和圆柱模型已移植，R1～R13 坐标沿用其示意图估算值。仿真每次根据场地几何生成一张 **只包含固定禁行区域** 的 1 cm 栅格地图。随机圆柱只放在 Gazebo 世界里，导航靠仿真雷达、`terrain_analysis` 和 `persistent_terrain_memory` 发现并记住它们。这张仿真地图不会修改实车的 `field.pgm`。

```bash
cd /home/szx/nav_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select carry_gazebo
source install/setup.bash

# 将仿真与实车的 ROS 话题隔开，查看话题和发布目标的终端也要设置同一个 ID。
export ROS_DOMAIN_ID=84
ros2 launch carry_gazebo sim.launch.py
```

需要 Gazebo Fortress（`ign gazebo --versions` 应有 6.x）和 Humble 的 `ros_gz_bridge`。默认同时打开 Gazebo、RViz，右下方外圈为仿真起点，车头朝 +y，R8 放一根圆柱。上方起点使用 `start:=1`。仿真不启动实车雷达、FAST-LIO2、串口或比赛点位流程。

| 场景 | 命令 |
|---|---|
| 空场，先调 A* 和 MPPI | `ros2 launch carry_gazebo sim.launch.py scenario:=empty` |
| 固定挡路，复现绕行 | `ros2 launch carry_gazebo sim.launch.py scenario:=detour` |
| 可复现的障碍抽签 | `ros2 launch carry_gazebo sim.launch.py scenario:=random seed:=42 obstacle_count:=2` |
| 手选障碍位 | `ros2 launch carry_gazebo sim.launch.py scenario:=manual slots:=R2,R7,R10` |
| 无窗口运行 | `ros2 launch carry_gazebo sim.launch.py gui:=false rviz:=false` |

空场可在 RViz 用 **2D Goal Pose** 指向地图 `(2.125, 1.20)`，车头朝上。也可另开终端，载入工作区并设置相同的 `ROS_DOMAIN_ID` 后执行：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 2.125, y: 1.20}, orientation: {z: 0.70710678, w: 0.70710678}}}}'
```

用 `ros2 topic echo /plan --once` 查看 A* 路径，用 `ros2 topic echo /sim/nav_cmd_vel` 查看 MPPI 的前向、侧向和转动速度。RViz 的“历史障碍物”显示 `/persistent_terrain_map`；需要比较视野时再勾选“当前雷达扫描”（`/registered_scan`）。`detour` 场景对同一个目标规划时，可对比路径是否避开 R8。重启仿真会清空障碍记忆。

当前是导航仿真：约 28 cm 麦轮模型，180° 前向模拟雷达，定位使用 Gazebo 真值。雷达视野是为了复现转弯后看不到障碍的情形，不是 Mid360S 的光学模型；也未包含转盘、机械臂、视觉抓放和竞赛全流程。仿真结果不用于估计实车定位精度。

---

## 15. 环境配置教程（新机 / Jetson 部署）

### 15.1 系统与 ROS 2 依赖

要求 **Ubuntu 22.04 + ROS 2 Humble**。安装导航、点云与仿真所需系统包：

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake git pkg-config \
  python3-colcon-common-extensions python3-rosdep \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-nav2-mppi-controller \
  ros-humble-pcl-ros ros-humble-pcl-conversions \
  ros-humble-tf2-tools ros-humble-tf2-geometry-msgs \
  ros-humble-rviz2 \
  libpcl-dev libeigen3-dev
```

如果需要使用第 14 节的 Gazebo Fortress 仿真，额外安装：

```bash
sudo apt install -y ros-humble-ros-gz-bridge ros-humble-ros-gz-sim
```

### 15.2 安装 Livox-SDK2（编译 `livox_ros_driver2` 必需）

`src/livox_ros_driver2/CMakeLists.txt` 强制依赖 `/usr/local/lib/liblivox_lidar_sdk_shared.so`。新机编译前需先安装支持 Mid360S 的 **Livox-SDK2**：

```bash
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd Livox-SDK2 && mkdir build && cd build
cmake .. && make -j$(nproc)
sudo make install
sudo ldconfig
```

安装完成后确认动态库存在：

```bash
ls -l /usr/local/lib/liblivox_lidar_sdk_shared.so
```

### 15.3 串口权限与 Python 环境

1. 将当前用户加入 `dialout` 组（只需配置一次，完成后**重新登录**生效）：
   ```bash
   sudo usermod -aG dialout $USER
   ```
2. 编译和运行前务必退出 conda，避免 Python 解释器冲突导致找不到 `rclpy` / `nav2_msgs`：
   ```bash
   conda deactivate
   ```

### 15.4 有线网卡静态 IP 配置（连接 Mid360S）

Mid360S 默认网段为 `192.168.1.x`，本工作区默认配置为：

```text
主机有线网卡：192.168.1.50 / 24
Mid360S 雷达：192.168.1.107
```

可在系统“设置 -> 网络 -> 有线 -> IPv4 -> 手动”填写地址 `192.168.1.50`、子网掩码 `255.255.255.0`（网关留空），或用 `nmcli` 配置：

```bash
# 先查看有线连接名（如 "Wired connection 1"）
nmcli con show

# 设置静态 IP（把连接名换成你本机的名称）
sudo nmcli con mod "Wired connection 1" ipv4.method manual ipv4.addresses 192.168.1.50/24
sudo nmcli con up "Wired connection 1"

# 验证与雷达连通
ping -c 3 192.168.1.107
```

### 15.5 编译与验证

```bash
cd /home/szx/nav_ws
conda deactivate
source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble
source install/setup.bash
```

> 仅修改了单个包（如 `carry_nav` 或 `carry_serial`）时，可加 `--packages-select <包名>` 加速重编；若只改了 `--symlink-install` 下的 `.yaml` / `.py` / `.launch.py` 文件，通常无需重新编译。

---

## 16. 更换硬件后的修改指南

### 16.1 更换雷达（换另一台 Mid360S 或换普通 Mid360）

1. **换了另一台 Mid360S（IP 变了）**
   - Mid360S 静态 IP 一般为 `192.168.1.1xx`（`xx` 为机身 SN 码后两位）。
   - 修改 `src/livox_ros_driver2/config/MID360s_nav_config.json`：
     - `lidar_configs[0].ip` 改为新雷达 IP
     - `Mid360s.host_net_info[0].host_ip` 保持与本机有线网卡 IP 一致
   - 用 `ping <新雷达IP>` 验证连通后启动 `bringup_mid360s.launch.py`。
2. **从 Mid360S 换成普通 Mid360**
   - 检查 `src/livox_ros_driver2/config/MID360_config.json` 中的 `host_ip` 和 `lidar_configs[0].ip`。
   - 改用 `ros2 launch carry_nav bringup.launch.py` 启动。
3. **更换其他品牌/型号激光雷达**
   - 替换驱动节点，确保发布点云与 IMU 话题。
   - 修改 `src/fast_lio_ros2/config/mid360.yaml` 中的 `common.lid_topic`、`common.imu_topic`、`preprocess.lidar_type`（`1` Livox / `2` Velodyne / `3` Ouster / `4` 通用 PointCloud2）、`scan_line` 以及 `mapping.extrinsic_T` / `extrinsic_R`。

### 16.2 更换工控机 / Jetson 计算平台

1. 按第 15 节安装依赖、Livox-SDK2 并编译工作区。
2. 将新主机的有线网卡 IP 设为 `192.168.1.50/24`（或同步改 `MID360s_nav_config.json` 里的 `host_ip`）。
3. 如果新主板 CPU 算力较弱，运行中出现 `Optimizer fail to compute path` 或控制器超时，在 `src/carry_nav/config/nav2_params.yaml` 的 `controller_server -> FollowPath` 中适当调低：
   - `batch_size`（默认 `2000`，可降至 `1000`～`1200`）
   - `time_steps`（默认 `56`，可降至 `40`）
   - `controller_frequency`（默认 `20.0`，可降至 `15.0`）

### 16.3 更换 USB 转串口模块或电控串口变化

1. **串口设备名变化（如变成 `/dev/ttyUSB1` 或 `/dev/ttyACM0`）**
   - **注意**：`src/carry_serial/src/chassis_serial.cpp` 中串口路径是源码常量写死的，**不读取 yaml 里的 `port`**：
     ```cpp
     static constexpr const char * kSerialPort = "/dev/ttyUSB0";
     ```
   - 更换后有两种处理方式：
     - **方式 A**：修改 `chassis_serial.cpp` 中的 `kSerialPort`，然后执行 `colcon build --symlink-install --packages-select carry_serial`。
     - **方式 B（推荐）**：通过 udev 规则将该 USB 串口芯片固定映射为 `/dev/ttyUSB0`（避免插拔顺序变动）。
2. **波特率、限幅或超时调整**
   - 修改 `src/carry_serial/config/serial.yaml`（`baud`、`send_rate`、`cmd_timeout`、`mcu_timeout`、`max_linear`、`max_angular`）。
3. **STM32 通信协议变更**
   - 同步修改 `src/carry_serial/include/carry_serial/protocol.hpp`（`NavToMcu` 17 字节 / `McuToNav` 5 字节）和 STM32 端结构体，重新编译 `carry_serial`。

### 16.4 更换底盘尺寸、构型或速度上限

1. **车身长宽尺寸变化**
   - 同时修改 `src/carry_nav/config/nav2_params.yaml` 中 **`global_costmap`** 和 **`local_costmap`** 两处的 `footprint`（当前为 0.28 m × 0.28 m，即半宽 `0.14`）：
     ```yaml
     footprint: "[[0.14, 0.14], [0.14, -0.14], [-0.14, -0.14], [-0.14, 0.14]]"
     ```
   - 根据新车身半宽同步检查 `inflation_radius`（当前 `0.25`，需大于内切圆半径）。
2. **调整行车速度上限**
   - 需同时核对两处限幅：
     - 规划控制层：`src/carry_nav/config/nav2_params.yaml` 的 `vx_max`、`vx_min`、`vy_max`、`wz_max`（当前保守值 `0.6 m/s`、`1.5 rad/s`）。
     - 串口安全层：`src/carry_serial/config/serial.yaml` 的 `max_linear`（`1.0`）、`max_angular`（`3.0`）。
3. **麦轮改为差速底盘**
   - 在 `src/carry_nav/config/nav2_params.yaml` 中把 `motion_model: "Omni"` 改为 `"DiffDrive"`，并将 `vy_max` 置 `0.0`。

---

## 17. 代码与参数修改手册（外参、初始坐标、点位与地图）

### 17.1 修改雷达相对车体的安装位置（外参）

**修改文件**：`src/carry_nav/config/carry_nav.yaml` 中的 `lio_odom_bridge` 段落：

```yaml
lio_odom_bridge:
  ros__parameters:
    # 车体中心(地面投影点 base_link) -> Mid360S 内部 IMU 原点
    # 平移单位：m（前 +x，左 +y，上 +z）
    # 旋转单位：rad（roll, pitch, yaw；右手定则，pitch > 0 表示雷达前倾向下俯）
    base_to_imu_xyz: [0.08, 0.0, 0.30]
    base_to_imu_rpy: [0.0, 0.35, 0.0]
```

**测量与填写方法**：
- **坐标系约定**：`base_link` 原点在**车体几何中心在地面的投影点**，车头朝向为 `+x`，左侧为 `+y`，竖直向上为 `+z`。
- `base_to_imu_xyz: [x, y, z]`：用尺子量出雷达中心相对车体中心的偏移：
  - 雷达装在车体中心前方 8 cm、居中、离地 30 cm → `[0.08, 0.0, 0.30]`。
  - 若装在车体中心后方 5 cm → `x` 填 `-0.05`；偏右 3 cm → `y` 填 `-0.03`。
- `base_to_imu_rpy: [roll, pitch, yaw]`：将安装倾角由角度转为弧度（`弧度 = 角度 × π / 180`）：
  - 雷达向前低头 20° → `pitch = +0.349`（约 `0.35`）。
  - 雷达水平倒装（出线口朝前而非朝后）→ `yaw = 3.14159`。
- **同步项**：若使用 `fake_lio` 测试，请把 `carry_nav.yaml` 下方 `fake_lio` 里的 `base_to_imu_xyz/rpy` 改成相同值。
- **不要改错地方**：`src/fast_lio_ros2/config/mid360.yaml` 中的 `extrinsic_T: [-0.011, -0.02329, 0.04412]` 是 **Mid360 出厂自带的激光头到内部 IMU 外参**，更改雷达在车上的安装位置时**不需要改这里**。

**外参验证方法**（启动 `bringup_mid360s.launch.py runner:=false` 后在 RViz 中观察）：
1. **查 `roll` / `pitch`**：车辆静止，在 RViz（Fixed Frame 设 `map`）侧视点云，地面点云应与网格平面（`z = 0`）平行；若地面倾斜，微调 `roll`/`pitch` 符号与大小。
2. **查 `x` / `y` / `yaw`**：原地旋转车体 360°，观察 `base_link` 坐标轴应基本原地自转不画大圆，且旋转前后墙面点云不重影。

### 17.2 修改初始坐标（开机位姿）

**修改文件**：`src/carry_nav/config/carry_nav.yaml` 中的 `lio_odom_bridge`：

```yaml
lio_odom_bridge:
  ros__parameters:
    # 开机位姿（map 系：场地左下角为原点，向右 +x，向上 +y）
    start_x: 2.25        # 单位 m
    start_y: 0.15        # 单位 m
    start_yaw: 1.5707963 # 单位 rad（朝上 +y = 1.5708，朝右 +x = 0.0，朝左 -x = 3.1416，朝下 -y = -1.5708）
```

**原理与注意事项**：
- `lio_odom_bridge` 在开机时发布静态 TF `map → odom = (start_x, start_y, start_yaw)`，FAST-LIO2 从开机瞬间的位置开始累计 `odom → base_link`。
- **每次实车启动前，必须将车精确摆放在 `(start_x, start_y, start_yaw)` 对应的位置与朝向**，再启动导航栈。
- 如果改了启停区位置，需同步更新 `src/carry_nav/config/points.yaml` 中的 `start_zones_x`、`start_zones_y`（两个启停区中心坐标），以便 `point_runner` 自动识别出发区域并在最后回到该启停区。

### 17.3 修改比赛 1~8 号点位与流程参数

**修改文件**：`src/carry_nav/config/points.yaml`：

```yaml
point_runner:
  ros__parameters:
    names:  ["二维码", "原料区", "粗加工区", "暂存区", "原料区", "粗加工区", "暂存区", "启停区"]
    xs:     [2.10,     1.20,     1.20,      0.25,     1.20,     1.20,      0.25,     2.24]
    ys:     [1.20,     2.20,     0.25,      1.20,     2.20,     0.25,      1.20,     0.18]
    yaws:   [0.0,      90.0,     -90.0,     180.0,    90.0,     -90.0,     180.0,    90.0]
```

**修改要点**：
- **单位区分**：`points.yaml` 中的 `yaws` 单位是**度（°）**，而 `carry_nav.yaml` 中的 `start_yaw` 单位是**弧度（rad）**，修改时注意不要混淆。
- **贴边安全距离**：车宽 `0.28 m`（半宽 `0.14 m`），目标点中心离墙边或固定障碍至少留 `0.15 m`（建议 `≥ 0.18 m`），否则会触发致命区碰撞拒绝规划；`end_zone_inset: 0.05` 用于把终点启停区自动往场内缩 5 cm。
- **联调开关**：
  - `wait_start: true`：正式比赛模式，等待电控发 `state != 0` 后开始跑第 1 点。
  - 单独测导航流程不接电控启动信号时，可临时改为 `wait_start: false`。
  - 单段超时 `nav_timeout`（默认 30 s）、电控作业超时 `mcu_done_timeout`（默认 60 s）、失败重试次数 `nav_retry`（默认 1）均可直接在此调整。

### 17.4 修改场地地图、障碍物高度与雷达盲区

1. **更换/重制场地静态地图**
   - 地图文件位于 `src/carry_nav/maps/field.pgm` 与 `field.yaml`（分辨率 `0.01 m`，原点 `[-0.05, -0.05, 0.0]`）。
   - 若有新的原始场地图，用脚本把边框外移，避免启停区贴边触发致命区：
     ```bash
     python3 src/carry_nav/scripts/make_field_map.py <原始.yaml> src/carry_nav/maps --border-px 2 --pad 0.05 --name field
     ```
2. **修改障碍物过滤高度**
   - 需同时修改两处保持一致（当前 `0.03 m ~ 0.50 m`）：
     - `src/carry_nav/launch/bringup_mid360s.launch.py`（及 `bringup.launch.py`）中 `persistent_terrain_memory` 的 `min_z`、`max_z`。
     - `src/carry_nav/config/nav2_params.yaml` 中 `global_costmap` 和 `local_costmap` 下 `persistent_obstacle_layer` 的 `min_obstacle_height`、`max_obstacle_height`。
3. **修改 FAST-LIO2 近距盲区**
   - 在 `src/fast_lio_ros2/config/mid360.yaml` 中修改 `preprocess.blind`（当前 `0.5` m）：
     - 雷达扫到车身立柱/机械臂导致建图飘移时，可适当调大。
     - 若需在更近距离发现随机圆柱且不扫到自身，可适当调小（如 `0.3`）。

