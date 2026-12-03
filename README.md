# RPLIDAR C1 二维激光里程计

在 ROS 2 Jazzy 下采集 RPLIDAR C1 的二维扫描，录制和回放 `/scan`，并估计雷达相对启动点的平面位姿。Ubuntu 24.04 电脑上已验证实体雷达、录包回放和实时里程计。树莓派 4B、树莓派 5、二维 SLAM 和已有地图定位仍待验收。飞控通信与高度估计由其他工程负责。

## Ubuntu 桌面快速开始

在仓库根目录执行以下命令。默认开发镜像是本地的 `alin-uav-follow-sim:jazzy`，需要预先具备。也可以通过 `LIDAR_IMAGE` 指定已安装 Jazzy、colcon 和工程依赖的本地镜像。显示镜像默认是 `rplidar-c1:jazzy`，Dockerfile 可以通过 `BASE_IMAGE` 构建参数更换它的基础镜像。

```bash
./docker.sh build
docker build -t rplidar-c1:jazzy - < Dockerfile
./docker.sh live-view /dev/ttyUSB0
```

`live-view` 同时启动雷达和 RViz，只显示实时扫描。图形桌面需要 X11 或 XWayland 和可读的 Xauthority 文件。看完回到终端按 Ctrl+C。雷达驱动也接受 `ls -l /dev/serial/by-id/` 列出的完整设备路径。USB 重插后重启雷达容器，以重新映射设备。如果串口已被另一实例占用，先结束该实例。

### 分开启动、录包与回放

在仓库根目录的不同终端按需执行：

| 操作 | 命令 |
|---|---|
| 启动 C1 | `./docker.sh scan /dev/ttyUSB0` |
| 检查扫描频率 | `./docker.sh check` |
| 显示原始扫描 | `./docker.sh view` |
| 录制扫描 | `./docker.sh record classroom-test` |
| 回放扫描 | `./docker.sh play bags/classroom-test` |
| 启动实时里程计 | `./docker.sh odom` |
| 显示扫描和里程计轨迹 | `./docker.sh odom-view` |

正式采集前让 C1 在扫描模式下运转约 2 分钟，保持扫描平面水平。录制时看到已订阅 `/scan` 后再开始动作。结束时先在录包终端按 Ctrl+C 等待文件写完，再停止雷达。回放时先停掉实时扫描，避免两路数据同时发布。

验证里程计时先启动 `odom` 和 `odom-view`，再开始回放或启动实体雷达。每次独立测试前重启里程计，使起点重新归零。需要与其他 ROS 工程并行运行时，可在相关终端设置相同的 `ROS_DOMAIN_ID`。

容器用 `--rm` 清理临时实例。编译产物和录包保存在挂载的工作区，退出容器后可继续使用。

## 里程计输出

节点用相邻帧的点到线匹配估计平面运动，按扫描消息的原始时间戳发布：

- `/odom`（`nav_msgs/msg/Odometry`）给出平面位置和朝向。
- `odom → laser` TF 表示雷达本体相对于起点的位姿。
- `/diagnostics` 报告匹配状态、匹配点数和残差。

被拒绝或时间戳倒序的扫描不会产生新位姿。扫描中断时诊断会报告 `scan_timeout`。新帧到达后，如果距离上次接受的扫描已超过 0.75 秒，节点会报告 `lost`，需要重启节点重新建立原点。协方差使用高不确定性的占位值，尚未标定。

### 实测结果

| 数据 | 实测 |
|---|---|
| C1 静态实机扫描 | 11.20 秒内收到 113 帧，成功回放并在 RViz 显示 |
| 教室手持长路线，`classroom-baseline-01` | 506 帧输入，503 组位姿与 TF，9.93 Hz，拒绝 3 帧 |
| 教室桌面短路线，`classroom-baseline-02` | 560 帧输入，558 组位姿与 TF，9.97 Hz，拒绝 2 帧 |

两份运动数据均以原速回放，位姿和 TF 的坐标、时间戳一致。短路线能辨认两段约 60 cm 的移动和一次右转。这些结果验证了数据链路和运动趋势。现场起终点缺少精确真值，因此未测得绝对定位精度。

### 离线分析

`tools/scan_odometry.py` 和实时节点共用匹配算法与扫描时间戳。它读取含 `/scan` 的 MCAP 录包，输出轨迹和匹配状态 CSV。第二个参数须指向新文件。

```bash
docker run --rm --user "$(id -u):$(id -g)" -e OPENBLAS_NUM_THREADS=1 \
  -v "$PWD:/workspace" -w /workspace --entrypoint bash alin-uav-follow-sim:jazzy \
  -c 'source /opt/ros/jazzy/setup.bash && python3 tools/scan_odometry.py bags/classroom-baseline-01 bags/classroom-baseline-01-scan-time.csv'
```

`bags/`、ROS 日志和编译产物由 Git 忽略。克隆仓库后可自行录制，或另行复制实验录包到 `bags/`。

## 树莓派 4B / 5

两款板均按 Ubuntu Server 24.04 ARM64 和 ROS 2 Jazzy ROS Base 准备。板端安装 colcon、rosdep、NumPy 和所需的 ROS 包，在 ARM64 上重新构建驱动。里程计依赖 `rclpy`、`nav_msgs`、`sensor_msgs`、`diagnostic_msgs` 与 `tf2_ros`。需要板端离线读包时，还需要 `rosbag2_py` 和 MCAP 存储插件。

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths ros_ws/src --ignore-src --rosdistro jazzy -r -y
./run.sh build
./run.sh scan /dev/ttyUSB0
```

在另一终端运行 `./run.sh odom`。串口运行账号应具备设备节点的读写权限。板端验收需要测量 C1 冷启动时的供电稳定性、连续扫描与定位的延迟、CPU 占用和温度。RViz 可放在电脑端。安装到机体后，若要输出机体坐标系下的位姿，需要实测并配置雷达安装变换。

## 驱动来源

`ros_ws/src/rplidar_ros` 来自商家随附的 ROS 2 驱动 2.1.4，内含 SDK，保留其 [许可证](ros_ws/src/rplidar_ros/LICENSE)。C1 启动配置默认使用 460800 波特率和 `laser` 坐标系。
