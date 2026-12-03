# RPLIDAR C1 二维定位工程

第一阶段验收是 C1 连续发布 `/scan`，RViz 能显示周围物体的轮廓，关闭实时驱动后仍能回放录包。工程内的 `ros_ws/src/rplidar_ros` 来自商家随附的 ROS 2 驱动 2.1.4，含 SDK 和许可证。C1 启动文件使用 460800 波特率和 `laser` 坐标系。

## Ubuntu 桌面联调

### 只看实时扫描

在已能运行 Docker 的 Ubuntu 图形桌面终端执行。上次验收已构建驱动与 RViz 镜像。

```bash
cd ~/hfut/RPLIDAR/lidar_project
./docker.sh live-view /dev/ttyUSB0
```

这条命令在同一个容器内启动 C1 和 RViz，只实时显示 `/scan`。运行前先结束其他雷达驱动或录包回放。串口也可以用完整的 `/dev/serial/by-id/...` 路径。观察时保持雷达水平，看墙面是否呈连续线段、墙角是否清楚，以及缓慢移动时这些结构是否持续出现。查看结束后回到启动终端按 Ctrl+C，同时退出 RViz 和雷达驱动。

### 分开启动与录包

以下命令在能执行 `docker ps`、同时能看到 USB 串口的宿主机桌面终端执行。每个终端先进入工程目录。

```bash
cd ~/hfut/RPLIDAR/lidar_project
./docker.sh build
ls -l /dev/serial/by-id/
./docker.sh scan /dev/ttyUSB0
```

最后一条持续运行。当前截图中设备为 `/dev/ttyUSB0`，也可以把该参数换成上一步列出的完整 `/dev/serial/by-id/...` 路径。设备重插后需重启扫描容器，脚本会重新解析设备链接。默认用已有的 `alin-uav-follow-sim:jazzy` 镜像。用 `LIDAR_IMAGE` 可指定另一枚已安装 Jazzy 和相应工具的本地镜像。

另开终端运行 `./docker.sh check`，确认 `/scan` 持续有频率输出。首次使用 RViz 时先执行 `docker build -t rplidar-c1:jazzy - < Dockerfile`。该镜像在现有仿真镜像基础上添加 RViz。然后在图形桌面终端运行 `./docker.sh view`。桌面需要有 X11 或 XWayland 和可读的 Xauthority 文件。RViz 默认固定坐标系为 `laser`，用 LaserScan 显示将 `/scan` 的极坐标距离渲染成二维散点。走动或移动一个物体时，可以观察轮廓是否随之变化。

录制时启动 `./docker.sh record c1-test`，结束时按 Ctrl+C 以写完录包。先停止实时驱动，再运行 `./docker.sh play bags/c1-test`，让 RViz 显示同一份扫描。录包名称应唯一。

容器使用 `--rm`。退出后会删除临时容器，工作区和配置、`ros_ws/.docker/` 下的编译产物、`bags/` 下的录包依靠工作区挂载持久保存。在容器内部临时安装的软件会随容器退出而消失。长期新增依赖时把安装步骤写入 Dockerfile，构建项目自己的镜像。

首次实机验收录包为 `bags/c1-first-0954`。它包含 11.20 秒内的 113 帧 `/scan`，已验证关停雷达后仍可回放，并在 RViz 中显示散点。截图为 `bags/c1-first-0954-rviz.png`。此录包只包含 `/scan`，因此 RViz 全局状态仍会提示缺少 TF。定位阶段还需录制带明显平移和转向的扫描。

## 树莓派 5

板端使用 Ubuntu Server 24.04 ARM64，安装 ROS 2 Jazzy ROS Base、colcon 和工作区依赖后，复制工程源码与配置。编译产物按板端架构重建。可在工程目录使用以下命令。

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths ros_ws/src --ignore-src --rosdistro jazzy -r -y
./run.sh build
./run.sh scan /dev/ttyUSB0
```

串口参数也接受完整的 by-id 链接。原生运行账号应有目标串口节点的读写权限，Ubuntu 上可先用 `ls -lL` 检查节点属组，再用 `id` 检查账号所在组。另一个终端可用 `./run.sh check` 检查话题。

## 定位阶段

用同一段真实录包依次验证以下目标。

### 实时无图激光里程计

先在一个终端运行 `./docker.sh odom`，再开终端用
`./docker.sh play bags/classroom-baseline-02` 回放。也可以用
`./docker.sh scan /dev/ttyUSB0` 作为实时输入。要看轨迹，在图形桌面另开终端运行
`./docker.sh odom-view`，最好在开始回放前打开。RViz 用 `odom` 为固定坐标系，
显示扫描散点和历次位姿的朝向箭头。每次独立回放前重启里程计节点，使起点重新归零。

节点订阅 `/scan`，按扫描本身的时间戳发布 `/odom`（`nav_msgs/msg/Odometry`）
以及 `odom → laser` TF。当前跟踪雷达本体的二维位姿，位置单位为米，角度按 ROS
坐标约定用四元数表达。`/diagnostics` 报告匹配状态、匹配点数及残差。被拒绝或
时间戳倒序的扫描不发布新位姿。距离上次接受的扫描超过 0.75 秒会进入 `lost`，
须重启节点才能重新建立原点。协方差是表示高不确定性的占位值，尚未标定。

树莓派端可用 `./run.sh odom`，依赖 Jazzy 的 `rclpy`、`nav_msgs`、
`sensor_msgs`、`diagnostic_msgs`、`tf2_ros` 和系统 `python3-numpy`。
板上运行耗时尚未实测。机体安装后，若需要输出机体位姿，应实测雷达到机体的安装变换。

本机 Jazzy 容器中以原速回放，`classroom-baseline-01` 收到 503 组位姿与 TF，
平均 9.93 Hz，拒绝 3 帧。`classroom-baseline-02` 收到 558 组，平均 9.97 Hz，
拒绝 2 帧。每组位姿和 TF 的时间戳及平面坐标一致，位姿与使用同一雷达时间戳
离线计算的结果一致。轨迹截图为 `bags/classroom-baseline-01-odom-rviz.png`。

### 离线分析

首段运动录包为 `bags/classroom-baseline-01`。离线实验脚本 `tools/scan_odometry.py` 使用相邻帧的点到线匹配，输出相对首帧的二维轨迹和匹配诊断。它读取 MCAP 格式的 `/scan`，需要在已加载 Jazzy、且包含 NumPy 的环境运行。第二个参数是新 CSV 路径，脚本会拒绝覆盖已有结果。

```bash
docker run --rm --user "$(id -u):$(id -g)" -e OPENBLAS_NUM_THREADS=1 \
  -v "$PWD:/workspace" -w /workspace --entrypoint bash alin-uav-follow-sim:jazzy \
  -c 'source /opt/ros/jazzy/setup.bash && python3 tools/scan_odometry.py bags/classroom-baseline-01 bags/classroom-baseline-01-scan-time.csv'
```

该脚本与实时节点共用匹配算法。输出没有绝对真值校验。SLAM 和有图定位仍待实现和验收。

- 无先验地图的激光里程计，检验以启动位置为原点的连续二维位姿和漂移。
- 无先验地图的二维 SLAM，检验地图生成和地图坐标系下的位姿。需要配置雷达与机体之间的变换，并明确里程计输入。
- 有先验地图的定位，检验重启后能否在保存的地图中重定位。

飞控通信和高度估计由其他工程负责。
