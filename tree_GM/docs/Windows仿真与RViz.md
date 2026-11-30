# Windows 同时看树林仿真与 RViz

在 Windows 已有的 DroneSim WSL 内运行 ROS Noetic 版 RViz。WSLg 将 Gazebo 和 RViz 显示为 Windows 桌面上的两个窗口。

Gazebo 展示树林、虚拟无人机和相机。RViz 使用项目原来的 fusion.rviz，展示定位轨迹、前方障碍点云、当前有效的绿色虚线路线和相机画面。两者使用同一轮仿真、同一个 ROS master 和仿真时钟。

## 更新与环境

在 WSL 的仓库目录更新代码，进入 tree_GM 文件夹。

```bash
git pull --ff-only
cd tree_GM
```

本入口需要 Gazebo Classic 11、gazebo_ros、ROS Noetic RViz、项目已编译的工作空间，以及机型使用的 Classic 飞控插件。WSL 运行需要本机架构的插件库。

如果 WSL 还没有安装 RViz 或中文字体，在 WSL 终端安装。

```bash
sudo apt install ros-noetic-rviz fonts-noto-cjk
```

首次从源码下载后，在 WSL 中编译两个工作空间。其他 ROS 依赖按项目原有的构建要求准备。

```bash
bash scripts/build.sh
bash scripts/build_openvins.sh
```

## 同时打开两个窗口

编译完成后，在 tree_GM 文件夹内执行。

```bash
bash scripts/start_fusion_sim_rviz.sh
```

此入口启动 Gazebo、原 OpenVINS、原 EGO-Planner 和 RViz，使用本机 11321 端口。运行前先结束占用该端口的上一轮仿真。

起点沿用项目已选的树林位置。Gazebo 初始观察视角与这个起点对应。RViz 的 Fixed Frame 沿用 global。

## 飞行与验收

双窗口入口负责场景、算法和显示。虚拟飞控与飞行任务使用项目已有的 ArduCopter SITL 和 forest_mission.py，需要在这轮仿真的同一个 ROS master 中运行。虚拟飞控就绪后，通过现有飞行任务启动起飞。

RViz 要显示世界坐标中的障碍点云，需要定位完成初始化、有效里程计和深度数据。原地初始化尚未完成时，先看相机和深度话题是否持续更新，并核对 localization/status。绿色路线需要规划器发布当前有效路线。

可以先核对这些话题。命令在 WSL 的另一个终端中执行。

```bash
source openvins_ws/devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11321
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME
rostopic hz /oak/stereo/image_raw
```

其他验收话题包括 /oak/imu/data、/localization/validated_odom、/fusion/front_obstacles 和 /fusion/planned_path。按 Ctrl+C 结束当前话题检查，再检查下一路。

已在 Jetson 侧核对启动配置、消息话题和入口传参，Windows 两个窗口的实际渲染与飞行效果仍待现场验证。
