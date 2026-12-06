# Jetson 双杆台架程序

本目录保存 2026 年 12 月 6 日实测使用的 OpenVINS、OAK 深度点云、EGO-Planner 和 RViz 配置。原版 EGO 只接收一个杆后终点。网格为 0.05 米，障碍膨胀为 0.25 米。仓库原有的其他入口仍服务于旧工程。

## 获取源码

三个源码目录在本分支内完整展开，保留原项目许可证。OpenVINS 固定在 `93adc241390d13e99232652cf05cbe18a93c7bea`，EGO-Planner 固定在 `bfda51284c8c1b476043255a8145ef925a3778a5`。预留的 VINS-Fusion 模块固定在 `be55a937a57436548ddfb1bd324bc1e9a9e828e0`。这次穿杆使用 OpenVINS 和 EGO。

## Jetson 构建

板端环境为 ARM64 和 ROS Noetic。使用 ROS、OAK 驱动、PCL、depth_image_proc、RViz 及相容的 OpenCV/cv_bridge。原板的 42 个 OpenCV 4.2 软件包列在 `dependencies/opencv-4.2-packages.json` 中，本包已随附板上解包的 `dependencies/opencv-4.2/`，清单可用于复核原始 arm64 deb。工具链按此相对路径查找头文件和库。其他架构需使用其自身的匹配依赖。

在本目录的干净终端构建，示例沿用板端构建目录和目标。

```bash
source /opt/ros/noetic/setup.bash
tc="$PWD/config/opencv42-toolchain.cmake"
catkin_make -C openvins_ws --build "$PWD/openvins_ws/build_opencv42" run_subscribe_msckf -j2 -DCATKIN_DEVEL_PREFIX="$PWD/openvins_ws/devel_opencv42" -DCMAKE_TOOLCHAIN_FILE="$tc" '-DCATKIN_WHITELIST_PACKAGES=ov_core;ov_init;ov_msckf' -DCMAKE_BUILD_TYPE=Release '-DCMAKE_CXX_FLAGS_RELEASE=-O3 -DNDEBUG -g0' -DENABLE_ARUCO_TAGS=OFF -DDISABLE_MATPLOTLIB=ON -DCATKIN_ENABLE_TESTING=OFF
catkin_make -C ego_ws --build "$PWD/ego_ws/build_opencv42" ego_planner_node waypoint_generator -j2 -DCATKIN_DEVEL_PREFIX="$PWD/ego_ws/devel_opencv42" -DCMAKE_TOOLCHAIN_FILE="$tc" '-DCATKIN_WHITELIST_PACKAGES=quadrotor_msgs;plan_env;path_searching;bspline_opt;traj_utils;ego_planner;waypoint_generator' -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF
```

## 复现这次双杆测试

1. 在本目录的第一个终端加载 ROS 和候选 OpenVINS 环境，启动实测时的相机、定位与点云。为保留板端启动文件的相对引用，采集入口和 OAK 参数保存在原目录结构中。

   ```bash
   source /opt/ros/noetic/setup.bash
   source openvins_ws/devel_opencv42/setup.bash --extend
   export ROS_MASTER_URI=http://127.0.0.1:11368 ROS_IP=127.0.0.1
   roslaunch -p 11368 output/diagnosis/gate65-conf200/route_lrc5/capture.launch timing_file:="$(mktemp -d)/timing.txt"
   ```

2. 保持第一终端运行。确认 `/ov_msckf/odomimu` 和 `/candidate/cloud_global` 持续出数。在**本次定位的 global 坐标系**内测出杆后终点的 X、Y。如需等高，Z 取规划开始时当前里程计的高度。不要跨次照抄之前的 XYZ。
3. 在本目录第二个终端加载候选 EGO 后启动规划与 RViz。先把三个变量赋为本次实测的值。

   ```bash
   source /opt/ros/noetic/setup.bash
   source ego_ws/devel_opencv42/setup.bash --extend
   export ROS_MASTER_URI=http://127.0.0.1:11368 ROS_IP=127.0.0.1
   roslaunch --wait -p 11368 launch/gate_live_one_goal.launch goal_x:="${X:?请设置本次终点X}" goal_y:="${Y:?请设置本次终点Y}" goal_z:="${Z:?请设置本次起点高度Z}"
   ```

原版样条发布在 `/candidate/bspline`，并和里程计一起录制约 60 秒。单终点离线回放及实时台架都观察到路线从两杆之间穿过。实时测试的起点高度约 −0.232 米，给定终点约 +0.048 米，因此到终点约抬高 28 厘米。等高闭环飞行仍待验证。Gazebo/Windows 的旧入口属于另一个启动流程。

## 仿真资源和回放工具

场景 `../sim/two_poles_65cm.world` 和原入口 `../launch/gate65_sim.launch` 来自板端现有文件。它们复用旧融合流程；候选版的单终点板端入口见上文。GitHub 主仓库原有 Windows 修改和构建说明随包提供。ARM64 依赖用于 Jetson，WSL 请使用与自身 CPU 匹配的 ROS、OpenCV 和 Gazebo 环境。

附带的定位恢复和双杆回放程序可配合操作者已有的录包使用。现场相机数据和运行日志保留在 Jetson。
