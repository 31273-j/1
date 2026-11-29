# 室内无人机定位与避障

平台：Orin NX / Ubuntu 20.04，传感器：OAK-D Pro。

- `catkin_ws/src/VINS-Fusion`：双目惯性定位源码。
- `catkin_ws/src/ego-planner`：局部避障规划源码。
- `scripts/install_dependencies.sh`：安装 ROS Noetic、DepthAI ROS 驱动及依赖。
- `scripts/build.sh`：编译工作空间。
- `install.log`：当前依赖安装日志。
- `build.log`：依赖安装后自动编译的日志。

安装与编译完成后，在终端执行：

```bash
source /home/nvidia/tree_GM/catkin_ws/devel/setup.bash
```

手持测试已配置出厂双目标定和图像话题；IMU 外参和融合尚未完成，也未连接飞控。编译成功不代表定位准确。

## 手持双目定位测试

启动：`bash scripts/start_positioning.sh`。

此测试使用出厂标定与双目视觉定位（不融合 IMU），不连接飞控。
相机输出 640×400 双目矫正图像，标定备份见 `config/oak_calibration.json`。
启动后缓慢平移相机，观察 RViz 中 `/vins_estimator/path`。
`positioning-live.log` 记录运行错误；未出现位姿输出时不代表定位成功。
OpenCV：定位使用工作空间编译的 cv_bridge，驱动使用系统 ROS 的 cv_bridge，通过 launch 中的库路径隔离。

## 轻量显示

`bash scripts/start_positioning.sh` 默认加载 `config/positioning_light.rviz`：1280×800 窗口、30 FPS，保留定位轨迹、相机姿态、当前特征点及跟踪图像；关闭历史点云和未运行的回环/全局定位显示，并关闭 RGB 图像矫正节点。相机和 VINS 标定参数保持原配置。原 RViz 配置仍保存在 `config/positioning.rviz`。

## 跟踪丢失修复（2026-11-19）

运行日志显示特征不足后发生 0.1 秒内约 8 米的跳变。原版 PnP 失败未向上层返回，且 `failureDetection()` 直接返回 `false`。本次修改源码的 PnP 与故障处理，未更改标定或开启 IMU：

- PnP 使用 RANSAC（2 像素阈值），至少 12 个内点且内点比例不低于 50%，随后仅用内点从上一帧位姿开始精化，并检查正深度，避免候选解翻转。
- PnP 失败时停止发布并退出定位进程；launch 在 1 秒后重新启动定位。相机驱动独立运行。避免调用原有重置路径中的嵌套互斥锁。
- 双目无 IMU 模式中，非有限位姿、超过 0.5 秒的帧间隔、位移超过 `0.1 + 3 × dt` 米或旋转超过 `0.15 + 6 × dt` 弧度会触发同样的重启。这些限值用于本项目的手持测试。

重启会清空轨迹并重新建立局部原点；丢失期间没有有效定位，不能将新原点视为原坐标系中的真实运动。此修复不提供回环重定位，也不消除纯视觉定位的长期漂移。

诊断证据、修复前二进制、源代码补丁、测试日志保存在 `output/diagnosis/`。`scripts/validate_tracking_recovery.py` 在独立话题回放保存的图像，注入无特征画面，对比修复前后的位姿输出和恢复行为，需要 ROS master 和编译后的工作空间。

## 显示与 CPU 调整（2026-11-19）

在 VINS 启动处调用 `cv::setNumThreads`，由 launch 的 `opencv_threads` 参数控制，默认 2；仅设置环境变量时本机 TBB 后端仍报告 8 线程。RViz 从 15 FPS 调至 30 FPS。定位算法、相机分辨率、标定和定位输入帧率未改动。性能测量见 `output/diagnosis/performance/`。

## 大幅动作诊断与试验参数（2026-11-19）

大幅动作时日志出现 PnP 可靠对应点不足，触发定位进程重启。旧运行记录中的失效到下一次初始化完成的中位时间为 2.56 秒，表现为轨迹和特征跟踪画面暂停。这与单纯 CPU 或 RViz 刷新率不足不同。

当前 launch 使用 `config/oak_motion.yaml`：双目 30 Hz、自动曝光上限 5000 微秒、640×400 分辨率不变，仍为纯双目定位。原 20 Hz 配置保存在 `config/oak_test.yaml`。驱动参数与实时图像确认 30 Hz；检查时画面亮度与修改前接近。运动试运行仍发生 PnP 失败和重启，不能认为已解决快速动作下的连续定位。

尚需验证相机与 IMU 的外参和时间同步，再融合 IMU；当前未直接打开 IMU 融合。试验数据和诊断见 `output/diagnosis/motion/`。

## OpenVINS Jetson 实验

独立部署在 `openvins_ws`，以官方 v2.7 为基础。启动入口为 `bash scripts/start_openvins.sh`，已有相机节点时添加 `camera:=false`。旧的 `start_positioning.sh` 仍启动 VINS-Fusion。

实验配置在 `config/openvins/`，相机配置为 `config/oak_openvins.yaml`；采用校准加速度/角速度与当前 ROS TF 坐标约定。出厂几何和暂定噪声仅用于实验初值。当前通过静止初始化，等待实际运动完成正常视觉更新；动态精度尚未验证。完整过程与已知限制见 `output/openvins/README.md`。

## 摄像机定位显示与静止漂移测试

`bash scripts/start_openvins.sh` 默认启用 `localization_view` 观察节点和 `config/localization.rviz`。它消费现有 `/ov_msckf/odomimu`，利用驱动的 IMU→右目摄像机 TF，将位置与速度转换到 `oak_right_camera_frame`。右目镜头位置作为观测点，采用前、左、上为正方向的摄像机坐标。第一次有效输出建立启动参考点，面板同时显示启动坐标下的位移和角度、摄像机当前朝向下的速度和运动方向。

原始速度数值保留在状态中。方向文字默认以 0.03 m/s 为显示阈值，这个阈值用于减少文字跳动。静止测试由操作者确认摄像机固定后主动启动，默认记录 60 秒，可通过 `stationary_seconds:=120` 等启动参数修改时长。位置漂移以厘米记录，姿态漂移以度记录，包括当前偏移、最大偏移、位置 RMS、位置各轴峰峰值和横滚/俯仰/偏航变化。当前未设置精度合格阈值。

启动后先等待初始化，按需要轻微移动以进入正常定位更新，然后固定摄像机。在另一个已 source ROS 的终端启动静止采样。

```bash
source /opt/ros/noetic/setup.bash
rosservice call /localization/start_stationary_test
```

可用 `/localization/finish_stationary_test` 提前结束采样。数据中断、时钟异常或非法位姿会使当前采样失效。恢复后确认设备状态，再调用 `/localization/reset_reference` 建立新的参考点。重设参考点会清除观察节点的轨迹显示，已有测试报告保存在 `output/localization/`。报告中的 `operator_confirmed_stationary` 表示采样由操作者发起，物理固定条件需要由操作者保证。

面板在 `/localization/dashboard`，结构化数据在 `/localization/status`，摄像机位姿和轨迹分别在 `/localization/camera_pose`、`/localization/camera_path`，当前摄像机坐标下的速度在 `/localization/camera_velocity`。这些输出保留原始估计时间戳。`metrics:=false` 可使用原有 OpenVINS RViz 配置。

已检查坐标变换、相机安装偏移产生的速度、四元数符号、角度跨越 ±180°、漂移单位、重复时间戳和数据中断，并检查已有录包中 1077 条里程计的摄像机转换。布局预览的数值为软件示例，检查记录在 `output/localization/validation.json`。相机—IMU 外参和动态精度仍需实机验证，静止漂移测量也需在真实固定条件下完成。

11 月 22 日的两份实机静止记录分别报出 53.8 米和 277.3 米偏移，定位估计已经发散。观察节点以 3 m/s 作为手持测试速度上限，可通过 `max_observed_speed_mps` 调整。超过上限，或两帧位置差超过 0.15 米加上限速度乘以帧间隔时，本次观察失效，需要重启定位。界面停止显示该位姿的实时读数，静止采样保留失效原因。

姿态读数显示相对观察原点的左转或右转、抬头或低头、侧倾，以及两姿态之间的最小旋转角。静止采样使用自己的起始姿态。接近竖直时，朝向和侧倾读数显示为“—”，俯仰和总旋转角仍可用。

复测使用 `bash scripts/start_openvins.sh rviz:=false desktop:=true stationary_updates:=true record:=true`。零速度更新仍是试验项。本轮录包中，视觉更新后的位姿在相邻两帧跳变 0.61 米。另一段 15 秒内特征移动的中位数为每帧 0.03 像素，位置估计偏移约 1.30 米。同一录包离线对照中，仅在初始化阶段做零速度更新的配置发散更重，增多特征和收紧视觉更新门限也未改善整体结果。本次没有替换估计器参数。录包最多 180 秒，保存在 `output/openvins/localization-test_*.bag`。

下一轮用固定的桌边或墙面纹理作为背景，标出实际起点与 0.5 米处，启动后先放稳几秒。等定位初始化后，沿标线慢速往返两次，回到起点固定相机并开始静止采样。约 90° 的水平转动另做一轮。这样可以用真实起点和角度检查估计误差，再判断下一次参数改动是否有效。

静止漂移复测可加 `static_velocity_constraint:=true`。这个试验模式在图像特征和 IMU 连续约 0.25 秒支持静止时，向 OpenVINS 加入标准差为 0.03 m/s 的零速度观测。原先的更新用加速度和角速度残差校正状态，速度误差能继续影响位置。在同一份录包上，低运动区间 145 至 160 秒的估计偏移由 0.786 米降至 0.031 米。该回放仍有约 0.60 米的视觉跳变，实机复测也还未进行。细节见 `output/localization/static-velocity-replay-20261122.json`。

零速度观测现在先预计算位置与姿态修正。预计超过 0.15 米或 5° 时，拒绝该观测并锁定本次定位失效，需要重启定位。网页同步显示失效原因。视觉参照面板独立检查同步双目图像，显示 0.4～4 米范围的匹配、连续跟踪及画面覆盖。连续三次采样参照不足时，根据匹配点是否主要过近或过远提示对应原因。0.4～4 米是当前地面观察分组。计数来自诊断匹配，OpenVINS 仍按自身方法筛选和更新。验证记录见 `output/localization/velocity-guard-and-visual-quality-20261122.json` 和 `output/localization/stereo-working-range-20261122.json`。

## EGO-Planner 地面联调

避障采用现有 EGO-Planner 的执行顺序。检测到计划轨迹的碰撞风险后先尝试重规划，成功后沿新轨迹运动，重规划失败且碰撞迫近时进入原有急停状态，速度降低后再次规划。定位与避障分别开发和验收。当前完善工作集中在传感器数据、时序、接口和真实轨迹显示。

定位用 `bash scripts/start_openvins.sh rviz:=false` 启动。定位输出后，在另一终端执行 `bash scripts/start_avoidance_bench.sh`。如果尚未编译规划和轨迹显示节点，先运行 `source /opt/ros/noetic/setup.bash`，再运行 `PYTHONNOUSERSITE=1 catkin_make -C catkin_ws -j2 ego_planner_node tree_gm_trajectory_view`。

联调脚本用 OAK 深度曝光时刻的 OpenVINS 位姿和 OAK 的相机 TF，将深度点转换到 `global` 坐标系。膨胀后的障碍地图在 `/avoidance/occupancy_inflate`，地面测试目标输入在 `/avoidance/goal`，轨迹输出在 `/avoidance/bspline`。规划节点使用项目原有手动目标模式，目标高度固定为 `global` 坐标系中的 1 米。联调入口运行规划、传感器数据转换和轨迹显示节点。

轨迹显示节点读取原始 B 样条消息，使用 EGO-Planner 自身的 `UniformBspline` 和原始节点向量计算 `/avoidance/planned_path`，方便直接展示规划路线。时间戳沿用规划器的轨迹起始时间，点位按轨迹时间采样。急停保持位置的轨迹也沿用同一计算方式。

已验证实时深度建图，以及使用合成障碍验证轨迹绕行。记录在 `output/avoidance/`。相机和 IMU 外参仍沿用驱动几何初值，动态定位精度及实物绕行尚需验证。

## 定位与避障三维视图

在 Jetson 物理桌面的终端运行 `bash scripts/start_fusion.sh desktop:=false rviz:=true`。若已有单项测试占用 OAK，先在原终端结束该测试。RViz 在同一坐标系中显示定位、障碍和路线。地面联调的目标高度在 EGO 的重力对齐坐标系中为 1 米。

红点来自 `/fusion/front_obstacles`。默认显示深度采集时相机前方 6 米、左右各 1 米、高度上下各 0.65 米以内的测量点。亮红为轮廓和深度突变边缘，深红为实际测到的表面。EGO 建图仍使用全部通过深度滤波的点 `/fusion/cloud`。绿虚线来自 `/fusion/bspline` 的采样结果 `/fusion/planned_path`，蓝线为已观测到的相机轨迹。同一定位段内，点云过期或起点被占用时暂停使用路线，保留目标。数据恢复且起点空闲后，EGO 从当前位置重新规划。融合入口提供地面规划与显示。

每个新定位段在定位和深度有效后，默认提交一次相机水平朝前 3.5 米的试验目标。也可用 **2D Nav Goal** 手动选目标，或加 `auto_goal:=false` 使用纯手动模式。深度短暂掉帧时，RViz 最多显示 0.75 秒以内的上一帧。同一段内的上次路线在暂停时显示为灰色虚线，并标注“上次路线 · 当前暂停”。当前有效路线使用独立的绿色虚线。确认大幅漂移或切换定位段时清除历史。EGO 仍按原有时限检查实时输入，规划器撤销路线时会记录定位和深度的帧龄。

使用局域网 SSH 时，可从 Windows PowerShell 运行下面的命令。把示例 IP 换成 Jetson 当前的局域网地址。保持此终端打开，在 Windows 浏览器访问 `http://127.0.0.1:8080`，选择「定位与避障」。绿虚线随 EGO 的最新输出和 Jetson 时钟更新，只显示当前路线剩余的采样线段。定位或深度过期、EGO 保持位置、路线上报撤销或目标改变时，原绿线消失。

```powershell
ssh -t -o ExitOnForwardFailure=yes -L 127.0.0.1:8080:127.0.0.1:8080 nvidia@192.168.43.157 "cd /home/nvidia/tree_GM && bash scripts/start_fusion.sh desktop:=true rviz:=false desktop_address:=127.0.0.1"
```

地面复测按两轮进行。第一轮运行 `bash scripts/start_openvins.sh rviz:=true static_velocity_constraint:=true record:=true`，用地面起点和 0.5 米标记做往返，再回起点固定相机。原始双目和 IMU 录包在 `output/openvins/`。结束后关闭该程序。

第二轮运行 `bash scripts/start_fusion.sh desktop:=false rviz:=true auto_goal:=false record:=true`。用 **2D Nav Goal** 选定一个固定终点，手持相机前进，布置纸箱使其进入原路线。观察亮绿路线的更新，并记录纸箱进入路线的时刻。融合录包在 `output/avoidance/fusion-test_*.bag`，包含点云、目标、轨迹、定位状态和板端时序。执行 `source openvins_ws/devel/setup.bash`，再运行 `python3 scripts/analyze_fusion_recording.py <录包路径>` 可查看分阶段延迟，以及路线撤销当时对应的深度帧和定位帧龄。

位姿晚于深度到达时，融合节点从短缓存中选择已经有位姿可用于插值的最新深度帧，统一用该帧的真实采集时间查询变换。输入和发布前都检查 350 毫秒的深度时效。

RViz 的 **Live depth (camera frame)** 按相机坐标显示实时深度，定位失效时仍可用于检查相机测距。**Planning status** 显示定位首先触发的保护原因。复现定位故障时可为融合启动命令添加 `record_localization:=true`，同时保存 60 秒原始双目、IMU 和估计器输出到 `output/openvins/`。融合录包也会记录 OpenVINS 的视觉更新位姿和 IMU 预测里程计，便于对比两路输出中出现跳变的时刻。

手持融合台架默认开启 `bench_auto_recovery`。用同一采集时刻的校正双目图像复核可疑位移。确认大幅漂移后，RViz 清线并提示放稳相机。原始双目和 IMU 连续证实静止 5 秒后，估计器重新启动。新实例在停稳处给出有效位姿后，定位以当前位置和朝向建立新起点，规划器使用新段的点云和目标。相机和录包贯穿整个过程。可用 `bench_auto_recovery:=false` 关闭自动重建，以原门限复查原始位姿。EGO 判定起点落在膨胀障碍内时，RViz 会显示原因；在 Displays 中启用 **EGO obstacle safety margin** 可查看实际膨胀网格。试验参数 `conservative_visual_updates:=true` 降低视觉更新权重，用于相同场景的 A/B 复测。

## 实时相机障碍显示

在设备桌面的终端运行 `bash scripts/start_obstacle_view.sh`，打开类似定位界面的 RViz 窗口。窗口同时显示实时右目图像、彩色深度图和近处障碍点云。数据来自 OAK-D Pro，采用相机自身坐标系。深度图和点云使用一致的固定距离配色，红色较近、蓝色较远，灰色表示没有可用深度。图下方显示距离色标、可用像素比例和最近有效测距。

入口复用已安装的相机驱动，深度处理在 `catkin_ws/src/tree_gm_obstacle_view`，独立于定位和规划。已有 OAK 相机节点时，运行 `bash scripts/start_obstacle_view.sh camera:=false` 复用其图像、深度和相机 TF。处理节点检查图像与内参尺寸、坐标系和时间戳，移除缺少邻域支持的孤立点。点云话题为 `/obstacles/points`，彩色深度图为 `/obstacles/depth_color`。超过 0.5 秒的测量标记为 delayed，measurement_fresh 为 false，仍带原采集时间戳展示，避免在 500 ms 附近的时延抖动导致整幅点云闪灭。超过 2 秒、时间戳异常或标定错误时清空显示。连续 0.5 秒未处理到新帧也会清空显示。此显示逻辑独立于规划输入，原有规划输入的时效检查保持有效。

2026-11-21 实机采样确认深度为 640×400，但旧配置发布了 RGB 相机的 1280×720 内参，导致点云全部投向光轴一侧。当前配置显式指定 `stereo_i_board_socket_id: 2`（右目 CAM_C）和 640×400 深度输出。2026-11-22 将显示范围调整为 0.22～4 米，启用 companding 近距视差搜索、3 位亚像素、IR 点阵补纹理、散斑/空间/轻度时间滤波。空间补洞半径为 0，时间滤波使用 `PERSISTENCY_OFF`。近距实际测量范围与动态效果待实机验证。

修改后需停止旧相机启动进程，再重新运行 `bash scripts/start_obstacle_view.sh`，让驱动重新加载参数。复用已有相机的 `camera:=false` 模式要求该相机已加载正确的深度配置。

运行 `source /opt/ros/noetic/setup.bash`，再运行 `python3 scripts/inspect_obstacle_depth.py` 可采样核对。预期深度与 CameraInfo 尺寸均为 640×400，右目内参约为 fx=398.03、fy=398.05、cx=312.99、cy=200.18。检查输出在 `output/avoidance/depth-inspection/`。已用保存的实机深度和出厂标定进行离线投影验证，重启后的实时画面仍待复查。

深度处理节点每 5 秒自动更新 `output/avoidance/live-obstacle-status.json`、`live-depth.npz` 和 `live-depth-preview.png`，便于核对实机配置、原始深度及过滤效果。离线检查覆盖近距目标、孤立噪点、无效区域、标定不匹配、过期帧、配色一致性以及节点发现，结果在 `output/avoidance/near-view-validation.json`。当前执行环境无法访问设备 USB、桌面和 ROS socket，修改后的实时效果仍需重启实机复查。

## Windows 本机渲染的专用界面

新的入口是 scripts/start_desktop_view.sh。Jetson 提供网页文件、传感器数据和算法结果，Windows 上的浏览器使用本机 WebGL 渲染三维点云及路线。Jetson 不启动 RViz，也不向电脑传输桌面画面。界面文件从板子加载，更新后刷新即可，日常算法修改也无需重复下载 JSON 布局。

先在原相机程序的终端按 Ctrl+C，结束此前的相机与通信桥入口，然后在板子终端启动。

~~~bash
cd /home/nvidia/tree_GM
bash scripts/start_desktop_view.sh
~~~

Windows 的 Edge 或 Chrome 浏览器打开 http://192.168.43.157:8080 。IP 以板子当前局域网地址为准。默认界面展示右目图像、彩色深度、三维障碍和数据状态，提供正面/俯视/斜视、旋转、缩放、平移和点大小调整。原始无效测距保留为空，显示范围目前为 0.22～4 米，参考网格为 1 米。

查看定位时，先按 Ctrl+C 结束之前的相机显示程序，再在 Jetson 终端运行 `bash scripts/start_openvins.sh rviz:=false desktop:=true`。这个入口同时启动定位和网页服务。在 Windows 刷新同一个地址，选择“摄像机定位”查看位移、姿态、速度和轨迹。定位开始更新后，把相机固定，再点“开始静止采样”。默认记录 60 秒的位移和姿态漂移。

“原版规划 · 地面联调”读取现有 /avoidance/occupancy_inflate、/avoidance/planned_path 和 /avoidance/odom，需要相应联调程序已运行；“独立仿真”读取原 EGO 仿真数据。仿真显示先运行 bash scripts/start_avoidance_standalone.sh rviz:=false，另一终端运行 ROS_MASTER_URI=http://127.0.0.1:11321 ROS_IP=127.0.0.1 bash scripts/start_desktop_view.sh start_depth:=false。网页不会自行启动或融合这些算法，也不生成替代路线。黄色为原始 B 样条求值后的规划路线，绿色为实际收到的运动轨迹。仿真模式明确标为模拟数据。当前网页仅观察规划结果，不提供飞行目标或飞控指令。

本次诊断在已有运行日志中发现连续的 Send buffer limit reached，以及深度源帧龄频繁超过 500 ms。原远程显示同时传输未压缩图像和点云，默认 2 MB 的通信桥发送缓冲持续溢出；显示节点又在 500 ms 附近频繁清空几何，造成卡顿和闪烁。更换渲染设备并未解决这些数据链路问题。

专用入口采用单次请求单个最新数据包，默认最多每秒 10 次。慢连接跳过旧显示帧，网页按当前模式请求需要的点云。点云保留原始 FLOAT32 XYZ 和 RGB 位值，彩色深度采用无损 PNG，右目采用 JPEG。Windows 客户端的单窗口绘制上限为 30 FPS，页面分别显示数据接收频率和本机绘制帧率。

相机显示配置将 stereo/left/right/RGB 的主机接收队列上限设为 1。深度观察节点也只保留一帧待处理数据，保存诊断文件的压缩工作移到独立线程。队列参数用途已对照 [DepthAI ROS 驱动源码](https://github.com/luxonis/depthai-ros/blob/noetic/depthai_ros_driver/src/dai_nodes/sensors/stereo.cpp) 检查；修改后仍需重启相机才能生效。此改动只应用于独立深度观察的相机配置，定位实验配置继续独立使用。

界面分别显示源帧龄、板端接收时帧龄和 HTTP 请求耗时，保留各数据源时间戳。深度、点云、姿态过期后隐藏；历史轨迹保留时明确显示未更新提示。定位状态无效时保留原有失效提示。每 5 秒自动保存 output/avoidance/desktop-view-status.json，其中记录原话题、坐标系、接收计数、被新帧取代的显示帧数和编码耗时。

离线检查命令如下。它们不会向运行中的 ROS 网络发布测试数据。

~~~bash
source catkin_ws/devel/setup.bash
python3 scripts/validate_desktop_view.py
node scripts/validate_desktop_frontend.js
~~~

检查覆盖点云坐标/颜色逐字节一致、字节序/行填充、深度 PNG 无损、慢客户端只接收最新值、实际 HTTP 响应封装、采集时间戳保留、延迟提示、过期移除和坐标系不匹配拒绝。记录在 output/avoidance/desktop-view-validation.json、desktop-frontend-validation.json。一份已保存实机深度的深度图加点云由约 1.03 MB 压到 0.18 MB，此数值不含右目图像，并随场景变化。

当前执行环境无法访问设备网络、USB 和图形设备，Windows 实际 GPU 渲染、重启后的端到端延迟和测距稳定性尚待验证。应在相同场景下核对点数、时间戳、有效深度和实际物体距离，再验证定位精度与原版规划结果。Windows 显示同一份算法输出；无人机实际飞行还需要验证传感器、定位、控制链和动态响应。

## Windows 局域网远程显示

Jetson 与 Windows 连接同一个可互通的局域网，可以通过 Wi-Fi 连接。`scripts/start_obstacle_remote.sh` 在 Jetson 上启动同一套真实相机与深度处理节点，并通过 ROS Foxglove Bridge 提供数据，默认监听 `0.0.0.0:8765`。Windows 使用 Lichtblick 进行本地渲染，直接连接 Jetson 的局域网 IP。电脑端显示来自 Jetson 的 ROS 消息，处理后的点云与深度图使用同一帧时间戳。

首次在板子安装桥接组件。

```bash
sudo apt install ros-noetic-foxglove-bridge
```

停止此前的相机启动进程，在板子或 SSH 终端运行远程入口并保持运行。

```bash
cd /home/nvidia/tree_GM
bash scripts/start_obstacle_remote.sh
```

Windows 从 [Lichtblick 官方发布页](https://github.com/lichtblick-suite/lichtblick/releases/latest) 安装桌面程序。在板子终端执行下列命令，查看当前局域网 IP。

```bash
hostname -I
```

在 Lichtblick 中选择 `Open connection`，类型选择 `Foxglove WebSocket`，地址填写 `ws://JETSON_IP:8765`，将 `JETSON_IP` 换成板子的当前局域网 IP。保持板子上的远程入口运行。连接方式见 [Lichtblick ROS 1 文档](https://lichtblick-suite.github.io/docs/docs/connecting-to-data/frameworks/ros1/)。

已准备四份布局，保存在 `config/windows/`。在 Windows PowerShell 中复制到电脑，把命令中的 `JETSON_IP` 换成板子的局域网 IP。

```powershell
scp -r nvidia@JETSON_IP:/home/nvidia/tree_GM/config/windows .
```

在 Lichtblick 的布局列表中使用 `Import from file` 导入相应 JSON，再连接上述地址。布局只保存显示设置，画面内容来自正在运行的 ROS 程序。

| 布局文件 | 用途 |
| --- | --- |
| `obstacles.json` | 实时右目、彩色深度、相机坐标下的近距点云和数据健康状态 |
| `localization.json` | 中文位移/角度/速度/静止漂移面板、摄像机轨迹与姿态 |
| `avoidance-simulation.json` | 原版 EGO 仿真的障碍、黄色规划路线、绿色运动轨迹和蓝色位姿箭头 |
| `avoidance-bench.json` | 现有实机地面联调的膨胀地图、规划路线和定位面板 |

分别运行定位或独立仿真时，通信桥使用 `start_depth:=false`，接入对应的 ROS master。这个选项只启动通信桥。`camera:=false` 则仍会启动深度处理节点，用于复用已有相机。

定位使用两个板子终端，先启动定位，再启动通信桥，Windows 导入 `localization.json`。

```bash
# 终端一
bash scripts/start_openvins.sh rviz:=false
# 终端二
bash scripts/start_obstacle_remote.sh start_depth:=false
```

独立避障仿真同样使用两个终端。仿真默认使用 11321 端口，Windows 导入 `avoidance-simulation.json`。

```bash
# 终端一
bash scripts/start_avoidance_standalone.sh rviz:=false
# 终端二
ROS_MASTER_URI=http://127.0.0.1:11321 ROS_IP=127.0.0.1 bash scripts/start_obstacle_remote.sh start_depth:=false send_buffer_limit:=16000000
```

仿真布局的 3D 发布工具配置为 `Pose`，话题为 `/move_base_simple/goal`，用于原有 waypoint generator。地图初始位置在 x=-18 米附近，可先选择附近空闲位置测试。灰色点为模拟地图，橙色点为规划器膨胀障碍，黄色线为原 B 样条计算出的路线，绿色线为模拟器运动轨迹。此布局使用模拟数据。

已有仿真日志记录整幅地图约 57.6 万点，单条点云消息约 9.2 MB，超过实时深度入口默认的 2 MB 发送缓冲限制。因此仿真示例单独配置为 16 MB。无线传输带宽和延迟仍需实测。

实机地面联调布局用于前述 OpenVINS 与 `start_avoidance_bench.sh` 已运行的场景，再启动 `start_depth:=false` 的通信桥即可查看。当前仍按定位与避障分别验收，实机融合入口保留用于后续联调。

切换这些模式前，结束上一模式的通信桥。默认它们使用同一个 8765 端口。若调整了仿真 master 端口，也要同步修改通信桥的 `ROS_MASTER_URI`。

| 窗口 | 话题或设置 |
| --- | --- |
| Image 原始右目图像 | `/oak/right/image_rect` |
| Image 彩色深度图 | `/obstacles/depth_color` |
| 3D 近处障碍点云 | `/obstacles/points`，固定坐标系 `oak_right_camera_frame` |
| Raw Messages 数据状态 | `/obstacles/status`，包含帧龄、有效状态和显示点数 |
| Image 原始深度对照 | `/oak/stereo/image_raw` |
| Image 定位数值面板 | `/localization/dashboard`，定位程序运行时可用 |
| 3D 定位轨迹 | `/localization/camera_path`，固定坐标系 `localization_origin` |
| 3D 原算法规划路线 | `/avoidance/planned_path`，规划程序运行时可用 |

彩色深度图会显示帧龄。超过有效时限的帧会在 `/obstacles/status` 中给出原因，最近的健康状态同时保存在 `output/avoidance/live-frame-health.json`。界面效果需要结合有效测距、帧龄和实际障碍位置评估。Windows 端连接和渲染仍待实机联调。

当前已检查远程启动配置、各模式节点隔离、布局结构、话题匹配和缺少依赖时的提示。布局字段参考 [Lichtblick 官方源码](https://github.com/lichtblick-suite/lichtblick/tree/develop/packages/suite-base/src/panels/ThreeDeeRender)。Windows 实际导入与显示尚未验证。2026-11-22 已在设备安装 Foxglove Bridge 0.8.4，并核对插件注册和动态库依赖。操作者提供的板子局域网 IP 为 `192.168.43.157`，对应连接地址为 `ws://192.168.43.157:8765`。当前执行环境在 ROS 启动的网卡检查阶段返回 `Operation not permitted`，服务需在设备终端启动。IP 在重新联网后可能变化，以当时的 `hostname -I` 为准。

## 独立避障仿真

在设备桌面的终端执行 `bash scripts/start_avoidance_standalone.sh`。入口复用已有 EGO-Planner 的 `run_in_sim.launch`，包括固定种子的障碍地图、局部点云感知、规划器、轨迹服务器、SO3 控制器和动力学模拟器。输入采用模拟里程计。默认 ROS master 为 `http://127.0.0.1:11321`，日志在 `output/avoidance/standalone/ros/log/`。

RViz 显示灰色障碍地图、橙色膨胀障碍、黄色规划路线、绿色运动轨迹和蓝色无人机。规划路线来自原始 B 样条消息，并使用规划器自己的计算方法插值。控制多边形可在显示列表中按需启用。初始位置在地图左侧，使用工具栏的 `2D Nav Goal` 在附近空闲区域拖出目标。当前沿用手动目标模式，目标高度固定为 1 米。

速度和加速度上限沿用地面测试的 0.6 m/s 和 0.6 m/s²，障碍膨胀设为 0.25 米。先检查单障碍绕行、连续换目标时的重规划、窄通道和无路可走场景，再评估传感器融合。仿真结果用于检查规划与执行链路，实物感知和飞行效果仍需后续验证。

可添加 `rviz:=false` 启动后台仿真，或通过环境变量 `AVOIDANCE_MASTER_PORT` 指定独立端口。模拟器缺失时执行 `source /opt/ros/noetic/setup.bash`，然后执行 `catkin_make -C catkin_ws -j2 quadrotor_simulator_so3`。

本次已完成模拟器编译、启动配置和节点依赖检查。检查记录在 `output/avoidance/standalone-config-validation.json`。当前执行环境限制 ROS socket 和桌面访问，运行中的绕行、到达及 RViz 画面尚未验证。
