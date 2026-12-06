官方回环诊断回放

已批准的单项配置对照：num_pts 从 150 增加到 300。
命令：
bash /home/nvidia/tree_GM/algorithm_original_candidate/recovery_trial/replay/run_recovery_replay.sh --num-pts-300
配置副本位于本目录 num_pts_300_config/；正式配置不变。
启动时逐文件核验正式配置与 recovery-20261204-190655-i28xpzrp 基线一致，
并确认副本只有 num_pts 这一项差异；不符合即退出。
其他运行覆盖、输入包、播放速度、回环阈值和环境沿用基线。
结果写入 runs/recovery-numpts300-时间-随机后缀/，不覆盖旧结果。
旧基线已由用户在物理终端完成，原始与校正位置未产生差异。
新增对照目前仅完成静态核验，尚未实际回放。

在 Jetson 物理终端执行：
bash /home/nvidia/tree_GM/algorithm_original_candidate/recovery_trial/replay/run_recovery_replay.sh

预计约 6～7 分钟。使用已有录包，不打开相机，也不需要移动相机。
助手执行环境禁止创建本地网络端口（PermissionError: Operation not permitted），故回放需在物理终端执行。
已通过 bash -n、Python AST、配置差异检查；不等同于运行验证通过。

范围：
- 新建独立 master，端口 11343；若端口被占用直接退出，不连接已有 master。
- 使用 2026-12-04 17:51:10 的 uncal_startstop_occlusion 原始录包。
  时长 81.0798604488 秒，起始记录时间 1796377870.7157109。
  左右目各 1622 条，IMU 6614 条。只播放这三个话题，不播放原包 /tf_static。
- 0.25 倍速播放，保留消息内容和采集时间戳。不是新增采集，也不是仿真真值输入。
- 官方 run_subscribe_msckf 与官方 ov_secondary 在独立进程、独立库环境运行。
  不混用 OpenVINS 的 OpenCV 4.2 和回环的 OpenCV 3。
- 两条位姿来自同一次估计运行；不把订阅式回放结果等同于之前串行回放的逐帧结果。
- 不启动 EGO、RViz、飞控或实机相机，不发送运动命令，不修改正式配置和算法源码。

本轮新增文件：
run_recovery_replay.sh：清理继承环境并加载 ROS，调用调度器。
replay_trial.py 的 main()：准备独立结果目录、调度官方程序、记录消息头、保存原始输出、关闭本次子进程。
它不计算或发布定位、深度、规划或控制结果；observe() 只保存原输入头到 CSV。

配置依据：
- 每次复制候选 config/openvins/ 三个 YAML 到新的结果目录；不改原文件。
- 运行参数 init_imu_thresh=1.0，try_zupt=true，verbosity=ALL。
  init_imu_thresh=1.0 来自已批准并成功初始化的 startstop-ab-YnU9nM/zupt_true 试验日志。
  正式配置的 init_imu_thresh=1.5 未变；本轮数值只用于同包诊断。
- ZUPT 噪声、速度阈值、开始阶段限制等沿用候选配置。
- loop_config.yaml 保持官方所有判定参数；仅把 output_path 和 pose_graph_save_path 改为本次结果目录。
  不放宽 min_loop_feat_num、min_score、max_pos_diff、pnp_inflation 等阈值。
- OpenVINS 的 TF 发布关闭，避免诊断结果成为其他模块的坐标输入。

数据接口：
/oak/left/image_rect、/oak/right/image_rect、/oak/imu/data → /recovery/vio
/recovery/vio/loop_intrinsics、loop_extrinsic、loop_pose、loop_feats + 左目图像 → /recovery/loop
原始位姿：/recovery/vio/poseimu
校正位姿：/recovery/loop/pose_rect
两路均记录在 diagnostic_outputs.bag，另外记录里程计、匹配图像、位姿图和原始回环输入。
这里的两个 global 仅作诊断对比，尚未处理规划地图和控制端的坐标一致性。

输出：
recovery_trial/runs/recovery-时间-随机后缀/
manifest.json：输入、配置哈希、启动命令、消息计数、退出状态。
received_input_headers.csv：诊断观察节点收到的输入头；不代表估计器处理了全部输入。
diagnostic_outputs.bag：原始与校正位姿及回环证据。
openvins.log、loop.log、player.log、recorder.log、master.log。
state_estimate.txt、state_deviation.txt、timing.txt。
官方 vio_loop.csv 是关键帧记录，不能替代与原始位姿按相同采集时间配对的分析。

收尾与空间：
低于 1 GiB 剩余空间时停止本次试验；不自动删除任何旧包。
启动前等待订阅就绪，播放结束后等待 15 秒处理队列。
只向本次 Popen 创建的进程组发信号，不使用 killall/pkill 或批量 rosnode kill。
shutdown 阶段的退出码单独记录；提前退出则判定本次试验未完成。
若最终结果包不存在、打不开或缺少任一路位姿，状态不会写成完整的待分析回放。

后续分析指标：
1. 输入头与原包逐条对照，检查时间戳、序号、配对和间断；再关联 OpenVINS 更新日志。
2. 回环内参与外参是否收到，图像/点云/位姿是否配对，关键帧是否形成。
3. 匹配是否被官方阈值接受，是否有位姿图优化与实际校正量；匹配候选不等于有效回环。
4. 原始和校正 pose 按相同 header.stamp 配对，对比遮挡前后偏移和突跳。
5. 参考静止窗口暂取原包相对时间 30～34 秒及 55～80 秒；遮挡时段需结合原图复核。
6. 无外部位置真值，只能评估已知静止/回到同一场景时的残余偏移，不能宣称绝对定位精度或实飞通过。
7. 即使回环输出改善，也不表示底层 OpenVINS 内部状态已被修复。
