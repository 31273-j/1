# Windows 树林启动

Gazebo 会重新打开项目原有的树林和无人机。Jetson 负责仿真 ROS 主节点；Windows 负责 Gazebo 和虚拟相机。启动后自动在 Jetson 检查 10 秒实收帧数。本轮飞机停在地面。

在 Windows PowerShell 中，逐条执行下面三行。出现 `password:` 时输入 Jetson 用户 `nvidia` 的登录密码，输入时屏幕不会显示字符。

先下载启动包。

```powershell
wsl.exe -d DroneSim --exec scp nvidia@192.168.77.1:/home/nvidia/tree_GM/output/diagnosis/ros-wired-test/windows-forest-start.tar.gz /tmp/tree_gm_forest_start.tar.gz
```

传输成功后解压。

```powershell
wsl.exe -d DroneSim --exec tar -xzf /tmp/tree_gm_forest_start.tar.gz -C /tmp
```

启动并保持这个 PowerShell 窗口打开。

```powershell
wsl.exe -d DroneSim --exec bash /tmp/tree_gm_forest_start/run-windows-forest.sh
```

成功时会显示板端日志路径，及左右目、深度、IMU 的实际接收帧数和仿真时钟倍率。按 `Ctrl+C` 结束本轮 Gazebo、临时主节点和 SSH 通道。

如果显示启动停止，请把最后几行发给我。WSL 上缺少开发依赖时，入口会报告具体错误。
