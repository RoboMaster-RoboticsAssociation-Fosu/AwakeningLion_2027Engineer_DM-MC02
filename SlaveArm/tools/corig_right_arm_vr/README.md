# 单臂 VR 控制

在 Windows CoRig 中打开同目录的 `单臂VR控制.crpj`，进入「运行界面」，点击「启动控制」。工程内含 SteamVR 原生采集与震动插件以及右臂控制插件。正常使用无需单独导入插件或配置 Windows Python。

右臂节点连接 `127.0.0.1:18792`。默认会启动 SteamVR 跟踪会话，并在需要时调用 WSL 发行版 `Ubuntu-24.04-E` 的 `/home/xuyan/workspace/vr_right_arm_ws/scripts/start_right_arm.sh`。已经手动启动的单臂场景可以直接复用。使用自行管理的 SteamVR 会话时，在节点属性中关闭「管理 SteamVR 跟踪会话」。

| 右手柄操作 | 单臂行为 |
| --- | --- |
| 长按系统键 | 回位并校准手柄与右臂的参考姿态 |
| 按 Menu | 规划并执行当前预览目标 |
| 按住 Grip | 从当前姿态开始跟随，松开后脱离 |
| 跟随时按扳机 | 调节夹爪开度 |
| ROS 报告碰撞 | 在右手柄发出限频震动 |

界面开关控制运行和暂停。暂停时停止转发输入，保留本次会话。CoRig 的「停止」会释放连接并退出由本节点启动的仿真。ROS 单独启动时可在 PowerShell 执行：

```powershell
wsl.exe -d Ubuntu-24.04-E -- bash /home/xuyan/workspace/vr_right_arm_ws/scripts/start_right_arm.sh
```

## 重新构建

在本目录使用匹配的 CoRig SDK 2、Qt 6.12 和 MSVC 2022 x64 工具链构建。以下 PowerShell 变量分别指向 SDK、Qt、CoRig 安装目录和已启动并停止运行的专用构建实例数据目录。

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 "-DCMAKE_PREFIX_PATH=$sdk;$qt"
cmake --build build --config Release
python build_project.py --data-dir "$dataDir" --cli "$app\CoRig-cli.exe" --package .\build\RightArmVR.crpl
```

`bin/SteamVrSession.exe` 来自原双臂工程内的 SteamVR 会话助手，原样随右臂插件打包。`run_owned_ros.py` 通过标准输入管道管理本工程启动的 ROS 进程组。Windows 与 WSL 通过单调时钟探测校正采样时间，过期帧不会续持跟随。

## 验证范围

在 ROS GenericSystem 上回放左右手柄数据，验证右手校准、Menu 规划、Grip 跟随、扳机夹爪、输入超时脱离及暂停恢复。注入场景障碍物后，ROS 中止运动，CoRig 输出右手柄震动请求。此项验证使用仿真关节反馈，未连接 H7，也未验证实体手柄的震感。
