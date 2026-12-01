# COMTool-x 从臂调试

`slavearm_parameters.py` 是当前 COMTool-x 工程中 `slavearm.parameters` 插件的维护源码。
保存的 `.comtoolx` 工程包携带插件实现，打开工程无需另外加载 Python 文件。
修改源码后需要更新工程包；已经打开的工程不会自动加载磁盘上的改动。

## 逐轴标零

1. 烧录本版从臂固件，保持 `input_task.h` 中的 `ARM_INPUT_SOURCE_DEBUG_LINK` 默认配置。
2. 在当前 COMTool-x「单项调参」面板选择轴。
3. 点击「当前位置设为零点」，发送一次
   `{"type":"set","name":"arm.<joint>.set_zero","value":1}` 加 LF。

固件只接受八个完整轴名和数值 `1`。串口任务仅暂存调试输入，InputTask 提取后经
`ArmTaskCommand_t.zero_request_mask` 交给 ArmTask，在下一控制周期调用
`DM_Save_Motor_Zero()` 或 `RS05_Motor_SetZero()`；同轴未消费的请求合并，失败不自动重试。
按本次要求，不检查失能、不切换模式、不暂停运控、不修改已有目标角或增益。
当前装配使用 MIT；RS05 的 MIT 位置模式不支持标零。

面板的「主机写入完成」仅表示串口写入，固件没有标零执行应答。
目标角、Kp、Kd 草稿和波形配置继续沿用当前工程。

输入来源宏与 `DEBUG_LINK_ACTIVE_VIEW` 观测视图宏独立。切换到
`ARM_INPUT_SOURCE_APPLICATION` 后，上位机控制请求不进入 ArmTask，观测上传仍然有效。
ArmTask 不依赖 COMTool-x；正式输入同样通过 `ArmTask_Notify()` 提交目标、增益或标零。

## 离线验证

使用 COMTool-x 源码环境的 Python，在该程序目录运行
`python <本目录>/tests/test_parameters.py`。
测试复用真实插件与 Qt 控件，只替换发送边界，不连接串口或操作电机。
