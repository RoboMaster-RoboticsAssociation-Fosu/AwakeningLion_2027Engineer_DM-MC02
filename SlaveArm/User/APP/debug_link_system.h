/**
 * @file debug_link_system.h
 * @brief 从臂 UART7 的 DebugLink 命名观测与调参入口。
 */
#ifndef DEBUG_LINK_SYSTEM_H
#define DEBUG_LINK_SYSTEM_H

/** @brief 编译期选择一套观测内容；变量含义由 COMTool 曲线名称标识。 */
typedef enum
{
    /** @brief 八轴反馈角，arm.<joint>.feedback_rad，单位 rad；坐标由 H7 的 ARM_DEBUG_RAW_MOTOR_VIEW 选择。 */
    DEBUG_LINK_VIEW_ARM_JOINT_ANGLES = 0,
    /** @brief DBUS CH0..CH3 与 iw，remote.ch0..ch3 / remote.iw，去中心原始值。 */
    DEBUG_LINK_VIEW_REMOTE_INPUT = 2,
    /** @brief INS 姿态(rad)、角速度(rad/s)及加速度(m/s^2)。 */
    DEBUG_LINK_VIEW_INS_ATTITUDE = 3,
    /** @brief arm.<joint>.link_state；0 未知、1 在线、2 离线、3 失能、4 使能、5 错误。 */
    DEBUG_LINK_VIEW_ARM_MOTOR_LINK_STATE = 4,
    /** @brief 每轴反馈角及实际下发目标，共16项；仅反馈跟随H7视图，目标始终保持转换后坐标。 */
    DEBUG_LINK_VIEW_ARM_CONTROL_ANGLES = 5,
    /** @brief 枚举边界，不是有效视图。 */
    DEBUG_LINK_VIEW_COUNT
} DebugLinkView_e;

struct ArmTaskCommand;

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief ServiceTask 每 10 ms 处理下发并尝试上传命名快照，首次调用启动接收。
 * @note 视图由 debug_link_system.c 的 DEBUG_LINK_ACTIVE_VIEW 选择。
 *       UART7 忙时直接跳过，实际帧率受 115200 波特率和命名文本帧长限制。
 *       临界区内仅采集快照，锁外编码并中断发送；缓冲区保持到发送完成。
 *       默认上传八轴反馈/实际下发目标；合法控制更新暂存于本模块，由 InputTask 提取。
 *       接收溢出/串口错误后丢弃至下一 LF 再接收命令，无执行应答或使能入口。
 */
void DebugLinkSystem_Step(void);
/**
 * @brief InputTask 单次提取目标、Kp/Kd 和标零更新；不修改 command 中的遥控许可。
 * @note 调用前填好 freeze_targets；冻结时丢弃待应用目标，其间收到的目标也拒绝。
 *       每次提取清空更新掩码，数值只在对应掩码置位时有效；NULL 不操作。
 *       非调试输入模式不调用此接口，上位机控制更新不进入 ArmTask。
 */
void DebugLinkSystem_TakeArmCommand(struct ArmTaskCommand *command);
/** @brief UART7 IDLE / DMA 半满、全满事件入口；按实时 DMA 写位置搬运，不解析 JSON。 */
void DebugLinkSystem_OnRxEvent(void);
/** @brief UART7 错误中断入口；标记流失效，由 ServiceTask 恢复接收。 */
void DebugLinkSystem_OnError(void);

#ifdef __cplusplus
}
#endif
#endif /* DEBUG_LINK_SYSTEM_H */
