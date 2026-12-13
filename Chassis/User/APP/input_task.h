/** @file input_task.h @brief UART5 遥控输入及 SW2 阶段选择。 */
#ifndef INPUT_TASK_H
#define INPUT_TASK_H

#include "Remote_Control.h"
#include "chassis_task.h"

/** @brief 遥控阶段由输入任务持有，电机执行状态由底盘任务回报。 */
typedef struct
{
    ChassisControlPhase_e control_phase;
    ChassisControlPhase_e pending_phase; /* LOCKED 表示没有等待请求。 */
    uint8_t previous_sw2; /* 0 表示尚无有效档位历史。 */
    uint8_t previous_sw1; /* 离线时保留最后有效档位，不把断联当作模式退出。 */
    bool gantry_selected;
#if CHASSIS_LEG_CONTROL_ENABLED
    RC_EdgeCursor_t edge; /* 每周期消费边沿；动作忙碌时也不积压请求。 */
#endif
} InputTask_t;

#ifdef __cplusplus
extern "C" {
#endif
/** @brief 每 1 ms 更新 UART5 遥控并发布底盘控制阶段。 */
void InputTask_Run(void);
#ifdef __cplusplus
}
#endif
#endif /* INPUT_TASK_H */
