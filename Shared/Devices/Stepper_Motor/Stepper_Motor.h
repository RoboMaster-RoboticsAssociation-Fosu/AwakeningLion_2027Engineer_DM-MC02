#ifndef STEPPER_MOTOR_H
#define STEPPER_MOTOR_H

#include "main.h"
#include <stdbool.h>

#define STEPPER_MOTOR_ADDR       3U
#define STEPPER_ACCEL            255U
#define STEPPER_REDUCTION_RATIO  30.0F
#define STEPPER_MAX_SPEED_RAD_S  (2100.0F * 6.283185307F / (60.0F * STEPPER_REDUCTION_RATIO))

typedef enum
{
    Stepper_Disable = 0,
    Stepper_Enable = 1
} Stepper_Motor_Cmd_e;

typedef struct
{
    struct
    {
        uint8_t motor_Addr;
        uint16_t pulses_per_rev; /* 电机轴每转脉冲数，按步距角和MStep填写。 */
    } Set;

    struct
    {
        volatile float speed;          /* 输出轴实际角速度，rad/s。 */
        volatile float total_position; /* 输出轴累计角度，rad。 */
        volatile float position;       /* 输出轴单圈位置，[0, 2π)rad。 */
        volatile float phase_current;  /* 电机相电流，mA。 */
        volatile uint8_t motor_status;
    } Data;
    bool feedback_valid;
    uint32_t last_feedback_time_ms;
    uint32_t feedback_sequence;
} Stepper_Motor_Info_t;

HAL_StatusTypeDef Stepper_Motor_Set_Cmd(
    Stepper_Motor_Info_t *Motor,
    Stepper_Motor_Cmd_e Cmd);

/* Speed为输出轴rad/s；底层换算为电机轴RPM。 */
HAL_StatusTypeDef Stepper_Motor_Set_Speed(
    Stepper_Motor_Info_t *Motor,
    float Speed,
    uint8_t Accel);

HAL_StatusTypeDef Stepper_Motor_Clear_Position(Stepper_Motor_Info_t *Motor);

/* Position为输出轴累计rad，Speed为输出轴rad/s。 */
HAL_StatusTypeDef Stepper_Motor_Set_Position(
    Stepper_Motor_Info_t *Motor, float Position,
    float Speed, uint8_t Accel);

void Stepper_Motor_Call_Info(Stepper_Motor_Info_t *Motor);

void Stepper_RxInfo_Unpack(
    Stepper_Motor_Info_t *Motor,
    const FDCAN_RxHeaderTypeDef *Header,
    const uint8_t *Data);

#endif
