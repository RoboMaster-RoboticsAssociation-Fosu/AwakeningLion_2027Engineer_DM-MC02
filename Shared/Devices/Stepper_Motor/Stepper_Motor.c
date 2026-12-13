#include "Stepper_Motor.h"
#include "fdcan.h"
#include "bsp_dwt.h"
#include <stddef.h>
#include <math.h>

/* 一次系统状态回复必须在下一次20ms查询周期前完成。 */
#define STEPPER_REPLY_TIMEOUT_MS 20U

static HAL_StatusTypeDef Stepper_Send(
    Stepper_Motor_Info_t *Motor,
    uint8_t *Data,
    uint32_t Length,
    uint8_t Packet)
{
    FDCAN_TxHeaderTypeDef Header = {
        .Identifier = ((uint32_t)Motor->Set.motor_Addr << 8) | Packet,
        .IdType = FDCAN_EXTENDED_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = Length,
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_CLASSIC_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
        .MessageMarker = 0,
    };

    return HAL_FDCAN_AddMessageToTxFifoQ(
        &hfdcan3, &Header, Data);
}

/* 对外统一输出轴rad/s；协议速度仍为电机轴RPM。 */
static uint16_t Stepper_SpeedToRpm(float Speed)
{
    const float limited = fminf(fabsf(Speed), STEPPER_MAX_SPEED_RAD_S);
    return (uint16_t)(limited * STEPPER_REDUCTION_RATIO *
        (60.0F / 6.283185307F) + 0.5F);
}

HAL_StatusTypeDef Stepper_Motor_Set_Cmd(
    Stepper_Motor_Info_t *Motor,
    Stepper_Motor_Cmd_e Cmd)
{
    uint8_t Data[5] = {
        0xF3, 0xAB, (uint8_t)Cmd, 0x00, 0x6B
    };

    return Stepper_Send(Motor, Data, FDCAN_DLC_BYTES_5, 0U);
}

HAL_StatusTypeDef Stepper_Motor_Set_Speed(
    Stepper_Motor_Info_t *Motor,
    float Speed,
    uint8_t Accel)
{
    if (!isfinite(Speed))
    {
        return HAL_ERROR;
    }
    const uint16_t Value = Stepper_SpeedToRpm(Speed);

    uint8_t Data[7] = {
        0xF6,
        (uint8_t)(Speed < 0),
        (uint8_t)(Value >> 8),
        (uint8_t)Value,
        Value == 0U ? 0 : Accel,
        0x00,
        0x6B
    };

    return Stepper_Send(Motor, Data, FDCAN_DLC_BYTES_7, 0U);
}

/* 将当前位置角度清零，位置数值由电机反馈更新。 */
HAL_StatusTypeDef Stepper_Motor_Clear_Position(Stepper_Motor_Info_t *Motor)
{
    uint8_t Data[3] = {0x0A, 0x6D, 0x6B};

    return Stepper_Send(Motor, Data, FDCAN_DLC_BYTES_3, 0U);
}

/* EMM绝对位置；输入为输出轴累计rad，协议脉冲对应电机轴。 */
HAL_StatusTypeDef Stepper_Motor_Set_Position(
    Stepper_Motor_Info_t *Motor, float Position,
    float Speed, uint8_t Accel)
{
    if ((Motor == NULL) || !isfinite(Position) || !isfinite(Speed) ||
        (Motor->Set.pulses_per_rev == 0U))
    {
        return HAL_ERROR;
    }
    const float pulse = fabsf(Position) * STEPPER_REDUCTION_RATIO *
        (float)Motor->Set.pulses_per_rev / 6.283185307F;
    if (!isfinite(pulse) || (pulse >= 4294967296.0F))
    {
        return HAL_ERROR;
    }
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan3) < 2U)
    {
        return HAL_BUSY;
    }
    const uint16_t speed_rpm = Stepper_SpeedToRpm(Speed);
    const uint32_t value = (uint32_t)(pulse + 0.5F);
    uint8_t first[8] = {0xFD, (uint8_t)(Position < 0.0F),
        (uint8_t)(speed_rpm >> 8), (uint8_t)speed_rpm, Accel,
        (uint8_t)(value >> 24), (uint8_t)(value >> 16), (uint8_t)(value >> 8)};
    uint8_t last[5] = {0xFD, (uint8_t)value, 0x01, 0x00, 0x6B};
    HAL_StatusTypeDef result = Stepper_Send(Motor, first, FDCAN_DLC_BYTES_8, 0U);

    return result == HAL_OK ?
        Stepper_Send(Motor, last, FDCAN_DLC_BYTES_5, 1U) : result;
}

/* FW_EMM系统状态查询，一次返回位置、速度、电流和状态。 */
void Stepper_Motor_Call_Info(Stepper_Motor_Info_t *Motor)
{
    uint8_t Data[3] = {0x43, 0x7A, 0x6B};
    (void)Stepper_Send(Motor, Data, FDCAN_DLC_BYTES_3, 0U);
}

void Stepper_RxInfo_Unpack(
    Stepper_Motor_Info_t *Motor,
    const FDCAN_RxHeaderTypeDef *Header,
    const uint8_t *Data)
{
    static uint8_t Reply[30]; /* 31字节串口格式去掉地址；CAN每包重带0x43。 */
    static uint8_t NextPacket;
    static uint32_t ReplyStartTimeMs;

    if ((Motor == NULL) || (Header == NULL) || (Data == NULL))
    {
        return;
    }
    const uint32_t Length = Header->DataLength;
    const uint32_t Packet = Header->Identifier & 0xFFU;
    if ((Header->IdType != FDCAN_EXTENDED_ID) ||
        (Header->RxFrameType != FDCAN_DATA_FRAME) ||
        (Header->FDFormat != FDCAN_CLASSIC_CAN) ||
        ((Header->Identifier >> 8) != Motor->Set.motor_Addr) ||
        (Length < 2U) || (Length > 8U) || (Data[0] != 0x43U))
    {
        return;
    }
    const uint32_t now_ms = DWT_GetTimeMs();
    if (Packet == 0U)
    {
        NextPacket = 0U;
        ReplyStartTimeMs = now_ms;
    }
    else if ((uint32_t)(now_ms - ReplyStartTimeMs) >= STEPPER_REPLY_TIMEOUT_MS)
    {
        NextPacket = 0U;
    }
    if ((Packet != NextPacket) || (Packet > 4U) ||
        (Length != (Packet == 4U ? 2U : 8U)))
    {
        NextPacket = 0U;
        return;
    }
    Reply[0] = Data[0];
    for (uint32_t index = 1U; index < Length; ++index)
    {
        Reply[Packet * 7U + index] = Data[index];
    }
    if (++NextPacket < 5U)
    {
        return;
    }
    NextPacket = 0U;
    if ((Reply[1] != 0x1FU) || (Reply[2] != 0x09U) ||
        (Reply[29] != 0x6BU) || (Reply[14] > 1U) || (Reply[17] > 1U))
    {
        return;
    }

    const uint32_t Value = ((uint32_t)Reply[18] << 24) |
        ((uint32_t)Reply[19] << 16) | ((uint32_t)Reply[20] << 8) | Reply[21];
    float Position = (float)Value * (6.283185307F / 65536.0F) / STEPPER_REDUCTION_RATIO;
    const float Speed = (float)(((uint16_t)Reply[15] << 8) | Reply[16]) *
        (6.283185307F / (60.0F * STEPPER_REDUCTION_RATIO));
    if (Reply[17] != 0U)
    {
        Position = -Position;
    }
    Motor->Data.total_position = Position;
    Position = fmodf(Position, 6.283185307F);
    Motor->Data.position = Position < 0.0F ? Position + 6.283185307F : Position;
    Motor->Data.speed = Reply[14] ? -Speed : Speed;
    Motor->Data.phase_current = (float)(((uint16_t)Reply[5] << 8) | Reply[6]);
    Motor->Data.motor_status = Reply[28];
    Motor->last_feedback_time_ms = DWT_GetTimeMs();
    Motor->feedback_valid = true;
    ++Motor->feedback_sequence;
}
