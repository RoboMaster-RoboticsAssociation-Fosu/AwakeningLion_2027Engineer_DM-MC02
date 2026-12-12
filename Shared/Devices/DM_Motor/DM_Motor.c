/**
 ******************************************************************************
 * @file    DM_Motor.c
 * @version V1.0.0
 * @date    2026.03.04
 * @brief   DM系列电机驱动函数
 * @encoding UTF-8
 ******************************************************************************
 * @attention
 * * 无
 ******************************************************************************
 */

/* Includes ---------------------------------------------------------------- */
#include "DM_Motor.h"
#include "bsp_dwt.h"
#include "bsp_can.h"
#include "cmsis_os2.h"
#include <math.h>

/* Defines ----------------------------------------------------------------- */

/* Global variable --------------------------------------------------------- */

/* Static Fun -------------------------------------------------------------- */

struct DM_Motor_MitLimits
{
	float position_min;
	float position_max;
	float velocity_min;
	float velocity_max;
	float torque_min;
	float torque_max;
};

static const struct DM_Motor_MitLimits g_dm_motor_mit_limits[DM_MOTOR_TYPE_NUM] = {
	[DM_J4310] = {
		.position_min = J4310_P_MIN,
		.position_max = J4310_P_MAX,
		.velocity_min = J4310_V_MIN,
		.velocity_max = J4310_V_MAX,
		.torque_min = J4310_T_MIN,
		.torque_max = J4310_T_MAX,
	},
	[DM_J4310_TMAX_12_5] = {
		.position_min = J4310_P_MIN,
		.position_max = J4310_P_MAX,
		.velocity_min = J4310_V_MIN,
		.velocity_max = J4310_V_MAX,
		.torque_min = J4310_TMAX_12_5_MIN,
		.torque_max = J4310_TMAX_12_5_MAX,
	},
	[DM_J4340] = {
		.position_min = J4340_P_MIN,
		.position_max = J4340_P_MAX,
		.velocity_min = J4340_V_MIN,
		.velocity_max = J4340_V_MAX,
		.torque_min = J4340_T_MIN,
		.torque_max = J4340_T_MAX,
	},
	[DM_J4340_V1_1] = {
		.position_min = J4340_P_MIN,
		.position_max = J4340_P_MAX,
		.velocity_min = J4340_V_MIN,
		.velocity_max = J4340_V_MAX,
		.torque_min = J4340_V1_1_T_MIN,
		.torque_max = J4340_V1_1_T_MAX,
	},
	[DM_J10010L] = {
		.position_min = J10010L_P_MIN,
		.position_max = J10010L_P_MAX,
		.velocity_min = J10010L_V_MIN,
		.velocity_max = J10010L_V_MAX,
		.torque_min = J10010L_T_MIN,
		.torque_max = J10010L_T_MAX,
	},
    /* J8520P-2EC 与旧型号共用发送/反馈格式，使用自身的预设映射范围。 */
    [DM_J8520P_2EC] = {
        .position_min = J8520P_2EC_P_MIN,
        .position_max = J8520P_2EC_P_MAX,
        .velocity_min = J8520P_2EC_V_MIN,
        .velocity_max = J8520P_2EC_V_MAX,
        .torque_min = J8520P_2EC_T_MIN,
        .torque_max = J8520P_2EC_T_MAX,
    },
    /* J6248P-2EC 同样只替换映射范围，报文格式与其余型号一致。 */
    [DM_J6248P_2EC] = {
        .position_min = J6248P_2EC_P_MIN,
        .position_max = J6248P_2EC_P_MAX,
        .velocity_min = J6248P_2EC_V_MIN,
        .velocity_max = J6248P_2EC_V_MAX,
        .torque_min = J6248P_2EC_T_MIN,
        .torque_max = J6248P_2EC_T_MAX,
    },
};

static const struct DM_Motor_MitLimits *DM_GetMitLimits(DM_Motor_Type_e motor_type)
{
	if((motor_type == DM_J4310) ||
	   (motor_type == DM_J4310_TMAX_12_5) ||
	   (motor_type == DM_J4340) ||
	   (motor_type == DM_J4340_V1_1) ||
	   (motor_type == DM_J10010L) ||
       (motor_type == DM_J8520P_2EC) ||
       (motor_type == DM_J6248P_2EC))
	{
		return &g_dm_motor_mit_limits[motor_type];
	}

	return NULL;
}

/** @brief 有限物理量按协议范围钳位，不引入机械或业务限位。 */
static float DM_Clamp(float value, float min_value, float max_value)
{
	if(value < min_value)
	{
		return min_value;
	}
	if(value > max_value)
	{
		return max_value;
	}
	return value;
}

/**
 * @brief  浮点数转无符号整型
 * @param  x_float: 要转换的浮点数
 * @param  x_min: 范围最小值
 * @param  x_max: 范围最大值
 * @param  bits: 目标无符号整数的位数
 * @param  limited: 返回限幅后、整数编码前的物理值；内部调用必须提供有效指针
 * @return 无符号整数
 * @note   将浮点数x在指定范围[x_min, x_max]内进行线性映射，映射为指定位数的一个无符号整数
 */
static uint16_t DM_FloatToUint(float x_float, float x_min, float x_max,
                               uint8_t bits, float *limited)
{
	float span = x_max - x_min;
	uint32_t max_code = (1UL << bits) - 1UL;

	x_float = DM_Clamp(x_float, x_min, x_max);
	*limited = x_float;
	return (uint16_t)(((x_float - x_min) * (float)max_code) / span);
}

/**
 * @brief  无符号整型转浮点数
 * @param  x_int: 要转换的无符号整数
 * @param  x_min: 范围最小值
 * @param  x_max: 范围最大值
 * @param  bits: 无符号整数的位数
 * @return 浮点数
 * @note   将无符号整数x_int在指定范围[x_min, x_max]内进行线性映射，映射为一个浮点数
 */
static float DM_UintToFloat(uint16_t x_int, float x_min, float x_max, uint8_t bits)
{
	float span = x_max - x_min;
	uint32_t max_code = (1UL << bits) - 1UL;

	return ((float)x_int * span) / (float)max_code + x_min;
}

/* Functions --------------------------------------------------------------- */

/**
 * @brief  DM电机反馈数据处理
 * @param  motor: 电机信息结构体指针
 * @param  rx_data: 接收数据指针
 * @param  data_len: 数据长度
 * @return 无
 * @note   从接收到的CAN数据中提取DM电机反馈信息，包括ID、状态、位置、速度、扭矩和温度
 */
void DM_Motor_Info_Update(DM_Motor_Info_t *motor, const uint8_t *rx_data,uint32_t data_len)
{ 
	const struct DM_Motor_MitLimits *limits;

	if((motor != NULL) && (rx_data != NULL) && (data_len == FDCAN_DLC_BYTES_8))
	{
	  motor->Data.id = (rx_data[0])&0x0F;
	  motor->Data.state = (DM_Motor_State_e)(rx_data[0] >> 4);
	  motor->Data.p_int=(rx_data[1]<<8)|rx_data[2];
	  motor->Data.v_int=(rx_data[3]<<4)|(rx_data[4]>>4);
	  motor->Data.t_int=((rx_data[4]&0xF)<<8)|rx_data[5];
	  limits = DM_GetMitLimits(motor->Motor_Type);
	  if(limits != NULL)
	  {
		motor->Data.pos = DM_UintToFloat((uint16_t)motor->Data.p_int,
										 limits->position_min,
										 limits->position_max,
										 16U);
		motor->Data.vel = DM_UintToFloat((uint16_t)motor->Data.v_int,
										 limits->velocity_min,
										 limits->velocity_max,
										 12U);
		motor->Data.tor = DM_UintToFloat((uint16_t)motor->Data.t_int,
										 limits->torque_min,
										 limits->torque_max,
										 12U);
	  }
	  motor->Data.Tmos = (float)(rx_data[6]);
	  motor->Data.Tcoil = (float)(rx_data[7]);
	  /* 最后发布反馈证据，任务看到新序号时前面的数据已经全部更新。 */
	  motor->last_feedback_time_ms = DWT_GetTimeMs();
	  motor->feedback_valid = true;
	  motor->feedback_sequence++;
	}
}

/**
 * @brief  使能电机模式
 * @param  hcan: CAN句柄
 * @param  motor_id: 电机ID
 * @param  mode_id: 模式ID
 * @param  delay_time: 延时时间
 * @return 0 表示CAN发送成功，非零表示发送失败
 * @note   delay_time为0时不阻塞当前任务
 */
uint8_t DM_Enable_Motor(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id, uint8_t delay_time)
{
	uint8_t data[8];
	uint8_t send_status;
	uint16_t id = motor_id + mode_id;
	
	data[0] = 0xFF;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = 0xFF;
	data[4] = 0xFF;
	data[5] = 0xFF;
	data[6] = 0xFF;
	data[7] = 0xFC;
	
	send_status = canx_send_data(hcan, id, data, 8);
	if(delay_time > 0U)
	{
		osDelay(delay_time);
	}
	return send_status;
}

/**
 * @brief  保存电机零点
 * @param  hcan: CAN句柄
 * @param  motor_id: 电机ID
 * @param  mode_id: 模式ID
 * @param  delay_time: 延时时间
 * @return 0 表示CAN发送成功，非零表示发送失败
 * @note   delay_time为0时不阻塞当前任务
 */
uint8_t DM_Save_Motor_Zero(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id, uint8_t delay_time)
{
	uint8_t data[8];
	uint8_t send_status;
	uint16_t id = motor_id + mode_id;
	
	data[0] = 0xFF;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = 0xFF;
	data[4] = 0xFF;
	data[5] = 0xFF;
	data[6] = 0xFF;
	data[7] = 0xFE;
	
	send_status = canx_send_data(hcan, id, data, 8);
	if(delay_time > 0U)
	{
		osDelay(delay_time);
	}
	return send_status;
}

/**
 * @brief  失能电机模式
 * @param  hcan: CAN句柄
 * @param  motor_id: 电机ID
 * @param  mode_id: 模式ID
 * @param  delay_time: 延时时间
 * @return 0 表示CAN发送成功，非零表示发送失败
 * @note   delay_time为0时不阻塞当前任务
 */
uint8_t DM_Disable_Motor(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id, uint8_t delay_time)
{
	uint8_t data[8];
	uint8_t send_status;
	uint16_t id = motor_id + mode_id;
	
	data[0] = 0xFF;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = 0xFF;
	data[4] = 0xFF;
	data[5] = 0xFF;
	data[6] = 0xFF;
	data[7] = 0xFD;
	
	send_status = canx_send_data(hcan, id, data, 8);
	if(delay_time > 0U)
	{
		osDelay(delay_time);
	}
	return send_status;
}

/**
 * @brief  DM电机控制
 * @param  hcan: CAN句柄
 * @param  motor: 电机信息结构体指针
 * @param  pos: 位置
 * @param  vel: 速度
 * @param  kp: KP系数
 * @param  kd: KD系数
 * @param  torq: 扭矩
 * @param  delay_time: 延时时间
 * @param  applied: 可选 MIT 限幅结果，发送成功后提交，失败或浮点模式保持不变
 * @return 0 表示CAN发送成功，非零表示参数、型号、模式无效或发送失败
 * @note   delay_time为0时不阻塞当前任务；MIT 拒绝 NaN/Inf，不自动使能或切模式
 */
uint8_t DM_Motor_Ctrl(FDCAN_HandleTypeDef *hcan, volatile DM_Motor_Info_t *motor,
                      float pos, float vel, float kp, float kd, float torq,
                      uint8_t delay_time, DM_Motor_MitCommand_t *applied)
{
	uint8_t send_status = 1U;
	const struct DM_Motor_MitLimits *limits;

	if((hcan == NULL) || (motor == NULL))
	{
		return send_status;
	}

    switch (motor->Mode)
    {
        case Mit_mode:
        {
            uint8_t data_mit[8];
            uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tor_tmp;
            DM_Motor_MitCommand_t limited;

            uint16_t id = motor->ID_Set.TxIdentifier + MIT_MODE;

            limits = DM_GetMitLimits(motor->Motor_Type);
            if(limits == NULL || !isfinite(pos) || !isfinite(vel) ||
               !isfinite(kp) || !isfinite(kd) || !isfinite(torq))
            {
                break;
            }

            pos_tmp = DM_FloatToUint(pos, limits->position_min, limits->position_max, 16U, &limited.pos);
            vel_tmp = DM_FloatToUint(vel, limits->velocity_min, limits->velocity_max, 12U, &limited.vel);
            kp_tmp = DM_FloatToUint(kp, KP_MIN, KP_MAX, 12U, &limited.kp);
            kd_tmp = DM_FloatToUint(kd, KD_MIN, KD_MAX, 12U, &limited.kd);
            tor_tmp = DM_FloatToUint(torq, limits->torque_min, limits->torque_max, 12U, &limited.torq);

            data_mit[0] = (uint8_t)(pos_tmp >> 8U);
            data_mit[1] = (uint8_t)pos_tmp;
            data_mit[2] = (uint8_t)(vel_tmp >> 4U);
            data_mit[3] = (uint8_t)(((uint32_t)(vel_tmp & 0xFU) << 4U) | (kp_tmp >> 8U));
            data_mit[4] = (uint8_t)kp_tmp;
            data_mit[5] = (uint8_t)(kd_tmp >> 4U);
            data_mit[6] = (uint8_t)(((uint32_t)(kd_tmp & 0xFU) << 4U) | (tor_tmp >> 8U));
            data_mit[7] = (uint8_t)tor_tmp;

            send_status = canx_send_data(hcan, id, data_mit, 8);
            /* 仅发布成功提交总线的限幅结果，发送失败不覆盖调用者的旧记录。 */
            if(send_status == 0U && applied != NULL)
            {
                *applied = limited;
            }

            break;
        }
        case Pos_mode:
        {
            uint8_t data_pos_spd[8];
            uint8_t *pbuf, *vbuf;

            uint16_t id = motor->ID_Set.TxIdentifier + POS_MODE;

            pbuf = (uint8_t *)&pos;
            vbuf = (uint8_t *)&vel;

            data_pos_spd[0] = *pbuf;
            data_pos_spd[1] = *(pbuf + 1);
            data_pos_spd[2] = *(pbuf + 2);
            data_pos_spd[3] = *(pbuf + 3);

            data_pos_spd[4] = *vbuf;
            data_pos_spd[5] = *(vbuf + 1);
            data_pos_spd[6] = *(vbuf + 2);
            data_pos_spd[7] = *(vbuf + 3);

            send_status = canx_send_data(hcan, id, data_pos_spd, 8);

            break;
        }
        case Spd_mode:
        {
            uint8_t data_spd[4];
            uint8_t *vbuf;

            uint16_t id = motor->ID_Set.TxIdentifier + SPEED_MODE;

            vbuf = (uint8_t *)&vel;

            data_spd[0] = *vbuf;
            data_spd[1] = *(vbuf + 1);
            data_spd[2] = *(vbuf + 2);
            data_spd[3] = *(vbuf + 3);

            send_status = canx_send_data(hcan, id, data_spd, 4);

            break;
        }
    }
    if(delay_time > 0U)
    {
        osDelay(delay_time);
    }
    return send_status;
}



/* Private functions ------------------------------------------------------- */

/* Interrupt functions ----------------------------------------------------- */

/* ------------------------------------------------------------------------- */

/** @brief 非阻塞单电机使能握手，重试节奏和超时由所属任务决定。 */
DM_ManageResult_e DM_Motor_Manage(DM_Motor_Info_t *motor, FDCAN_HandleTypeDef *hcan, bool enabled,
                                  bool due, uint8_t feedback_state, uint32_t feedback_sequence,
                                  uint32_t now_ms, uint32_t timeout_ms)
{
    DM_Motor_CommandState_t *command = &motor->Command;
    uint16_t id = (uint16_t)motor->ID_Set.TxIdentifier;
    if (!enabled)
    {
        command->state = DM_ENABLE_DISABLED;
        return due && DM_Disable_Motor(hcan, id, Mit_mode, 0U) != 0U ? DM_MANAGE_SEND_FAILED : DM_MANAGE_OK;
    }
    if (command->state == DM_ENABLE_DISABLED)
    {
        if ((feedback_state != 0U && feedback_state != 1U) || !due) { return DM_MANAGE_NOT_READY; }
        command->feedback_sequence = feedback_sequence;
        command->start_time_ms = now_ms;
        if (DM_Enable_Motor(hcan, id, Mit_mode, 0U) != 0U) { return DM_MANAGE_SEND_FAILED; }
        command->state = DM_ENABLE_WAITING;
        return DM_MANAGE_OK;
    }
    if (command->state == DM_ENABLE_WAITING)
    {
        if (feedback_sequence != command->feedback_sequence && feedback_state == 1U)
        { command->state = DM_ENABLE_ACTIVE; }
        else
        {
            if (due && DM_Enable_Motor(hcan, id, Mit_mode, 0U) != 0U) { return DM_MANAGE_SEND_FAILED; }
            return (uint32_t)(now_ms - command->start_time_ms) > timeout_ms ? DM_MANAGE_TIMEOUT : DM_MANAGE_OK;
        }
    }
    if (feedback_state != 1U) { command->state = DM_ENABLE_DISABLED; return DM_MANAGE_NOT_READY; }
    return DM_MANAGE_OK;
}
