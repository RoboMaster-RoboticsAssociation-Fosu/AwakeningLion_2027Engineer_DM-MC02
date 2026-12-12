/**
 ******************************************************************************
 * @file    DM_Motor.h
 * @version V1.0.0
 * @date    2026.03.04
 * @brief   DM系列电机驱动函数声明
 * @encoding UTF-8
 ******************************************************************************
 * @attention
 * * 无
 ******************************************************************************
 */

/* Define to prevent recursive inclusion ------------------------------------ */
#ifndef __DM_MOTOR_H
#define __DM_MOTOR_H

/* Includes ----------------------------------------------------------------- */
#include "stm32h7xx_hal.h"
#include <stdbool.h>

/* Defines ------------------------------------------------------------------ */
#define MIT_MODE 					0x000		/* MIT模式 */
#define POS_MODE					0x100		/* 位置模式 */
#define SPEED_MODE					0x200		/* 速度模式 */

#define KP_MIN    0.0f
#define KP_MAX    500.0f
#define KD_MIN    0.0f
#define KD_MAX    5.0f

#define J4310_P_MIN     -12.5f
#define J4310_P_MAX     12.5f
#define J4310_V_MIN     -30.0f
#define J4310_V_MAX     30.0f
#define J4310_T_MIN     -10.0f
#define J4310_T_MAX     10.0f

/* J4310 模组内部 10:1 减速后，以已配置的 TMAX 映射输出轴力矩。 */
#define J4310_TMAX_12_5_MIN  -12.5f
#define J4310_TMAX_12_5_MAX   12.5f

/* 两版 J4340 的 MIT 位置、速度和力矩均以内部 40:1 减速器输出轴为基准。 */
#define J4340_P_MIN     -12.5f
#define J4340_P_MAX     12.5f
#define J4340_V_MIN     -10.0f
#define J4340_V_MAX     10.0f
#define J4340_T_MIN 	-28.0f
#define J4340_T_MAX 	28.0f

/* V1.1 共用 J4340 的位置和速度映射，已配置的 TMAX 为 40 N·m。 */
#define J4340_V1_1_T_MIN  -40.0f
#define J4340_V1_1_T_MAX   40.0f

#define J10010L_P_MIN    -12.5f
#define J10010L_P_MAX    12.5f
#define J10010L_V_MIN    -25.0f
#define J10010L_V_MAX    25.0f
/* MIT 协议编码满量程；不是电机机械峰值扭矩 120 Nm。 */
#define J10010L_T_MIN    -200.0f
#define J10010L_T_MAX    200.0f

/* DM-J8520P-2EC V1.1 手册第 14～15 页的预设编码范围，须与电机 PMAX/VMAX/TMAX 一致。
 * 位置、速度、转矩均为减速后的输出轴值；这里沿用协议映射，不另加机械峰值限幅。
 */
#define J8520P_2EC_P_MIN    -12.566f
#define J8520P_2EC_P_MAX    12.566f
#define J8520P_2EC_V_MIN    -20.0f
#define J8520P_2EC_V_MAX    20.0f
#define J8520P_2EC_T_MIN    -300.0f
#define J8520P_2EC_T_MAX    300.0f

/* DM-J6248P-2EC 使用说明书 V1.4 第 27、29、30 页上位机 MIT 面板的三处预设编码范围，
 * 须与电机驱动器的 PMAX/VMAX/TMAX 一致。同版第 11 页正文的“±12.5、±45、±18”是系列
 * 通用模板，与 6248P 截图矛盾，不采用。位置、速度、转矩均为减速后的输出轴值；
 * TMAX 是 MIT 协议编码满量程，不是机械峰值扭矩 97 N·m，也不代表持续负载能力。
 */
#define J6248P_2EC_P_MIN    -12.5f
#define J6248P_2EC_P_MAX    12.5f
#define J6248P_2EC_V_MIN    -20.0f
#define J6248P_2EC_V_MAX    20.0f
#define J6248P_2EC_T_MIN    -150.0f
#define J6248P_2EC_T_MAX    150.0f

/* Enums -------------------------------------------------------------------- */
/**
 * @brief DM电机类型枚举
 */
typedef enum{
    DM_J4310 = 0,
    DM_J4340,
    DM_J8006,
    DM_J10010L,
    DM_J8520P_2EC,                  /* 追加型号，保留已有型号的枚举值。 */
    DM_J6248P_2EC,                  /* J6248P-2EC 编码范围为 12.5 / 20 / 150。 */
    DM_J4340_V1_1,
    DM_J4310_TMAX_12_5,
    DM_MOTOR_TYPE_NUM,
}DM_Motor_Type_e;

/**
 * @brief DM电机模式枚举
 */
typedef enum{
    Mit_mode = 0x000,
    Pos_mode = 0x100,
    Spd_mode = 0x200,
}DM_Motor_mode_e;

/**
 * @brief DM 反馈帧 D[0] 高四位状态码。
 * @note 0 和 1 分别是失能、使能；异常码含义须结合型号手册。
 *       J8520P-2EC：2/3 为电机侧/输出轴编码器未识别，5/7 为读取编码器错误。
 *       保留旧型号的 3/4/5 名称和数值，新型号反馈仍保存原始状态码。
 */
typedef enum
{
	DM_MOTOR_STATE_DISABLED = 0x0,
	DM_MOTOR_STATE_ENABLED = 0x1,
    DM_MOTOR_STATE_MOTOR_ENCODER_NOT_RECOGNIZED = 0x2, /* J8520P-2EC。 */
	DM_MOTOR_STATE_OUTPUT_ENCODER_CALIBRATION_ERROR = 0x3,
	DM_MOTOR_STATE_SENSOR_ERROR = 0x4,
	DM_MOTOR_STATE_MOTOR_ENCODER_CALIBRATION_ERROR = 0x5,
    DM_MOTOR_STATE_ENCODER_READ_ERROR = 0x7,          /* J8520P-2EC。 */
	DM_MOTOR_STATE_OVER_VOLTAGE = 0x8,
	DM_MOTOR_STATE_UNDER_VOLTAGE = 0x9,
	DM_MOTOR_STATE_OVER_CURRENT = 0xA,
	DM_MOTOR_STATE_MOS_OVER_TEMPERATURE = 0xB,
	DM_MOTOR_STATE_COIL_OVER_TEMPERATURE = 0xC,
	DM_MOTOR_STATE_COMMUNICATION_LOST = 0xD,
	DM_MOTOR_STATE_OVERLOAD = 0xE,
}DM_Motor_State_e;

/* Structs ------------------------------------------------------------------ */
/** @brief MIT 五参数的协议限幅结果；数值位于整数编码前，不包含量化误差。 */
typedef struct
{
    float pos;     /* 输出轴位置，rad。 */
    float vel;     /* 输出轴速度，rad/s。 */
    float kp;      /* 位置增益。 */
    float kd;      /* 速度增益。 */
    float torq;    /* 前馈力矩，N·m。 */
}DM_Motor_MitCommand_t;

/**
 * @brief DM电机ID结构体
 */
typedef struct
{
  uint32_t TxIdentifier;	/* FDCAN发送标识符 */
  uint32_t RxIdentifier;	/* FDCAN接收标识符 */
}DM_Motor_ID_t;

/**
 * @brief DM电机数据结构体
 */
typedef struct 
{
	uint16_t id;			/* 电机ID */
	DM_Motor_State_e state;	/* D[0] 高四位状态码 */
	int p_int;			    /* 位置整数 */
	int v_int;			    /* 速度整数 */
	int t_int;			    /* 扭矩整数 */
	int kp_int;			    /* KP整数 */
	int kd_int;			    /* KD整数 */
	float pos;			    /* 位置 */
	float vel;			    /* 速度 */
	float tor;			    /* 扭矩 */
	float Kp;			    /* KP系数 */
	float Kd;			    /* KD系数 */
	float Tmos;			    /* MOS管温度 */
	float Tcoil;			/* 线圈温度 */
}DM_Motor_Data_t;

/** @brief 单电机使能握手状态；周期与许可由所属任务提供。 */
typedef enum
{
    DM_ENABLE_DISABLED = 0,
    DM_ENABLE_WAITING,
    DM_ENABLE_ACTIVE
} DM_EnableState_e;

typedef enum
{
    DM_MANAGE_OK = 0,
    DM_MANAGE_NOT_READY,
    DM_MANAGE_TIMEOUT,
    DM_MANAGE_SEND_FAILED
} DM_ManageResult_e;

typedef struct
{
    DM_EnableState_e state;
    uint32_t feedback_sequence;
    uint32_t start_time_ms;
} DM_Motor_CommandState_t;

/**
 * @brief DM电机实例，包含固定装配配置和最近一次反馈。
 */
typedef struct
{
    DM_Motor_mode_e Mode;		    /* 电机模式 */
    DM_Motor_Type_e Motor_Type;	    /* 电机类型 */
    DM_Motor_ID_t ID_Set;		    /* ID设置 */
    DM_Motor_Data_t Data;		    /* 数据 */
	DM_Motor_CommandState_t Command;	/* 使能/失能请求状态 */
	bool feedback_valid;				/* 已收到过反馈的锁存位，不表示当前在线 */
	uint32_t last_feedback_time_ms;	/* 最近合法反馈时间 */
	uint32_t feedback_sequence;		/* 每收到一帧合法反馈递增一次 */
}DM_Motor_Info_t;

/**
 * @brief 使用固定模式、型号和收发 ID 静态创建一个 DM 电机实例。
 * @note 反馈数据和在线状态由 C 的静态零初始化完成，不需要额外 Init。
 *       新型号可使用 DM_MOTOR_CREATE(Mit_mode, DM_J8520P_2EC, tx_id, rx_id)
 *       或 DM_MOTOR_CREATE(Mit_mode, DM_J6248P_2EC, tx_id, rx_id)。
 *       固定模式和编码范围须与电机已配置的值一致，创建宏不配置硬件。
 */
#define DM_MOTOR_CREATE(mode_value, type_value, tx_id_value, rx_id_value) \
	{ \
		.Mode = (mode_value), \
		.Motor_Type = (type_value), \
		.ID_Set = { \
			.TxIdentifier = (tx_id_value), \
			.RxIdentifier = (rx_id_value), \
		}, \
	}

/* Externs ------------------------------------------------------------------ */

/* Functions ---------------------------------------------------------------- */
/** @brief 在任务上下文执行单电机使能握手；反馈由调用方提供一致快照。 */
DM_ManageResult_e DM_Motor_Manage(DM_Motor_Info_t *motor, FDCAN_HandleTypeDef *hcan, bool enabled,
                                  bool due, uint8_t feedback_state, uint32_t feedback_sequence,
                                  uint32_t now_ms, uint32_t timeout_ms);
uint8_t DM_Enable_Motor(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id, uint8_t delay_time);
uint8_t DM_Disable_Motor(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id, uint8_t delay_time);
uint8_t DM_Save_Motor_Zero(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id, uint8_t delay_time);
void DM_Motor_Info_Update(DM_Motor_Info_t *motor, const uint8_t *rx_data,uint32_t data_len);
/**
 * @brief 按现有模式发送控制指令，MIT 五参数的协议限幅统一在驱动完成。
 * @param applied 可选 MIT 限幅结果，NULL 表示不读取；只在 MIT 发送成功后更新。
 * @return 0 表示发送成功，非零表示参数、型号、模式无效或发送失败。
 * @note MIT 拒绝 NaN/Inf；位置/速度浮点模式保持原始发送语义，不更新 applied。
 *       结果为限幅后、整数编码前的值；失败保持输出不变，不表示电机已执行。
 */
uint8_t DM_Motor_Ctrl(FDCAN_HandleTypeDef *hcan, volatile DM_Motor_Info_t *motor,
                      float pos, float vel, float kp, float kd, float torq,
                      uint8_t delay_time, DM_Motor_MitCommand_t *applied);

/* -------------------------------------------------------------------------- */
#endif /* __DM_MOTOR_H */
