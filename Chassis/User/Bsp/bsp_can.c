/**
 ******************************************************************************
 * @file    bsp_can.c
 * @version V1.0.0
 * @date    2026.03.04
 * @brief   CAN通信功能函数
 * @encoding UTF-8
 ******************************************************************************
 * @attention
 * * 无
 ******************************************************************************
 */

/* Includes ---------------------------------------------------------------- */
#include "bsp_can.h"
#include "chassis_task.h"
#include "fdcan.h"
#include "string.h"

/* Defines ----------------------------------------------------------------- */

/* Static Fun -------------------------------------------------------------- */

/* Functions --------------------------------------------------------------- */
/**
 * @brief  FDCAN1过滤器和中断配置
 * @param  无
 * @return 无
 * @note   无
 */
void FDCAN1_Config(void)
{
	FDCAN_FilterTypeDef sFilterConfig;
	/* 配置Rx过滤器 */	
	sFilterConfig.IdType = FDCAN_STANDARD_ID; //标准ID
	sFilterConfig.FilterIndex = 0;
	sFilterConfig.FilterType = FDCAN_FILTER_MASK;
	sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	sFilterConfig.FilterID1 = 0x00000000;
	sFilterConfig.FilterID2 = 0x00000000;

	if(HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK)
	{
		Error_Handler();
	}

	/* 全局过滤器配置 */
	/* 接收到消息ID为标准ID，过滤器不匹配，则拒绝标准ID远程帧 */
	if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
	{
		Error_Handler();
	}
	
	/* 激活RX FIFO0新消息通知中断 */
	if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
	{
		Error_Handler();
	}
	
  	/* 启动FDCAN模块 */
  	if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  	{
  	  Error_Handler();
  	}
}

/**
 * @brief  FDCAN2过滤器和中断配置
 * @param  无
 * @return 无
 * @note   无
 */
void FDCAN2_Config(void)
{
	FDCAN_FilterTypeDef sFilterConfig;
	/* 配置Rx过滤器 */
	sFilterConfig.IdType =  FDCAN_STANDARD_ID;
	sFilterConfig.FilterIndex = 1;
	sFilterConfig.FilterType = FDCAN_FILTER_MASK;
	sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
	sFilterConfig.FilterID1 = 0x00000000;
	sFilterConfig.FilterID2 = 0x00000000;
	if (HAL_FDCAN_ConfigFilter(&hfdcan2, &sFilterConfig) != HAL_OK)
	{
		Error_Handler();
	}

	/* 全局过滤器配置 */
	/* 接收到消息ID为标准ID，过滤器不匹配，则拒绝标准ID远程帧 */
	if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
	{
		Error_Handler();
	}

	/* 激活RX FIFO1新消息通知中断 */
	if (HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0) != HAL_OK)
	{
		Error_Handler();
	}
	
	/* 启动FDCAN模块 */
	if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
	{
		Error_Handler();
	}
}

/**
 * @brief  FDCAN3过滤器和中断配置
 * @param  无
 * @return 无
 * @note   无
 */
void FDCAN3_Config(void)
{
	FDCAN_FilterTypeDef sFilterConfig;
	/* 配置Rx过滤器 */
	sFilterConfig.IdType =  FDCAN_STANDARD_ID;
	sFilterConfig.FilterIndex = 0;
	sFilterConfig.FilterType = FDCAN_FILTER_MASK;
	sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	sFilterConfig.FilterID1 = 0x00000000;
	sFilterConfig.FilterID2 = 0x00000000;
	if (HAL_FDCAN_ConfigFilter(&hfdcan3, &sFilterConfig) != HAL_OK)
	{
		Error_Handler();
	}

    /* 系统状态回复分5包，接收地址3的0x300～0x304扩展帧。 */
    sFilterConfig.IdType = FDCAN_EXTENDED_ID;
    sFilterConfig.FilterType = FDCAN_FILTER_RANGE;
    sFilterConfig.FilterID1 = (uint32_t)STEPPER_MOTOR_ADDR << 8;
    sFilterConfig.FilterID2 = sFilterConfig.FilterID1 | 4U;
    if (HAL_FDCAN_ConfigFilter(&hfdcan3, &sFilterConfig) != HAL_OK)
    {
        Error_Handler();
    }

	/* 全局过滤器配置 */
	/* 接收到消息ID为标准ID，过滤器不匹配，则拒绝标准ID远程帧 */
	if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
	{
		Error_Handler();
	}

	/* 激活RX FIFO0新消息通知中断 */
	if (HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
	{
		Error_Handler();
	}
	
	/* 启动FDCAN模块 */
	if (HAL_FDCAN_Start(&hfdcan3) != HAL_OK)
	{
		Error_Handler();
	}
}

/**
 * @brief  CAN发送数据
 * @param  hcan: CAN句柄
 * @param  id: 	 CAN ID
 * @param  data: 数据指针
 * @param  len:  数据长度
 * @return 0 表示成功，非零表示参数错误或 HAL 发送失败
 * @note   本函数只发送经典 CAN 帧，因此数据长度不得超过 8 字节。
 */
uint8_t canx_send_data(FDCAN_HandleTypeDef *hcan, uint32_t id, uint8_t *data, uint32_t len)
{
	FDCAN_TxHeaderTypeDef TxHeader;
	HAL_StatusTypeDef hal_status;

	if((hcan == NULL) || (data == NULL) || (len > 8U))
	{
		return 1U;
	}

	TxHeader.Identifier = id;
	TxHeader.IdType =  FDCAN_STANDARD_ID;
	TxHeader.TxFrameType = FDCAN_DATA_FRAME;
	/* 使用 HAL 的 DLC 定义，不能假定每个 HAL 版本都直接用字节数。 */
    static const uint32_t dlc[9] = {
        FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
        FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
        FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8,
    };
    TxHeader.DataLength = dlc[len];
											
	TxHeader.ErrorStateIndicator =  FDCAN_ESI_ACTIVE;
	TxHeader.BitRateSwitch = FDCAN_BRS_OFF; // 比特率切换关闭，仅用于经典CAN
	TxHeader.FDFormat =  FDCAN_CLASSIC_CAN; // 经典CAN
	TxHeader.TxEventFifoControl =  FDCAN_NO_TX_EVENTS;
	TxHeader.MessageMarker = 0; // 消息标记

	hal_status = HAL_FDCAN_AddMessageToTxFifoQ(hcan, &TxHeader, data);
	return (uint8_t)hal_status;
}

/* Private functions ------------------------------------------------------- */

/* Interrupt functions ----------------------------------------------------- */
/**
 * @brief  FDCAN RxFifo0回调函数
 * @param  hfdcan: FDCAN句柄
 * @param  RxFifo0ITs: RxFifo0中断标志
 * @return 无
 * @note   在FDCAN1和FDCAN3接收到新消息时调用
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef header;
    uint8_t data[64];

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
    {
        return;
    }
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &header, data) != HAL_OK)
        {
            break;
        }
        if ((header.IdType == FDCAN_STANDARD_ID) &&
            (header.RxFrameType == FDCAN_DATA_FRAME) &&
            (header.DataLength == FDCAN_DLC_BYTES_8) &&
            (header.FDFormat == FDCAN_CLASSIC_CAN))
        {
            if (hfdcan == &hfdcan1)
            {
                ChassisTask_OnCan1Rx(header.Identifier, data, header.DataLength);
            }
            else if (hfdcan == &hfdcan3)
            {
                ChassisTask_OnCan3Rx(header.Identifier, data, header.DataLength);
            }
        }
        else if ((hfdcan == &hfdcan3) &&
            (header.IdType == FDCAN_EXTENDED_ID) &&
            (header.FDFormat == FDCAN_CLASSIC_CAN))
        {
            Stepper_RxInfo_Unpack(&g_chassis.gantry_x_motor, &header, data);
        }
    }
}

/** @brief CAN2 使用 FIFO1；只向腿电机分发经典 CAN 标准 8 字节数据帧。 */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
    FDCAN_RxHeaderTypeDef header;
    uint8_t data[64];

    if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) == 0U)
    {
        return;
    }
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO1) > 0U)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &header, data) != HAL_OK)
        {
            break;
        }
        if ((hfdcan == &hfdcan2) && (header.IdType == FDCAN_STANDARD_ID) &&
            (header.RxFrameType == FDCAN_DATA_FRAME) &&
            (header.DataLength == FDCAN_DLC_BYTES_8) &&
            (header.FDFormat == FDCAN_CLASSIC_CAN))
        {
            ChassisTask_OnCan2Rx(header.Identifier, data, header.DataLength);
        }
    }
}
