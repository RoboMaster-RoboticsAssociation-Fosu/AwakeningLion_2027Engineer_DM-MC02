/** @file bsp_uart.c @brief 按本板职责分发 UART 事件，USART10 专用于板间转发。 */
#include "bsp_uart.h"
#include "board_link_system.h"
#include "rc_system.h"
#include "debug_link_system.h"

void BSP_USART_Init(void)
{
    BoardLinkSystem_Start();
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart == &huart7)
    {
        DebugLinkSystem_OnRxEvent();
        return;
    }
    if (huart == &huart10)
    {
        BoardLinkSystem_OnRxEvent(size);
        return;
    }
    if (huart == &huart5)
    {
        RcSystem_UartRxEvent(huart, size);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart10)
    {
        BoardLinkSystem_OnTxComplete();
        return;
    }
    RcSystem_UartTxComplete(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart7)
    {
        DebugLinkSystem_OnError();
        return;
    }
    if (huart == &huart10)
    {
        BoardLinkSystem_OnError();
        return;
    }
    RcSystem_UartError(huart);
}
