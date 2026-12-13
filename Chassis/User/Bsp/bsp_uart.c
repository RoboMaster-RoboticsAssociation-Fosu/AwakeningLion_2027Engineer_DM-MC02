/** @file bsp_uart.c @brief UART5 接遥控器；USART10 预留板间通信。 */
#include "bsp_uart.h"
#include "board_link_system.h"
#include "rc_system.h"

void BSP_USART_Init(void)
{
    /* BoardLinkSystem_Start();  USART10 板间链路接通后再启用。 */
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart == &huart10)
    {
        BoardLinkSystem_OnRxEvent(size);
        return;
    }
    if (huart == &huart5)
    {
        RcSystem_UartRxEvent(huart, size);
    }
    /* UART7 仅保留 VOFA TX。 */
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
    if (huart == &huart10)
    {
        BoardLinkSystem_OnError();
        return;
    }
    RcSystem_UartError(huart);
}
