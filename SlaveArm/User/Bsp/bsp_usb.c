/** @file bsp_usb.c @brief USB CDC 持久缓冲提交与忙状态处理，不承担业务解析。 */
#include "bsp_usb.h"

#include "FreeRTOS.h"
#include "task.h"
#include "usbd_cdc_if.h"
#include "usb_device.h"

extern USBD_HandleTypeDef hUsbDeviceHS;

bool USB_TransmitPersistent(const uint8_t *data, uint16_t length)
{
    USBD_CDC_HandleTypeDef *cdc;
    bool submitted = false;

    if ((data == NULL) || (length == 0U) || (length > APP_TX_DATA_SIZE))
    {
        return false;
    }
    /* Keep the configured-state check and CDC submission atomic with USB reset. */
    taskENTER_CRITICAL();
    cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceHS.pClassData;
    if ((hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED) &&
        (cdc != NULL) && (cdc->TxState == 0U))
    {
        submitted = CDC_Transmit_HS((uint8_t *)data, length) == USBD_OK;
    }
    taskEXIT_CRITICAL();
    return submitted;
}
