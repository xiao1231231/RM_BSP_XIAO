#include "bsp_usb.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <string.h>

extern "C" USBD_HandleTypeDef hUsbDeviceFS;
static USB_Rx_Callback usb_rx_callback = nullptr;
static constexpr uint16_t USB_TX_BUFFER_SIZE = 128U;
//CDC 提交后仍可能异步读取发送缓冲区。
//只有 CDC 空闲时才能覆盖它。
//alignas(4)让数组起始地址按 4 字节对齐
alignas(4) static uint8_t usb_tx_buffer[USB_TX_BUFFER_SIZE];


//初始化
void USB_Init(USB_Rx_Callback callback)
{
    usb_rx_callback = callback;
    MX_USB_DEVICE_Init();
}

//接收转发函数
void BSP_USB_RxCallback(uint8_t *data, uint32_t length)
{
    if (usb_rx_callback != nullptr)
    {
        const uint16_t received_length = static_cast<uint16_t>(length);
        usb_rx_callback(data, received_length);
    }
}

//发送函数
bool USB_Transmit(const uint8_t *data, uint16_t length)
{
    if (data == nullptr || length == 0U || length > USB_TX_BUFFER_SIZE)
    {
        return false;
    }


    const uint32_t saved_primask = __get_PRIMASK();
    __disable_irq();

    const USBD_CDC_HandleTypeDef *cdc = static_cast<const USBD_CDC_HandleTypeDef *>(hUsbDeviceFS.pClassData);

    const bool can_submit = cdc != nullptr && cdc->TxState == 0U;
    bool submitted = false;

    if (can_submit)
    {
        memcpy(usb_tx_buffer, data, length);
        submitted = CDC_Transmit_FS(usb_tx_buffer, length) == USBD_OK;
    }

    __set_PRIMASK(saved_primask);
    return submitted;
}