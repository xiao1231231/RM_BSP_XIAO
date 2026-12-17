#ifndef BSP_USB_H
#define BSP_USB_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

//在 USB 中断中调用。需要留存数据时，在回调返回前复制。
typedef void (*USB_Rx_Callback)(uint8_t *data, uint16_t length);

//在调度器启动前初始化 USB。传入空回调时，接收数据直接忽略。
void USB_Init(USB_Rx_Callback callback);

//非阻塞提交 1～128 字节。返回 true 表示协议栈已接受。
//返回后调用方可复用 data。USB 忙或未就绪时返回 false。
bool USB_Transmit(const uint8_t *data, uint16_t length);

// 由 CubeMX 生成的 CDC 接收函数转发调用。
void BSP_USB_RxCallback(uint8_t *data, uint32_t length);

#ifdef __cplusplus
}
#endif

#endif
