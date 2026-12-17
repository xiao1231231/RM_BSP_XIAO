#ifndef SYS_DEBUG_H
#define SYS_DEBUG_H

#include <stdbool.h>
#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

//行缓冲容量，包含行尾 \r\n 和字符串结束符 \0。
#define DEBUG_LINE_MAX 128

//仅在任务中调用，printf输出接口后面自动补\r\n
//并且尝试提交到指定的UART或者USB，链路忙时丢弃本行
void UART_Printf(UART_HandleTypeDef *huart, const char *format, ...);
void USB_Printf(const char *format, ...);
// 保存一行待发 USB 回执，新提交的回执覆盖旧回执。
void USB_Post_Printf(const char *format, ...);

// 由 USB 输出任务调用。有待发回执返回 true，USB 忙时留待下轮重试。
// 没有待发回执返回 false。
bool USB_Send_Pending(void);

#ifdef __cplusplus
}
#endif
#endif

