#include "sys_debug.h"
#include "bsp_uart.h"
#include "bsp_usb.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

struct Pending_USB_Line
{
    char text[DEBUG_LINE_MAX];
    uint16_t length;//要发送的字节数
    uint32_t sequence;//回执的序号，每次换成新回执就加一
};
static Pending_USB_Line pending_usb_line = {};


//共用的格式化函数
//把格式串和数值变成一条可以发送的文本
//在正文后补上 \r\n 对齐vofa的波形协议
static uint16_t Format_Debug_Line(char *line, uint16_t capacity, const char *format, va_list args)
{
    constexpr uint16_t line_ending_length = 2U;
    const uint16_t text_buffer_capacity = capacity - line_ending_length;
    const int format_result = vsnprintf(line, text_buffer_capacity, format, args);
    if (format_result < 0)
    {
        return 0U;
    }
    const uint16_t text_length = static_cast<uint16_t>(strlen(line));
    const uint16_t send_length = text_length + line_ending_length;
    line[text_length] = '\r';
    line[text_length + 1U] = '\n';
    line[send_length] = '\0';
    return send_length;
}

//UART发送函数
void UART_Printf(UART_HandleTypeDef *huart, const char *format, ...)
{
    if (format == nullptr)
    {
        return;
    }
    char line[DEBUG_LINE_MAX];
    va_list args;
    va_start(args, format);
    const uint16_t send_length = Format_Debug_Line(line, DEBUG_LINE_MAX, format, args);
    va_end(args);

    if(send_length == 0U)
    {
        return;
    }
    uint8_t *bytes = reinterpret_cast<uint8_t *>(line);
    (void)UART_Transmit_Data(huart, bytes, send_length);
}

//USB发送函数
void USB_Printf(const char *format, ...)
{
    if (format == nullptr)
    {
        return;
    }
    char line[DEBUG_LINE_MAX];
    va_list args;
    va_start(args, format);
    const uint16_t send_length = Format_Debug_Line(line, DEBUG_LINE_MAX, format, args);
    va_end(args);

    if (send_length == 0U)
    {
        return;
    }
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(line);
    (void)USB_Transmit(bytes, send_length);
}

//负责把一行文本存起来，等 USB 输出任务来取
void USB_Post_Printf(const char *format, ...)
{
    if (format == nullptr)
    {
        return;
    }
    char line[DEBUG_LINE_MAX];
    va_list args;
    va_start(args, format);
    const uint16_t send_length = Format_Debug_Line(line, DEBUG_LINE_MAX, format, args);
    va_end(args);
    if (send_length == 0U)
    {
        return;
    }

    const uint32_t saved_primask = __get_PRIMASK();
    __disable_irq();

    memcpy(pending_usb_line.text, line, send_length);
    pending_usb_line.length = send_length;
    ++pending_usb_line.sequence;

    __set_PRIMASK(saved_primask);
}

bool USB_Send_Pending(void)
{
    char line[DEBUG_LINE_MAX];
    //短暂关中断，把正文、长度和序号一起复制出来。长度为 0 时，memcpy 复制零字节，随后返回 false，输出任务可以发波形。
    const uint32_t read_primask = __get_PRIMASK();
    __disable_irq();

    const uint16_t send_length = pending_usb_line.length;
    const uint32_t receipt_sequence = pending_usb_line.sequence;
    memcpy(line, pending_usb_line.text, send_length);

    __set_PRIMASK(read_primask);

    //恢复中断后再调用 USB_Transmit()。USB 忙时直接返回 true，这轮先跳过波形，回执留到下轮重试。
    if (send_length == 0U)
    {
        return false;
    }

    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(line);
    if (!USB_Transmit(bytes, send_length))
    {
        return true;
    }

    const uint32_t clear_primask = __get_PRIMASK();
    __disable_irq();
    //只清除刚提交的回执，保留期间新写入的回执。
    //假如刚提交的是第 7 条，但共享缓冲里已经换成第 8 条，序号就对不上，第 8 条继续等下轮发送。
    if(pending_usb_line.sequence == receipt_sequence)
    {
        pending_usb_line.length = 0U;
    }
    __set_PRIMASK(clear_primask);
    return true;
}