#include "cmsis_os2.h"
#include "sys_debug.h"
#include "can.h"
#include "dm4340_control.h"
#include "sys_timestamp.h"

volatile uint32_t usb_output_overrun_count = 0;

extern "C" void USB_Output_Task(void *argument)
{
    (void)argument;

    uint32_t wake = osKernelGetTickCount();

    // rad/s 转换为 rpm
    constexpr float radps_to_rpm = 60.0f / (2.0f * 3.1415926f);

    for (;;)
    {
        // 创建电机反馈快照
        Struct_DM4340_Feedback feedback = {};

        // 优先发送待处理回执，读取最近50ms内的有效反馈
        if (!USB_Send_Pending() && DM4340_Motor_Get_Feedback(&hcan1, 0x01U, feedback) && Sys_Get_Micros() - feedback.Last_Rx_Time_Us <= 50000ULL)
        {
            // 获取电机实际转速
            const float rpm = feedback.Measure.Velocity_Radps * radps_to_rpm;

            // USB输出实际转速
            USB_Printf("data:%.3f", (double)rpm);
        }

        // 每5ms调度一次，输出最高200Hz
        wake += 5U;
        const uint32_t now_tick = osKernelGetTickCount();

        if ((int32_t)(now_tick - wake) >= 0)
        {
            usb_output_overrun_count +=
                (now_tick - wake) / 5U + 1U;

            wake = now_tick + 5U;
        }

        osDelayUntil(wake);
    }
}