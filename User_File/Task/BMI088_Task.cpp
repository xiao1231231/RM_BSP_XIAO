#include "bsp_bmi088.h"
#include "sys_attitude.h"
#include "cmsis_os2.h"

extern "C" void BMI088_Task(void *argument)
{
    (void)argument;

    // 优先级由 CubeMX 配置；当前为 Normal，低于 Motor 和 IMU_Service。

    for (;;)
    {
        // 只等待样本入队通知
        const uint32_t flags =
            osThreadFlagsWait(0x0001U, osFlagsWaitAny, osWaitForever);

        if ((flags & osFlagsError) != 0U)
        {
            osDelay(1U);
            continue;
        }

        if (BSP_BMI088.BMI088_Gyro.Get_Queue_Depth() != 0U)
        {
            uint32_t budget = 3U;
            do
            {
                BSP_BMI088.Calculate();
                Attitude_Task();
                // 每处理 3 帧休眠 1 tick；修改预算后需验证队列积压和掉拍计数。
                if (--budget == 0U)
                {
                    budget = 3U;
                    osDelay(1U);
                }
            } while (BSP_BMI088.BMI088_Gyro.Get_Queue_Depth() != 0U);
        }
    }
}
