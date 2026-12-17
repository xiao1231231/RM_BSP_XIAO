#include "cmsis_os2.h"
#include "Motor_Task.h"
#include "can.h"
#include "dji3508_control.h"
#include "dji6020_control.h"
#include "dm4310_control.h"
#include "dm4340_control.h"
#include "sys_timestamp.h"
#include "dt7.h"

// 调试器观察：累计错过的节拍数、相邻两次控制完成的间隔（秒）
volatile uint32_t motor_task_overrun_count = 0;
volatile float motor_task_period_s = 0.0f;

static volatile bool maintenance_requested = false;
static volatile bool maintenance_ready = false;

void Motor_Maintenance_Request()
{
    maintenance_ready = false;
    __DMB();
    maintenance_requested = true;
}

bool Motor_Maintenance_Is_Ready()
{
    return maintenance_ready;
}

void Motor_Maintenance_Release()
{
    maintenance_requested = false;
    maintenance_ready = false;
}
// 只有本任务发送电机帧；维护前等待旧邮箱排空，并确认本批报文发送完成。
static void Motor_Maintenance_Service()
{
    static bool previous_batch_submitted = false;
    static uint32_t complete_before = 0U;
    static uint32_t submitted = 0U;


    if (!maintenance_requested)
    {
        previous_batch_submitted = false;
        return;
    }
    if (maintenance_ready ||
        HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) != 3U ||
        HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) != 3U)
    {
        return;
    }
    // 等待维护前本批报文发送完成
    if (previous_batch_submitted && can_tx_complete_count - complete_before == submitted)
    {
        maintenance_ready = true;
        return;
    }
    complete_before = can_tx_complete_count;
    const uint32_t submit_before = can_tx_submit_count;
    // 按当前目标提交本批报文，随后等待发送完成。
    const bool m3508_sent = DJI_M3508_Update();
    const bool gm6020_sent = DJI_GM6020_Update();
    const bool dm4310_sent = DM4310_Motor_Update();
    const bool dm4340_sent = DM4340_Motor_Update();
    submitted = can_tx_submit_count - submit_before;
    previous_batch_submitted = m3508_sent && gm6020_sent &&   dm4310_sent && dm4340_sent;
}




//临时测试
//DT7左摇杆水平控制4340电机转速
static void DM4340_Remote_Control()
{
    //摇杆中心死区
    constexpr int deadband = 10;
    //最大目标转速，单位rpm
    constexpr float max_rpm = 50.0f;
    //电机旋转方向
    constexpr float direction = -1.0f;
    //遥控器回中解锁标志
    static bool ready = false;
    //获取遥控器快照
    Struct_DT7_Data rc = {};
    const bool valid = !maintenance_requested && DT7_Get_Snapshot(&rc);
    //左摇杆水平通道
    const int ch = rc.Channel[2];
    //遥控器失联时取消解锁
    if (!valid)
    {
        ready = false;
    }
    // 摇杆回中后允许控制
    else if (ch >= -deadband && ch <= deadband)
    {
        ready = true;
    }
    //未解锁时请求电机失能
    if (!ready)
    {
        DM4340_Motor_Stop(&hcan1, 0x01U);
        return;
    }
    //摇杆死区处理
    int offset = 0;
    if (ch > deadband)
    {
        offset = ch - deadband;
    }
    else if (ch < -deadband)
    {
        offset = ch + deadband;
    }
    //将摇杆偏移量线性映射为目标转速
    const float rpm = direction * max_rpm * offset / (DT7_CHANNEL_LIMIT - deadband);
    //请求电机使能
    DM4340_Motor_Enable(&hcan1, 0x01U);
    //设置电机目标转速
    DM4340_Motor_Set_Speed_Rpm(&hcan1, 0x01U, rpm);
}
















extern "C" void Motor_Task(void *argument)
{
    (void)argument;

    uint32_t wake = osKernelGetTickCount();
    uint32_t last_cycle = Sys_Get_Cycle();

    for (;;)
    {
        // 读取遥控器并设置4340目标转速
        DM4340_Remote_Control();

        Motor_Maintenance_Service();
        if (!maintenance_requested)
        {
            //设置3508速度
            DJI_M3508_Set_Speed_Rpm(&hcan1, 1U, 0.0f);
            DJI_M3508_Set_Speed_Rpm(&hcan1, 2U, 0.0f);
            DJI_M3508_Set_Speed_Rpm(&hcan1, 3U, 0.0f);
            DJI_M3508_Set_Speed_Rpm(&hcan1, 4U, 0.0f);

            //设置6020速度
            DJI_GM6020_Set_Speed_Rpm(&hcan1, 5U, 0.0f);
            DJI_GM6020_Set_Speed_Rpm(&hcan1, 6U, 0.0f);

            //设置4310速度
            DM4310_Motor_Set_Speed_Rpm(&hcan1, 0x05U, 0.0f);

            //设置4340速度
            //DM4340_Motor_Set_Speed_Rpm(&hcan1, 0x02U, 50.0f);

            // 按各电机的控制模式计算输出并统一发送。
            DJI_M3508_Update();
            DJI_GM6020_Update();
            DM4340_Motor_Update();
            DM4310_Motor_Update();


        }

        motor_task_period_s = Sys_Get_DeltaTime(&last_cycle);
        // 推进到下一个 1ms 节拍
        wake += 1U;
        const uint32_t now_tick = osKernelGetTickCount();

        // 已错过唤醒时刻：记录丢拍，重新定位到未来节拍
        if ((int32_t)(now_tick - wake) >= 0)
        {
            motor_task_overrun_count += (now_tick - wake) + 1U;
            wake = now_tick + 1U;
        }

        osDelayUntil(wake);
    }
}
