#include "system_init.h"
#include "usart.h"
#include "can.h"
#include "sys_timestamp.h"
#include "bsp_uart.h"
#include "bsp_can.h"
#include "dji3508_control.h"
#include "dji6020_control.h"
#include "dm4310_control.h"
#include "dm4340_control.h"
#include "dt7.h"
#include "callback.h"
#include "led.h"
#include "key.h"
#include "buzzer.h"
#include "sys_attitude.h"
#include "usb_device.h"
#include "bsp_usb.h"

void System_Init(void)
{
    Sys_Timestamp_Init();

    LED_Init();
    Buzzer_Init();
    Key_Init();

    /* USART1：调试串口（波形输出，只发不收 → 回调给 NULL） */
    UART_Init(&huart1, NULL);

    /* USART6：3-pin UART 接口（PG14/PG9），目前还没接外设。
     * 回调给一个只计数的占位实现（callback.cpp），收链路活着即可；
     * 接了真实外设（上位机/视觉）后把解析逻辑写进去。 */
    UART_Init(&huart6, USART6_Frame_Callback);

    // USART3：DT7/DR16，连接 C 板专用 DBUS 接口
    DT7_Init();
    /* USB 虚拟串口（CDC）：发送走 USB_Transmit；接收回调先给占位计数
     * （usb_frame_count，验证收链路活着），接上位协议时替换。
     * 调度器启动前在这里显式调用 USB_Init，初始化不依赖生成任务的弱入口。 */
    USB_Init(USB_Frame_Callback);

    /* CAN1：PD0/PD1；CAN2：PB5/PB6；均为 1Mbps。
     * 过滤器全收 + FIFO0 收报中断，设备由电机模块注册。
     * ★ CAN 起不来 = 总线上电机不可用，所以失败必须能听见（长鸣一声）——
     *   否则现象是"电机没反应"，排查会先去怀疑电调和接线。 */
    const bool can1_ready = CAN_Init(&hcan1);
    const bool can2_ready = CAN_Init(&hcan2);
    if (!can1_ready || !can2_ready)
    {
        Buzzer_Beep(2000.0f, 0.5f);
    }

    //3508和6020的初始化
    // CAN、编号、减速比和 PID 参数分别由控制模块配置表提供
    const bool m3508_ready = DJI_M3508_Init();
    const bool gm6020_ready = DJI_GM6020_Init();

    if (!m3508_ready || !gm6020_ready)
    {
        Buzzer_Beep(2000.0f, 0.5f);
    }

    // DM4310 参数集中在 dm4310_control.cpp 的配置表中
    // 初始化配置和反馈接收，并提出使能请求
    if (!DM4310_Motor_Init())
    {
        Buzzer_Beep(2000.0f, 0.5f);
    }

    if (!DM4340_Motor_Init())
    {
        Buzzer_Beep(2000.0f, 0.5f);
    }
    /* 姿态解算（SPI 层 + BMI088 + VQF）。放在调度器启动前 ——
     * 配置逐步读回校验并有限重试，初始化会阻塞。
     * 零偏优先加载 Flash；仅加载失败时执行约 1 秒开机静止标定，
     * 走开机标定分支时须保持板子静止。 */
    Attitude_Init();
}
