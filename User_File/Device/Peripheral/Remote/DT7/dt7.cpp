#include "dt7.h"
#include "bsp_uart.h"
#include "sys_timestamp.h"
#include "usart.h"

//保存最近一帧合法的遥控数据
static Struct_DT7_Data dt7_data = {};

//摇杆四通道解析
static bool DT7_Decode_Frame(const uint8_t *buffer, uint16_t length, Struct_DT7_Data &out)
{
    //判断报文是否完整
    if (length != DT7_FRAME_LENGTH)
    {
        return false;
    }
    //四路摇杆的解码
    out.Channel[0] = (buffer[0] | (buffer[1] << 8)) & 0x07FFU;
    out.Channel[1] = ((buffer[1] >> 3) | (buffer[2] << 5)) & 0x07FFU;
    out.Channel[2] = ((buffer[2] >> 6) | (buffer[3] << 2) | (buffer[4] << 10)) & 0x07FFU;
    out.Channel[3] = ((buffer[4] >> 1) | (buffer[5] << 7)) & 0x07FFU;
    // 将中心变成零，并检查数据是否有效
    for (uint8_t i = 0U; i < 4U; ++i)
    {
        out.Channel[i] -= DT7_CHANNEL_CENTER;
        if (out.Channel[i] < -DT7_CHANNEL_LIMIT || out.Channel[i] > DT7_CHANNEL_LIMIT)
        {
            return false;
        }
    }
    //左右拨杆的解码
    out.Switch_Left  = (buffer[5] >> 6) & 0x03U;
    out.Switch_Right = (buffer[5] >> 4) & 0x03U;
    //鼠标三轴解码
    out.Mouse_X = (int16_t)(buffer[6] | (buffer[7] << 8));
    out.Mouse_Y = (int16_t)(buffer[8] | (buffer[9] << 8));
    out.Mouse_Z = (int16_t)(buffer[10] | (buffer[11] << 8));
    //鼠标按键解码
    out.Mouse_Left_Button  = buffer[12];
    out.Mouse_Right_Button = buffer[13];
    //键盘按键解码
    out.Keyboard = (uint16_t)(buffer[14] | (buffer[15] << 8));
    //最后两字节保留原始值
    out.Aux_Raw = (uint16_t)(buffer[16] | (buffer[17] << 8));
    return true;
}

static void DT7_Rx_Callback(uint8_t *buffer,uint16_t length)
{
    Struct_DT7_Data received = {};
    if (!DT7_Decode_Frame(buffer, length, received))
    {
        return;
    }
    //记录时间标记有效
    received.Last_Rx_Time_Us = Sys_Get_Micros();
    received.Valid = 1U;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    dt7_data = received;

    __set_PRIMASK(primask);

}

void DT7_Init()
{
    //清空数据
    dt7_data = {};
    //使能串口3的接收回调
    UART_Init(&huart3, DT7_Rx_Callback);
}

bool DT7_Get_Snapshot(Struct_DT7_Data *out)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    *out = dt7_data;

    __set_PRIMASK(primask);

    if (out->Valid == 0 || Sys_Get_Micros() -  out->Last_Rx_Time_Us >= DT7_TIMEOUT_US)
    {
        out->Valid = 0U;
        return false;
    }
    return true;
}