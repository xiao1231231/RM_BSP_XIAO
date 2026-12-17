#include "dji3508.h"
//初始化电调编号
void Class_DJI3508::Init(const Struct_DJI3508_Config &config)
{
    Config = config;
}
// 反馈 ID：0x200 + 电调编号
uint16_t Class_DJI3508::Get_Feedback_Id() const
{
    return 0x200U + Config.Motor_Id;
}
// 1～4 号属于 0x200，5～8 号属于 0x1FF
uint16_t Class_DJI3508::Get_Control_Id() const
{
    if (Config.Motor_Id <= 4U)
    {
        return 0x200U;
    }

    return 0x1FFU;
}

// 将编号映射为组内槽位 0～3
uint8_t Class_DJI3508::Get_Control_Slot() const
{
    return (Config.Motor_Id - 1U) % 4U;
}

//反馈解码
//Data[0]、`Data[1]`                转子编码器值
//Data[2]、`Data[3]`                转子速度，rpm
//Data[4]、`Data[5]`                反馈电流原始值
//Data[6]                          电调温度
//Data[7]                          保留字节
bool Class_DJI3508::Decode_Feedback(const Struct_DJI3508_Frame &frame,Struct_DJI3508_Measure &measure) const
{
    // 识别当前电机的完整反馈帧
    if (frame.Id != Get_Feedback_Id() || frame.Length != 8U)
    {
        return false;
    }
    // 编码器值：高字节在前，低字节在后
    const uint16_t ecd = (uint16_t)((frame.Data[0] << 8) | frame.Data[1]);
    // 编码器有效范围为 0～8191
    if (ecd > 8191U)
    {
        return false;
    }
    measure.Ecd = ecd;
    measure.Rotor_Speed_Rpm = (int16_t)((frame.Data[2] << 8) | frame.Data[3]);
    measure.Current_Raw = (int16_t)((frame.Data[4] << 8) | frame.Data[5]);
    measure.Temperature = frame.Data[6];

    return true;
}

//打包电流发送信息组，一帧包含四台电机的控制电流信息
void Class_DJI3508::Encode_Current_Group(const float currents[4],Struct_DJI3508_Frame &frame) const
{
    frame.Id = Get_Control_Id();
    frame.Length = 8U;
    for (uint8_t i = 0U; i < 4U; ++i)
    {
        float current = currents[i];
        // 限制到协议允许的原始电流指令范围
        if (current > 16384.0f)
        {
            current = 16384.0f;
        }
        else if (current < -16384.0f)
        {
            current = -16384.0f;
        }
        // 去掉小数部分，取得对应的 16 位编码
        const int16_t current_raw = (int16_t)current;
        const uint16_t raw = (uint16_t)current_raw;

        // 每个槽位占两个字节，高字节在前
        frame.Data[i * 2U] = (uint8_t)(raw >> 8);
        frame.Data[i * 2U + 1U] = (uint8_t)raw;

    }
}