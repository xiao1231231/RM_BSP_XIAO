#include "dji6020.h"
//6020的电流控制
void Class_DJI6020::Init(const Struct_DJI6020_Config &config)
{
    Config = config;
}

// 反馈 ID：0x204 + 电机编号
uint16_t Class_DJI6020::Get_Feedback_Id() const
{
    return 0x204U + Config.Motor_Id;
}

// 电流模式：1～4 号使用 0x1FE，5～7 号使用 0x2FE
uint16_t Class_DJI6020::Get_Control_Id() const
{
    if (Config.Motor_Id <= 4U)
    {
        return 0x1FEU;
    }

    return 0x2FEU;
}

uint8_t Class_DJI6020::Get_Control_Slot() const
{
    return (Config.Motor_Id - 1U) % 4U;
}

bool Class_DJI6020::Decode_Feedback(const Struct_DJI6020_Frame &frame,Struct_DJI6020_Measure &measure) const
{
    // 识别当前电机的完整反馈帧
    if (frame.Id != Get_Feedback_Id() || frame.Length != 8U)
    {
        return false;
    }
    //把两个字节拼成一个完整的编码器数值
    const uint16_t ecd = (uint16_t)((frame.Data[0] << 8) | frame.Data[1]);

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

//和 3508 一样，都是限幅、转换成整数，再拆成高低字节
void Class_DJI6020::Encode_Current_Group(const float currents[4],Struct_DJI6020_Frame &frame) const
{
    frame.Id = Get_Control_Id();
    frame.Length = 8U;
    for (uint8_t i = 0U; i < 4U; ++i)
    {
        float current = currents[i];

        if (current > 16384.0f)
        {
            current = 16384.0f;
        }
        else if (current < -16384.0f)
        {
            current = -16384.0f;
        }

        const int16_t current_raw = (int16_t)current;
        const uint16_t raw = (uint16_t)current_raw;

        frame.Data[i * 2U] = (uint8_t)(raw >> 8);
        frame.Data[i * 2U + 1U] = (uint8_t)raw;
    }
    // 第二组只有 5、6、7 号，最后一个槽位填零
    if (frame.Id == 0x2FEU)
    {
        frame.Data[6] = 0U;
        frame.Data[7] = 0U;
    }
}