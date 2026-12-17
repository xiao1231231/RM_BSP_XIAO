#include "dm4340.h"

//共用数值换算函数
//编码：物理量 → 所处比例 → 协议整数
//解码：协议整数 → 所处比例 → 物理量
//编码
static uint16_t Float_To_Uint(float value,float min_value,float max_value, uint16_t max_raw)
{
    //将命令限制在协议允许的范围内
    if (value < min_value){value = min_value;}
    else if (value > max_value){value = max_value;}
    //计算输入在物理范围中的相对位置，得到 0～1 的比例。
    const float ratio = (value - min_value) / (max_value - min_value);
    //乘整数上限，转换成协议整数
    return (uint16_t )(ratio * (float)max_raw);
}
//解码
static float Uint_To_Float(uint16_t value,float min_value,float max_value,uint16_t max_raw)
{
    const float ratio = (float)value / (float)max_raw;

    return ratio * (max_value - min_value) + min_value;
}




//把调用方传入的配置保存到当前对象
void Class_DM4340::Init(const Struct_DM4340_Config &config)
{
    Config = config;
}

//生成使能报文，给外层函数发送
void Class_DM4340::Encode_Command(uint8_t command, Struct_DM4340_Frame &frame) const
{
    frame.Id = Config.Motor_Id;
    frame.Length = 8U;
    for (uint8_t i = 0U; i < 7U; ++i)
    {
        frame.Data[i] = 0xFFU;
    }
    frame.Data[7] = command;
}
//使能
void Class_DM4340::Encode_Enable(
    Struct_DM4340_Frame &frame) const
{
    Encode_Command(0xFCU, frame);
}
//失能
void Class_DM4340::Encode_Disable(
    Struct_DM4340_Frame &frame) const
{
    Encode_Command(0xFDU, frame);
}
//清错
void Class_DM4340::Encode_Clear_Error(
    Struct_DM4340_Frame &frame) const
{
    Encode_Command(0xFBU, frame);
}




// 将目标位置、目标角速度、Kp、Kd 和前馈扭矩编码为 8 字节的 MIT 控制帧数据。
// 位置占 16 位，其余四个字段各占 12 位。下标 [高位:低位] 表示编码后整数的位范围。
// Data[0]  目标位置[15:8]
// Data[1]  目标位置[7:0]
// Data[2]  目标角速度[11:4]
// Data[3]  高 4 位存目标角速度[3:0]，低 4 位存 Kp[11:8]
// Data[4]  Kp[7:0]
// Data[5]  Kd[11:4]
// Data[6]  高 4 位存 Kd[3:0]，低 4 位存前馈扭矩[11:8]
// Data[7]  前馈扭矩[7:0]
bool Class_DM4340::Encode_MIT(const Struct_DM4340_MIT_Command &command,Struct_DM4340_Frame &frame) const
{
    //1,将五个物理量转化为协议整数
    const uint16_t position_raw = Float_To_Uint(command.Position_Rad,-Config.P_Max,Config.P_Max,65535U);
    const uint16_t velocity_raw = Float_To_Uint(command.Velocity_Radps,-Config.V_Max, Config.V_Max, 4095U);
    const uint16_t kp_raw = Float_To_Uint(command.K_P, 0.0f, 500.0f, 4095U);
    const uint16_t kd_raw = Float_To_Uint(command.K_D, 0.0f, 5.0f, 4095U);
    const uint16_t torque_raw = Float_To_Uint(command.Torque_Nm,-Config.T_Max, Config.T_Max, 4095U);
    //2. 避免普通控制数据形成特殊命令
    if (position_raw == 0xFFFFU && velocity_raw == 0x0FFFU && kp_raw == 0x0FFFU && kd_raw == 0x0FFFU && torque_raw >= 0x0FFBU && torque_raw <= 0x0FFEU)
    {
        return false;
    }
    //3. 填写 CAN ID 和数据长度
    frame.Id = Config.Motor_Id;
    frame.Length = 8U;
    // 4. 按协议排列八个字节
    frame.Data[0] = (uint8_t)(position_raw >> 8);
    frame.Data[1] = (uint8_t)position_raw;
    frame.Data[2] = (uint8_t)(velocity_raw >> 4);
    frame.Data[3] = (uint8_t)(((velocity_raw & 0x0FU) << 4) | (kp_raw >> 8));
    frame.Data[4] = (uint8_t)kp_raw;
    frame.Data[5] = (uint8_t)(kd_raw >> 4);
    frame.Data[6] = (uint8_t)(((kd_raw & 0x0FU) << 4) | (torque_raw >> 8));
    frame.Data[7] = (uint8_t)torque_raw;
    return true;
}


//Data[0]            高 4 位是状态，低 4 位是电机编号
//Data[1]            位置高 8 位
//Data[2]            位置低 8 位
//Data[3]            速度高 8 位
//Data[4]            高 4 位是速度低位，低 4 位是扭矩高位
//Data[5]            扭矩低 8 位
//Data[6]            MOS 温度
//Data[7]            电机内部温度
//反馈报文解码
bool Class_DM4340::Decode_Feedback(const Struct_DM4340_Frame &frame,Struct_DM4340_Measure &measure) const
{
    // 识别是否为当前电机的完整反馈帧
    if (frame.Id != Config.Feedback_Id ||frame.Length != 8U ||(frame.Data[0] & 0x0FU) != Config.Motor_Id)
    {
        return false;
    }
    // 拼回三个协议整数
    const uint16_t position_raw = (uint16_t)((frame.Data[1] << 8) | frame.Data[2]);
    const uint16_t velocity_raw = (uint16_t)((frame.Data[3] << 4) | (frame.Data[4] >> 4));
    const uint16_t torque_raw = (uint16_t)(((frame.Data[4] & 0x0FU) << 8) | frame.Data[5]);
    // 换算成物理量
    measure.Position_Rad = Uint_To_Float(position_raw, -Config.P_Max, Config.P_Max, 65535U);
    measure.Velocity_Radps = Uint_To_Float(velocity_raw, -Config.V_Max, Config.V_Max, 4095U);
    measure.Torque_Nm = Uint_To_Float(torque_raw, -Config.T_Max, Config.T_Max, 4095U);
    // 提取状态和温度
    measure.State = frame.Data[0] >> 4;
    measure.Temperature_Mos = frame.Data[6];
    measure.Temperature_Rotor = frame.Data[7];

    return true;
}
