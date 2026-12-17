#ifndef DM4310_H
#define DM4310_H

#include <stdint.h>

struct Struct_DM4310_Config
{
    //电机接受控制指令使用的can id
    uint8_t Motor_Id = 0U;
    //电机发送反馈使用的can Id
    uint16_t Feedback_Id = 0U;
    //位置编码范围为[-P_Max,P_Max],单位rad
    float P_Max = 0.0f;
    //速度编码范围为[-V_Max,V_Max],单位rad/s
    float V_Max = 0.0f;
    //扭矩编码范围为[-T_Max,T_max],单位N·m
    float T_Max = 0.0f;

};
//定义can发送的数据帧结构体
struct Struct_DM4310_Frame
{
    //can报文标识符
    uint16_t Id = 0U;
    //有效数据字节数，本次MIT协议使用8字节
    uint8_t Length = 8U;
    //报文数据区
    uint8_t Data[8] = {};
};
//定义MIT发送的控制命令的结构体
struct Struct_DM4310_MIT_Command
{
    //目标位置:单位rad
    float Position_Rad = 0.0f;
    //目标角速度，单位rad/s
    float Velocity_Radps = 0.0f;
    //电机内部的位置增益，范围0~500
    float K_P = 0.0f;
    //电机内部的速度阻尼增益，范围0~5
    float K_D = 0.0f;
    //前馈扭矩，单位N·m
    float Torque_Nm = 0.0f;
};


//定义电机反馈回来的信息的数据结构体
struct Struct_DM4310_Measure
{
    //实际位置，单位rad
    float Position_Rad = 0.0f;
    //实际角速度，单位rad/s
    float Velocity_Radps = 0.0f;
    //电机的实际扭矩，单位N·m
    float Torque_Nm = 0.0f;
    //电机上报的状态码
    uint8_t State = 0U;
    //驱动器MOS温度，单位℃
    uint8_t Temperature_Mos = 0U;
    //电机内部温度，单位℃
    uint8_t Temperature_Rotor = 0U;
};

class Class_DM4310
{
public:
    //初始化当前电机的协议配置
    void Init(const Struct_DM4310_Config &config);

    //生成使能报文，交给外层发送
    void Encode_Enable(Struct_DM4310_Frame &frame) const;
    //生成失能报文，交给外层发送
    void Encode_Disable(Struct_DM4310_Frame &frame) const;
    //生成清错报文，交给外层发送
    void Encode_Clear_Error(Struct_DM4310_Frame &frame) const;
    //MIT 命令编码接口
    // 将物理量命令转换为 CAN 数据帧
    // 成功返回 true；与特殊命令冲突时返回 false
    bool Encode_MIT(const Struct_DM4310_MIT_Command &command, Struct_DM4310_Frame &Frame) const;
    //电机反馈解码
    // 识别并解析当前电机的反馈，成功返回 true
    bool Decode_Feedback(const Struct_DM4310_Frame &frame,Struct_DM4310_Measure &measure) const;

private:
    Struct_DM4310_Config Config = {};
    //统一三种状态（使能，失能，清错）放进一个私有函数，避免重复写三遍
    void Encode_Command(uint8_t command,Struct_DM4310_Frame &frame) const;
};


#endif

