#ifndef DJI6020_H
#define DJI6020_H
#include <stdint.h>

// 单台 GM6020 的协议配置，采用电流模式
struct Struct_DJI6020_Config
{
    //电调编号（1~7）
    uint8_t Motor_Id = 1U;
};

//can报文
struct Struct_DJI6020_Frame
{
    //CAN标准帧ID
    uint16_t Id = 0U;
    //有效数据长度
    uint8_t Length = 8U;
    //数据区
    uint8_t Data[8] = {};
};


//从反馈报文中解析出的原始测量值
struct Struct_DJI6020_Measure
{
    //转子单圈编码器值，范围0~8191
    uint16_t Ecd = 0U;
    //转子速度。单位rpm
    int16_t Rotor_Speed_Rpm = 0;
    //反馈电流的原始值
    int16_t Current_Raw = 0;
    //电调温度
    uint8_t Temperature = 0U;
};

class Class_DJI6020
{
public:
    //初始化电调编号
    void Init(const Struct_DJI6020_Config &config);
    //当前电机的反馈CAN ID
    uint16_t Get_Feedback_Id() const;
    //当前电机所属控制组的CAN ID
    uint16_t Get_Control_Id() const;
    // 当前电机在控制组中的槽位，范围 0～3
    //槽位就是这台电机的电流指令，在一帧报文里占哪个位置。
    //6020 的控制帧有 8 个字节，每台电机的电流指令占 2 个字节，因此一帧可以放四台电机的指令。
    uint8_t Get_Control_Slot() const;
    //识别并解析当前电机的反馈
    bool Decode_Feedback(const Struct_DJI6020_Frame &frame,Struct_DJI6020_Measure &measure) const;
    // 将同组四路原始电流指令打包成一帧
    void Encode_Current_Group(const float currents[4],Struct_DJI6020_Frame &frame) const;
private:
    Struct_DJI6020_Config Config = {};

};
#endif