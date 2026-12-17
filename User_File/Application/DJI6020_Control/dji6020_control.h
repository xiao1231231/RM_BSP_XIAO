#ifndef DJI6020_CONTROL_H
#define DJI6020_CONTROL_H

#include "bsp_can.h"
#include "dji6020.h"
#include "alg_pid.h"

// 一台 GM6020 电流模式的完整控制配置
struct Struct_DJI6020_Motor_Config
{
    // 当前电机挂载的 CAN
    CAN_HandleTypeDef *CAN_Handler = nullptr;

    // 电调编号
    Struct_DJI6020_Config Device = {};

    // GM6020 输出轴与转子直接连接，减速比为 1
    float Gear_Ratio = 1.0f;

    // 当前电机的速度 PID 参数
    Struct_PID_Config PID = {};
};

// 一帧完整反馈，包含原始数据、输出轴数据和接收信息
struct Struct_DJI6020_Feedback
{
    // 协议解析出的原始测量值
    Struct_DJI6020_Measure Raw = {};
    // 输出轴累计位置，单位 rad，首次反馈作为零点
    float Position_Rad = 0.0f;
    // 输出轴速度，单位 rpm
    float Speed_Rpm = 0.0f;
    // 最近一帧有效反馈的接收时刻，单位 us
    uint64_t Last_Rx_Time_Us = 0U;
    // 有效反馈帧计数
    uint32_t Sequence = 0U;
    // 是否收到过有效反馈
    bool Received = false;
};

enum Enum_DJI6020_Control_Mode : uint8_t
{
    DJI6020_CONTROL_SPEED = 0, // 主控速度 PID 计算电流
    DJI6020_CONTROL_CURRENT    // 使用外部给定的电流
};

class Class_DJI6020_Control
{
public:
    //保存配置，初始化协议和 PID，并注册 CAN 接收
    bool Init(const Struct_DJI6020_Motor_Config &config);
    //获取整帧反馈快照，返回是否收到过有效反馈
    bool Get_Feedback_Snapshot(Struct_DJI6020_Feedback &out) const;
    // 设置输出轴目标速度，单位 rpm
    void Set_Speed_Target_Rpm(float rpm);
    // 设置原始电流指令
    void Set_Current_Target(float current);
    // 计算本拍原始电流指令
    float Calculate_Current();
    // 获取当前电机协议对象的只读引用
    //分组发送时，需要取得每台电机的控制帧 ID、槽位，并调用协议编码函数，所以定义一个协议访问接口
    const Class_DJI6020 &Get_Protocol() const;
private:
    //当前电机的完整配置
    Struct_DJI6020_Motor_Config Config = {};
    //当前电机自己的协议对象
    Class_DJI6020 Protocol;
    //当前电机自己的速度 PID
    Class_PID Speed_PID;
    //最近一帧完整反馈
    Struct_DJI6020_Feedback Feedback = {};
    //CAN 接收回调，context 用来找回对应的控制对象
    static void CAN_Rx_Callback(void *context,uint8_t *data,uint16_t length);
    // 当前控制模式
    Enum_DJI6020_Control_Mode Control_Mode = DJI6020_CONTROL_SPEED;
    // 输出轴目标速度，单位 rpm
    float Target_Speed_Rpm = 0.0f;
    // 直接电流模式的原始电流目标
    float Target_Current = 0.0f;
};
// 初始化配置表中的全部 6020，返回是否全部注册成功
bool DJI_GM6020_Init();

// 设置指定 CAN 上指定 6020 的输出轴速度，单位 rpm
void DJI_GM6020_Set_Speed_Rpm(CAN_HandleTypeDef *hcan,uint8_t motor_id,float rpm);

// 设置指定电机的原始电流指令
void DJI_GM6020_Set_Current(CAN_HandleTypeDef *hcan,uint8_t motor_id,float current);
// 获取指定电机的完整反馈快照
bool DJI_GM6020_Get_Feedback(CAN_HandleTypeDef *hcan,uint8_t motor_id,Struct_DJI6020_Feedback &out);
// 更新全部 6020，返回所有控制组是否均提交成功
bool DJI_GM6020_Update();
#endif