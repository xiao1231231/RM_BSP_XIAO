#ifndef DM4340_CONTROL_H
#define DM4340_CONTROL_H

#include "bsp_can.h"
#include "dm4340.h"
#include "alg_pid.h"

//列出两种控制模式，选用主控PID或拓展其他控制算法算扭矩通过MIT报文发送的方式控制，也就是DM4340_CONTROL_SPEED
enum Enum_DM4340_Control_Mode
{
    DM4340_CONTROL_MIT = 0,
    DM4340_CONTROL_SPEED
};


// 一台电机的完整配置
// 一台电机的完整配置
struct Struct_DM4340_Motor_Config
{
    // 当前电机挂载的 CAN
    CAN_HandleTypeDef *CAN_Handler = nullptr;

    // 控制 ID、反馈 ID，以及协议映射范围
    Struct_DM4340_Config Device = {};

    // 当前电机的速度 PID 参数
    Struct_PID_Config PID = {};
};

struct Struct_DM4340_Feedback
{
    //最近一帧有效反馈的测量值
    Struct_DM4340_Measure Measure = {};

    //接收时刻，单位us
    uint64_t Last_Rx_Time_Us = 0U;

    //有效反馈帧计数
    uint32_t Sequence = 0U;

    //是否收到过有效反馈
    bool Received = false;
};

class Class_DM4340_Control
{
public:
    //初始化
    bool Init(const Struct_DM4340_Motor_Config &config);
    //获取反馈快照
    bool Get_Feedback_Snapshot(Struct_DM4340_Feedback &out) const;
    void Set_Speed_Target_Rpm(float rpm);
    void Set_MIT_Target(const Struct_DM4340_MIT_Command &command);
    //执行单台电机的一拍控制，返回can的提交结果
    bool Update();
    //请求失能，并清除原来的控制目标
    void Request_Stop();
    //请求重新使能
    void Request_Enable();
    //请求主动清错
    void Request_Clear_Error();
private:
    //电机保存自己的完整配置
    Struct_DM4340_Motor_Config Config = {};
    //建立独立的协议对象与速度PID
    Class_DM4340 Protocol;
    Class_PID Speed_PID;
    //当前电机反馈快照
    Struct_DM4340_Feedback Feedback = {};
    //控制层对电机的使能或失能
    bool Enable_Requested= false;
    Enum_DM4340_Control_Mode Control_Mode = DM4340_CONTROL_MIT;
    float Target_Speed_Rpm = 0.0f;
    //回调声明
    static void CAN_Rx_Callback(void *context,uint8_t *data,uint16_t length);
    // 直接 MIT 模式使用的目标命令
    Struct_DM4340_MIT_Command Target_MIT = {};
    // 将协议模块生成的数据帧提交给 CAN
    bool Transmit_Frame(const Struct_DM4340_Frame &frame);
    // 首次启动时，处理一次通信丢失故障
    bool Startup_Recovery_Pending = false;
    // 尚未成功提交的主动清错请求
    bool Clear_Error_Requested = false;
};

// 按配置表初始化全部 DM4340，各台使用自己的 CAN
bool DM4340_Motor_Init();

// 设置指定 CAN 上指定控制 ID 电机的目标速度，单位 rpm
void DM4340_Motor_Set_Speed_Rpm(CAN_HandleTypeDef *hcan, uint8_t motor_id, float rpm);
// 找到指定电机并保存MIT目标
void DM4340_Motor_Set_MIT(CAN_HandleTypeDef *hcan, uint8_t motor_id,const Struct_DM4340_MIT_Command &command);
// 更新全部电机；全部 CAN 提交成功才返回 true
bool DM4340_Motor_Update();
//请求指定电机失能
void DM4340_Motor_Stop(CAN_HandleTypeDef *hcan, uint8_t motor_id);
//请求指定电机重新使能
void DM4340_Motor_Enable(CAN_HandleTypeDef *hcan, uint8_t motor_id);
// 请求指定电机提交清错命令
void DM4340_Motor_Clear_Error(CAN_HandleTypeDef *hcan, uint8_t motor_id);
//找到指定电机并获取反馈，收到有效反馈才返回true
bool DM4340_Motor_Get_Feedback(CAN_HandleTypeDef *hcan, uint8_t motor_id,Struct_DM4340_Feedback &out);

#endif