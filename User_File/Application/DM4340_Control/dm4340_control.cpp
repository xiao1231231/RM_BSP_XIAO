#include "dm4340_control.h"
#include "dm4340.h"
#include "alg_pid.h"
#include "sys_timestamp.h"
#include "can.h"
//电机配置表，加新的4340电机只需要在这里加
// 示例配置，接入前请核对总线、控制和反馈 ID、三个映射范围及 PID 参数。
static const Struct_DM4340_Motor_Config Motor_Configs[] =
{
    {
        // 当前电机挂载的 CAN
        &hcan1,

        // Motor_Id、Feedback_Id、P_Max、V_Max、T_Max
        {0x01U, 0x12U, 12.5f, 30.0f, 10.0f},

        // K_P、K_I、K_D、D_T、I_Out_Max、Out_Max
        {0.5f, 0.1f, 0.0f, 0.001f, 10.0f, 10.0f}
    }
};

//计算有多少台
static const uint32_t Motor_Count = sizeof(Motor_Configs) / sizeof(Motor_Configs[0]);

//创建Motor_Count台电机
static Class_DM4340_Control Motors[Motor_Count];

//初始化
bool Class_DM4340_Control::Init(const Struct_DM4340_Motor_Config &config)
{
    Config = config;
    Protocol.Init(Config.Device);
    Speed_PID.Init(Config.PID);
    Speed_PID.Reset();
    Feedback = {};

    //使能标志位，由后面的update发送
    Enable_Requested = true;

    Startup_Recovery_Pending = true;

    Clear_Error_Requested = false;
    //注册can设备
    return CAN_Register_Device(Config.CAN_Handler,Config.Device.Feedback_Id,this,CAN_Rx_Callback);
}

void Class_DM4340_Control::CAN_Rx_Callback(void *context,uint8_t *data,uint16_t length)
{
    if (length != 8U)
    {
        return;
    }
    //找回注册时传入的控制对象
    Class_DM4340_Control *motor = (Class_DM4340_Control *)context;
    Struct_DM4340_Frame frame;
    frame.Id = motor->Config.Device.Feedback_Id;
    frame.Length = 8U;
    for (uint8_t i = 0U; i < 8U; ++i)
    {
        frame.Data[i] = data[i];
    }
    Struct_DM4340_Measure measure;
    //调用协议解码函数，解析失败就结束本次回调
    if (!motor->Protocol.Decode_Feedback(frame,measure))
    {
        return;
    }
    //在局部变量中准备完整反馈
    Struct_DM4340_Feedback feedback;
    feedback.Measure = measure;
    feedback.Last_Rx_Time_Us = Sys_Get_Micros();
    feedback.Received = true;


    feedback.Sequence = motor->Feedback.Sequence + 1U;
    motor->Feedback = feedback;


}


//返回是否接收到反馈快照
bool Class_DM4340_Control::Get_Feedback_Snapshot(Struct_DM4340_Feedback &out) const
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();


    out = Feedback;


    __set_PRIMASK(primask);
    return out.Received;
}



bool DM4340_Motor_Init()
{
    bool all_registered = true;

    for (uint32_t i = 0U; i < Motor_Count; ++i)
    {
        if (!Motors[i].Init(Motor_Configs[i]))
        {
            all_registered = false;
        }
    }

    return all_registered;
}

void Class_DM4340_Control::Set_MIT_Target(const Struct_DM4340_MIT_Command &command)
{
    Control_Mode = DM4340_CONTROL_MIT;
    Target_MIT = command;
    Target_Speed_Rpm = 0.0f;
}

//设置电机速度
void Class_DM4340_Control::Set_Speed_Target_Rpm(float rpm)
{
    Control_Mode = DM4340_CONTROL_SPEED;
    Target_Speed_Rpm = rpm;
}

void DM4340_Motor_Set_Speed_Rpm(
    CAN_HandleTypeDef *hcan, uint8_t motor_id, float rpm)
{
    for (uint32_t i = 0U; i < Motor_Count; ++i)
    {
        if (Motor_Configs[i].CAN_Handler == hcan &&
            Motor_Configs[i].Device.Motor_Id == motor_id)
        {
            Motors[i].Set_Speed_Target_Rpm(rpm);
        }
    }
}

//封装task应用层调用接口，给指定id电机设置MIT
void DM4340_Motor_Set_MIT(CAN_HandleTypeDef *hcan, uint8_t motor_id,const Struct_DM4340_MIT_Command &command)
{
    for (uint32_t i = 0U; i < Motor_Count; ++i)
    {
        if (Motor_Configs[i].CAN_Handler == hcan && Motor_Configs[i].Device.Motor_Id == motor_id)
        {
            Motors[i].Set_MIT_Target(command);
        }
    }
}

bool Class_DM4340_Control::Transmit_Frame(const Struct_DM4340_Frame &frame)
{
    return CAN_Transmit(Config.CAN_Handler,frame.Id,frame.Data,frame.Length);
}

bool Class_DM4340_Control::Update()
{
    Struct_DM4340_Frame frame;
    // 优先处理外部明确提出的清错请求
    if (Clear_Error_Requested)
    {
        Speed_PID.Reset();
        Protocol.Encode_Clear_Error(frame);

        const bool submitted = Transmit_Frame(frame);
        if (submitted)
        {
            Clear_Error_Requested = false;

            // 已主动提交清错，结束首次启动的自动清错机会
            Startup_Recovery_Pending = false;
        }

        return submitted;
    }
    //请求状态清空PID历史
    if (!Enable_Requested)
    {
        Speed_PID.Reset();
        Protocol.Encode_Disable(frame);
        return Transmit_Frame(frame);
    }

    // 取出完整的反馈快照
    Struct_DM4340_Feedback feedback;
    const bool received = Get_Feedback_Snapshot(feedback);


    // 收到过反馈，并且最近一帧没有超过 50 ms
    const bool fresh =received && Sys_Get_Micros() - feedback.Last_Rx_Time_Us <= 50000ULL;

    // 尚无新鲜反馈，或者反馈表明电机处于失能状态
    //要求运行，但反馈已超时，或者电机实际还没使能，所以清空 PID，然后发送使能命令
    if (!fresh || feedback.Measure.State == 0U)
    {
        Speed_PID.Reset();
        Protocol.Encode_Enable(frame);
        return Transmit_Frame(frame);
    }
    //有新鲜反馈，但电机没有处于使能状态
    if (feedback.Measure.State != 1U)
    {
        Speed_PID.Reset();
        //启动故障，恢复
        if (Startup_Recovery_Pending &&feedback.Measure.State == 0x0DU)
        {
            //首次启动遇到通信故障，尝试提交一次清错命令
            Protocol.Encode_Clear_Error(frame);
            const bool submitted = Transmit_Frame(frame);
            if(submitted)
            {
                Startup_Recovery_Pending = false;
            }
            return submitted;
        }
        // 其他故障不自动清除，提交零扭矩命令,比如过温，欠压，过电流，MOS过温，电机线圈过问，通信丢失，过载
        Struct_DM4340_MIT_Command command = {};
        if (!Protocol.Encode_MIT(command, frame))
        {
            return false;
        }

        return Transmit_Frame(frame);

    }
    //收到正常使能反馈，结束首次启动恢复阶段
    Startup_Recovery_Pending = false;

    Struct_DM4340_MIT_Command command = {};
    //判断控制模式是主控上的pid控制还是用达妙的MIT协议控制
    if (Control_Mode == DM4340_CONTROL_SPEED)
    {
        //主控pid控速
        //1,计算rpm转化为rad/s的转换因子，单位rad/s
        constexpr float  radps_per_rpm = 2.0f * 3.1415926f / 60.0f;
        //2,将目标速度换算成rad/s,并且限制在协议允许的范围内
        float target_radps = Target_Speed_Rpm * radps_per_rpm;
        if (target_radps > Config.Device.V_Max)
        {
            target_radps = Config.Device.V_Max;
        }
        else if (target_radps < -Config.Device.V_Max)
        {
            target_radps = -Config.Device.V_Max;
        }
        //3，PID的目标和反馈统一使用rpm
        //把限制后的角速度再转换回来
        const float target_rpm = target_radps /radps_per_rpm;
        //把电机反馈回来的实际角速度转化为多少rpm
        const float feedback_rpm = feedback.Measure.Velocity_Radps / radps_per_rpm;
        //4,调用PID计算出输出扭矩，单位N·m
        command.Torque_Nm = Speed_PID.Calculate(target_rpm,feedback_rpm);
    }
    else
    {
        //MIT协议控制
        command = Target_MIT;
    }
    //将控制命令编码成CAN报文
    if (!Protocol.Encode_MIT(command,frame))
    {
        return false;
    }
    return Transmit_Frame(frame);
}

bool DM4340_Motor_Update()
{
    bool all_submitted = true;
    for(uint32_t i = 0U; i < Motor_Count; ++i)
    {
        if (!Motors[i].Update())
        {
            all_submitted = false;
        }
    }
    return all_submitted;
}
//失能请求
void Class_DM4340_Control::Request_Stop()
{
    Enable_Requested = false;
    Clear_Error_Requested = false;
    Target_Speed_Rpm = 0.0f;
    Target_MIT = {};
}

//使能请求
void Class_DM4340_Control::Request_Enable()
{
    Enable_Requested = true;
}
//清错请求
void Class_DM4340_Control::Request_Clear_Error()
{
    Clear_Error_Requested = true;
}
//失能指定电机
void DM4340_Motor_Stop(CAN_HandleTypeDef *hcan, uint8_t motor_id)
{
    for (uint32_t i = 0U; i < Motor_Count; ++i)
    {
        if (Motor_Configs[i].CAN_Handler == hcan && Motor_Configs[i].Device.Motor_Id == motor_id)
        {
            Motors[i].Request_Stop();
        }
    }
}

//使能指定电机
void DM4340_Motor_Enable(CAN_HandleTypeDef *hcan, uint8_t motor_id)
{
    for (uint32_t i = 0U; i < Motor_Count; ++i)
    {
        if (Motor_Configs[i].CAN_Handler == hcan && Motor_Configs[i].Device.Motor_Id == motor_id)
        {
            Motors[i].Request_Enable();
        }
    }
}
//清错指定电机
void DM4340_Motor_Clear_Error(CAN_HandleTypeDef *hcan, uint8_t motor_id)
{
    for (uint32_t i = 0U; i < Motor_Count; ++i)
    {
        if (Motor_Configs[i].CAN_Handler == hcan && Motor_Configs[i].Device.Motor_Id == motor_id)
        {
            Motors[i].Request_Clear_Error();
        }
    }
}

//获取指定电机的反馈
bool DM4340_Motor_Get_Feedback(CAN_HandleTypeDef *hcan, uint8_t motor_id,Struct_DM4340_Feedback &out)
{
    for (uint32_t i = 0U; i < Motor_Count;++i)
    {
        if (Motor_Configs[i].CAN_Handler == hcan && Motor_Configs[i].Device.Motor_Id == motor_id)
        {
            return Motors[i].Get_Feedback_Snapshot(out);
        }
    }
    return false;
}
