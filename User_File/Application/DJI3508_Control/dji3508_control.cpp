#include "dji3508_control.h"
#include "sys_timestamp.h"
#include "can.h"

static const Struct_DJI3508_Motor_Config Motor_Configs[] =
{
    {
        &hcan1, {1U}, 19.2f,
        {38.0f, 15.0f, 0.0f, 0.001f, 16384.0f, 16384.0f}
    },
    {
        &hcan1, {2U}, 19.2f,
        {25.0f, 16.0f, 0.0f, 0.001f, 16384.0f, 16384.0f}
    },
    {
        &hcan1, {3U}, 19.2f,
        {20.0f, 13.0f, 0.0f, 0.001f, 16384.0f, 16384.0f}
    },
    {
        &hcan1, {4U}, 19.2f,
        {20.0f, 15.0f, 0.0f, 0.001f, 16384.0f, 16384.0f}
    }
};
// 根据配置表计算电机数量
static const uint32_t Motor_Count = sizeof(Motor_Configs) / sizeof(Motor_Configs[0]);

// 每台电机拥有独立的控制对象
static Class_DJI3508_Control Motors[Motor_Count];


//初始化，初始化后默认使用速度模式
bool Class_DJI3508_Control::Init(const Struct_DJI3508_Motor_Config &config)
{
    // 保存当前电机的完整配置
    Config = config;
    // 初始化协议对象
    Protocol.Init(Config.Device);
    // 初始化速度 PID，并清除历史数据
    Speed_PID.Init(Config.PID);
    Speed_PID.Reset();
    // 清空反馈快照
    Feedback = {};
    Control_Mode = DJI3508_CONTROL_SPEED;
    Target_Speed_Rpm = 0.0f;
    Target_Current = 0.0f;
    // 注册当前电机的反馈接收
    return CAN_Register_Device(Config.CAN_Handler,Protocol.Get_Feedback_Id(),this,CAN_Rx_Callback);
}

//解码，输出轴换算，跨零累计和整帧提交
void Class_DJI3508_Control::CAN_Rx_Callback(void *context,uint8_t *data,uint16_t length)
{
    if (length != 8U)
    {
        return;
    }
    // 找回当前电机的控制对象
    Class_DJI3508_Control *motor = (Class_DJI3508_Control *)context;

    Struct_DJI3508_Frame frame;
    frame.Id = motor->Protocol.Get_Feedback_Id();
    frame.Length = length;

    for (uint8_t i = 0U; i < 8U; ++i)
    {
        frame.Data[i] = data[i];
    }

    // 从上一帧开始，保留累计位置
    Struct_DJI3508_Feedback feedback = motor->Feedback;
    const uint16_t previous_ecd = feedback.Raw.Ecd;
    if (!motor->Protocol.Decode_Feedback(frame, feedback.Raw))
    {
        return;
    }
    // 换算输出轴速度
    feedback.Speed_Rpm = (float)feedback.Raw.Rotor_Speed_Rpm / motor->Config.Gear_Ratio;
    // 首帧只建立编码器基准，后续反馈累计位置
    if (feedback.Received)
    {
        int32_t delta = (int32_t)feedback.Raw.Ecd - (int32_t)previous_ecd;
        //处理编码器经过 8191/0 时产生的跳变
        if (delta > 4096)
        {
            delta -= 8192;
        }
        else if (delta < -4096)
        {
            delta += 8192;
        }
        constexpr float rad_per_count = 2.0f * 3.1415926f / 8192.0f;
        feedback.Position_Rad += (float)delta * rad_per_count / motor->Config.Gear_Ratio;
    }
    feedback.Last_Rx_Time_Us = Sys_Get_Micros();
    feedback.Received = true;


    // CAN 接收中断是该反馈对象的唯一写入者
    feedback.Sequence = motor->Feedback.Sequence + 1U;
    motor->Feedback = feedback;


}

//任务读取反馈时，CAN 接收中断可能更新 Feedback。因此复制期间短暂屏蔽中断，保证取得的原始数据、累计位置和时间戳属于同一帧。
bool Class_DJI3508_Control::Get_Feedback_Snapshot(Struct_DJI3508_Feedback &out) const
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    out = Feedback;

    __set_PRIMASK(primask);

    return out.Received;
}

void Class_DJI3508_Control::Set_Speed_Target_Rpm(float rpm)
{
    Control_Mode = DJI3508_CONTROL_SPEED;
    Target_Speed_Rpm = rpm;
    Target_Current = 0.0f;
}

void Class_DJI3508_Control::Set_Current_Target(float current)
{
    Control_Mode = DJI3508_CONTROL_CURRENT;
    Target_Current = current;
    Target_Speed_Rpm = 0.0f;

    // 直接电流控制期间，清除速度 PID 的历史
    Speed_PID.Reset();
}

float Class_DJI3508_Control::Calculate_Current()
{
    Struct_DJI3508_Feedback feedback;
    // 没收到有效反馈，或最近一帧超过 5 ms
    if (!Get_Feedback_Snapshot(feedback) || Sys_Get_Micros() - feedback.Last_Rx_Time_Us > 5000ULL)
    {
        Speed_PID.Reset();
        return 0.0f;
    }
    if (Control_Mode == DJI3508_CONTROL_SPEED)
    {
        return Speed_PID.Calculate(Target_Speed_Rpm,feedback.Speed_Rpm);
    }
    return Target_Current;
}

bool DJI_M3508_Init()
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

void DJI_M3508_Set_Speed_Rpm(CAN_HandleTypeDef *hcan,uint8_t motor_id,float rpm)
{
    for (uint32_t i = 0U; i < Motor_Count; ++i)
    {
        if (Motor_Configs[i].CAN_Handler == hcan && Motor_Configs[i].Device.Motor_Id == motor_id)
        {
            Motors[i].Set_Speed_Target_Rpm(rpm);
        }
    }
}

void DJI_M3508_Set_Current(CAN_HandleTypeDef *hcan,uint8_t motor_id,float current)
{
    for (uint32_t i = 0U; i < Motor_Count; ++i)
    {
        if (Motor_Configs[i].CAN_Handler == hcan && Motor_Configs[i].Device.Motor_Id == motor_id)
        {
            Motors[i].Set_Current_Target(current);
        }
    }
}

bool DJI_M3508_Get_Feedback(CAN_HandleTypeDef *hcan,uint8_t motor_id,Struct_DJI3508_Feedback &out)
{
    for (uint32_t i = 0U; i < Motor_Count; ++i)
    {
        if (Motor_Configs[i].CAN_Handler == hcan && Motor_Configs[i].Device.Motor_Id == motor_id)
        {
            return Motors[i].Get_Feedback_Snapshot(out);
        }
    }

    return false;
}

const Class_DJI3508 &Class_DJI3508_Control::Get_Protocol() const
{
    return Protocol;
}

//以当前配置的CAN1 上 1～4 号电机为例
//1，外层循环先找到 1 号，确定当前组是 CAN1、`0x200`。
//2，内层循环计算四台电机的电流，分别填入槽位 0～3，并标记为已归组。
//3，打包后提交一帧 0x200。
//4，外层继续走到其他三台时，发现已经归组，直接跳过。
//每台电机每拍计算一次电流，同一控制组每拍提交一帧
bool DJI_M3508_Update()
{
    bool all_submitted = true;
    // 记录本轮已经归组的电机，每次调用重新清零
    bool grouped[Motor_Count] = {};
    for (uint32_t i = 0U; i < Motor_Count; ++i)
    {
        if (grouped[i])
        {
            continue;
        }

        CAN_HandleTypeDef *hcan = Motor_Configs[i].CAN_Handler;
        const Class_DJI3508 &protocol = Motors[i].Get_Protocol();
        const uint16_t control_id = protocol.Get_Control_Id();

        // 当前组四个槽位的电流，空槽位保持零
        float currents[4] = {};

        // 收集同 CAN、同控制帧 ID 的电机
        for (uint32_t j = i; j < Motor_Count; ++j)
        {
            const Class_DJI3508 &other = Motors[j].Get_Protocol();

            if (Motor_Configs[j].CAN_Handler == hcan && other.Get_Control_Id() == control_id)
            {
                const uint8_t slot = other.Get_Control_Slot();
                currents[slot] = Motors[j].Calculate_Current();
                grouped[j] = true;
            }
        }
        // 将当前组打包，并提交到对应 CAN
        Struct_DJI3508_Frame frame;
        protocol.Encode_Current_Group(currents, frame);

        if (!CAN_Transmit(hcan, frame.Id, frame.Data, frame.Length))
        {
            all_submitted = false;
        }
    }
    return all_submitted;
}