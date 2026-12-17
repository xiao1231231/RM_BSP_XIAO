#include "alg_pid.h"
#include <cmath>
//清空计算历史，保留参数配置
void Class_PID::Reset()
{
    Integral_Error = 0.0f;
    Pre_Error = 0.0f;
    Pre_Now = 0.0f;
    Pre_Target = 0.0f;
    Out = 0.0f;
    D_Filter.Reset(0.0f);
}


//初始化一阶低通滤波的参数
void Class_PID::Init(const Struct_PID_Config &config)
{
    float filter_out = 0.0f;

    //原来启用了滤波，当参数改变，并且微分模式未改变时，再次调用init的时候就能保留滤波历史
    if (Config.D_Filter_Cutoff > 0.0f && Config.D_First == config.D_First)
    {
        filter_out = D_Filter.Get_Out();
    }
    Config = config;
    if (Config.D_Filter_Cutoff > 0.0f)
    {
        D_Filter.Init(Config.D_Filter_Cutoff,1.0f / Config.D_T);
        D_Filter.Reset(filter_out);
    }
    else
    {
        D_Filter.Reset(0.0f);
    }
}

float Class_PID::Calculate(float target, float feedback)
{
    float error = target - feedback;
    float abs_error = std::fabs(error);

    //死区处理
    if (abs_error <= Config.Dead_Zone)
    {
        error = 0.0f;
        abs_error = 0;
    }
    else if (error > 0.0f)
    {
        error -= Config.Dead_Zone;
    }
    else
    {
        error += Config.Dead_Zone;
    }
    const float p_out = Config.K_P * error;

    float speed_ratio = 1.0f;
    if (Config.I_Variable_Speed_A != 0.0f || Config.I_Variable_Speed_B != 0.0f)
    {
        if (abs_error >= Config.I_Variable_Speed_B)
        {
            speed_ratio = 0.0f;
        }
        else if (abs_error > Config.I_Variable_Speed_A)
        {
            speed_ratio = (Config.I_Variable_Speed_B - abs_error) / (Config.I_Variable_Speed_B - Config.I_Variable_Speed_A);
        }
    }

    float i_out = 0.0f;
    //判断积分项是否开启
    if (Config.K_I == 0.0f || (Config.I_Separate_Threshold != 0.0f && abs_error >= Config.I_Separate_Threshold))
    {
        Integral_Error = 0.0f;
    }
    else
    {
        Integral_Error += speed_ratio * error * Config.D_T;
        //积分限幅
        if (Config.I_Out_Max != 0.0f)
        {
            const float integral_max = std::fabs(Config.I_Out_Max / Config.K_I);
            if (Integral_Error > integral_max)
            {
                Integral_Error = integral_max;
            }
            else if (Integral_Error < -integral_max)
            {
                Integral_Error = -integral_max;
            }
        }
        //计算输出
        i_out = Config.K_I * Integral_Error;
    }

    float d_delta;
    //判断是普通微分还是微分先行
    if (Config.D_First == PID_D_First_DISABLE)
    {
        //普通微分：本拍误差减去上一拍误差
        d_delta = error - Pre_Error;
    }
    else
    {
        //微分先行：对反馈变化（取负号）
        d_delta = Pre_Now - feedback;
    }
    float d_out;
    //微分项低通滤波
    if (Config.D_Filter_Cutoff >0.0f)
    {
        const float d_rate = d_delta / Config.D_T;
        const float filtered_rate = D_Filter.Calculate(d_rate);
        d_out = Config.K_D * filtered_rate;
    }
    else
    {
        d_out = Config.K_D * d_delta / Config.D_T;
    }

    const float f_out = Config.K_F * (target - Pre_Target);


    Out = p_out + i_out + d_out + f_out;
    //总输出限幅
    if (Config.Out_Max != 0.0f)
    {
        if (Out > Config.Out_Max)
        {
            Out = Config.Out_Max;
        }
        else if (Out < -Config.Out_Max)
        {
            Out = -Config.Out_Max;
        }
    }

    //把本派计算保存为下一拍的历史
    Pre_Error = error;
    Pre_Now = feedback;
    Pre_Target = target;

    return Out;
}