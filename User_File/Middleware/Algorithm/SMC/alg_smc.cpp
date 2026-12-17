#include "alg_smc.h"
#include <cmath>

void Class_SMC::Init(const Struct_SMC_Config &config)
{
    Config = config;
    Initialize = true;
}

float Class_SMC::Calculate(float error,float error_rate,float target_acceleration) const
{
    //准备整形变量
    float shaped_error = error;
    float shaped_slope = 1.0f;
    //计算幂指数
    const float alpha = (float)Config.Q / (float)Config.P;

    //超过线性阈值时，进入幂次段
    const float abs_error = std::abs(error);
    if (abs_error > Config.Linear_Threshold)
    {
        const float ratio = abs_error / Config.Linear_Threshold;   //算比例
        const float power_value = std::pow(ratio, alpha);      //幂次计算
        const float shaped_abs = Config.Linear_Threshold * (1.0f + (power_value - 1.0f) / alpha);//计算整形后的误差大小
        shaped_error = std::copysign(shaped_abs, error);  //恢复误差的符号
        shaped_slope = power_value / ratio;              //计算对应斜率
    }
    //计算滑模S变量值
    const float s = error_rate + Config.C * shaped_error;
    //计算边界饱和函数
    float saturation = s / Config.Phi;
    if (saturation > 1.0f){saturation = 1.0f;}
    else if (saturation < -1.0f){saturation = -1.0f;}
    //计算加速度
    const float acceleration = target_acceleration + Config.C * shaped_slope * error_rate + Config.K * s + Config.Epsilon * saturation;
    //通过J来换算实际的控制输出
    const float control = Config.J * acceleration;
    //输出限幅
    if (control > Config.Out_Max){return Config.Out_Max;}
    if (control < -Config.Out_Max){return -Config.Out_Max;}
    return control;
}