#ifndef ALG_SMC_H
#define ALG_SMC_H

#include <stdint.h>

//         输入                      含义                 旋转机构采用的单位
//        error              目标位置-实际位置                 rad
//      error_rate           目标速度-实际速度                rad/s
//   target_acceleration     目标速度的变化率                 rad/s²
// 直线机构可使用 m、m/s、m/s²；改用其他单位时，相关参数也要按新单位重新确定。
// 输出 u：单位由 J 的换算约定决定，限幅为 [-Out_Max, Out_Max]。
// 正输出应使被控位置沿正方向加速。
// 应用层负责角度跨零、单位统一和执行器方向换算。
// 算法不读取传感器、不获取时间、不发送电机控制指令。

struct Struct_SMC_Config
{
    // 滑模面位置误差权重，单位 1/s，要求 > 0
    float C = 0.0f;
    // 线性趋近增益，单位 1/s，要求 >= 0
    float K = 0.0f;
    // 切换项强度 Epsilon，单位 rad/s²，要求 >= 0；
    float Epsilon = 0.0f;
    // 边界层半宽，单位 rad/s，要求 > 0
    float Phi = 0.0f;
    // 加速度到控制指令的换算系数，单位为输出单位/(rad/s²)，要求 > 0
    float J = 0.0f;
    // 近零线性段半宽，单位 rad，要求 > 0
    float Linear_Threshold = 0.0f;
    // 输出幅值上限，与控制输出同单位，要求 > 0
    float Out_Max = 0.0f;
    // 幂指数的分母，要求 > 0
    uint16_t P = 0U;
    // 幂指数的分子，要求 > 0
    uint16_t Q = 0U;
};

class Class_SMC
{
public:
    // 声明供应用层调用的函数
    void Init(const Struct_SMC_Config &config);
    //初始化状态查询接口
    bool Is_Initialized() const
    {
        return Initialize;
    }

    //接收本次计算所需的数据
    //error：位置误差     error_rate：速度误差     target_acceleration：参考轨迹的加速度
    float Calculate(float error,float error_rate,float target_acceleration = 0.0f) const;



private:
    Struct_SMC_Config Config = {};
    bool Initialize = false;
};

#endif // ALG_SMC_H
