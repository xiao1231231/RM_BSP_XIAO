#ifndef ALG_PID_H
#define ALG_PID_H

#include "alg_filter_iir.h"

enum Enum_PID_D_First
{
    PID_D_First_DISABLE = 0,
    PID_D_First_ENABLE
};

struct Struct_PID_Config
{
    //比例增益
    float K_P = 0.0f;
    //积分增益
    float K_I = 0.0f;
    //微分增益
    float K_D = 0.0f;
    //计算周期，单位s，要求>0
    float D_T = 0.001f;
    //积分项输出限幅(0为不限制)
    float I_Out_Max = 0.0f;
    //总输出限幅（0为不限制）
    float Out_Max = 0.0f;
    //误差死区宽度，与目标值，反馈值同单位(0为关闭)
    float Dead_Zone= 0.0f;
    //每拍目标增量前馈增益（0为关闭）
    //根据目标变化产生额外输出
    //Fk = Kf(Rk-Rk-1)
    //Rk是本拍目标，Rk-1是上一拍目标
    //例如目标从10变成12，K_F = 2
    //本拍前馈输出就是2（12-10）=4
    float K_F = 0.0f;


    //变速积分
    //A和B同时为零表示关闭变速积分
    //误差小于A 积分累计比例就是％100
    //误差大于B 就关闭积分
    //误差大于A小于B就使用线性比例计算
    //ratio = (B-|e|) / (B-A)
    //累计积分 += ratio × e × Dt
    //作用在误差大的时候关机积分项，等待误差小的时候再开始积分
    //变速积分内段阈值，与误差同单位
    float I_Variable_Speed_A = 0.0f;
    //变速积分外段阈值，注意0<=A<B
    float I_Variable_Speed_B =0.0f;
    //比例为零时，已有积分仍然保留

    // 积分分离阈值，与误差同单位；零表示关闭
    //启用后，当误差幅值达到或超过 I_Separate_Threshold，就清空累计积分；回到阈值以内后重新累积
    float I_Separate_Threshold = 0.0f;

    //微分先行：关闭时对误差求微分，开启时对反馈求微分
    //普通微分使用误差变化率           Dk = Kd（ek - ek-1）/DT
    //微分先行使用反馈变化率，并带负号   Dk = -Kd（xk -xk-1）/DT
    Enum_PID_D_First D_First = PID_D_First_DISABLE;

    //D项低通截至频率，单位HZ；零表示关闭滤波
    //D项滤波则用于平滑计算出来的微分速率
    float D_Filter_Cutoff = 0.0f;
};

class Class_PID
{
public:
    //初始化各个参数变量
    void Init(const Struct_PID_Config &config);
    //输入本派目标和反馈，返回控制输出
    float Calculate(float target,float feedback);
    //清空计算历史，保留参数配置
    void Reset();
private:
    Struct_PID_Config Config = {};
    float Integral_Error = 0.0f;          //累计误差，用于积分项
    float Pre_Error = 0.0f;               //上一拍处理后的误差，用于普通微分
    float Pre_Now = 0.0f;                 //上一拍反馈，用于微分先行
    float Pre_Target = 0.0f;              //上一排目标，用于目标增量前馈
    float Out = 0.0f;                     //最近一次控制输出
    Class_Filter_IIR_First_Order D_Filter;//当前PID的D项滤波器及其历史
};

#endif

