#ifndef ALG_FILTER_IIR_H
#define ALG_FILTER_IIR_H


//一阶低通滤波
//Yk = Yk-1 + α(Xk - Yk-1)
//Xk:本次输入的新样本
//Yk-1:上一次滤波输出
//Yk：本次滤波输出
//α:更新比例，决定输出向新输入靠近多少
class Class_Filter_IIR_First_Order
{
public:
    //对外函数接口

    //配置截止频率和采样频率，单位均为Hz
    void Init(float cutoff_frequency,float sample_frequency);
    //输入本拍样本，返回滤波输出
    float Calculate(float input);
    //将滤波历史设为指定值
    void Reset(float value);
    //只读接口
    float Get_Out() const
    {
        return Out;
    }
private:
    float Alpha = 1.0f;         //α，（暂定为1，系数为1时，公式计算结果等于输入）
    float Out = 0.0f;           //输出成员的初值
    bool Has_Sample = false;    //用于建立滤波历史的数据的标志位，初值为0，尚未建立

};

#endif /* ALG_FILTER_IIR_H */
