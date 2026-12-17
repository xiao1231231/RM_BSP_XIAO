//一阶低通滤波
#include "alg_filter_iir.h"
#include <cmath>
//初始化各个变量
void Class_Filter_IIR_First_Order::Init(float cutoff_frequency,float sample_frequency)
{
    //截至频率最大值取采样频率的一半
    const float max_cutoff = sample_frequency / 2.0f;
    //截止频率限幅
    if (cutoff_frequency > max_cutoff)   {cutoff_frequency = max_cutoff;}
    const float Pi = 3.14159265358979f;
    Alpha = 1.0f - std::exp(-2.0f * Pi * cutoff_frequency / sample_frequency);
    Out = 0;//清空输出为0
    Has_Sample = false; //标记为首样本
}
//公式计算实现一阶低通滤波
float Class_Filter_IIR_First_Order::Calculate(float input)
{
    //首次调用建立初值 以及标记首样本
    if (!Has_Sample)
    {
        Out = input;
        Has_Sample = true;
        return Out;
    }
    Out += Alpha * (input - Out);
    return Out;
}
//把指定的值设置为上一拍的输出，方便下一拍从这里计算
void Class_Filter_IIR_First_Order::Reset(float value)
{
    Out = value;
    Has_Sample = true;   //一定要设置成true，不然又会进入到上面那个Calculate的函数把out又覆盖掉
}


