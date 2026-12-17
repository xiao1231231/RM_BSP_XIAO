#include "sys_timestamp.h"
#include "main.h"

//CPU主频，单位Hz
//这里不用define直接定死是可以初始化的时候读取SystemCoreClock然后这样修改时钟或者把这个框架搬动到其他芯片上就能直接读取而不用手动修改
//用于将周期数换算成秒
static uint32_t cpu_freq_hz = 0;

//每微秒对应的CPU周期数
//用于将周期数换算成微秒
static uint32_t cycles_per_us = 0;

//累计经过的CPU周期数
//用 64 位变量保存累计周期数
static uint64_t total_cycles = 0;

//上次进行累计时读到的计数值
//与本次读数相减，得到新增的周期数，再加到累计值中
static uint32_t previous_cycle = 0;

void Sys_Timestamp_Init(void)
{
    //读取当前CPU主频
    cpu_freq_hz = SystemCoreClock;
    //计算每微秒对应多少周期
    cycles_per_us = cpu_freq_hz / 1000000U;
    //开启DWT所需的跟踪功能,相当于使能DWT，这是第一级开关，第二级在下面
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    //清零硬件计数器和软件累计状态
    DWT->CYCCNT = 0;
    total_cycles = 0;
    previous_cycle = 0;
    //启动CPU周期计算，这是使能DWT的第二级开关，这里启动DWT的内部周期计数器
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t Sys_Get_Cycle(void)
{
    return DWT->CYCCNT;
}

float Sys_Get_DeltaTime(uint32_t *last_cycle)
{
    //读取当前周期计算
    const uint32_t now = Sys_Get_Cycle();
    //计算经过的周期数
    //使用无符号减法，可以处理计数器跨零回绕
    const uint32_t delta = now - *last_cycle;
    //保存本次读数，供下一次计算用
    *last_cycle = now;
    //   周期数/每秒周期数  得到经过多少s
    return (float)delta / (float)cpu_freq_hz;
}

uint64_t Sys_Get_Micros(void)
{
    uint64_t snapshot;
    //任务和中断可能同时调用，所以先关闭中断再去读，读取完过后再开启中断
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    const uint32_t now = Sys_Get_Cycle();
    const uint32_t delta = now - previous_cycle;

    total_cycles += delta;
    previous_cycle = now;

    // 取出累计值的副本
    snapshot = total_cycles;

    //开启中断
    __set_PRIMASK(primask);

    //累计周期数换成微秒
    return snapshot / cycles_per_us;
}

void Sys_Delay_US(float us)
{
    //将目标延时换算成CPU周期数
    const uint32_t ticks = (uint32_t)(us * (float)cycles_per_us);
    //保存开始时的计数值
    const uint32_t start = Sys_Get_Cycle();
    //经过的周期数不足就继续死等
    while ((uint32_t)(Sys_Get_Cycle() - start) < ticks){}
}

void Sys_Delay_S(float s)
{
    Sys_Delay_US(s * 1000000.0f);
}