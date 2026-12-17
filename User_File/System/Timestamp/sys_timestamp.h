#ifndef SYS_TIMESTAMP_H
#define SYS_TIMESTAMP_H

#include "stdint.h"

#ifdef __cplusplus
extern "C" {
#endif

//初始化DWT和时间累计状态，系统时钟配置后调用一次
void Sys_Timestamp_Init(void);

//获取当前32位CPU周期计数
uint32_t Sys_Get_Cycle(void);

//计算经过的时间(单位s),并且更新调用方的周期记录
float Sys_Get_DeltaTime(uint32_t *last_cycle);

//获取初始化以来的时间（单位us）
uint64_t Sys_Get_Micros(void);

//忙等延时(单位us)(阻塞式)
void Sys_Delay_US(float us);

//忙等延时(单位s)（阻塞式）
void Sys_Delay_S(float s);

#ifdef __cplusplus
}
#endif


#endif

