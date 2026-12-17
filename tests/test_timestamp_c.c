// 由 C 编译器编译，并与真实 C++ 时间戳实现链接。
#include "sys_timestamp.h"
int Timestamp_C_Check(void)
{
    Sys_Timestamp_Init();
    uint32_t last = Sys_Get_Cycle();
    if (Sys_Get_DeltaTime(&last) != 0.0f) return 0;
    if (Sys_Get_Micros() != 0U) return 0;
    Sys_Delay_US(0.0f);
    Sys_Delay_S(0.0f);
    return 1;
}
