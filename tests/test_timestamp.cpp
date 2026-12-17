#include "sys_timestamp.h"
#include "main.h"
#include <cmath>
#include <cstdio>

Host_DWT host_dwt;
Host_CoreDebug host_debug;
uint32_t host_primask = 0U;
uint32_t SystemCoreClock = 168000000U;
extern "C" int Timestamp_C_Check(void);

static void init(uint32_t frequency)
{
    SystemCoreClock = frequency;
    host_dwt = {};
    host_dwt.CTRL = 0x80U;
    host_debug.DEMCR = 0x20U;
    host_primask = 0U;
    host_dwt.CYCCNT.value = 123U;
    Sys_Timestamp_Init();
    assert(host_dwt.CYCCNT.value == 0U);
    assert(host_dwt.CTRL == (0x80U | DWT_CTRL_CYCCNTENA_Msk));
    assert(host_debug.DEMCR == (0x20U | CoreDebug_DEMCR_TRCENA_Msk));
    assert(Sys_Get_Cycle() == 0U && Sys_Get_Micros() == 0U);
}
static void near(float actual, float expected)
{
    assert(std::fabs(actual - expected) < 1e-8f);
}
static void elapsed_checks(uint32_t frequency)
{
    init(frequency);
    auto &counter = host_dwt.CYCCNT;
    const uint32_t cycles_per_us = frequency / 1000000U;
    counter.value = cycles_per_us - 1U;
    assert(Sys_Get_Micros() == 0U);
    counter.value = cycles_per_us;
    assert(Sys_Get_Micros() == 1U);
    counter.value = 2U * cycles_per_us - 1U;
    assert(Sys_Get_Micros() == 1U);
    counter.value = 2U * cycles_per_us;
    assert(Sys_Get_Micros() == 2U); // 不足一微秒的周期没有被逐次丢弃。

    uint32_t first = 0U;
    uint32_t second = frequency / 2000U;
    counter.value = frequency / 1000U;
    near(Sys_Get_DeltaTime(&first), 0.001f);
    near(Sys_Get_DeltaTime(&second), 0.0005f);
    counter.value = frequency / 500U;
    near(Sys_Get_DeltaTime(&first), 0.001f);
    near(Sys_Get_DeltaTime(&second), 0.001f);
    assert(first == counter.value && second == counter.value);
    assert(Sys_Get_Micros() == 2000U); // 时间差调用不修改绝对时间累计状态。

    first = 0xFFFFFFF0U;
    counter.value = 0x10U;
    near(Sys_Get_DeltaTime(&first), 32.0f / static_cast<float>(frequency));
    assert(first == 0x10U);

    init(frequency);
    for (uint64_t lap = 1U; lap <= 3U; ++lap) {
        counter.value = 0xFFFFFFF0U;
        (void)Sys_Get_Micros();
        counter.value = 0x10U;
        const uint64_t expected_cycles = lap * (1ULL << 32) + 0x10U;
        assert(Sys_Get_Micros() == expected_cycles / cycles_per_us);
    }
    counter.require_irq_disabled = true;
    host_primask = 0U;
    (void)Sys_Get_Micros();
    assert(host_primask == 0U);
    host_primask = 1U;
    (void)Sys_Get_Micros();
    assert(host_primask == 1U);
    host_primask = 0U;
    counter.require_irq_disabled = false;
}

static void delay_check(uint32_t start, bool seconds)
{
    init(168000000U);
    auto &counter = host_dwt.CYCCNT;
    counter.value = start;
    counter.step = 168U;
    counter.reads = 0U;
    if (seconds) Sys_Delay_S(0.002f);
    else Sys_Delay_US(500.0f);
    const uint32_t elapsed = counter.last_read - start;
    const uint32_t requested = seconds ? 336000U : 84000U;
    assert(elapsed >= requested && elapsed <= requested + counter.step);
    assert(host_primask == 0U);
}

int main()
{
    elapsed_checks(168000000U);
    elapsed_checks(84000000U); // 确认换算使用初始化读取的主频。
    delay_check(0U, false);
    delay_check(0xFFFFFF00U, false);
    delay_check(0xFFFF0000U, true);
    init(168000000U);
    Sys_Delay_US(0.0f);
    Sys_Delay_S(0.0f);
    assert(Timestamp_C_Check() == 1);
    std::puts("PASS: timestamp initialization/frequency conversion, independent deltas, fractional cycles, repeated wraps, IRQ restoration, real busy-wait exit conditions and C/C++ linkage");
}
