#ifndef TIMESTAMP_HOST_MAIN_H
#define TIMESTAMP_HOST_MAIN_H
#include <stdint.h>
#include <cassert>

extern uint32_t host_primask;
extern uint32_t SystemCoreClock;

// 可控硬件替身：读取时按指定步长递增，用于运行真实忙等循环。
struct Host_Counter {
    uint32_t value = 0U;
    uint32_t step = 0U;
    uint32_t last_read = 0U;
    unsigned reads = 0U;
    bool require_irq_disabled = false;
    operator uint32_t()
    {
        assert(++reads < 10000U && "delay loop failed to terminate");
        if (require_irq_disabled) assert(host_primask == 1U);
        last_read = value;
        value += step;
        return last_read;
    }
    Host_Counter &operator=(uint32_t next)
    {
        value = next;
        return *this;
    }
};
struct Host_DWT {
    uint32_t CTRL = 0U;
    Host_Counter CYCCNT;
};
struct Host_CoreDebug { uint32_t DEMCR = 0U; };
extern Host_DWT host_dwt;
extern Host_CoreDebug host_debug;
#define DWT (&host_dwt)
#define CoreDebug (&host_debug)
#define CoreDebug_DEMCR_TRCENA_Msk (1UL << 24)
#define DWT_CTRL_CYCCNTENA_Msk 1UL
inline uint32_t __get_PRIMASK() { return host_primask; }
inline void __disable_irq() { host_primask = 1U; }
inline void __set_PRIMASK(uint32_t value) { host_primask = value; }
#endif
