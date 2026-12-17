#include "key.h"
#include "main.h"
#include "cmsis_os2.h"
//按键PA0 上拉输入，按下是低电平
static inline bool Key_Is_Pressed(void)
{
    return HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET;
}

static bool     s_Raw_Last = false;         /* 上一拍的原始电平 */
static uint32_t s_Raw_Stable_Since = 0U;    /* 原始电平最近一次变化的时刻 */
static bool     s_Stable_Pressed = false;   /* 消抖后的稳定状态 */
static uint32_t s_Pressed_Since = 0U;       /* 确认按下的时刻（长按计时起点） */
static bool     s_LongPress_Fired = false;  /* 本次按住是否已触发过 */
static volatile bool s_LongPress_Event = false;

void Key_Init(void)
{
    //不需要写东西，为了在system_init里面的格式对其所以写个这个
    //单纯为了好看
}

void Key_Service(void)
{
    const bool raw = Key_Is_Pressed();
    const uint32_t now_ms = osKernelGetTickCount();

    if (raw != s_Raw_Last)
    {
        /* 原始电平变了：重新起算稳定窗口（机械抖动的每一跳都刷新它） */
        s_Raw_Last = raw;
        s_Raw_Stable_Since = now_ms;
        return;
    }
    if (now_ms - s_Raw_Stable_Since < KEY_DEBOUNCE_MS)
    {
        return;                             /* 电平还没稳够消抖时间 */
    }

    if (raw != s_Stable_Pressed)
    {
        /* 确认一次状态切换 */
        s_Stable_Pressed = raw;
        if (raw)
        {
            s_Pressed_Since = now_ms;       /* 按下沿：长按计时开始 */
            s_LongPress_Fired = false;
        }
        return;
    }

    if (s_Stable_Pressed && !s_LongPress_Fired &&
        now_ms - s_Pressed_Since >= KEY_LONG_PRESS_MS)
    {
        s_LongPress_Fired = true;           /* 按住不放不重复触发 */
        s_LongPress_Event = true;
    }
}

bool Key_Get_LongPress(void)
{
    const bool event = s_LongPress_Event;
    s_LongPress_Event = false;
    return event;
}
