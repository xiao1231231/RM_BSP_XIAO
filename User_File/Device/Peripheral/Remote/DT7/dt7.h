#ifndef DT7_H
#define DT7_H

#include "stdint.h"
#include "stdbool.h"


//一帧DBUS数据的字节数
#define DT7_FRAME_LENGTH 18
//摇杆原始数据的中心值
//原始值范围是364~1684
//后面利用原始值减去中心值就可以得到-660~+660的范围
#define DT7_CHANNEL_CENTER 1024
//摇杆的超限保护范围，防止意外情况
#define DT7_CHANNEL_LIMIT 660
//超时保护，0.1s内未收到合法的数据帧就判断数据失效
#define DT7_TIMEOUT_US 100000
//拨杆的位置标志位
// 拨到上是1，拨到下是2，拨到中间是3
#define DT7_SWITCH_UP     1
#define DT7_SWITCH_DOWN   2
#define DT7_SWITCH_MIDDLE 3

struct Struct_DT7_Data
{
    //四个摇杆通道的数组
    int16_t Channel[4];
    //左拨杆和右拨杆的位置变量 拨到上是1，拨到下是2，拨到中间是3
    uint8_t Switch_Left;
    uint8_t Switch_Right;
    //鼠标左键和右键的标志位   松开为0   按下为1
    uint8_t Mouse_Left_Button;
    uint8_t Mouse_Right_Button;
    //鼠标的三个轴（z轴是滚轮）
    int16_t Mouse_X;
    int16_t Mouse_Y;
    int16_t Mouse_Z;
    //键盘按键标志位
    uint16_t Keyboard;
    //报文的最后两个字节
    uint16_t Aux_Raw;

    //上一帧合法数据的接受时间时间，单位us
    uint64_t Last_Rx_Time_Us;
    //快照有效标志位
    uint8_t Valid;
};

//初始化
void DT7_Init();

//复制最近一帧数据，返回是否有效
bool DT7_Get_Snapshot(Struct_DT7_Data *out);

#endif

