/**
 * @file    bsp_flash.h
 * @brief   片上 Flash 数据区 —— 用最后一个扇区存掉电不丢的标定数据
 *
 * @note    C 板没有片外 Flash（W25Q64 那类），但 STM32F407 自己的 1MB Flash
 *          支持运行时擦写。标准做法是拿【最后一个扇区】（sector 11，
 *          0x080E0000，128KB）作为数据区，链接脚本需为此预留空间。
 *
 *          F407 只有一个 Flash bank：擦写期间访问该 Flash 会等待操作完成，
 *          中断响应和控制周期会受影响，实际停顿时长需上板测量。
 *            · Save 在任务上下文调用，调用方需允许保存期间控制任务暂停；
 *              标定使用时由调用方保证机构静止，不要求电机失能。
 *            · Load 读取并校验标定数据；Flash 空闲时不涉及擦写操作。
 */

#ifndef BSP_FLASH_H
#define BSP_FLASH_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 标定数据扇区：F407IGH6 的 sector 11（128KB，0x080E0000 ~ 0x080FFFFF） */
#define BSP_FLASH_CAL_SECTOR    FLASH_SECTOR_11
#define BSP_FLASH_CAL_ADDR      0x080E0000U

/**
 * @brief 保存零偏标定到片上 Flash（整扇区擦除 → 按 word 写入 → 写后读校验）
 * @param Gyro_Bias    三轴陀螺零偏（rad/s，语义 = "要从原始值里减掉的量"，即均值原值）
 * @param Temperature  标定时的 IMU 温度（°C），仅作记录
 * @return true = 写入并读回校验一致
 * @note  调用方保证机构静止，并允许同步擦写期间控制任务暂停。
 *        当前标定流程先等待维护批次发送完成，再暂停任务调度和加热；
 *        保存函数本身不改变电机的使能状态。
 */
bool BSP_Flash_Calibration_Save(const float Gyro_Bias[3], float Temperature);

/**
 * @brief 读取零偏标定（魔数 + CRC32 双重校验，任一不过按"无标定"处理）
 * @return true = 读到了有效标定
 * @note  Flash 空闲时可在任务、中断或调度器启动前调用；
 *        若 Flash 正在擦写，读取同样可能等待操作完成。
 */
bool BSP_Flash_Calibration_Load(float Gyro_Bias_out[3], float *Temperature_out);

#ifdef __cplusplus
}
#endif

#endif /* BSP_FLASH_H */
