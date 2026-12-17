#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "stdint.h"
#include "stdbool.h"
#include "stm32f4xx_hal.h"

// CAN1、CAN2两路CAN最多注册的can设备接收者数量
#define CAN_DEVICE_MAX 32

//配置接收过滤器，启动can，并开启所需通知
bool CAN_Init(CAN_HandleTypeDef *hcan);

//注册指定总线，指定ID的接收者
bool CAN_Register_Device(CAN_HandleTypeDef *hcan, uint32_t rx_id, void *context, void (*callback)(void *context, uint8_t *data, uint16_t length));

//提交一帧标准数据帧；邮箱满或提交失败时就返回false
//hcan使用哪条can    tx_id发送报文，支持0~0x7FF        data待发送的数据      length数据长度
bool CAN_Transmit(CAN_HandleTypeDef *hcan, uint32_t tx_id, const uint8_t *data, uint8_t length);

//接收FIFO0中的报文，并分发给已注册的接收者
void BSP_CAN_RxFifo0Callback(CAN_HandleTypeDef *hcan);

//处理一帧发送完成的时间
void BSP_CAN_TxCompleteCallback(CAN_HandleTypeDef *hcan);

//处理CAN错误时间
void BSP_CAN_ErrorCallback(CAN_HandleTypeDef *hcan);

//周期检查总线状态，由系统服务任务调用
void BSP_CAN_Service_PeriodElapsedCallback(CAN_HandleTypeDef *hcan);

//成功提交到邮箱的帧数
extern volatile uint32_t can_tx_submit_count;

//硬件确认发送完成的帧数
extern volatile uint32_t can_tx_complete_count;

//邮箱满导致本次未提交的次数
extern volatile uint32_t can_tx_drop_count;

//发送仲裁失败次数
extern volatile uint32_t can_tx_arbitration_lost_count;


//发送错误次数
extern volatile uint32_t can_tx_error_count;

//接收 FIFO0 溢出次数
extern volatile uint32_t can_rx_overrun_count;

//巡检观察到进入 bus-off 状态的次数
extern volatile uint32_t can_bus_off_count;

//最近观察到的非零 LEC 错误码
extern volatile uint32_t can_last_lec;

#endif
