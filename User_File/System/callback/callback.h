#ifndef SYSTEM_CALLBACK_H
#define SYSTEM_CALLBACK_H

#include <stdint.h>
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

//由imu通过SPI_Init()注册
void SPI1_Callback(uint8_t *Tx_Buffer, uint8_t *Rx_Buffer, uint16_t Tx_Length, uint16_t Rx_Length, GPIO_TypeDef *CS_Port, uint16_t CS_Pin);

//由 System_Init() 注册，供接收链路调试
void USART6_Frame_Callback(uint8_t *Buffer, uint16_t Length);
void USB_Frame_Callback(uint8_t *Buffer, uint16_t Length);

extern volatile uint32_t usart6_frame_count;
extern volatile uint32_t usb_frame_count;


#ifdef __cplusplus
}
#endif

#endif
