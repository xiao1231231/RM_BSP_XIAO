#include "callback.h"
#include "bsp_uart.h"
#include "bsp_can.h"
#include "bsp_bmi088.h"
#include "cmsis_os2.h"


// CubeMX 生成的任务句柄只在系统层用于通知转发。
extern "C"
{
    extern osThreadId_t BMI088Handle;
    extern osThreadId_t IMU_ServiceHandle;
}

// 接收回调在中断上下文执行，供调试器观察接收活动。
volatile uint32_t usart6_frame_count = 0U;
volatile uint32_t usb_frame_count = 0U;

void USART6_Frame_Callback(uint8_t *, uint16_t)
{
    ++usart6_frame_count;
}

void USB_Frame_Callback(uint8_t *, uint16_t)
{
    ++usb_frame_count;
}

extern "C"
{
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    BSP_UART_RxEventCallback(huart, size);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    BSP_UART_TxCpltCallback(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    BSP_UART_ErrorCallback(huart);
}
}

extern "C" void SPI1_Callback(uint8_t *Tx_Buffer, uint8_t *Rx_Buffer,uint16_t Tx_Length, uint16_t Rx_Length, GPIO_TypeDef *CS_Port, uint16_t CS_Pin)
{
    (void)Tx_Buffer;
    (void)Rx_Buffer;
    (void)Tx_Length;
    (void)Rx_Length;

    constexpr uint32_t imu_followup_flag = 0x0002U;
    constexpr uint32_t bmi088_samples_queued_flag = 0x0001U;

    const uint8_t events = BSP_BMI088.SPI_RxCpltCallback(CS_Port, CS_Pin);

    const bool needs_followup =
        (events & BMI088_GYRO_SPI_RESULT_FOLLOWUP_REQUIRED) != 0U;

    if (needs_followup && IMU_ServiceHandle != nullptr)
    {
        (void)osThreadFlagsSet(IMU_ServiceHandle, imu_followup_flag);
    }

    const bool samples_queued =
        (events & BMI088_GYRO_SPI_RESULT_SAMPLES_QUEUED) != 0U;

    if (samples_queued && BMI088Handle != nullptr)
    {
        (void)osThreadFlagsSet(BMI088Handle, bmi088_samples_queued_flag);
    }
}



extern "C" void HAL_GPIO_EXTI_Callback(uint16_t interrupt_pin)
{
    const bool is_bmi088_interrupt = interrupt_pin == BMI088_ACCEL_INT_Pin || interrupt_pin == BMI088_GYRO_INT_Pin;
    if (is_bmi088_interrupt)
    {
        BSP_BMI088.EXTI_Flag_Callback(interrupt_pin);
    }
}



extern "C"
{
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    BSP_CAN_RxFifo0Callback(hcan);
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
    BSP_CAN_TxCompleteCallback(hcan);
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
    BSP_CAN_TxCompleteCallback(hcan);
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
    BSP_CAN_TxCompleteCallback(hcan);
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    BSP_CAN_ErrorCallback(hcan);
}
}

