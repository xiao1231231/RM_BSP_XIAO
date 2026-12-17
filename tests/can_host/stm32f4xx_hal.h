#ifndef CAN_HOST_HAL_H
#define CAN_HOST_HAL_H

#include <stdint.h>

struct CAN_TypeDef { uint32_t ESR; };
extern CAN_TypeDef host_can1, host_can2;
#define CAN1 (&host_can1)
#define CAN2 (&host_can2)
struct CAN_HandleTypeDef { CAN_TypeDef *Instance; uint32_t ErrorCode; };
struct CAN_FilterTypeDef {
    uint32_t FilterIdHigh, FilterIdLow, FilterMaskIdHigh, FilterMaskIdLow;
    uint32_t FilterFIFOAssignment, FilterBank, FilterMode, FilterScale;
    uint32_t FilterActivation, SlaveStartFilterBank;
};
struct CAN_TxHeaderTypeDef {
    uint32_t StdId, ExtId, IDE, RTR, DLC, TransmitGlobalTime;
};
struct CAN_RxHeaderTypeDef {
    uint32_t StdId, ExtId, IDE, RTR, DLC, Timestamp, FilterMatchIndex;
};
enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT };

#define ENABLE 1U
#define DISABLE 0U
#define CAN_FILTERMODE_IDMASK 0U
#define CAN_FILTERSCALE_32BIT 1U
#define CAN_RX_FIFO0 0U
#define CAN_ID_STD 0U
#define CAN_ID_EXT 4U
#define CAN_RTR_DATA 0U
#define CAN_RTR_REMOTE 2U
#define CAN_IT_TX_MAILBOX_EMPTY 0x1U
#define CAN_IT_RX_FIFO0_MSG_PENDING 0x2U
#define CAN_IT_RX_FIFO0_OVERRUN 0x8U
#define HAL_CAN_ERROR_RX_FOV0 0x200U
#define HAL_CAN_ERROR_TX_ALST0 0x800U
#define HAL_CAN_ERROR_TX_TERR0 0x1000U
#define HAL_CAN_ERROR_TX_ALST1 0x2000U
#define HAL_CAN_ERROR_TX_TERR1 0x4000U
#define HAL_CAN_ERROR_TX_ALST2 0x8000U
#define HAL_CAN_ERROR_TX_TERR2 0x10000U
#define CAN_ESR_BOFF 0x4U
#define CAN_ESR_LEC 0x70U
#define CAN_ESR_LEC_Pos 4U

extern uint32_t host_primask, host_irq_disable_count;
inline uint32_t __get_PRIMASK() { return host_primask; }
inline void __disable_irq() { host_primask = 1U; ++host_irq_disable_count; }
inline void __set_PRIMASK(uint32_t value) { host_primask = value; }

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *, const CAN_FilterTypeDef *);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *, uint32_t);
uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *, uint32_t,
                                      CAN_RxHeaderTypeDef *, uint8_t *);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *, const CAN_TxHeaderTypeDef *,
                                      const uint8_t *, uint32_t *);
uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef *);

#endif
