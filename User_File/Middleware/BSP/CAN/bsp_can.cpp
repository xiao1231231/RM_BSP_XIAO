#include "bsp_can.h"
#include "string.h"

//接收注册记录,仅在本文件内使用
struct Struct_CAN_Device
{
    //接收者所在的CAN总线
    CAN_HandleTypeDef *CAN_Handler;

    //关注的标准报文ID
    uint32_t Rx_ID;

    //注册者的对象地址
    void *Context;

    //收到匹配报文后的调用函数
    void (*Callback)(void *context, uint8_t *data, uint16_t length);
};

//保存全部接收注册记录
static Struct_CAN_Device can_devices[CAN_DEVICE_MAX] = {};

//当前已经注册的记录数量
static volatile uint32_t can_device_count = 0;

//两条 CAN 的合计统计,对应头文件中的声明
volatile uint32_t can_tx_submit_count = 0U;
volatile uint32_t can_tx_complete_count = 0U;
volatile uint32_t can_tx_drop_count = 0U;
volatile uint32_t can_tx_arbitration_lost_count = 0U;
volatile uint32_t can_tx_error_count = 0U;
volatile uint32_t can_rx_overrun_count = 0U;
volatile uint32_t can_bus_off_count = 0U;
volatile uint32_t can_last_lec = 0U;

//上一次巡检时，两条总线是否处于 bus-off 状态
//下标 0 对应 CAN1，下标 1 对应 CAN2
static bool can_in_bus_off[2] = {};

//初始化CAN和过滤器，硬件决定哪些保温可以进入接收FIFO，这里先全部放行，后面由软件检查帧类型，再按总线和ID分发
bool CAN_Init(CAN_HandleTypeDef *hcan)
{
    CAN_FilterTypeDef filter = {};
    //掩码模式，采用32位过滤器
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    //掩码全零：硬件先接收所有报文
    filter.FilterIdHigh = 0U;
    filter.FilterIdLow = 0U;
    filter.FilterMaskIdHigh = 0U;
    filter.FilterMaskIdLow = 0U;
    //接收报文放入FIFO0
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    //CAN1使用第 0 组，CAN2 使用第 14 组
    filter.FilterBank = (hcan->Instance == CAN1) ? 0U : 14U;
    //从第 14 组开始分配给 CAN2
    filter.SlaveStartFilterBank = 14U;

    filter.FilterActivation = ENABLE;

    if (HAL_CAN_ConfigFilter(hcan, &filter) != HAL_OK)
    {
        return false;
    }
    // 启动 CAN
    if (HAL_CAN_Start(hcan) != HAL_OK)
    {
        return false;
    }
    // 开启接收、接收溢出和发送邮箱事件通知
    if (HAL_CAN_ActivateNotification(hcan,CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN | CAN_IT_TX_MAILBOX_EMPTY) != HAL_OK)
    {
        // 通知开启失败，停止刚启动的 CAN
        (void)HAL_CAN_Stop(hcan);
        return false;
    }
    return true;
}

bool CAN_Register_Device(CAN_HandleTypeDef *hcan, uint32_t rx_id, void *context, void (*callback)(void *context, uint8_t *data, uint16_t length))
{
    if (can_device_count >= CAN_DEVICE_MAX)
    {
        return false;
    }


    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    //占下一个空位
    Struct_CAN_Device &device = can_devices[can_device_count];
    //保存接收者信息
    device.CAN_Handler = hcan;
    device.Rx_ID = rx_id;
    device.Context = context;
    device.Callback = callback;

    //设备+1
    can_device_count++;

    __set_PRIMASK(primask);

    return true;
}

void BSP_CAN_RxFifo0Callback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef header = {};
    //header表示ID、帧类型、数据长度等信息
    uint8_t data[8] = {};

    //如果FIFO0中还有报文就继续取
    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0)
    {
        //取出一帧，分别保存报文头和数据
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) != HAL_OK)
        {
            return;
        }
        //只处理标准数据帧
        if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA)
        {
            continue;
        }
        //遍历接收注册表
        for (uint32_t i = 0U; i < can_device_count; i++)
        {
            const Struct_CAN_Device &device = can_devices[i];
            //总线和报文 ID 都匹配，才交给这个接收者
            if (device.CAN_Handler->Instance == hcan->Instance && device.Rx_ID == header.StdId)
            {
                device.Callback(device.Context, data, header.DLC);
            }
        }
    }
}

bool CAN_Transmit(CAN_HandleTypeDef *hcan,uint32_t tx_id,const uint8_t *data,uint8_t length)
{
    // 当前接口支持 1～8 字节
    if (length == 0U || length > 8U)
    {
        return false;
    }
    CAN_TxHeaderTypeDef header = {};
    header.StdId = tx_id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = length;
    header.TransmitGlobalTime = DISABLE;

    // 准备完整的 8 字节缓冲区
    uint8_t buffer[8] = {};
    memcpy(buffer, data, length);
    bool submitted = false;
    uint32_t mailbox = 0U;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0U)
    {
        // 邮箱已满，本次不提交
        can_tx_drop_count++;
    }
    else if (HAL_CAN_AddTxMessage(hcan, &header, buffer, &mailbox) == HAL_OK)
    {
        // 成功提交到硬件邮箱
        can_tx_submit_count++;
        submitted = true;
    }

    __set_PRIMASK(primask);

    return submitted;
}

void BSP_CAN_TxCompleteCallback(CAN_HandleTypeDef *hcan)
{
    // 当前统计两条 CAN 的合计，不区分总线
    (void)hcan;
    can_tx_complete_count++;
}

void BSP_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    const uint32_t errors = HAL_CAN_GetError(hcan);

    // 下标 0、1、2 分别对应三个发送邮箱
    static const uint32_t arbitration_errors[3] = {HAL_CAN_ERROR_TX_ALST0,HAL_CAN_ERROR_TX_ALST1,HAL_CAN_ERROR_TX_ALST2};
    static const uint32_t transmit_errors[3] = {HAL_CAN_ERROR_TX_TERR0,HAL_CAN_ERROR_TX_TERR1,HAL_CAN_ERROR_TX_TERR2};

    for (uint32_t i = 0U; i < 3U; i++)
    {
        if ((errors & arbitration_errors[i]) != 0U)
        {
            can_tx_arbitration_lost_count++;
        }
        if ((errors & transmit_errors[i]) != 0U)
        {
            can_tx_error_count++;
        }
        // 清除这个邮箱已经统计过的软件错误标志
        hcan->ErrorCode &= ~(arbitration_errors[i] | transmit_errors[i]);
    }

    if ((errors & HAL_CAN_ERROR_RX_FOV0) != 0U)
    {
        can_rx_overrun_count++;
    }

    //清除已经统计过的这一个软件错误标志
    hcan->ErrorCode &= ~HAL_CAN_ERROR_RX_FOV0;
}

void BSP_CAN_Service_PeriodElapsedCallback(CAN_HandleTypeDef *hcan)
{
    // 下标 0 对应 CAN1，下标 1 对应 CAN2
    const uint32_t bus_index = (hcan->Instance == CAN1) ? 0U : 1U;
    // 读取当前硬件状态
    const uint32_t esr = hcan->Instance->ESR;
    const bool bus_off_now = (esr & CAN_ESR_BOFF) != 0U;
    // 上次正常、本次 bus-off，才增加一次计数
    if (bus_off_now && !can_in_bus_off[bus_index])
    {
        can_bus_off_count++;
    }
    // 保存本次状态，供下一次巡检比较
    can_in_bus_off[bus_index] = bus_off_now;

    // 取出 ESR 中的最近错误码
    const uint32_t lec =(esr & CAN_ESR_LEC) >> CAN_ESR_LEC_Pos;

    // 只记录实际的总线错误，保留最近一次观察到的错误码
    if (lec >= 1U && lec <= 6U)
    {
        can_last_lec = lec;
    }
}