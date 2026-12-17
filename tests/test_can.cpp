#include "bsp_can.h"
#include <algorithm>
#include <array>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <string>
#include <vector>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "FAIL line " << __LINE__ << ": " #condition "\n"; \
    std::exit(1); } } while (false)

CAN_TypeDef host_can1 = {}, host_can2 = {};
uint32_t host_primask = 0U, host_irq_disable_count = 0U;
static CAN_HandleTypeDef bus1 = {CAN1, 0U}, bus2 = {CAN2, 0U};
static CAN_HandleTypeDef bus1_alias = {CAN1, 0U};
static std::vector<int> actions;
static CAN_FilterTypeDef last_filter = {};
static uint32_t notifications;
static HAL_StatusTypeDef filter_status = HAL_OK, start_status = HAL_OK;
static HAL_StatusTypeDef notify_status = HAL_OK, tx_status = HAL_OK;
static uint32_t free_mailboxes = 3U, tx_calls = 0U, rx_calls = 0U;
static CAN_TxHeaderTypeDef sent_header = {};
static std::array<uint8_t, 8> sent_data;
static CAN_HandleTypeDef *sent_bus;
static bool rx_fail = false;
struct Frame { CAN_RxHeaderTypeDef header; std::array<uint8_t, 8> data; };
static std::deque<Frame> fifo[2];
static size_t bus_index(const CAN_HandleTypeDef *h) { return h->Instance == CAN1 ? 0U : 1U; }

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *, const CAN_FilterTypeDef *f)
{ actions.push_back(1); last_filter = *f; return filter_status; }
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *)
{ actions.push_back(2); return start_status; }
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *)
{ actions.push_back(4); return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *, uint32_t n)
{ actions.push_back(3); notifications = n; return notify_status; }
uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef *h, uint32_t f)
{ CHECK(f == CAN_RX_FIFO0); return static_cast<uint32_t>(fifo[bus_index(h)].size()); }
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h, uint32_t f,
                                      CAN_RxHeaderTypeDef *header, uint8_t *data)
{
    CHECK(f == CAN_RX_FIFO0); ++rx_calls;
    auto &q = fifo[bus_index(h)];
    CHECK(!q.empty());
    if (rx_fail) { return HAL_ERROR; }
    *header = q.front().header;
    std::copy(q.front().data.begin(), q.front().data.end(), data);
    q.pop_front();
    return HAL_OK;
}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *)
{ CHECK(host_primask == 1U); return free_mailboxes; }
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, const CAN_TxHeaderTypeDef *header,
                                      const uint8_t *data, uint32_t *mailbox)
{
    CHECK(host_primask == 1U); CHECK(mailbox != nullptr); ++tx_calls;
    sent_bus = h; sent_header = *header;
    // Like the real F4 HAL, read all eight bytes regardless of DLC.
    std::copy_n(data, 8U, sent_data.begin());
    *mailbox = 2U;
    return tx_status;
}
uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef *h) { return h->ErrorCode; }

static void test_init()
{
    for (auto *h : {&bus1, &bus2}) {
        actions.clear(); CHECK(CAN_Init(h));
        CHECK(actions == std::vector<int>({1, 2, 3}));
        CHECK(last_filter.FilterBank == (h == &bus1 ? 0U : 14U));
        CHECK(last_filter.SlaveStartFilterBank == 14U);
        CHECK(last_filter.FilterFIFOAssignment == CAN_RX_FIFO0);
        CHECK(last_filter.FilterMode == CAN_FILTERMODE_IDMASK);
        CHECK(last_filter.FilterScale == CAN_FILTERSCALE_32BIT);
        CHECK(last_filter.FilterActivation == ENABLE);
        CHECK(last_filter.FilterIdHigh == 0U && last_filter.FilterIdLow == 0U);
        CHECK(last_filter.FilterMaskIdHigh == 0U && last_filter.FilterMaskIdLow == 0U);
        CHECK(notifications == (CAN_IT_TX_MAILBOX_EMPTY |
              CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN));
    }
    actions.clear(); filter_status = HAL_ERROR; CHECK(!CAN_Init(&bus1));
    CHECK(actions == std::vector<int>({1})); filter_status = HAL_OK;
    actions.clear(); start_status = HAL_ERROR; CHECK(!CAN_Init(&bus1));
    CHECK(actions == std::vector<int>({1, 2})); start_status = HAL_OK;
    actions.clear(); notify_status = HAL_ERROR; CHECK(!CAN_Init(&bus1));
    CHECK(actions == std::vector<int>({1, 2, 3, 4}));
}

struct Receiver { unsigned count = 0U; uint16_t length = 0U; std::array<uint8_t, 8> data = {}; };
static void receive(void *context, uint8_t *data, uint16_t length)
{
    auto &out = *static_cast<Receiver *>(context);
    ++out.count; out.length = length;
    std::copy_n(data, length, out.data.begin());
}
static void enqueue(CAN_HandleTypeDef *h, uint32_t id, uint32_t ide = CAN_ID_STD,
                    uint32_t rtr = CAN_RTR_DATA, uint32_t length = 8U)
{
    Frame frame = {};
    frame.header.StdId = id; frame.header.IDE = ide;
    frame.header.RTR = rtr; frame.header.DLC = length;
    frame.data = {1, 2, 3, 4, 5, 6, 7, 8};
    fifo[bus_index(h)].push_back(frame);
}
static void test_receive()
{
    Receiver a, b, duplicate, other;
    CHECK(CAN_Register_Device(&bus1, 0x201U, &a, receive));
    CHECK(host_primask == 0U && host_irq_disable_count == 1U);
    host_primask = 1U;
    CHECK(CAN_Register_Device(&bus2, 0x201U, &b, receive)); CHECK(host_primask == 1U);
    host_primask = 0U;
    CHECK(CAN_Register_Device(&bus1, 0x201U, &duplicate, receive));
    CHECK(CAN_Register_Device(&bus1, 0x202U, &other, receive));
    BSP_CAN_RxFifo0Callback(&bus1); CHECK(rx_calls == 0U);
    enqueue(&bus1, 0x201U, CAN_ID_EXT); enqueue(&bus1, 0x201U, CAN_ID_STD, CAN_RTR_REMOTE);
    enqueue(&bus1, 0x777U); enqueue(&bus1, 0x201U, CAN_ID_STD, CAN_RTR_DATA, 3U);
    enqueue(&bus1, 0x202U); enqueue(&bus2, 0x201U);
    BSP_CAN_RxFifo0Callback(&bus1_alias);
    CHECK(fifo[0].empty() && fifo[1].size() == 1U);
    CHECK(a.count == 1U && duplicate.count == 1U && other.count == 1U && b.count == 0U);
    CHECK(a.length == 3U && a.data[0] == 1U && a.data[2] == 3U);
    BSP_CAN_RxFifo0Callback(&bus2); CHECK(b.count == 1U);
    enqueue(&bus1, 0x201U); rx_fail = true;
    BSP_CAN_RxFifo0Callback(&bus1); CHECK(a.count == 1U && fifo[0].size() == 1U);
    rx_fail = false; BSP_CAN_RxFifo0Callback(&bus1); CHECK(a.count == 2U);
    CHECK(a.data[0] == 1U); // Callback owns its copied data after the BSP returns.
    for (uint32_t i = 4U; i < CAN_DEVICE_MAX; ++i)
        CHECK(CAN_Register_Device(&bus1, 0x300U + i, &other, receive));
    const auto disables = host_irq_disable_count;
    CHECK(!CAN_Register_Device(&bus1, 0x700U, &other, receive));
    CHECK(host_primask == 0U && host_irq_disable_count == disables);
    enqueue(&bus1, 0x201U); BSP_CAN_RxFifo0Callback(&bus1); CHECK(a.count == 3U);
}

static void test_transmit()
{
    const uint8_t data[8] = {10, 20, 30, 40, 50, 60, 70, 80};
    for (uint8_t length = 1U; length <= 8U; ++length) {
        host_primask = length & 1U;
        auto *h = length & 1U ? &bus1 : &bus2;
        CHECK(CAN_Transmit(h, 0x7FFU, data, length));
        CHECK(host_primask == (length & 1U)); CHECK(sent_bus == h);
        CHECK(sent_header.StdId == 0x7FFU && sent_header.IDE == CAN_ID_STD);
        CHECK(sent_header.RTR == CAN_RTR_DATA && sent_header.DLC == length);
        CHECK(sent_header.TransmitGlobalTime == DISABLE);
        for (uint8_t i = 0U; i < 8U; ++i) CHECK(sent_data[i] == (i < length ? data[i] : 0U));
    }
    CHECK(can_tx_submit_count == 8U && can_tx_complete_count == 0U);
    const auto calls = tx_calls;
    for (auto length : {0U, 9U, 255U})
        CHECK(!CAN_Transmit(&bus1, 1U, data, static_cast<uint8_t>(length)));
    CHECK(tx_calls == calls);
    for (auto mask : {0U, 1U}) {
        host_primask = mask; free_mailboxes = 0U;
        CHECK(!CAN_Transmit(&bus1, 1U, data, 8U)); CHECK(host_primask == mask);
        CHECK(tx_calls == calls);
    }
    CHECK(can_tx_drop_count == 2U);
    free_mailboxes = 1U; tx_status = HAL_ERROR; host_primask = 0U;
    CHECK(!CAN_Transmit(&bus1, 1U, data, 8U)); CHECK(host_primask == 0U);
    CHECK(can_tx_submit_count == 8U && can_tx_drop_count == 2U);
    tx_status = HAL_OK; CHECK(CAN_Transmit(&bus1, 0U, data, 1U));
    CHECK(can_tx_submit_count == 9U && can_tx_complete_count == 0U);
    BSP_CAN_TxCompleteCallback(&bus1); BSP_CAN_TxCompleteCallback(&bus2);
    CHECK(can_tx_complete_count == 2U);
}

static void test_errors()
{
    const uint32_t arbitration[] = {HAL_CAN_ERROR_TX_ALST0, HAL_CAN_ERROR_TX_ALST1, HAL_CAN_ERROR_TX_ALST2};
    const uint32_t transmit[] = {HAL_CAN_ERROR_TX_TERR0, HAL_CAN_ERROR_TX_TERR1, HAL_CAN_ERROR_TX_TERR2};
    constexpr uint32_t unrelated = 0x1U;
    for (uint32_t i = 0U; i < 3U; ++i) {
        bus1.ErrorCode = arbitration[i] | transmit[i] | HAL_CAN_ERROR_RX_FOV0 | unrelated;
        BSP_CAN_ErrorCallback(&bus1);
        CHECK(can_tx_arbitration_lost_count == i + 1U && can_tx_error_count == i + 1U);
        CHECK(can_rx_overrun_count == i + 1U && bus1.ErrorCode == unrelated);
        BSP_CAN_ErrorCallback(&bus1); CHECK(can_rx_overrun_count == i + 1U);
        CHECK(can_tx_arbitration_lost_count == i + 1U && can_tx_error_count == i + 1U);
    }
    bus2.ErrorCode = arbitration[0] | arbitration[1] | arbitration[2] |
                     transmit[0] | transmit[1] | transmit[2];
    BSP_CAN_ErrorCallback(&bus2);
    CHECK(can_tx_arbitration_lost_count == 6U && can_tx_error_count == 6U);
    CHECK(bus2.ErrorCode == 0U);
}

static void test_service()
{
    BSP_CAN_Service_PeriodElapsedCallback(&bus1); CHECK(can_bus_off_count == 0U);
    host_can1.ESR = CAN_ESR_BOFF; BSP_CAN_Service_PeriodElapsedCallback(&bus1);
    BSP_CAN_Service_PeriodElapsedCallback(&bus1); CHECK(can_bus_off_count == 1U);
    host_can2.ESR = CAN_ESR_BOFF; BSP_CAN_Service_PeriodElapsedCallback(&bus2);
    CHECK(can_bus_off_count == 2U);
    host_can1.ESR = 0U; BSP_CAN_Service_PeriodElapsedCallback(&bus1);
    host_can1.ESR = CAN_ESR_BOFF; BSP_CAN_Service_PeriodElapsedCallback(&bus1);
    CHECK(can_bus_off_count == 3U);
    host_can1.ESR = 0U;
    for (uint32_t code = 1U; code <= 6U; ++code) {
        host_can1.ESR = (code << CAN_ESR_LEC_Pos) | 0x80000000U;
        BSP_CAN_Service_PeriodElapsedCallback(&bus1); CHECK(can_last_lec == code);
    }
    host_can1.ESR = 0U; BSP_CAN_Service_PeriodElapsedCallback(&bus1); CHECK(can_last_lec == 6U);
    host_can1.ESR = 7U << CAN_ESR_LEC_Pos;
    BSP_CAN_Service_PeriodElapsedCallback(&bus1); CHECK(can_last_lec == 6U);
    host_can2.ESR = 3U << CAN_ESR_LEC_Pos;
    BSP_CAN_Service_PeriodElapsedCallback(&bus2); CHECK(can_last_lec == 3U);
}

int main(int argc, char **argv)
{
    CHECK(argc == 2); const std::string scenario = argv[1];
    if (scenario == "init") test_init();
    else if (scenario == "receive") test_receive();
    else if (scenario == "transmit") test_transmit();
    else if (scenario == "errors") test_errors();
    else if (scenario == "service") test_service();
    else CHECK(false);
    std::cout << "PASS: CAN " << scenario << '\n';
}
