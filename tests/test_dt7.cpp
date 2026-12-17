#include "dt7.h"
#include "bsp_uart.h"
#include "sys_timestamp.h"
#include "usart.h"
#include <array>
#include <cassert>
#include <cstdio>

Host_DWT host_dwt = {};
extern "C" { UART_HandleTypeDef huart3 = {}; }
static uint64_t now_us = 0U;
static UART_Callback callback = nullptr;

uint64_t Sys_Get_Micros() { return now_us; }
void UART_Init(UART_HandleTypeDef *uart, UART_Callback receive)
{
    assert(uart == &huart3);
    callback = receive;
}

using Frame = std::array<uint8_t, 18>;
static void word(Frame &frame, unsigned offset, uint16_t value)
{
    frame[offset] = static_cast<uint8_t>(value);
    frame[offset + 1U] = static_cast<uint8_t>(value >> 8);
}
static Frame pack(std::array<int16_t, 4> channels, uint8_t left = 3U,
                  uint8_t right = 1U)
{
    Frame frame = {};
    // 独立按协议位偏移编码，不复用被测解析表达式。
    for (unsigned i = 0U; i < 4U; ++i) {
        const unsigned raw = channels[i] + 1024;
        for (unsigned bit = 0U; bit < 11U; ++bit) {
            const unsigned offset = i * 11U + bit;
            frame[offset / 8U] |= ((raw >> bit) & 1U) << (offset % 8U);
        }
    }
    frame[5] |= static_cast<uint8_t>((left << 6) | (right << 4));
    return frame;
}
static void receive(Frame frame, uint16_t length = 18U)
{
    callback(frame.data(), length);
    // 模拟回调结束后 BSP 缓冲被复用。
    frame.fill(0xFFU);
}
static Struct_DT7_Data read()
{
    Struct_DT7_Data out;
    assert(DT7_Get_Snapshot(&out) && out.Valid == 1U);
    return out;
}
static void same_payload(const Struct_DT7_Data &a, const Struct_DT7_Data &b)
{
    for (unsigned i = 0U; i < 4U; ++i) assert(a.Channel[i] == b.Channel[i]);
    assert(a.Switch_Left == b.Switch_Left && a.Switch_Right == b.Switch_Right);
    assert(a.Mouse_X == b.Mouse_X && a.Mouse_Y == b.Mouse_Y && a.Mouse_Z == b.Mouse_Z);
    assert(a.Mouse_Left_Button == b.Mouse_Left_Button);
    assert(a.Mouse_Right_Button == b.Mouse_Right_Button);
    assert(a.Keyboard == b.Keyboard && a.Aux_Raw == b.Aux_Raw);
    assert(a.Last_Rx_Time_Us == b.Last_Rx_Time_Us);
}

int main()
{
    DT7_Init();
    assert(callback);
    Struct_DT7_Data out = {};
    assert(!DT7_Get_Snapshot(&out) && out.Valid == 0U);
    const Frame center = {0x00, 0x04, 0x20, 0x00, 0x01, 0xD8,
                          0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    assert(pack({0, 0, 0, 0}) == center);
    receive(center); // 时间戳为零也可以是一帧有效数据。
    out = read();
    assert(out.Last_Rx_Time_Us == 0U && out.Switch_Left == 3U && out.Switch_Right == 1U);
    for (auto value : out.Channel) assert(value == 0);

    for (unsigned channel = 0U; channel < 4U; ++channel) {
        for (int16_t value : {-660, -1, 0, 1, 660}) {
            std::array<int16_t, 4> channels = {};
            channels[channel] = value;
            ++now_us;
            receive(pack(channels));
            out = read();
            for (unsigned i = 0U; i < 4U; ++i) assert(out.Channel[i] == channels[i]);
        }
    }
    for (uint8_t left = 1U; left <= 3U; ++left) {
        for (uint8_t right = 1U; right <= 3U; ++right) {
            receive(pack({0, 0, 0, 0}, left, right));
            out = read();
            assert(out.Switch_Left == left && out.Switch_Right == right);
        }
    }
    Frame mixed = pack({660, -660, 123, -456}, 1U, 2U);
    word(mixed, 6U, 0x8000U);
    word(mixed, 8U, 0x7FFFU);
    word(mixed, 10U, 0xFFFEU);
    mixed[12] = 1U;
    mixed[13] = 0U;
    word(mixed, 14U, 0xABCDU);
    word(mixed, 16U, 0xFEDCU);
    receive(mixed);
    out = read();
    assert(out.Mouse_X == -32768 && out.Mouse_Y == 32767 && out.Mouse_Z == -2);
    assert(out.Mouse_Left_Button == 1U && out.Mouse_Right_Button == 0U);
    assert(out.Keyboard == 0xABCDU && out.Aux_Raw == 0xFEDCU);
    out.Mouse_X = 0;
    assert(read().Mouse_X == -32768); // 调用方修改快照不影响内部数据。
    for (unsigned bit = 0U; bit < 16U; ++bit) {
        Frame keys = center;
        word(keys, 14U, static_cast<uint16_t>(1U << bit));
        receive(keys);
        assert(read().Keyboard == (1U << bit));
    }

    ++now_us;
    receive(mixed);
    const Struct_DT7_Data saved = read();
    for (unsigned channel = 0U; channel < 4U; ++channel) {
        for (int16_t value : {-1024, -661, 661, 1023}) {
            std::array<int16_t, 4> channels = {};
            channels[channel] = value;
            ++now_us;
            receive(pack(channels));
            same_payload(read(), saved);
        }
    }
    for (uint16_t length : {0U, 1U, 17U, 19U, 36U}) {
        ++now_us;
        receive(center, length);
        same_payload(read(), saved);
    }

    now_us = saved.Last_Rx_Time_Us + 99999U;
    same_payload(read(), saved);
    ++now_us;
    assert(!DT7_Get_Snapshot(&out) && out.Valid == 0U);
    same_payload(out, saved);
    ++now_us;
    receive(center);
    out = read();
    assert(out.Last_Rx_Time_Us == now_us && out.Channel[0] == 0);
    now_us = (1ULL << 32) + 17U;
    receive(mixed);
    assert(read().Last_Rx_Time_Us == now_us);
    now_us += 100000U;
    assert(!DT7_Get_Snapshot(&out) && out.Valid == 0U);
    std::puts("PASS: DT7 USART3 binding, channel bit fields/ranges, switches, signed mouse, full keyboard/aux, rejected-frame preservation, snapshot copy, 100 ms timeout/recovery and 64-bit timestamps");
}
