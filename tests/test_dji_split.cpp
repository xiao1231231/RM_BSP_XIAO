// 编译真实协议、控制和 PID；只替换 CAN、时间及 CMSIS 边界。
#include "dji3508_control.h"
#include "dji6020_control.h"
#include "can.h"
#include "sys_timestamp.h"

#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

extern "C" {
CAN_HandleTypeDef hcan1 = {reinterpret_cast<void *>(1)};
CAN_HandleTypeDef hcan2 = {reinterpret_cast<void *>(2)};
}
Host_DWT host_dwt = {};
static uint64_t now_us = 100U;
static unsigned registration_attempts = 0U;
static bool fail_registration = false;
static bool fail_next_send = false;

struct Receiver {
    CAN_HandleTypeDef *bus;
    uint32_t id;
    void *context;
    void (*callback)(void *, uint8_t *, uint16_t);
};
struct Sent {
    CAN_HandleTypeDef *bus;
    uint32_t id;
    std::array<uint8_t, 8> bytes;
};
static std::vector<Receiver> receivers;
static std::vector<Sent> frames;

uint64_t Sys_Get_Micros() { return now_us; }

bool CAN_Register_Device(CAN_HandleTypeDef *bus, uint32_t id, void *context,
                         void (*callback)(void *, uint8_t *, uint16_t))
{
    const unsigned attempt = registration_attempts++;
    if (fail_registration && attempt == 1U) return false;
    for (const auto &rx : receivers)
        if (rx.bus == bus && rx.id == id) return false;
    receivers.push_back({bus, id, context, callback});
    return true;
}

bool CAN_Transmit(CAN_HandleTypeDef *bus, uint32_t id,
                  const uint8_t *data, uint8_t length)
{
    assert(length == 8U);
    Sent frame = {bus, id, {}};
    for (unsigned i = 0U; i < 8U; ++i) frame.bytes[i] = data[i];
    frames.push_back(frame);
    if (fail_next_send) {
        fail_next_send = false;
        return false;
    }
    return true;
}

static void receive(CAN_HandleTypeDef *bus, uint16_t id, uint16_t ecd,
                    int16_t rpm = 0, uint16_t length = 8U)
{
    const uint16_t raw_rpm = static_cast<uint16_t>(rpm);
    uint8_t bytes[8] = {static_cast<uint8_t>(ecd >> 8), static_cast<uint8_t>(ecd),
        static_cast<uint8_t>(raw_rpm >> 8), static_cast<uint8_t>(raw_rpm),
        0xFF, 0x9C, 35, 0};
    for (const auto &rx : receivers) {
        if (rx.bus == bus && rx.id == id) {
            rx.callback(rx.context, bytes, length);
            return;
        }
    }
    assert(false && "receiver missing");
}

static void near(float actual, float expected)
{
    assert(std::fabs(actual - expected) < 0.0001f);
}

template<class Control, class Config, class Feedback>
static void instance_checks(float gear)
{
    receivers.clear();
    Config config;
    config.CAN_Handler = &hcan1;
    config.Device.Motor_Id = 1U;
    config.Gear_Ratio = gear;
    config.PID = {2.0f, 1000.0f, 0.0f, 0.001f, 16384.0f, 16384.0f};
    Control first, second;
    assert(first.Init(config));
    config.CAN_Handler = &hcan2;
    config.PID.K_P = 7.0f;
    assert(second.Init(config));
    Feedback feedback;
    assert(!first.Get_Feedback_Snapshot(feedback));
    first.Set_Current_Target(123.0f);
    near(first.Calculate_Current(), 0.0f);

    const uint16_t id = first.Get_Protocol().Get_Feedback_Id();
    receive(&hcan1, id, 8190U, 192);
    assert(first.Get_Feedback_Snapshot(feedback));
    near(feedback.Position_Rad, 0.0f);
    near(feedback.Speed_Rpm, 192.0f / gear);
    assert(feedback.Sequence == 1U && feedback.Last_Rx_Time_Us == now_us);
    assert(feedback.Raw.Current_Raw == -100 && feedback.Raw.Temperature == 35U);
    const Feedback saved = feedback;
    Feedback other;
    assert(!second.Get_Feedback_Snapshot(other));
    feedback.Raw.Ecd = 0U;
    first.Get_Feedback_Snapshot(feedback);
    assert(feedback.Raw.Ecd == saved.Raw.Ecd);

    const float step = 4.0f * 2.0f * 3.1415926f / 8192.0f / gear;
    ++now_us;
    receive(&hcan1, id, 2U, -192);
    first.Get_Feedback_Snapshot(feedback);
    near(feedback.Position_Rad, step);
    near(feedback.Speed_Rpm, -192.0f / gear);
    receive(&hcan1, id, 8190U);
    first.Get_Feedback_Snapshot(feedback);
    near(feedback.Position_Rad, 0.0f);
    const uint32_t sequence = feedback.Sequence;
    const uint64_t last_rx = feedback.Last_Rx_Time_Us;
    ++now_us;
    receive(&hcan1, id, 8192U);
    receive(&hcan1, id, 1U, 0, 7U);
    first.Get_Feedback_Snapshot(feedback);
    assert(feedback.Sequence == sequence && feedback.Last_Rx_Time_Us == last_rx);

    receive(&hcan2, id, 1234U);
    first.Set_Current_Target(0.0f);
    first.Set_Speed_Target_Rpm(1.0f);
    second.Set_Speed_Target_Rpm(1.0f);
    near(first.Calculate_Current(), 3.0f);
    near(second.Calculate_Current(), 8.0f);
    // 每拍重设同一速度，积分历史应保留。
    first.Set_Speed_Target_Rpm(1.0f);
    near(first.Calculate_Current(), 4.0f);
    first.Set_Current_Target(-123.0f);
    near(first.Calculate_Current(), -123.0f);
    first.Set_Speed_Target_Rpm(1.0f);
    near(first.Calculate_Current(), 3.0f);
    // 零速目标仍有制动电流。
    first.Set_Current_Target(0.0f);
    receive(&hcan1, id, 8190U, 192);
    first.Set_Speed_Target_Rpm(0.0f);
    near(first.Calculate_Current(), -3.0f * 192.0f / gear);

    first.Set_Current_Target(123.0f);
    now_us += 5000U;
    near(first.Calculate_Current(), 123.0f);
    ++now_us;
    near(first.Calculate_Current(), 0.0f);
    receive(&hcan1, id, 8190U);
    first.Set_Speed_Target_Rpm(1.0f);
    near(first.Calculate_Current(), 3.0f);
    // 速度环超时须清空已经累积的积分。
    near(first.Calculate_Current(), 4.0f);
    now_us += 5001U;
    near(first.Calculate_Current(), 0.0f);
    receive(&hcan1, id, 8190U);
    near(first.Calculate_Current(), 3.0f);
    receivers.clear();
}

struct MotorCase { CAN_HandleTypeDef *bus; uint8_t id; float current; };
#ifdef DJI_TEST_ALTERNATE_CONFIG
static const MotorCase m3508[] = {
    {&hcan2, 8U, 20000.0f}, {&hcan1, 1U, -1000.0f},
    {&hcan2, 1U, -20000.0f}, {&hcan1, 6U, 123.9f}};
static const MotorCase gm6020[] = {
    {&hcan1, 5U, 1000.0f}, {&hcan2, 5U, -1000.0f},
    {&hcan1, 1U, 20000.0f}, {&hcan2, 7U, -20000.0f}};
#else
static const MotorCase m3508[] = {
    {&hcan1, 1U, 20000.0f}, {&hcan1, 2U, -20000.0f},
    {&hcan1, 3U, 123.9f}, {&hcan1, 4U, -123.9f}};
static const MotorCase gm6020[] = {
    {&hcan1, 5U, 1000.0f}, {&hcan1, 6U, -1000.0f}};
#endif

template<class Protocol>
static void expected_group(std::vector<Sent> &expected, const MotorCase &motor)
{
    Protocol protocol;
    protocol.Init({motor.id});
    const uint16_t id = protocol.Get_Control_Id();
    unsigned index = 0U;
    while (index < expected.size() &&
           (expected[index].bus != motor.bus || expected[index].id != id)) ++index;
    if (index == expected.size()) expected.push_back({motor.bus, id, {}});
    // 独立计算协议期望字节，不调用被测编码器生成期望值。
    float current = motor.current;
    if (current > 16384.0f) current = 16384.0f;
    if (current < -16384.0f) current = -16384.0f;
    const uint16_t raw = static_cast<uint16_t>(static_cast<int16_t>(current));
    const unsigned offset = protocol.Get_Control_Slot() * 2U;
    expected[index].bytes[offset] = static_cast<uint8_t>(raw >> 8);
    expected[index].bytes[offset + 1U] = static_cast<uint8_t>(raw);
}

static void compare_frames(const std::vector<Sent> &expected, bool zero = false)
{
    assert(frames.size() == expected.size());
    for (const auto &want : expected) {
        unsigned matches = 0U;
        for (const auto &actual : frames) {
            if (actual.bus == want.bus && actual.id == want.id) {
                ++matches;
                assert(actual.bytes == (zero ? std::array<uint8_t, 8>{} : want.bytes));
            }
        }
        assert(matches == 1U);
    }
}

int main(int argc, char **)
{
    fail_registration = argc > 1;
    if (!fail_registration) {
        instance_checks<Class_DJI3508_Control, Struct_DJI3508_Motor_Config,
                        Struct_DJI3508_Feedback>(19.2f);
        instance_checks<Class_DJI6020_Control, Struct_DJI6020_Motor_Config,
                        Struct_DJI6020_Feedback>(1.0f);
    }
    registration_attempts = 0U;
    const bool m_ready = DJI_M3508_Init();
    const bool gm_ready = DJI_GM6020_Init();
    const unsigned count = sizeof(m3508) / sizeof(m3508[0]) +
                           sizeof(gm6020) / sizeof(gm6020[0]);
    assert(m_ready == !fail_registration && gm_ready);
    assert(registration_attempts == count && frames.empty());
    if (fail_registration) {
        assert(receivers.size() == count - 1U);
        std::puts("PASS: failed registration reported, remaining motors initialized");
        return 0;
    }
    std::vector<Sent> expected;
    for (const auto &m : m3508) {
        DJI_M3508_Set_Current(m.bus, m.id, m.current);
        expected_group<Class_DJI3508>(expected, m);
    }
    for (const auto &m : gm6020) {
        DJI_GM6020_Set_Current(m.bus, m.id, m.current);
        expected_group<Class_DJI6020>(expected, m);
    }
    assert(DJI_M3508_Update());
    assert(DJI_GM6020_Update());
    compare_frames(expected, true); // 未收到反馈，直接电流也必须为零。
    Struct_DJI3508_Feedback f3508;
    Struct_DJI6020_Feedback f6020;
    for (const auto &m : m3508) {
        assert(!DJI_M3508_Get_Feedback(m.bus, m.id, f3508));
        receive(m.bus, 0x200U + m.id, 8190U);
        assert(DJI_M3508_Get_Feedback(m.bus, m.id, f3508));
        assert(f3508.Received && f3508.Sequence == 1U);
    }
    for (const auto &m : gm6020) {
        assert(!DJI_GM6020_Get_Feedback(m.bus, m.id, f6020));
        receive(m.bus, 0x204U + m.id, 1234U);
        assert(DJI_GM6020_Get_Feedback(m.bus, m.id, f6020));
        assert(f6020.Received && f6020.Sequence == 1U);
    }
    assert(!DJI_M3508_Get_Feedback(&hcan1, 0U, f3508));
    assert(!DJI_GM6020_Get_Feedback(&hcan1, 0U, f6020));
    frames.clear();
    fail_next_send = true;
    const bool m_sent = DJI_M3508_Update();
    const bool gm_sent = DJI_GM6020_Update();
    assert(!m_sent && gm_sent);
    compare_frames(expected); // 首组失败仍提交剩余组和另一型号。
    frames.clear();
    assert(DJI_M3508_Update());
    assert(DJI_GM6020_Update());
    compare_frames(expected);
    now_us += 5000U;
    frames.clear();
    assert(DJI_M3508_Update());
    assert(DJI_GM6020_Update());
    compare_frames(expected);
    ++now_us;
    frames.clear();
    assert(DJI_M3508_Update());
    assert(DJI_GM6020_Update());
    compare_frames(expected, true);
    // 只恢复其中一台，其他实例继续超时零输出。
    receive(m3508[0].bus, 0x200U + m3508[0].id, 2U);
    assert(DJI_M3508_Get_Feedback(m3508[0].bus, m3508[0].id, f3508));
    assert(f3508.Sequence == 2U);
    near(f3508.Position_Rad, 4.0f * 2.0f * 3.1415926f / 8192.0f / 19.2f);
    for (auto &frame : expected) frame.bytes = {};
    expected_group<Class_DJI3508>(expected, m3508[0]);
    frames.clear();
    assert(DJI_M3508_Update());
    assert(DJI_GM6020_Update());
    compare_frames(expected);
    std::puts("PASS: independent PID/CAN/feedback, wrap, zero-speed braking, 5 ms timeout/recovery, grouped bytes, send failure/retry, simultaneous models");
}
