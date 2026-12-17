// 两台相同控制 ID、相同反馈 ID 的电机分别位于 CAN1/CAN2。
#include "dm4310_control.h"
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
static bool fail_next_send = false;
struct Receiver {
    CAN_HandleTypeDef *bus;
    uint32_t id;
    void *context;
    void (*callback)(void *, uint8_t *, uint16_t);
};
struct Sent {
    CAN_HandleTypeDef *bus;
    std::array<uint8_t, 8> bytes;
};
static std::vector<Receiver> receivers;
static std::vector<Sent> frames;

uint64_t Sys_Get_Micros() { return now_us; }
bool CAN_Register_Device(CAN_HandleTypeDef *bus, uint32_t id, void *context,
                         void (*callback)(void *, uint8_t *, uint16_t))
{
    for (const auto &rx : receivers)
        if (rx.bus == bus && rx.id == id) return false;
    receivers.push_back({bus, id, context, callback});
    return true;
}
bool CAN_Transmit(CAN_HandleTypeDef *bus, uint32_t id,
                  const uint8_t *data, uint8_t length)
{
    assert(id == 0x05U && length == 8U);
    Sent frame = {bus, {}};
    for (unsigned i = 0U; i < 8U; ++i) frame.bytes[i] = data[i];
    frames.push_back(frame);
    if (fail_next_send) { fail_next_send = false; return false; }
    return true;
}
static void receive(CAN_HandleTypeDef *bus, uint16_t position)
{
    uint8_t bytes[8] = {0x15, static_cast<uint8_t>(position >> 8),
        static_cast<uint8_t>(position), 0x80, 0x08, 0x00, 35, 40};
    for (const auto &rx : receivers) {
        if (rx.bus == bus && rx.id == 0x15U) {
            rx.callback(rx.context, bytes, 8U);
            return;
        }
    }
    assert(false && "receiver missing");
}
static const Sent &sent(CAN_HandleTypeDef *bus)
{
    for (const auto &frame : frames) if (frame.bus == bus) return frame;
    assert(false && "transmit missing");
    return frames[0];
}
static bool special(CAN_HandleTypeDef *bus, uint8_t command)
{
    const auto &data = sent(bus).bytes;
    for (unsigned i = 0U; i < 7U; ++i) if (data[i] != 0xFFU) return false;
    return data[7] == command;
}
static void update(bool success = true)
{
    frames.clear();
    assert(DM4310_Motor_Update() == success);
    assert(frames.size() == 2U && frames[0].bus != frames[1].bus);
}
static void torque(CAN_HandleTypeDef *bus, float expected)
{
    const auto &data = sent(bus).bytes;
    const unsigned raw = ((data[6] & 0x0FU) << 8) | data[7];
    const float actual = static_cast<float>(raw) * 20.0f / 4095.0f - 10.0f;
    assert(std::fabs(actual - expected) < 0.006f);
}
int main()
{
    assert(DM4310_Motor_Init());
    assert(receivers.size() == 2U && frames.empty());
    update();
    assert(special(&hcan1, 0xFCU) && special(&hcan2, 0xFCU));

    Struct_DM4310_Feedback first, second;
    assert(!DM4310_Motor_Get_Feedback(&hcan1, 0x05U, first));
    assert(!DM4310_Motor_Get_Feedback(&hcan2, 0x05U, second));
    receive(&hcan1, 0x9000U);
    assert(DM4310_Motor_Get_Feedback(&hcan1, 0x05U, first));
    assert(!DM4310_Motor_Get_Feedback(&hcan2, 0x05U, second));
    receive(&hcan2, 0x7000U);
    assert(DM4310_Motor_Get_Feedback(&hcan2, 0x05U, second));
    assert(first.Measure.Position_Rad > 0.0f && second.Measure.Position_Rad < 0.0f);
    assert(first.Sequence == 1U && second.Sequence == 1U);

    DM4310_Motor_Set_Speed_Rpm(&hcan1, 0x05U, 10.0f);
    DM4310_Motor_Set_Speed_Rpm(&hcan2, 0x05U, -20.0f);
    update();
    constexpr float rpm_per_radps = 60.0f / (2.0f * 3.1415926f);
    const float velocity_rpm = first.Measure.Velocity_Radps * rpm_per_radps;
    torque(&hcan1, 0.05f * (10.0f - velocity_rpm));
    torque(&hcan2, 0.1f * (-20.0f - velocity_rpm));

    Struct_DM4310_MIT_Command command;
    command.Torque_Nm = 3.0f;
    DM4310_Motor_Set_MIT(&hcan1, 0x05U, command);
    command.Torque_Nm = -4.0f;
    DM4310_Motor_Set_MIT(&hcan2, 0x05U, command);
    update();
    torque(&hcan1, 3.0f);
    torque(&hcan2, -4.0f);

    DM4310_Motor_Stop(&hcan1, 0x05U);
    update();
    assert(special(&hcan1, 0xFDU));
    torque(&hcan2, -4.0f);
    DM4310_Motor_Enable(&hcan1, 0x05U);
    command.Torque_Nm = 2.0f;
    DM4310_Motor_Set_MIT(&hcan1, 0x05U, command);
    update();
    torque(&hcan1, 2.0f);
    torque(&hcan2, -4.0f);

    DM4310_Motor_Stop(&hcan2, 0x05U);
    update();
    torque(&hcan1, 2.0f);
    assert(special(&hcan2, 0xFDU));
    DM4310_Motor_Enable(&hcan2, 0x05U);
    command.Torque_Nm = -4.0f;
    DM4310_Motor_Set_MIT(&hcan2, 0x05U, command);

    DM4310_Motor_Clear_Error(&hcan1, 0x05U);
    fail_next_send = true;
    update(false);
    assert(special(&hcan1, 0xFBU));
    torque(&hcan2, -4.0f);
    update(); // 提交失败的清错请求继续重试。
    assert(special(&hcan1, 0xFBU));
    torque(&hcan2, -4.0f);
    update();
    torque(&hcan1, 2.0f);
    DM4310_Motor_Clear_Error(&hcan2, 0x05U);
    update();
    torque(&hcan1, 2.0f);
    assert(special(&hcan2, 0xFBU));

    now_us += 50000U;
    update();
    torque(&hcan1, 2.0f);
    torque(&hcan2, -4.0f);
    ++now_us;
    update();
    assert(special(&hcan1, 0xFCU) && special(&hcan2, 0xFCU));
    receive(&hcan2, 0x7100U);
    update();
    assert(special(&hcan1, 0xFCU));
    torque(&hcan2, -4.0f);
    DM4310_Motor_Get_Feedback(&hcan1, 0x05U, first);
    DM4310_Motor_Get_Feedback(&hcan2, 0x05U, second);
    assert(first.Sequence == 1U && second.Sequence == 2U);
    assert(first.Last_Rx_Time_Us == 100U && second.Last_Rx_Time_Us == now_us);
    std::puts("PASS: DM4310 same-ID cross-CAN registration, feedback, speed/PID, MIT, stop/enable, clear-error retry, timeout/recovery isolation");
}
