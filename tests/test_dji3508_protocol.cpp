
#include "dji3508.h"
#include <cassert>
#include <cstdio>
#include <cstring>

static void expect_bytes(const Struct_DJI3508_Frame& frame, uint16_t id, const uint8_t (&expected)[8])
{
    assert(frame.Id == id && frame.Length == 8);
    assert(std::memcmp(frame.Data, expected, 8) == 0);
}
static void unchanged(const Struct_DJI3508_Measure& measure)
{
    assert(measure.Ecd == 123 && measure.Rotor_Speed_Rpm == -456);
    assert(measure.Current_Raw == 789 && measure.Temperature == 42);
}
int main()
{
    Class_DJI3508 motor;
    const uint8_t slots[8] = {0,1,2,3,0,1,2,3};
    for (uint8_t id = 1; id <= 8; ++id)
    {
        motor.Init({id});
        assert(motor.Get_Feedback_Id() == 0x200 + id);
        assert(motor.Get_Control_Id() == (id <= 4 ? 0x200 : 0x1FF));
        assert(motor.Get_Control_Slot() == slots[id - 1]);
    }
    motor.Init({1});
    Class_DJI3508 second;
    second.Init({8});
    assert(motor.Get_Feedback_Id() == 0x201 && second.Get_Feedback_Id() == 0x208);
    Struct_DJI3508_Frame frame;
    const float mixed[4] = {1000, -1000, 0, 0};
    const uint8_t mixed_bytes[8] = {0x03,0xE8,0xFC,0x18,0,0,0,0};
    motor.Encode_Current_Group(mixed, frame);
    expect_bytes(frame, 0x200, mixed_bytes);
    const float boundaries[4] = {20000, -20000, 0.99f, -3.99f};
    const uint8_t boundary_bytes[8] = {0x40,0,0xC0,0,0,0,0xFF,0xFD};
    second.Encode_Current_Group(boundaries, frame);
    expect_bytes(frame, 0x1FF, boundary_bytes);
    const float all_slots[4] = {1, -1, 16384, -16384};
    const uint8_t slot_bytes[8] = {0,1,0xFF,0xFF,0x40,0,0xC0,0};
    motor.Encode_Current_Group(all_slots, frame);
    expect_bytes(frame, 0x200, slot_bytes);
    // Exact byte vectors retained from the original grouped driver baseline.
    const float first_group[4] = {1000,0,0,0};
    const uint8_t first_bytes[8] = {0x03,0xE8,0,0,0,0,0,0};
    motor.Encode_Current_Group(first_group, frame);
    expect_bytes(frame, 0x200, first_bytes);
    const float second_group[4] = {0,0,0,-16384};
    const uint8_t second_bytes[8] = {0,0,0,0,0,0,0xC0,0};
    second.Encode_Current_Group(second_group, frame);
    expect_bytes(frame, 0x1FF, second_bytes);
    Struct_DJI3508_Frame rx = {0x201, 8, {0x1F,0xFF,0xFF,0x9C,0x80,0,35,0xAA}};
    Struct_DJI3508_Measure measure;
    assert(motor.Decode_Feedback(rx, measure));
    assert(measure.Ecd == 8191 && measure.Rotor_Speed_Rpm == -100);
    assert(measure.Current_Raw == -32768 && measure.Temperature == 35);
    rx.Data[0] = rx.Data[1] = 0;
    rx.Data[2] = 0x80; rx.Data[3] = 0;
    rx.Data[4] = 0x7F; rx.Data[5] = 0xFF;
    assert(motor.Decode_Feedback(rx, measure));
    assert(measure.Ecd == 0 && measure.Rotor_Speed_Rpm == -32768 && measure.Current_Raw == 32767);
    measure = {123, -456, 789, 42};
    rx.Id = 0x202;
    assert(!motor.Decode_Feedback(rx, measure)); unchanged(measure);
    rx.Id = 0x201; rx.Length = 7;
    assert(!motor.Decode_Feedback(rx, measure)); unchanged(measure);
    rx.Length = 9;
    assert(!motor.Decode_Feedback(rx, measure)); unchanged(measure);
    rx.Length = 8; rx.Data[0] = 0x20; rx.Data[1] = 0;
    assert(!motor.Decode_Feedback(rx, measure)); unchanged(measure);
    rx.Data[0] = 0xFF; rx.Data[1] = 0xFF;
    assert(!motor.Decode_Feedback(rx, measure)); unchanged(measure);
    std::puts("PASS: all 8 IDs/slots, independent instances, both control groups, baseline bytes, signed currents, limits/truncation, feedback extrema and rejected frames preserving output.");
}
