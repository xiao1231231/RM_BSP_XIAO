
#include "dji6020.h"
#include <array>
#include <cassert>
#include <cstdio>
#include <cstring>
static void bytes(const Struct_DJI6020_Frame& f,uint16_t id,std::array<uint8_t,8> expected)
{
    assert(f.Id==id && f.Length==8);
    assert(std::memcmp(f.Data,expected.data(),8)==0);
}
int main()
{
    Class_DJI6020 motor;
    const uint8_t slots[7]={0,1,2,3,0,1,2};
    for(uint8_t id=1;id<=7;++id)
    {
        motor.Init({id});
        assert(motor.Get_Feedback_Id()==0x204+id);
        assert(motor.Get_Control_Id()==(id<=4?0x1FE:0x2FE));
        assert(motor.Get_Control_Slot()==slots[id-1]);
    }
    motor.Init({1});
    Class_DJI6020 last;last.Init({7});
    assert(motor.Get_Feedback_Id()==0x205 && last.Get_Feedback_Id()==0x20B);
    Struct_DJI6020_Frame frame;
    const float extremes[4]={1000,-1000,20000,-20000};
    motor.Encode_Current_Group(extremes,frame);
    bytes(frame,0x1FE,{0x03,0xE8,0xFC,0x18,0x40,0,0xC0,0});
    last.Encode_Current_Group(extremes,frame);
    bytes(frame,0x2FE,{0x03,0xE8,0xFC,0x18,0x40,0,0,0});
    // Original GM6020 second-group baseline, plus a nonzero reserved input slot.
    const float baseline[4]={0,0,16384,1234};
    last.Encode_Current_Group(baseline,frame);
    bytes(frame,0x2FE,{0,0,0,0,0x40,0,0,0});
    const float fractional[4]={0.5f,-1.5f,16384,-16384};
    motor.Encode_Current_Group(fractional,frame);
    bytes(frame,0x1FE,{0,0,0xFF,0xFF,0x40,0,0xC0,0});
    Struct_DJI6020_Frame rx={0x205,8,{0x1F,0xFF,0x03,0xE8,0xFC,0x18,35,0xAA}};
    Struct_DJI6020_Measure measure;
    assert(motor.Decode_Feedback(rx,measure));
    assert(measure.Ecd==8191 && measure.Rotor_Speed_Rpm==1000 && measure.Current_Raw==-1000 && measure.Temperature==35);
    rx.Data[0]=rx.Data[1]=0;rx.Data[2]=0x80;rx.Data[3]=0;rx.Data[4]=0x7F;rx.Data[5]=0xFF;
    assert(motor.Decode_Feedback(rx,measure));
    assert(measure.Ecd==0 && measure.Rotor_Speed_Rpm==-32768 && measure.Current_Raw==32767);
    for(unsigned error=0;error<5;++error)
    {
        auto bad=rx;
        if(error==0)bad.Id=0x206;
        if(error==1)bad.Length=7;
        if(error==2)bad.Length=9;
        if(error==3){bad.Data[0]=0x20;bad.Data[1]=0;}
        if(error==4){bad.Data[0]=0xFF;bad.Data[1]=0xFF;}
        measure={123,-456,789,42};
        assert(!motor.Decode_Feedback(bad,measure));
        assert(measure.Ecd==123 && measure.Rotor_Speed_Rpm==-456 && measure.Current_Raw==789 && measure.Temperature==42);
    }
    std::puts("PASS: IDs 1-7, group IDs/slots, independent instances, signed current limits/truncation, reserved slot zero, original GM6020 baseline, feedback extrema and rejected-frame output preservation.");
}
