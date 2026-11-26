#pragma once
#include <systemc>
#include <array>
#include <cstdint>
#include <stdexcept>
#include <vector>
// 体系结构指令模型：每线程13个可写寄存器、3个只读线程标识。
struct GpuModel:sc_core::sc_module{
 std::array<uint8_t,256> memory{};std::vector<std::pair<unsigned,unsigned>> writes;
 explicit GpuModel(sc_core::sc_module_name name):sc_module(name){}
 void execute(const std::array<uint16_t,256>& program,unsigned threads){
  if(!threads||threads>16||threads%4)throw std::runtime_error("unsupported thread count");
  writes.clear();
  for(unsigned id=0;id<threads;++id){
   std::array<uint8_t,16> r{};r[13]=id/4;r[14]=4;r[15]=id%4;uint8_t pc=0,nzp=0;bool retired=false;
   for(unsigned budget=0;budget<2048;++budget){
    const unsigned w=program[pc],op=w>>12,rd=(w>>8)&15,rs=(w>>4)&15,rt=w&15;int value=-1;uint8_t next=pc+1;
    switch(op){
     case 0:break;
     case 1:if(nzp&((w>>9)&7))next=w&255;break;
     case 2:{uint32_t difference=uint32_t(r[rs])-uint32_t(r[rt]);nzp=difference?4:2;break;}
     case 3:value=unsigned(r[rs])+unsigned(r[rt]);break;
     case 4:value=int(r[rs])-int(r[rt]);value&=255;break;
     case 5:value=unsigned(r[rs])*unsigned(r[rt]);break;
     case 6:if(!r[rt])throw std::runtime_error("division by zero");value=unsigned(r[rs])/unsigned(r[rt]);break;
     case 7:value=memory[r[rs]];break;
     case 8:memory[r[rs]]=r[rt];writes.emplace_back(r[rs],r[rt]);break;
     case 9:value=w&255;break;
     case 15:retired=true;break;
     default:throw std::runtime_error("unsupported opcode");
    }
    if(value>=0&&rd<13){r[rd]=uint8_t(value);}
    pc=next;
    wait(1,sc_core::SC_NS);
    if(retired)break;
   }
   if(!retired)throw std::runtime_error("instruction budget exhausted");
  }
 }
};
