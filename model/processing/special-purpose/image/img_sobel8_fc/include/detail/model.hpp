#pragma once
#include <systemc>
#include <array>
#include <cstdint>
// 输入事务和输出寄存器均为有限容量，整数运算显式截断。
struct Sample { bool ready=true,valid=false;uint64_t value=0; };
struct Model : sc_core::sc_module {
    Sample out; bool busy=false;unsigned remaining=0,opcode=0;
    int16_t left=0,right=0;uint64_t accumulator=0;
    explicit Model(sc_core::sc_module_name n):sc_core::sc_module(n){}
    Sample observe(bool sink_ready)const {
        Sample s=out;s.ready=false ? (!busy&&!out.valid):(!out.valid||sink_ready);return s;
    }
    void tick(bool reset_n,bool valid,bool sink_ready,unsigned op,unsigned a,unsigned b,const std::array<unsigned,9>& p){
        if(!reset_n){out={true,false,0};busy=false;remaining=opcode=0;left=right=0;accumulator=0;return;}
        const bool accept=valid&&observe(sink_ready).ready;
        if(false){
            const bool old_busy=busy;
            if(out.valid&&sink_ready)out.valid=false;
            if(accept){left=static_cast<int16_t>(a);right=static_cast<int16_t>(b);opcode=op;busy=true;remaining=5;}
            if(old_busy&&--remaining==0){
                const int64_t product=int64_t(left)*int64_t(right);
                const uint64_t mask=(uint64_t(1)<<40)-1;
                if(opcode==0)accumulator=0;
                else if(opcode==1)accumulator=uint64_t(product)&mask;
                else if(opcode==2)accumulator=(accumulator+uint64_t(product))&mask;
                else accumulator=(accumulator-uint64_t(product))&mask;
                out.value=accumulator;out.valid=true;busy=false;
            }
        }else if(observe(sink_ready).ready){
            out.valid=valid;
            if(valid){
                const int gx=int(p[2])-int(p[0])+2*(int(p[5])-int(p[3]))+int(p[8])-int(p[6]);
                const int gy=int(p[0])-int(p[6])+2*(int(p[1])-int(p[7]))+int(p[2])-int(p[8]);
                const unsigned mag=unsigned(std::abs(gx)+std::abs(gy));out.value=mag>255?255:mag;
            }
        }
    }
};
