// Hand-maintained architectural model, 2026-10-15.
// This is independent C++ implementation; it does not run Verilator or VCS.
#pragma once
#include <array>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

class E203Isa {
public:
 std::array<uint32_t,32> x{};
 std::vector<uint8_t> mem=std::vector<uint8_t>(65536,0);
 std::map<uint32_t,uint32_t> csr;
 uint32_t pc=0x80000000, reservation=0, exit_code=0;
 bool reserved=false,finished=false;
 uint64_t instructions=0,compressed=0,loads=0,stores=0;

 /** @brief 从交付的十六进制程序映像加载外部存储器。 */
 void load(const std::string& file){
  std::ifstream f(file);if(!f)throw std::runtime_error("image open failed");
  uint32_t word;unsigned a=0;
  while(f>>std::hex>>word){if(a+4>mem.size())throw std::runtime_error("image too large");
   for(unsigned b=0;b<4;++b)mem[a++]=uint8_t(word>>(8*b));}
  csr[0x301]=0x40001105; // RV32 I M A C, machine mode.
  csr[0xf14]=0;
 }
 /** @brief 将固定位数的立即数进行符号扩展。 */
 static uint32_t sext(uint32_t v,unsigned bits){
  uint32_t sign=uint32_t(1)<<(bits-1);return (v^sign)-sign;
 }
 /** @brief 校验当前模型支持的外部地址范围。 */
 static unsigned index(uint32_t a,unsigned bytes){
  if(a<0x80000000 || uint64_t(a)+bytes>0x80010000ULL)throw std::runtime_error("external memory address error");
  return a-0x80000000;
 }
 /** @brief 按小端顺序读取 1、2 或 4 个字节。 */
 uint32_t read(uint32_t a,unsigned bytes)const{
  unsigned p=index(a,bytes);uint32_t v=0;
  for(unsigned b=0;b<bytes;++b)v|=uint32_t(mem[p+b])<<(8*b);
  return v;
 }
 /** @brief 执行存储并输出与外部 ICB 字节写使能对应的可见事件。 */
 void write(uint32_t a,unsigned bytes,uint32_t value){
  unsigned p=index(a,bytes);if((a&3)+bytes>4)throw std::runtime_error("unaligned store not modeled");
  uint32_t mask=((1u<<bytes)-1)<<(a&3);
  uint32_t lane=value<<((a&3)*8);uint32_t enabled=0;
  for(unsigned b=0;b<4;++b)if(mask&(1u<<b))enabled|=0xffu<<(8*b);
  std::cout<<"E203_STORE "<<std::hex<<std::setfill('0')<<std::setw(8)<<(a&~3u)<<" "<<std::setw(8)<<(lane&enabled)<<" "<<mask<<std::dec<<"\n";
  for(unsigned b=0;b<bytes;++b)mem[p+b]=uint8_t(value>>(8*b));
  ++stores;reserved=false;
  if(a==0x8000fff0){exit_code=value;finished=true;}
 }
 /** @brief 构造压缩指令对应的 I 型指令。 */
 static uint32_t itype(unsigned op,unsigned rd,unsigned f,unsigned rs,uint32_t imm){return ((imm&4095)<<20)|(rs<<15)|(f<<12)|(rd<<7)|op;}
 /** @brief 构造压缩指令对应的 R 型指令。 */
 static uint32_t rtype(unsigned rd,unsigned f,unsigned a,unsigned b,unsigned f7=0){return (f7<<25)|(b<<20)|(a<<15)|(f<<12)|(rd<<7)|0x33;}
 /** @brief 构造压缩指令对应的 S 型指令。 */
 static uint32_t stype(unsigned a,unsigned b,unsigned imm){return ((imm>>5)<<25)|(b<<20)|(a<<15)|(2<<12)|((imm&31)<<7)|0x23;}
 /** @brief 构造压缩跳转对应的 J 型指令。 */
 static uint32_t jtype(unsigned rd,uint32_t imm){return ((imm>>20&1)<<31)|((imm>>1&1023)<<21)|((imm>>11&1)<<20)|((imm>>12&255)<<12)|(rd<<7)|0x6f;}
 /** @brief 构造压缩分支对应的 B 型指令。 */
 static uint32_t btype(unsigned rs,unsigned f,uint32_t imm){return ((imm>>12&1)<<31)|((imm>>5&63)<<25)|(rs<<15)|(f<<12)|((imm>>1&15)<<8)|((imm>>11&1)<<7)|0x63;}
 /** @brief 将本配置使用的 RV32C 整数指令展开为基础指令。 */
 static uint32_t decompress(uint16_t c){
  unsigned q=c&3,f=c>>13,rd=(c>>7)&31,rs2=(c>>2)&31,rp=8+((c>>7)&7),sp=8+((c>>2)&7);
  uint32_t ci=sext(((c>>2)&31)|((c>>12&1)<<5),6);
  if(q==0){
   unsigned off=((c>>5&1)<<6)|((c>>10&7)<<3)|((c>>6&1)<<2);
   if(f==0){unsigned u=((c>>7&15)<<6)|((c>>11&3)<<4)|((c>>5&1)<<3)|((c>>6&1)<<2);if(!u)throw std::runtime_error("reserved C.ADDI4SPN");return itype(0x13,sp,0,2,u);}
   if(f==2)return itype(0x03,sp,2,rp,off);
   if(f==6)return stype(rp,sp,off);
  } else if(q==1){
   uint32_t ji=sext(((c>>12&1)<<11)|((c>>11&1)<<4)|((c>>9&3)<<8)|((c>>8&1)<<10)|((c>>7&1)<<6)|((c>>6&1)<<7)|((c>>3&7)<<1)|((c>>2&1)<<5),12);
   if(f==0)return itype(0x13,rd,0,rd,ci);
   if(f==1)return jtype(1,ji);
   if(f==2)return itype(0x13,rd,0,0,ci);
   if(f==3){
    if(rd==2){uint32_t u=sext(((c>>12&1)<<9)|((c>>6&1)<<4)|((c>>5&1)<<6)|((c>>3&3)<<7)|((c>>2&1)<<5),10);return itype(0x13,2,0,2,u);}
    return (ci<<12)|(rd<<7)|0x37;
   }
   if(f==4){unsigned sub=(c>>10)&3;
    if(sub==0)return itype(0x13,rp,5,rp,rs2);
    if(sub==1)return itype(0x13,rp,5,rp,rs2|0x400);
    if(sub==2)return itype(0x13,rp,7,rp,ci);
    if(c&0x1000)throw std::runtime_error("RV64 compressed arithmetic");
    unsigned a=(c>>5)&3;unsigned fun[]={0,4,6,7};return rtype(rp,fun[a],rp,sp,a==0?0x20:0);
   }
   if(f==5)return jtype(0,ji);
   if(f==6||f==7){uint32_t u=sext(((c>>12&1)<<8)|((c>>10&3)<<3)|((c>>5&3)<<6)|((c>>3&3)<<1)|((c>>2&1)<<5),9);return btype(rp,f==6?0:1,u);}
  } else if(q==2){
   if(f==0)return itype(0x13,rd,1,rd,rs2);
   if(f==2){unsigned u=((c>>12&1)<<5)|((c>>4&7)<<2)|((c>>2&3)<<6);return itype(0x03,rd,2,2,u);}
   if(f==4){
    if(!(c&0x1000))return rs2?rtype(rd,0,0,rs2):itype(0x67,0,0,rd,0);
    if(rs2)return rtype(rd,0,rd,rs2);
    if(rd)return itype(0x67,1,0,rd,0);
    return 0x00100073;
   }
   if(f==6){unsigned u=((c>>9&15)<<2)|((c>>7&3)<<6);return stype(2,rs2,u);}
  }
  throw std::runtime_error("unsupported compressed instruction");
 }
 /** @brief 执行一条架构指令；不模拟内部流水线或 ICB 周期。 */
 void step(){
  if(finished)return;
  uint32_t insn=read(pc,2),length=2;
  if((insn&3)==3){insn=read(pc,4);length=4;}else{insn=decompress(uint16_t(insn));++compressed;}
  unsigned op=insn&127,rd=(insn>>7)&31,f=(insn>>12)&7,a=(insn>>15)&31,b=(insn>>20)&31,f7=insn>>25;
  uint32_t av=x[a],bv=x[b],next=pc+length,result=0;bool dest=false;
  uint32_t imm=sext(insn>>20,12);
  switch(op){
   case 0x37:result=insn&0xfffff000;dest=true;break;
   case 0x17:result=pc+(insn&0xfffff000);dest=true;break;
   case 0x6f:{uint32_t u=sext(((insn>>31)<<20)|((insn>>12&255)<<12)|((insn>>20&1)<<11)|((insn>>21&1023)<<1),21);result=next;next=pc+u;dest=true;break;}
   case 0x67:result=next;next=(av+imm)&~1u;dest=true;break;
   case 0x63:{uint32_t u=sext(((insn>>31)<<12)|((insn>>7&1)<<11)|((insn>>25&63)<<5)|((insn>>8&15)<<1),13);bool take=false;
    switch(f){case 0:take=av==bv;break;case 1:take=av!=bv;break;case 4:take=int32_t(av)<int32_t(bv);break;case 5:take=int32_t(av)>=int32_t(bv);break;case 6:take=av<bv;break;case 7:take=av>=bv;break;default:throw std::runtime_error("bad branch");}
    if(take){next=pc+u;}
    break;}
   case 0x03:{unsigned size=1u<<(f&3);if(size>4)throw std::runtime_error("bad load");result=read(av+imm,size);if(f<4)result=sext(result,size*8);dest=true;++loads;break;}
   case 0x23:{uint32_t u=sext(((insn>>25)<<5)|((insn>>7)&31),12);write(av+u,1u<<f,bv);break;}
   case 0x13:dest=true;switch(f){case 0:result=av+imm;break;case 2:result=int32_t(av)<int32_t(imm);break;case 3:result=av<imm;break;case 4:result=av^imm;break;case 6:result=av|imm;break;case 7:result=av&imm;break;case 1:result=av<<(b&31);break;case 5:result=(insn&0x40000000)?uint32_t(int32_t(av)>>(b&31)):av>>(b&31);break;}break;
   case 0x33:dest=true;
    if(f7==1){int64_t sa=int32_t(av),sb=int32_t(bv);switch(f){
     case 0:result=uint32_t(uint64_t(av)*bv);break;
     case 1:result=uint32_t(uint64_t(sa*sb)>>32);break;
     case 2:result=uint32_t(uint64_t(sa*int64_t(bv))>>32);break;
     case 3:result=uint32_t((uint64_t(av)*bv)>>32);break;
     case 4:result=bv==0?~0u:(av==0x80000000&&bv==~0u?av:uint32_t(sa/sb));break;
     case 5:result=bv==0?~0u:av/bv;break;
     case 6:result=bv==0?av:(av==0x80000000&&bv==~0u?0:uint32_t(sa%sb));break;
     case 7:result=bv==0?av:av%bv;break;
    }}else switch(f){case 0:result=f7==0x20?av-bv:av+bv;break;case 1:result=av<<(bv&31);break;case 2:result=int32_t(av)<int32_t(bv);break;case 3:result=av<bv;break;case 4:result=av^bv;break;case 5:result=f7==0x20?uint32_t(int32_t(av)>>(bv&31)):av>>(bv&31);break;case 6:result=av|bv;break;case 7:result=av&bv;break;}
    break;
   case 0x0f:break; // Single agent, no cache: fences have no pending memory state.
   case 0x2f:{unsigned fn=insn>>27;uint32_t old=read(av,4),value=0;dest=true;result=old;
    if(fn==2){reserved=true;reservation=av;++loads;break;}
    if(fn==3){
     bool success=reserved&&reservation==av;result=success?0:1;reserved=false;
     if(success){write(av,4,bv);}
     else{
      // E203 LSU still emits a command when SC fails, with all byte lanes disabled.
      std::cout<<"E203_STORE "<<std::hex<<std::setfill('0')<<std::setw(8)<<(av&~3u)<<" 00000000 0"<<std::dec<<"\n";
      ++stores;
     }
     break;}
    switch(fn){case 0:value=old+bv;break;case 1:value=bv;break;case 4:value=old^bv;break;case 8:value=old|bv;break;case 12:value=old&bv;break;case 16:value=int32_t(old)<int32_t(bv)?old:bv;break;case 20:value=int32_t(old)>int32_t(bv)?old:bv;break;case 24:value=old<bv?old:bv;break;case 28:value=old>bv?old:bv;break;default:throw std::runtime_error("bad atomic");}
    ++loads;write(av,4,value);break;}
   case 0x73:{
    if(f==0){
     if(insn==0x30200073){next=csr[0x341];break;}
     if(insn==0x00000073||insn==0x00100073){csr[0x341]=pc;csr[0x342]=insn==0x00000073?11:3;csr[0x343]=0;next=csr[0x305]&~3u;break;}
     if(insn==0x10500073)throw std::runtime_error("WFI requires explicit interrupt environment");
     throw std::runtime_error("environment instruction not in contract");}
    unsigned id=insn>>20;
    switch(id){case 0x300:case 0x301:case 0x304:case 0x305:case 0x340:case 0x341:case 0x342:case 0x343:case 0x344:case 0xb00:case 0xb02:case 0xf14:break;default:throw std::runtime_error("CSR outside model contract");}
    uint32_t old=csr[id],source=f>=4?a:av;result=old;dest=true;
    if((f&3)==1)csr[id]=source;
    else if((f&3)==2&&source)csr[id]=old|source;
    else if((f&3)==3&&source)csr[id]=old&~source;
    break;}
   default:throw std::runtime_error("unsupported opcode");
  }
  if(dest&&rd)x[rd]=result;
  x[0]=0;pc=next;++instructions;
  csr[0xb00]=uint32_t(instructions);csr[0xb02]=uint32_t(instructions);
 }
};
