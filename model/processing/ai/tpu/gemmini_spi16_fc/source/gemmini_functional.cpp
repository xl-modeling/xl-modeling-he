#include "detail/gemmini_functional.hpp"
#include <algorithm>
#include <cstring>
#include <stdexcept>

namespace gemmini {
namespace {
int32_t wrap32(int64_t value) { uint32_t bits=static_cast<uint32_t>(value); int32_t out; std::memcpy(&out,&bits,4); return out; }
int32_t sign20(int64_t value) { uint32_t bits=static_cast<uint32_t>(value)&0xfffff; return bits&0x80000 ? static_cast<int32_t>(bits)-0x100000 : static_cast<int32_t>(bits); }
int8_t sign8(uint8_t value) { return static_cast<int8_t>(value<128?int(value):int(value)-256); }
unsigned rows(uint64_t value) { return (value>>48)&0xffff; }
unsigned cols(uint64_t value) { return (value>>32)&0xffff; }
void require(bool condition,const char* message) { if(!condition)throw std::runtime_error(message); }
void dims(uint64_t value) { require(rows(value)>=1&&rows(value)<=16&&cols(value)>=1&&cols(value)<=16,"matrix dimensions outside 1..16 contract"); }
}
FunctionalModel::FunctionalModel(sc_core::sc_module_name name):sc_module(name) {
    registers.register_b_transport(this,&FunctionalModel::transport);
    SC_THREAD(worker);
    reset();
}
void FunctionalModel::reset() {
    ++epoch_; stage_=Command{};pending_=Command{};
    cmd_pending_=false;busy_=false;error_=false;failure.clear();
    weights_valid_=false;transpose_a_=false;transpose_b_=false;relu_=false;
    load_stride_.fill(0);store_stride_=0;
    // RTL memories have no reset: retain both data and known-value validity.
    // The arrays start invalid at construction; only completed writes make them valid.
    command_event_.notify(sc_core::SC_ZERO_TIME);
}
uint32_t FunctionalModel::read32(uint8_t a) const {
    if(a==0)return 0x474d3136;
    if(a==1)return uint32_t(cmd_pending_)|(uint32_t(busy_)<<4)|(uint32_t(error_)<<7);
    if(a==0x18||a==0x19||a==0x1a||(a>=0x20&&a<=0x25))
        throw std::runtime_error("response/DMA read register outside functional TLM contract");
    return 0;
}
void FunctionalModel::write32(uint8_t a,uint32_t v) {
    if((a==2&&(v&14))||(a>=0x28&&a<=0x2c))
        throw std::runtime_error("response/DMA action outside functional TLM contract");
    switch(a) {
    case 2:
        if(v&1) { if(cmd_pending_)error_=true; else { pending_=stage_;cmd_pending_=true;command_event_.notify(sc_core::SC_ZERO_TIME); } }
        break;
    case 0x10:stage_.funct=v&0x7f;break;
    case 0x11:stage_.rs1=(stage_.rs1&0xffffffff00000000ULL)|v;break;
    case 0x12:stage_.rs1=(stage_.rs1&0xffffffffULL)|(uint64_t(v)<<32);break;
    case 0x13:stage_.rs2=(stage_.rs2&0xffffffff00000000ULL)|v;break;
    case 0x14:stage_.rs2=(stage_.rs2&0xffffffffULL)|(uint64_t(v)<<32);break;
    case 0x15:stage_.flags=v&0xff;break;
    default:break;
    }
}
void FunctionalModel::transport(tlm::tlm_generic_payload& p,sc_core::sc_time& delay) {
    if(p.get_address()>0x3fc||(p.get_address()&3)||p.get_data_length()!=4||p.get_byte_enable_ptr()) {
        p.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);return;
    }
    if(delay!=sc_core::SC_ZERO_TIME) { wait(delay);delay=sc_core::SC_ZERO_TIME; }
    uint32_t value=0;
    if(p.is_write()) { std::memcpy(&value,p.get_data_ptr(),4);write32(p.get_address()/4,value); }
    else if(p.is_read()) { value=read32(p.get_address()/4);std::memcpy(p.get_data_ptr(),&value,4); }
    else {p.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE);return;}
    p.set_response_status(tlm::TLM_OK_RESPONSE);
}
void FunctionalModel::worker() {
    while(true) {
        if(!cmd_pending_) {wait(command_event_);continue;}
        uint64_t accepted_epoch=epoch_;
        wait(sc_core::sc_time(25,sc_core::SC_NS));
        if(epoch_!=accepted_epoch||!cmd_pending_)continue;
        Command cmd=pending_;cmd_pending_=false;busy_=true;
        try {execute(cmd);}catch(const std::exception& e) {if(epoch_==accepted_epoch)failure=e.what();}
        if(epoch_==accepted_epoch){busy_=false;if(failure.empty())++commands_completed;}
    }
}
void FunctionalModel::transfer(bool write,uint32_t address,uint8_t* data,unsigned length) {
    const uint64_t transfer_epoch=epoch_;
    tlm::tlm_generic_payload p;
    p.set_command(write?tlm::TLM_WRITE_COMMAND:tlm::TLM_READ_COMMAND);
    p.set_address(address);p.set_data_ptr(data);p.set_data_length(length);p.set_streaming_width(length);
    sc_core::sc_time delay=sc_core::SC_ZERO_TIME;
    memory->b_transport(p,delay);
    require(!p.is_response_error(),"external memory address/transaction error");
    if(delay!=sc_core::SC_ZERO_TIME)wait(delay);
    if(epoch_!=transfer_epoch)throw std::runtime_error("transaction cancelled by reset");
    if(write)write_bytes+=length;else read_bytes+=length;
}
int8_t FunctionalModel::scratch(unsigned r,unsigned c) const {
    require(r<256&&c<16,"scratchpad bounds");require(scratch_valid_[r*16+c],"read of uninitialised scratchpad data");return scratch_[r*16+c];
}
int32_t FunctionalModel::accumulator(unsigned r,unsigned c) const {
    require(r<64&&c<16,"accumulator bounds");require(accumulator_valid_[r*16+c],"read of uninitialised accumulator data");return accumulator_[r*16+c];
}
void FunctionalModel::set_scratch(unsigned r,unsigned c,int8_t v) {require(r<256&&c<16,"scratchpad bounds");scratch_[r*16+c]=v;scratch_valid_[r*16+c]=true;}
void FunctionalModel::set_accumulator(unsigned r,unsigned c,int32_t v,bool add) {require(r<64&&c<16,"accumulator bounds");if(add)v=wrap32(int64_t(v)+accumulator(r,c));accumulator_[r*16+c]=v;accumulator_valid_[r*16+c]=true;}
void FunctionalModel::execute(const Command& cmd) {
    require(cmd.flags==0xc0,"only FLAGS=0xC0 is within the model contract");
    const uint64_t x=cmd.rs1,y=cmd.rs2;
    if(cmd.funct==0) {
        switch(x&3) {
        case 0:
            require((x>>32)==0x3f800000&&((x>>16)&0xffff)==1&&(x&0xfc)==4&&((y>>48)&0xffff)==1&&(uint32_t)y==0,"unsupported execute configuration");
            transpose_a_=x&(1<<8);transpose_b_=x&(1<<9);
            require(!(transpose_a_&&transpose_b_),"simultaneous transposes not in validated contract");break;
        case 1: {
            unsigned state=(x>>3)&3;require(state<3&&(x>>32)==0x3f800000&&(x&7)==1&&((x>>8)&0xff)==1&&((x>>16)&0xffff)==16,"unsupported load configuration");
            load_stride_[state]=uint32_t(y);break; }
        case 2:
            require((y>>32)==0x3f800000&&(x==2||x==6),"unsupported store configuration");store_stride_=uint32_t(y);relu_=x&4;break;
        default:throw std::runtime_error("unsupported configuration subtype");
        }
    } else if(cmd.funct==1||cmd.funct==2||cmd.funct==14) {
        dims(y);unsigned state=cmd.funct==2?0:cmd.funct==1?1:2;
        uint32_t addr=uint32_t(y);bool acc=addr&0x80000000;unsigned base=addr&(acc?0x3f:0xff);unsigned width=acc?4:1;
        require(load_stride_[state]>0,"load stride not configured");
        for(unsigned i=0;i<rows(y);++i) {
            std::array<uint8_t,64> bytes{};
            if(x!=0)transfer(false,uint32_t(x)+i*load_stride_[state],bytes.data(),cols(y)*width);
            for(unsigned j=0;j<cols(y);++j) {
                if(acc) {uint32_t bits=uint32_t(bytes[j*4])|(uint32_t(bytes[j*4+1])<<8)|(uint32_t(bytes[j*4+2])<<16)|(uint32_t(bytes[j*4+3])<<24);set_accumulator(base+i,j,wrap32(bits),addr&0x40000000);}
                else set_scratch(base+i,j,sign8(bytes[j]));
            }
        }
    } else if(cmd.funct==3) {
        dims(y);uint32_t addr=uint32_t(y);bool acc=addr&0x80000000, full=acc&&(addr&0x20000000);unsigned base=addr&(acc?0x3f:0xff);
        require(store_stride_>0,"store stride not configured");
        for(unsigned i=0;i<rows(y);++i) {
            std::array<uint8_t,64> bytes{};
            for(unsigned j=0;j<cols(y);++j) {
                int32_t value=acc?accumulator(base+i,j):scratch(base+i,j);
                if(full) {uint32_t bits=static_cast<uint32_t>(value);for(unsigned k=0;k<4;++k)bytes[j*4+k]=bits>>(k*8);}
                else {if(acc){if(relu_&&value<0)value=0;value=std::max(-128,std::min(127,value));}bytes[j]=static_cast<uint8_t>(value);}
            }
            transfer(true,uint32_t(x)+i*store_stride_,bytes.data(),cols(y)*(full?4:1));
        }
    } else if(cmd.funct==6) {
        dims(x);dims(y);require(!(uint32_t(x)&0x80000000),"weights must be in scratchpad");
        unsigned base=uint32_t(x)&0xff;weight_rows_=rows(x);weight_cols_=cols(x);
        for(unsigned i=0;i<weight_rows_;++i)for(unsigned j=0;j<weight_cols_;++j)weights_[i*16+j]=scratch(base+i,j);
        result_address_=uint32_t(y);result_rows_=rows(y);result_cols_=cols(y);weights_valid_=true;
    } else if(cmd.funct==4) {
        dims(x);require(weights_valid_&&uint32_t(y)==0xffffffff,"compute requires loaded weights and GARBAGE rs2");
        require(result_address_&0x80000000,"validated compute writes accumulator only");
        unsigned base=uint32_t(x)&0xff, cbase=result_address_&0x3f;
        unsigned m=transpose_a_?cols(x):rows(x), kdim=transpose_a_?rows(x):cols(x), n=transpose_b_?weight_rows_:weight_cols_;
        require(kdim==(transpose_b_?weight_cols_:weight_rows_)&&m==result_rows_&&n==result_cols_,"matrix shape mismatch");
        for(unsigned i=0;i<m;++i)for(unsigned j=0;j<n;++j) {
            int32_t sum=0;
            for(unsigned k=0;k<kdim;++k) {int32_t av=transpose_a_?scratch(base+k,i):scratch(base+i,k);int32_t bv=transpose_b_?weights_[j*16+k]:weights_[k*16+j];sum=sign20(int64_t(sum)+av*bv);++macs;}
            set_accumulator(cbase+i,j,sum,result_address_&0x40000000);
        }
    } else throw std::runtime_error("unsupported Gemmini funct");
}
}
