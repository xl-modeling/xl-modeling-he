#pragma once
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <array>
#include <cstdint>
#include <string>

namespace gemmini {
class FunctionalModel : public sc_core::sc_module {
public:
    tlm_utils::simple_target_socket<FunctionalModel> registers{"registers"};
    tlm_utils::simple_initiator_socket<FunctionalModel> memory{"memory"};
    SC_HAS_PROCESS(FunctionalModel);
    explicit FunctionalModel(sc_core::sc_module_name name);
    void reset();
    uint32_t read32(uint8_t word_address) const;
    void write32(uint8_t word_address, uint32_t value);
    uint64_t commands_completed = 0, macs = 0, read_bytes = 0, write_bytes = 0;
    std::string failure;
private:
    struct Command { uint8_t funct=0, flags=0xc0; uint64_t rs1=0, rs2=0; };
    Command stage_, pending_;
    bool cmd_pending_=false, busy_=false, error_=false;
    uint64_t epoch_=0;
    sc_core::sc_event command_event_;
    std::array<int8_t,4096> scratch_{};
    std::array<bool,4096> scratch_valid_{};
    std::array<int32_t,1024> accumulator_{};
    std::array<bool,1024> accumulator_valid_{};
    std::array<int8_t,256> weights_{};
    bool weights_valid_=false, transpose_a_=false, transpose_b_=false, relu_=false;
    unsigned weight_rows_=0, weight_cols_=0, result_rows_=0, result_cols_=0;
    uint32_t result_address_=0, store_stride_=0;
    std::array<uint32_t,3> load_stride_{};
    void transport(tlm::tlm_generic_payload&, sc_core::sc_time&);
    void worker();
    void execute(const Command&);
    void transfer(bool write,uint32_t address,uint8_t* data,unsigned length);
    int8_t scratch(unsigned row,unsigned column) const;
    int32_t accumulator(unsigned row,unsigned column) const;
    void set_scratch(unsigned row,unsigned column,int8_t value);
    void set_accumulator(unsigned row,unsigned column,int32_t value,bool add=false);
};
}
