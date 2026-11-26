#include "e203_p32_fc.h"

#include <cmath>
#include <stdexcept>

namespace {
std::uint32_t read_word(const unsigned char* bytes) {
    return std::uint32_t(bytes[0]) | (std::uint32_t(bytes[1]) << 8) |
           (std::uint32_t(bytes[2]) << 16) | (std::uint32_t(bytes[3]) << 24);
}

void write_word(unsigned char* bytes, std::uint32_t word) {
    for (unsigned i = 0; i < 4; ++i) bytes[i] = static_cast<unsigned char>(word >> (8 * i));
}
}  // namespace

E203P32Fc::E203P32Fc(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name), m_cfgs(cfgs),
      instruction_step_(cfgs.instruction_step_ns, sc_core::SC_NS),
      instruction_budget_(cfgs.instruction_budget) {
    if (m_cfgs.module_name != "e203_p32_fc" || m_cfgs.isa != "RV32IMAC" ||
        m_cfgs.memory_base != memory_base || m_cfgs.memory_bytes != memory_bytes)
        throw std::invalid_argument("E203 configuration is outside the model contract");
    if (m_cfgs.instruction_step_ns < 1 || m_cfgs.instruction_step_ns > 1000)
        throw std::invalid_argument("instruction_step_ns must be an integer in [1, 1000]");
    if (m_cfgs.instruction_budget < 1 || m_cfgs.instruction_budget > 1000000)
        throw std::invalid_argument("instruction_budget must be an integer in [1, 1000000]");
    target_socket.register_b_transport(this, &E203P32Fc::transport);
    reset();
    SC_THREAD(run);
}

E203P32Fc::E203P32Fc(sc_core::sc_module_name name, const std::string& config_file)
    : E203P32Fc(name, get_configs_from_json(config_file.c_str())) {}

void E203P32Fc::reset() {
    isa_ = E203Isa{};
    isa_.csr[0x301] = 0x40001105;
    isa_.csr[0xf14] = 0;
    state_ = State::idle;
}

void E203P32Fc::run() {
    while (true) {
        if (state_ != State::running) wait(start_);
        try {
            while (!isa_.finished && isa_.instructions < instruction_budget_) {
                isa_.step();
                wait(instruction_step_);
            }
            state_ = isa_.finished && isa_.exit_code == 1 ? State::passed : State::failed;
        } catch (const std::exception& error) {
            std::cerr << "E203 execution error at PC 0x" << std::hex << isa_.pc << std::dec
                      << ": " << error.what() << '\n';
            state_ = State::failed;
        }
    }
}

void E203P32Fc::transport(tlm::tlm_generic_payload& payload, sc_core::sc_time& delay) {
    const auto address = payload.get_address();
    const bool is_memory = address >= memory_base && address < std::uint64_t(memory_base) + memory_bytes;
    if ((address & 3) || (!is_memory && address > 0x1c)) {
        payload.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
        return;
    }
    if (payload.get_byte_enable_ptr()) {
        payload.set_response_status(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE);
        return;
    }
    if (payload.get_data_length() != 4 || payload.get_streaming_width() < 4) {
        payload.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE);
        return;
    }
    if (!payload.get_data_ptr()) {
        payload.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
        return;
    }
    if ((!payload.is_read() && !payload.is_write()) ||
        (!is_memory && payload.is_write() && address != 0x04) ||
        (payload.is_read() && address == 0x04)) {
        payload.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE);
        return;
    }
    if (delay != sc_core::SC_ZERO_TIME) {
        wait(delay);
        delay = sc_core::SC_ZERO_TIME;
    }

    auto* bytes = payload.get_data_ptr();
    if (payload.is_write() && state_ == State::running) {
        payload.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
        return;
    }
    if (is_memory) {
        auto* word = isa_.mem.data() + (address - memory_base);
        if (payload.is_write()) write_word(word, read_word(bytes));
        else write_word(bytes, read_word(word));
    } else if (payload.is_write()) {
        const auto command = read_word(bytes);
        if (command == 1) {
            reset();
        } else if (command == 2 && state_ == State::idle) {
            state_ = State::running;
            start_.notify(sc_core::SC_ZERO_TIME);
        } else {
            payload.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
            return;
        }
    } else {
        std::uint32_t word = 0;
        switch (address) {
        case REG_IDENTITY: word = identity; break;
        case REG_STATE: word = static_cast<std::uint32_t>(state_); break;
        case REG_RESULT: word = isa_.exit_code; break;
        case REG_INSTRUCTIONS: word = static_cast<std::uint32_t>(isa_.instructions); break;
        case REG_COMPRESSED: word = static_cast<std::uint32_t>(isa_.compressed); break;
        case REG_LOADS: word = static_cast<std::uint32_t>(isa_.loads); break;
        case REG_STORES: word = static_cast<std::uint32_t>(isa_.stores); break;
        }
        write_word(bytes, word);
    }
    payload.set_response_status(tlm::TLM_OK_RESPONSE);
}
