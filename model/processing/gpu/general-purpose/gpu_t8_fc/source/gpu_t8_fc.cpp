#include "gpu_t8_fc.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

#include "detail/gpu_model.hpp"

namespace {

constexpr std::uint64_t data_base = 0x1000;
constexpr std::uint64_t threads_register = 0x2000;
constexpr std::uint64_t start_register = 0x2004;
constexpr std::uint64_t status_register = 0x2008;
constexpr std::uint64_t writes_register = 0x200c;
constexpr std::uint64_t events_base = 0x3000;

std::uint32_t read_word(const unsigned char* data) {
    std::uint32_t value = 0;
    for (unsigned i = 0; i < 4; ++i) {
        value |= std::uint32_t(data[i]) << (i * 8);
    }
    return value;
}

void write_word(unsigned char* data, std::uint32_t value) {
    for (unsigned i = 0; i < 4; ++i) {
        data[i] = static_cast<unsigned char>(value >> (i * 8));
    }
}

} // namespace

namespace xl {

struct GpuT8Fc::Impl {
    GpuModel core{"core"};
    std::array<unsigned char, 512> program_bytes{};
    unsigned threads = 4;
    unsigned max_threads = 16;
    bool busy = false;
    bool done = false;
    bool error = false;
};

GpuT8Fc::GpuT8Fc(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name), m_cfgs(cfgs), impl_(std::make_unique<Impl>()) {
    if (m_cfgs.module_name != "gpu_t8_fc" || m_cfgs.category != "处理-图形处理器GPU" ||
        m_cfgs.tlm_bus_width_bits != 32) {
        throw std::invalid_argument("GPU configuration is outside the model contract");
    }
    if (m_cfgs.max_threads < 4 || m_cfgs.max_threads > 16 || m_cfgs.max_threads % 4 != 0) {
        throw std::invalid_argument("max_threads must be a multiple of four in [4, 16]");
    }
    if (m_cfgs.instruction_words != 256 || m_cfgs.data_bytes != 256 || m_cfgs.instruction_step_ns != 1.0) {
        throw std::invalid_argument("GPU configuration conflicts with the archived core");
    }
    impl_->max_threads = m_cfgs.max_threads;
    target_socket.register_b_transport(this, &GpuT8Fc::transport);
}

GpuT8Fc::GpuT8Fc(sc_core::sc_module_name name, const std::string& config_file)
    : GpuT8Fc(name, get_configs_from_json(config_file.c_str())) {}

GpuT8Fc::~GpuT8Fc() = default;

void GpuT8Fc::transport(tlm::tlm_generic_payload& payload, sc_core::sc_time& delay) {
    payload.set_dmi_allowed(false);
    auto finish = [&](tlm::tlm_response_status response) { payload.set_response_status(response); };
    auto* data = payload.get_data_ptr();
    const auto length = payload.get_data_length();
    const auto address = payload.get_address();
    const auto command = payload.get_command();
    if (command != tlm::TLM_READ_COMMAND && command != tlm::TLM_WRITE_COMMAND) {
        return finish(tlm::TLM_COMMAND_ERROR_RESPONSE);
    }
    if (payload.get_byte_enable_ptr()) {
        return finish(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE);
    }
    if (!data || !length || payload.get_streaming_width() < length) {
        return finish(tlm::TLM_BURST_ERROR_RESPONSE);
    }

    auto& state = *impl_;
    if (state.busy && (address != status_register || command != tlm::TLM_READ_COMMAND)) {
        return finish(tlm::TLM_GENERIC_ERROR_RESPONSE);
    }
    auto access_bytes = [&](auto& memory, std::uint64_t offset) {
        if (length > memory.size() - offset) {
            return finish(tlm::TLM_ADDRESS_ERROR_RESPONSE);
        }
        auto* start = memory.data() + offset;
        if (command == tlm::TLM_READ_COMMAND) {
            std::copy_n(start, length, data);
        } else {
            std::copy_n(data, length, start);
        }
        finish(tlm::TLM_OK_RESPONSE);
    };
    if (address < state.program_bytes.size()) {
        return access_bytes(state.program_bytes, address);
    }
    if (address >= data_base && address - data_base < state.core.memory.size()) {
        return access_bytes(state.core.memory, address - data_base);
    }
    if (address != threads_register && address != start_register && address != status_register &&
        address != writes_register && (address < events_base || (address - events_base) % 4 != 0)) {
        return finish(tlm::TLM_ADDRESS_ERROR_RESPONSE);
    }
    if (length != 4) {
        return finish(tlm::TLM_BURST_ERROR_RESPONSE);
    }
    if (command == tlm::TLM_READ_COMMAND) {
        if (address == threads_register) {
            write_word(data, state.threads);
        } else if (address == status_register) {
            write_word(data, unsigned(state.busy) | (unsigned(state.done) << 1) | (unsigned(state.error) << 2));
        } else if (address == writes_register) {
            write_word(data, static_cast<std::uint32_t>(state.core.writes.size()));
        } else if (address >= events_base) {
            const auto index = (address - events_base) / 4;
            if (index >= state.core.writes.size()) {
                return finish(tlm::TLM_ADDRESS_ERROR_RESPONSE);
            }
            const auto& event = state.core.writes[index];
            write_word(data, event.first | (event.second << 8));
        } else {
            return finish(tlm::TLM_COMMAND_ERROR_RESPONSE);
        }
        return finish(tlm::TLM_OK_RESPONSE);
    }
    if (address == threads_register) {
        const auto value = read_word(data);
        if (value < 4 || value > state.max_threads || value % 4 != 0) {
            return finish(tlm::TLM_GENERIC_ERROR_RESPONSE);
        }
        state.threads = value;
        return finish(tlm::TLM_OK_RESPONSE);
    }
    if (address != start_register || read_word(data) != 1) {
        return finish(tlm::TLM_COMMAND_ERROR_RESPONSE);
    }
    const auto caller = sc_core::sc_get_current_process_handle();
    if (!caller.valid() || caller.proc_kind() != sc_core::SC_THREAD_PROC_) {
        return finish(tlm::TLM_COMMAND_ERROR_RESPONSE);
    }

    std::array<std::uint16_t, 256> program{};
    for (unsigned i = 0; i < program.size(); ++i) {
        program[i] = static_cast<std::uint16_t>(state.program_bytes[i * 2] |
                                               (unsigned(state.program_bytes[i * 2 + 1]) << 8));
    }
    const auto original_memory = state.core.memory;
    auto original_events = state.core.writes;
    state.busy = true;
    state.done = false;
    state.error = false;
    struct RunGuard {
        Impl& state;
        const std::array<std::uint8_t, 256>& memory;
        std::vector<std::pair<unsigned, unsigned>>& events;
        ~RunGuard() {
            state.busy = false;
            if (!state.done) {
                state.core.memory = memory;
                state.core.writes.swap(events);
                state.error = true;
            }
        }
    } guard{state, original_memory, original_events};
    if (delay != sc_core::SC_ZERO_TIME) {
        sc_core::wait(delay);
        delay = sc_core::SC_ZERO_TIME;
    }
    try {
        state.core.execute(program, state.threads);
    } catch (const std::runtime_error&) {
        return finish(tlm::TLM_GENERIC_ERROR_RESPONSE);
    }
    state.done = true;
    finish(tlm::TLM_OK_RESPONSE);
}

} // namespace xl
