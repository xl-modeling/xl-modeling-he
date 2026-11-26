#include "gemmini_spi16_fc.h"

#include <cstdint>
#include <stdexcept>

namespace {
constexpr std::uint64_t reset_register = 0x400;

std::uint32_t read_word(const unsigned char* bytes) {
    return std::uint32_t(bytes[0]) | (std::uint32_t(bytes[1]) << 8) |
           (std::uint32_t(bytes[2]) << 16) | (std::uint32_t(bytes[3]) << 24);
}

void write_word(unsigned char* bytes, std::uint32_t word) {
    for (unsigned i = 0; i < 4; ++i) bytes[i] = static_cast<unsigned char>(word >> (8 * i));
}
}

GemminiSpi16Fc::GemminiSpi16Fc(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name), m_cfgs(cfgs) {
    if (m_cfgs.module_name != "gemmini_spi16_fc" || m_cfgs.category != "处理-AI专用处理器" ||
        m_cfgs.array_rows != 16 || m_cfgs.array_columns != 16 || m_cfgs.input_bits != 8 ||
        m_cfgs.accumulator_bits != 32 || m_cfgs.scratch_bytes != 4096 || m_cfgs.accumulator_bytes != 4096 ||
        m_cfgs.worker_step_ns != 25) {
        throw std::invalid_argument("Gemmini configuration is outside the model contract");
    }
    target_socket.register_b_transport(this, &GemminiSpi16Fc::transport);
    register_bus_.bind(core_.registers);
    core_.memory.bind(memory_socket);
}

GemminiSpi16Fc::GemminiSpi16Fc(sc_core::sc_module_name name, const std::string& config_file)
    : GemminiSpi16Fc(name, get_configs_from_json(config_file.c_str()))
{}

void GemminiSpi16Fc::transport(tlm::tlm_generic_payload& payload, sc_core::sc_time& delay) {
    const auto address = payload.get_address();
    const sc_core::sc_time access(m_cfgs.access_latency_ns, sc_core::SC_NS);
    if (address > reset_register || (address & 3)) {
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
    if ((!payload.is_read() && !payload.is_write()) || (address == reset_register && payload.is_read())) {
        payload.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE);
        return;
    }

    std::uint32_t word = payload.is_write() ? read_word(payload.get_data_ptr()) : 0;
    if (address == reset_register) {
        if (word != 1) {
            payload.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
            return;
        }
        if (delay != sc_core::SC_ZERO_TIME) {
            wait(delay);
            delay = sc_core::SC_ZERO_TIME;
        }
        core_.reset();
        delay += access;
        payload.set_response_status(tlm::TLM_OK_RESPONSE);
        return;
    }

    // 归档核心按原生字访问；XL 接口明确为小端字节序
    tlm::tlm_generic_payload internal;
    internal.set_address(address);
    internal.set_command(payload.get_command());
    internal.set_data_ptr(reinterpret_cast<unsigned char*>(&word));
    internal.set_data_length(4);
    internal.set_streaming_width(4);
    try {
        register_bus_->b_transport(internal, delay);
    } catch (const std::runtime_error&) {
        payload.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE);
        return;
    }
    if (payload.is_read() && internal.is_response_ok()) write_word(payload.get_data_ptr(), word);
    if (internal.is_response_ok()) delay += access;
    payload.set_response_status(internal.get_response_status());
}
