#include "img_sobel8_fc.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <stdexcept>

namespace {

// 保留归档实现的字节级行为；通用 Model 与 Sample 符号仅在本编译单元内可见。
#include "detail/model.hpp"

constexpr std::uint64_t cycle_address = 0x00;
constexpr std::uint64_t sample_address = 0x20;
constexpr unsigned cycle_bytes = 24;
constexpr unsigned sample_bytes = 12;

sc_core::sc_time clock_period(const double ns) {
    if (!std::isfinite(ns) || ns <= 0) {
        throw std::invalid_argument("cycle_period_ns must be positive and finite");
    }
    const sc_core::sc_time period(ns, sc_core::SC_NS);
    if (period == sc_core::SC_ZERO_TIME) {
        throw std::invalid_argument("cycle_period_ns is below the SystemC time resolution");
    }
    return period;
}

} // namespace

struct ImgSobel8Fc::Impl {
    Model core{"core"};
    Sample sample{};
    bool has_sample = false;
};

ImgSobel8Fc::ImgSobel8Fc(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name)
    , m_cfgs(cfgs)
    , cycle_period_(clock_period(cfgs.cycle_period_ns))
    , impl_(std::make_unique<Impl>())
{
    if (m_cfgs.pixel_bits != 8 || m_cfgs.window_width != 3 || m_cfgs.window_height != 3 ||
        m_cfgs.result_bits != 8 || m_cfgs.tlm_bus_width_bits != 32 || m_cfgs.pipeline_cycles != 1) {
        throw std::invalid_argument("IMG-SOBEL8 configuration is outside the model contract");
    }
    target_socket.register_b_transport(this, &ImgSobel8Fc::transport);
}

ImgSobel8Fc::ImgSobel8Fc(sc_core::sc_module_name name, const std::string& config_file)
    : ImgSobel8Fc(name, get_configs_from_json(config_file.c_str()))
{}

ImgSobel8Fc::~ImgSobel8Fc() = default;

void ImgSobel8Fc::transport(tlm::tlm_generic_payload& payload, sc_core::sc_time& delay) {
    payload.set_dmi_allowed(false);
    auto finish = [&](tlm::tlm_response_status response) { payload.set_response_status(response); };
    const auto address = payload.get_address();
    const auto command = payload.get_command();
    auto* data = payload.get_data_ptr();
    const auto length = payload.get_data_length();
    if (address != cycle_address && address != sample_address) {
        return finish(tlm::TLM_ADDRESS_ERROR_RESPONSE);
    }
    if ((address == cycle_address && command != tlm::TLM_WRITE_COMMAND) ||
        (address == sample_address && command != tlm::TLM_READ_COMMAND)) {
        return finish(tlm::TLM_COMMAND_ERROR_RESPONSE);
    }
    if (payload.get_byte_enable_ptr()) {
        return finish(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE);
    }
    if (!data || length != (address == cycle_address ? cycle_bytes : sample_bytes) ||
        payload.get_streaming_width() < length) {
        return finish(tlm::TLM_BURST_ERROR_RESPONSE);
    }

    auto& state = *impl_;
    if (address == sample_address) {
        if (!state.has_sample) {
            return finish(tlm::TLM_GENERIC_ERROR_RESPONSE);
        }
        data[0] = static_cast<unsigned char>(state.sample.ready);
        data[1] = static_cast<unsigned char>(state.sample.valid);
        data[2] = 0;
        data[3] = 0;
        for (unsigned i = 0; i < 8; ++i) {
            data[4 + i] = static_cast<unsigned char>(state.sample.value >> (8 * i));
        }
        return finish(tlm::TLM_OK_RESPONSE);
    }

    if (data[0] > 1 || data[1] > 1 || data[2] > 1 || data[3] > 3 ||
        std::any_of(data + 17, data + cycle_bytes, [](unsigned char b) { return b != 0; })) {
        return finish(tlm::TLM_GENERIC_ERROR_RESPONSE);
    }
    const unsigned a = data[4] | (unsigned(data[5]) << 8);
    const unsigned b = data[6] | (unsigned(data[7]) << 8);
    std::array<unsigned, 9> pixels{};
    std::copy_n(data + 8, pixels.size(), pixels.begin());
    state.sample = state.core.observe(data[2] != 0);
    state.has_sample = true;
    state.core.tick(data[0] != 0, data[1] != 0, data[2] != 0, data[3], a, b, pixels);
    delay += cycle_period_;
    finish(tlm::TLM_OK_RESPONSE);
}
