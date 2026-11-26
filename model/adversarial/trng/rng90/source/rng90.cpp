#include "rng90.h"

#include <algorithm>
#include <utility>

namespace rng90 {
namespace {
constexpr unsigned random_command_bytes = 24;
constexpr std::uint8_t random_opcode = 0x16;
constexpr std::uint8_t parse_error = 0x03;
constexpr std::uint8_t execution_error = 0x0f;
// 原有构造函数未给出 json 时的标注值，与 json/rng90.json 一致
constexpr double default_power_mw = 4.125;   // 0.75 mA × 5.5 V
constexpr double default_area_mm2 = 6.0;     // 2 mm × 3 mm UDFN 封装
}  // namespace

Rng90::Rng90(sc_core::sc_module_name name, BlockSource source, Timing timings)
    : sc_module(name), source_(std::move(source)), timings_(timings) {
    m_cfgs.module_name = "rng90";
    m_cfgs.version = 0.1;
    m_cfgs.category = "对抗-真随机数发生器TRNG";
    m_cfgs.reference_device = "Microchip RNG90";
    m_cfgs.timing_profile = "custom";
    m_cfgs.first_latency_ns = timings.first.to_seconds() * 1e9;
    m_cfgs.latency_ns = timings.subsequent.to_seconds() * 1e9;
    m_cfgs.power_mw = default_power_mw;
    m_cfgs.area_mm2 = default_area_mm2;
    init(timings);
}

Rng90::Rng90(sc_core::sc_module_name name, const configs& cfgs, BlockSource source)
    : sc_module(name), m_cfgs(cfgs), source_(std::move(source)),
      timings_{sc_core::sc_time(cfgs.first_latency_ns, sc_core::SC_NS),
               sc_core::sc_time(cfgs.latency_ns, sc_core::SC_NS)} {
    init(timings_);
}

Rng90::Rng90(sc_core::sc_module_name name, const std::string& config_file, BlockSource source)
    : Rng90(name, get_configs_from_json(config_file.c_str()), std::move(source))
{}

void Rng90::init(const Timing& timing) {
    if (!source_ || timing.first <= sc_core::SC_ZERO_TIME ||
        timing.subsequent <= sc_core::SC_ZERO_TIME) {
        throw std::invalid_argument("RNG90 needs a block source and two positive execution times");
    }
    socket.register_b_transport(this, &Rng90::transport);
    SC_METHOD(complete_if_due);
    sensitive << completion_;
    dont_initialize();
}

void Rng90::start_new_session() {
    completion_.cancel();
    deadline_ = sc_core::SC_ZERO_TIME;
    state_ = State::idle;
    first_ = true;
    error_ = 0;
    block_.fill(0);
}

void Rng90::complete_if_due() {
    if (state_ != State::busy || sc_core::sc_time_stamp() < deadline_) {
        return;
    }
    first_ = false;
    if (auto sample = source_()) {
        block_ = *sample;
        state_ = State::ready;
    } else {
        error_ = execution_error;
        state_ = State::error;
    }
}

tlm::tlm_response_status Rng90::submit(const unsigned char* data, unsigned length) {
    if (state_ == State::busy) {
        return tlm::TLM_GENERIC_ERROR_RESPONSE;
    }
    block_.fill(0);
    if (length != random_command_bytes || data[0] != random_opcode ||
        data[1] != 0 || data[2] != 0 || data[3] != 0) {
        error_ = parse_error;
        state_ = State::error;
        return tlm::TLM_OK_RESPONSE;
    }

    // The 20 command data bytes are required and do not feed the block source.
    error_ = 0;
    state_ = State::busy;
    const auto latency = first_ ? timings_.first : timings_.subsequent;
    deadline_ = sc_core::sc_time_stamp() + latency;
    completion_.notify(latency);
    return tlm::TLM_OK_RESPONSE;
}

tlm::tlm_response_status Rng90::read_response(unsigned char* data, unsigned length) const {
    if (state_ == State::ready) {
        if (length != block_.size()) {
            return tlm::TLM_BURST_ERROR_RESPONSE;
        }
        std::copy(block_.begin(), block_.end(), data);
        return tlm::TLM_OK_RESPONSE;
    }
    if (state_ == State::error) {
        if (length != 1) {
            return tlm::TLM_BURST_ERROR_RESPONSE;
        }
        data[0] = error_;
        return tlm::TLM_OK_RESPONSE;
    }
    return tlm::TLM_GENERIC_ERROR_RESPONSE;
}

void Rng90::transport(tlm::tlm_generic_payload& payload, sc_core::sc_time& delay) {
    payload.set_dmi_allowed(false);
    if (delay != sc_core::SC_ZERO_TIME) {
        sc_core::wait(delay);
        delay = sc_core::SC_ZERO_TIME;
    }

    // Define the behavior at an exact completion time independently of delta ordering.
    complete_if_due();
    auto* data = payload.get_data_ptr();
    const unsigned length = payload.get_data_length();
    if (payload.get_byte_enable_ptr() != nullptr) {
        payload.set_response_status(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE);
        return;
    }
    if (data == nullptr) {
        payload.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
        return;
    }
    if (length == 0 || payload.get_streaming_width() < length) {
        payload.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE);
        return;
    }

    auto result = tlm::TLM_COMMAND_ERROR_RESPONSE;
    switch (payload.get_address()) {
    case command:
        if (payload.is_write()) {
            result = submit(data, length);
        }
        break;
    case status:
        if (payload.is_read()) {
            result = tlm::TLM_BURST_ERROR_RESPONSE;
            if (length == 1) {
                data[0] = static_cast<std::uint8_t>(state_);
                result = tlm::TLM_OK_RESPONSE;
            }
        }
        break;
    case response:
        if (payload.is_read()) {
            result = read_response(data, length);
        }
        break;
    case restart:
        if (payload.is_write()) {
            if (length != 1) {
                result = tlm::TLM_BURST_ERROR_RESPONSE;
            } else if (data[0] == 1) {
                start_new_session();
                result = tlm::TLM_OK_RESPONSE;
            }
        }
        break;
    default:
        result = tlm::TLM_ADDRESS_ERROR_RESPONSE;
        break;
    }
    payload.set_response_status(result);
}

}  // namespace rng90
