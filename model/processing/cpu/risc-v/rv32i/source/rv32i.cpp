#include "rv32i.h"
#include "Vrv32i_cpu_bench_soc.h"

#include <cmath>
#include <stdexcept>

namespace {
sc_core::sc_time clock_period(const Rv32i::configs& cfgs) {
    const double frequency = cfgs.clock_hz;
    if (!std::isfinite(frequency) || frequency <= 0.0)
        throw std::invalid_argument("RV32I clock_hz must be finite and positive");

    const auto period = sc_core::sc_time(1.0 / frequency, sc_core::SC_SEC);
    if (period < sc_core::sc_get_time_resolution() * 2.0)
        throw std::invalid_argument("RV32I clock period is below the simulation resolution");
    return period;
}
}  // namespace

Rv32i::Rv32i(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name),
      clk("clk", clock_period(cfgs)),
      m_cfgs(cfgs),
      dut_(std::make_unique<Vrv32i_cpu_bench_soc>("dut")) {
    if (m_cfgs.imem_bytes != imem_words * 4U || m_cfgs.dmem_bytes != dmem_words * 4U
        || m_cfgs.tlm_bus_width_bits != 32 || m_cfgs.cores != 1 || m_cfgs.hardware_threads != 1
        || m_cfgs.isa != "RV32I")
        throw std::invalid_argument("RV32I JSON does not match the generated model configuration");

    dut_->clk_i(clk);
    dut_->rst_ni(reset_n);
    dut_->run_i(run_en);
    dut_->prog_we_i(prog_we);
    dut_->prog_data_i(prog_data);
    dut_->gpio_o(gpio);
    dut_->halted_o(halted);
    dut_->trap_o(trap);
    dut_->console_valid_o(console_valid);
    dut_->console_data_o(console_data);
    dut_->result_o(result);
    control.register_b_transport(this, &Rv32i::b_transport);
}

Rv32i::Rv32i(sc_core::sc_module_name name, const std::string& config_file)
    : Rv32i(name, get_configs_from_json(config_file.c_str())) {}

Rv32i::~Rv32i() = default;

void Rv32i::finalize() { dut_->final(); }

void Rv32i::b_transport(tlm::tlm_generic_payload& tx, sc_core::sc_time& delay) {
    // 先消耗发起端给出的到达时间注释，再驱动 RTL 引脚
    if (delay != sc_core::SC_ZERO_TIME) {
        wait(delay);
        delay = sc_core::SC_ZERO_TIME;
    }
    ++transactions;
    const auto fail = [&](tlm::tlm_response_status status) {
        ++rejected_transactions;
        tx.set_response_status(status);
    };

    auto* const bytes = tx.get_data_ptr();
    if (!bytes || tx.get_data_length() != 4 || tx.get_streaming_width() < 4) {
        fail(tlm::TLM_BURST_ERROR_RESPONSE);
        return;
    }
    if (tx.get_byte_enable_ptr()) {
        fail(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE);
        return;
    }
    const auto address = tx.get_address();
    if ((address & 3U) || address > 0x1c) {
        fail(tlm::TLM_ADDRESS_ERROR_RESPONSE);
        return;
    }

    if (tx.is_write()) {
        if (address > 0x0c) {
            fail(tlm::TLM_COMMAND_ERROR_RESPONSE);
            return;
        }
        std::uint32_t value = 0;
        for (unsigned index = 0; index < 4; ++index)
            value |= std::uint32_t(bytes[index]) << (8 * index);
        if ((address == 8 && value > 15) || (address != 8 && value > 1)) {
            fail(tlm::TLM_GENERIC_ERROR_RESPONSE);
            return;
        }
        switch (address) {
            case 0x00: reset_n.write(value != 0); break;
            case 0x04: run_en.write(value != 0); break;
            case 0x08: prog_data.write(value); break;
            case 0x0c: prog_we.write(value != 0); break;
        }
    } else if (tx.is_read()) {
        std::uint32_t value = 0;
        switch (address) {
            case 0x00: value = reset_n.read(); break;
            case 0x04: value = run_en.read(); break;
            case 0x08: value = prog_data.read().to_uint(); break;
            case 0x0c: value = prog_we.read(); break;
            case 0x10: value = unsigned(halted.read()) | (unsigned(trap.read()) << 1); break;
            case 0x14: value = gpio.read().to_uint(); break;
            case 0x18: value = result.read().to_uint(); break;
            case 0x1c: value = console_data.read().to_uint() | (unsigned(console_valid.read()) << 8); break;
        }
        for (unsigned index = 0; index < 4; ++index)
            bytes[index] = static_cast<unsigned char>(value >> (8 * index));
    } else {
        fail(tlm::TLM_COMMAND_ERROR_RESPONSE);
        return;
    }
    tx.set_response_status(tlm::TLM_OK_RESPONSE);
}
