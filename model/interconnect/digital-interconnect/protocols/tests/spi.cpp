#include "sc18is606.h"
#include "mcp23s17.h"

#include <array>
#include <iostream>

using namespace sc_core;
using namespace tlm;

struct SpiChain : sc_module {
    tlm_utils::simple_initiator_socket<SpiChain> host{"host"};
    SC18IS606 bridge;
    MCP23S17 gpio;
    sc_signal<bool> reset_n, irq_n, int_a, int_b;
    sc_signal<sc_dt::sc_uint<3>> cs_in, cs_out, cs_oe;
    sc_signal<sc_dt::sc_uint<16>> io_in, io_out, io_oe;
    bool passed = false;

    SC_HAS_PROCESS(SpiChain);
    SpiChain(sc_module_name name, const char* bridge_config, const char* gpio_config)
        : sc_module(name), bridge("bridge", bridge_config), gpio("gpio", gpio_config) {
        host.bind(bridge.i2c);
        bridge.spi.bind(gpio.spi);
        bridge.reset_n(reset_n);
        bridge.int_n(irq_n);
        bridge.cs_in(cs_in);
        bridge.cs_out(cs_out);
        bridge.cs_oe(cs_oe);
        gpio.reset_n(reset_n);
        gpio.io_in(io_in);
        gpio.io_out(io_out);
        gpio.io_oe(io_oe);
        gpio.int_a(int_a);
        gpio.int_b(int_b);
        SC_THREAD(run);
    }

    bool i2c(tlm_command command, unsigned char* data, unsigned length) {
        tlm_generic_payload tx;
        tx.set_command(command);
        tx.set_address(bridge.address());
        tx.set_data_ptr(data);
        tx.set_data_length(length);
        sc_time delay = SC_ZERO_TIME;
        host->b_transport(tx, delay);
        return tx.is_response_ok();
    }

    bool exchange(std::array<unsigned char, 4> request, unsigned char expected_miso) {
        const sc_time start = sc_time_stamp();
        if (!i2c(TLM_WRITE_COMMAND, request.data(), request.size())) return false;
        wait(sc_time(1, SC_MS), irq_n.negedge_event());
        // Default JSON: I2C (one address plus four data bytes) at 400 kHz,
        // then SPI (three full-duplex bytes) at 1.875 MHz.
        const sc_time elapsed = sc_time_stamp() - start;
        if (irq_n.read() || elapsed != sc_time(125300, SC_NS)) {
            std::cerr << "Expected completion in 125300 ns; observed " << elapsed << '\n';
            return false;
        }
        std::array<unsigned char, 3> response{};
        return i2c(TLM_READ_COMMAND, response.data(), response.size()) &&
               response.back() == expected_miso;
    }

    void run() {
        reset_n.write(true);
        wait(1, SC_US);
        // MCP23S17 opcode 0x40 writes IODIRA, 0x41 reads the same register.
        if (!exchange({1, 0x40, 0, 0xf0}, 0xff) || gpio.reg(0) != 0xf0) return;
        if (!exchange({1, 0x41, 0, 0}, 0xf0)) return;

        tlm_generic_payload invalid;
        sc_time delay = SC_ZERO_TIME;
        gpio.b_transport(invalid, delay);
        passed = invalid.get_response_status() == TLM_GENERIC_ERROR_RESPONSE;
    }
};

int sc_main(int argc, char** argv) {
    if (argc != 3) return 2;
    SpiChain bench("bench", argv[1], argv[2]);
    sc_start();
    return bench.passed ? 0 : 1;
}
