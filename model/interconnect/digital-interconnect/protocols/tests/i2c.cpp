#include "../i2c.h"
#include "sc18is604.h"
#include "pca9548a.h"
#include "pca9555.h"
#include "ds2482.h"
#include <iostream>

using namespace sc_core;
using namespace tlm;

// Whole-transaction legacy device: acknowledges a write but cannot execute a
// repeated START. The switch and bridge must not fabricate a successful read.
struct LegacyDevice : sc_module {
    tlm_utils::simple_target_socket<LegacyDevice> input{"input"};
    explicit LegacyDevice(sc_module_name n) : sc_module(n) {
        input.register_b_transport(this, &LegacyDevice::receive);
    }
    void receive(tlm_generic_payload& tx, sc_time&) {
        auto* frame = tx.get_extension<interconnect::i2c::Extension>();
        if (tx.get_address() == 0x33 && frame && frame->read_len) {
            frame->nack_at = static_cast<int>(tx.get_data_length() + 1); // NACK second address
        }
        if (tx.get_address() == 0x34 && frame && frame->read_len == 1) {
            frame->rx.at(0) = 0x5a; // Compatibility with clients that expect preallocated storage.
            frame->combined_handled = true;
            tx.set_response_status(TLM_OK_RESPONSE);
            return;
        }
        if (tx.get_address() == 0x35) return; // A broken stub must not inherit caller's OK.
        tx.set_response_status(tx.get_address() == 0x32 ? TLM_OK_RESPONSE : TLM_ADDRESS_ERROR_RESPONSE);
    }
};

struct Bench : sc_module {
    SC_HAS_PROCESS(Bench);
    SC18IS604 bridge;
    PCA9548A mux;
    PCA9555 gpio;
    DS2482 one_wire;
    sc_signal<bool> strong_pullup;
    sc_vector<LegacyDevice> idle{"idle", 7};
    tlm_utils::simple_initiator_socket<Bench> host{"host"};
    sc_signal<bool> reset, cs, irq, gpio_irq;
    sc_signal<sc_dt::sc_uint<5>> bridge_input, bridge_output, bridge_oe;
    sc_signal<sc_dt::sc_uint<16>> gpio_input, gpio_output, gpio_oe;
    sc_event reset_request;
    bool done = false;
    unsigned errors = 0;

    Bench(sc_module_name n, char** configs) : sc_module(n), bridge("bridge", configs[0]),
        mux("mux", configs[1]), gpio("gpio", configs[2]), one_wire("one_wire", configs[3]) {
        host.bind(bridge.spi);
        bridge.i2c.bind(mux.i2c);
        mux.ch[0].bind(gpio.i2c);
        mux.ch[1].bind(idle[0].input);
        mux.ch[2].bind(one_wire.i2c);
        one_wire.ow.bind(idle[1].input);
        one_wire.pctlz(strong_pullup);
        for (unsigned i = 2; i < idle.size(); ++i) mux.ch[i + 1].bind(idle[i].input);
        bridge.reset_n(reset); bridge.cs_n(cs); bridge.int_n(irq);
        bridge.gpio_in(bridge_input); bridge.gpio_out(bridge_output); bridge.gpio_oe(bridge_oe);
        mux.reset_n(reset);
        gpio.io_in(gpio_input); gpio.io_out(gpio_output); gpio.io_oe(gpio_oe); gpio.int_n(gpio_irq);
        reset.write(true); cs.write(true); gpio_input.write(0xffff);
        SC_THREAD(run);
        SC_THREAD(pulse_reset);
    }

    void expect(bool condition, const char* message) {
        if (!condition) { ++errors; std::cerr << message << " at " << sc_time_stamp() << '\n'; }
    }
    std::vector<unsigned char> spi(std::vector<unsigned char> bytes) {
        tlm_generic_payload tx;
        SC18IS604::SpiExtension frame;
        frame.mode = 3;
        frame.sclk_hz = 1e6;
        tx.set_command(TLM_WRITE_COMMAND);
        tx.set_address(1);
        tx.set_data_ptr(bytes.data());
        tx.set_data_length(bytes.size());
        tx.set_streaming_width(bytes.size());
        tx.set_extension(&frame);
        sc_time delay = SC_ZERO_TIME;
        host->b_transport(tx, delay);
        tx.clear_extension(&frame);
        expect(tx.is_response_ok(), "SPI transaction failed");
        return frame.miso;
    }

    void pulse_reset() {
        wait(reset_request);
        wait(120, SC_US);
        reset.write(false);
        wait(2, SC_US);
        reset.write(true);
        wait(reset_request);
        reset.write(false); // Hold reset while the host probes the local address.
    }

    void run() {
        wait(1, SC_NS);
        // Exercise backwards-compatible transfers with no extension, including
        // two enabled channels, a real device and another target which NACKs.
        unsigned char data = 3;
        tlm_generic_payload tx;
        sc_time delay(8, SC_NS);
        interconnect::i2c::init_payload(tx, TLM_WRITE_COMMAND, 0x70, &data, 1);
        bridge.i2c->b_transport(tx, delay);
        expect(tx.is_response_ok() && delay == SC_ZERO_TIME, "mux setup");
        data = 6;
        interconnect::i2c::init_payload(tx, TLM_WRITE_COMMAND, 0x20, &data, 1);
        auto start = sc_time_stamp();
        bridge.i2c->b_transport(tx, delay);
        expect(tx.is_response_ok(), "legacy pointer write");
        expect(sc_time_stamp() - start == sc_time(180, SC_US) + sc_time(300, SC_PS),
               "100 kHz address and data must occupy the wire once");

        // Reuse both objects across responders; do not pre-clear their results.
        interconnect::i2c::Extension reused;
        reused.read_len = 1;
        tx.set_extension(&reused);
        bridge.i2c->b_transport(tx, delay);
        expect(tx.is_response_ok() && reused.combined_handled && reused.rx == std::vector<unsigned char>{0xff},
               "real GPIO returned no combined read");
        tx.set_address(0x32);
        bridge.i2c->b_transport(tx, delay);
        expect(tx.get_response_status() == TLM_COMMAND_ERROR_RESPONSE && !reused.combined_handled && reused.rx.empty(),
               "legacy device inherited the previous read result");
        tx.set_address(0x33);
        bridge.i2c->b_transport(tx, delay);
        expect(tx.get_response_status() == TLM_ADDRESS_ERROR_RESPONSE && reused.nack_at == 2,
               "fan-out lost repeated START address NACK position");
        tx.set_address(0x34);
        bridge.i2c->b_transport(tx, delay);
        expect(tx.is_response_ok() && reused.combined_handled && reused.rx == std::vector<unsigned char>{0x5a},
               "compatible target did not receive a fresh, preallocated reply buffer");
        tx.set_address(0x35);
        reused.read_len = 0;
        bridge.i2c->b_transport(tx, delay);
        expect(!tx.is_response_ok(), "incomplete branch inherited caller's previous OK");
        tx.clear_extension(&reused);

        spi({0x20, 0x02, 5}); // 375 kHz from the bridge takes precedence over the 100 kHz target default.
        spi({0x02, 1, 1, 0x40, 6, 0x41});
        start = sc_time_stamp();
        wait(irq.negedge_event());
        expect(sc_time_stamp() - start == sc_time(35 + 4 * 24, SC_US) + sc_time(300, SC_PS),
               "bridge setup plus repeated START timing");
        expect(bridge.i2c_stat() == 0xf0 && gpio.reg(6) == 0xff, "valid combined transaction");
        expect(spi({0x06, 0}) == std::vector<unsigned char>({0, 0xff}), "repeated START readback");
        spi({0x21, 4, 0}); // clear the completion IRQ

        spi({0x02, 1, 1, 0x64, 6, 0x65});
        wait(irq.negedge_event());
        expect(bridge.i2c_stat() == 0xf2, "unsupported combined operation must not return zeros and success");
        spi({0x21, 4, 0});
        spi({0x20, 3, 1}); // Enable timeout; an absent address only consumes nine SCL periods.
        spi({0x01, 250, 0x7f});
        wait(irq.negedge_event());
        expect(bridge.i2c_stat() == 0xf1, "long read of absent address must report address NACK");
        spi({0x21, 4, 0});
        // The refused first data byte ends the wire before the bridge timeout.
        spi({0x00, 1, 0xe0, 7});
        wait(irq.negedge_event());
        spi({0x21, 4, 0});
        std::vector<unsigned char> invalid(35, 0xff);
        invalid[0] = 0; invalid[1] = 32; invalid[2] = 0x30; // DS2482 address 0x18
        spi(invalid);
        start = sc_time_stamp();
        wait(irq.negedge_event());
        expect(bridge.i2c_stat() == 0xf2, "first data byte NACK must not become a long-frame timeout");
        expect(sc_time_stamp() - start == sc_time(35 + 2 * 24, SC_US) + sc_time(300, SC_PS),
               "DS2482 address and refused opcode must occupy exactly two bytes");
        spi({0x21, 4, 0});
        for (unsigned refused : {2u, 3u}) {
            std::vector<unsigned char> bytes{0xe1, static_cast<unsigned char>(refused == 2 ? 0 : 0xf0), 0, 0};
            interconnect::i2c::init_payload(tx, TLM_WRITE_COMMAND, 0x18, bytes.data(), bytes.size());
            interconnect::i2c::Extension response;
            tx.set_extension(&response);
            bridge.i2c->b_transport(tx, delay);
            tx.clear_extension(&response);
            expect(tx.get_response_status() == TLM_GENERIC_ERROR_RESPONSE && response.nack_at == int(refused),
                   "DS2482 refused parameter or first extra byte reported at wrong wire offset");
        }
        spi({0x00, 1, 0xe0, 3});
        wait(irq.negedge_event());
        spi({0x21, 4, 0});
        data = 1;
        interconnect::i2c::init_payload(tx, TLM_WRITE_COMMAND, 0x70, &data, 1);
        interconnect::i2c::Extension no_stop;
        no_stop.stop = false;
        tx.set_extension(&no_stop);
        start = sc_time_stamp();
        bridge.i2c->b_transport(tx, delay);
        tx.clear_extension(&no_stop);
        expect(sc_time_stamp() - start == sc_time(90, SC_US), "mux STOP restriction must charge address phase");
        expect(tx.get_response_status() == TLM_COMMAND_ERROR_RESPONSE && mux.ctrl() == 3,
               "local control write changed routes without STOP");

        reset_request.notify(SC_ZERO_TIME);
        bridge.i2c->b_transport(tx, delay);
        expect(!tx.is_response_ok() && reset.read() && mux.ctrl() == 0,
               "in-flight control write survived a complete reset pulse");
        reset_request.notify(SC_ZERO_TIME);
        wait(1, SC_NS);
        tx.set_extension(&no_stop);
        start = sc_time_stamp();
        bridge.i2c->b_transport(tx, delay);
        tx.clear_extension(&no_stop);
        expect(tx.get_response_status() == TLM_ADDRESS_ERROR_RESPONSE && no_stop.nack_at == 0
                   && sc_time_stamp() - start == sc_time(90, SC_US),
               "local address under reset must NACK before checking STOP");
        done = true;
        sc_stop();
    }
};

int sc_main(int argc, char** argv) {
    if (argc != 5) return 2;
    Bench bench("bench", argv + 1);
    sc_start(sc_time(5, SC_MS));
    return bench.done && !bench.errors ? 0 : 1;
}
