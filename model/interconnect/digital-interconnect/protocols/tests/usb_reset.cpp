// A USB reset retires the HFC sequence, including a no-STOP segment being
// acknowledged by a real ConvertChip. The target's RTL-facing extension is untouched.
#include "usb4604.h"
#include "convertchip.h"
#include <iostream>
#include <fstream>
#include <cstdio>
#include <unistd.h>
#include <nlohmann/json.hpp>
#include <tlm_utils/simple_initiator_socket.h>

namespace usb = interconnect::usb;
namespace i2c = interconnect::i2c;
using namespace sc_core;

struct Bench : sc_module {
    USB4604 hub;
    ConvertChip bridge;
    tlm_utils::simple_initiator_socket<Bench> host{"host"}, target{"target"};
    tlm_utils::simple_target_socket<Bench> tap{"tap"}, spi{"spi"};
    sc_signal<bool> rst_n, irq;
    sc_signal<sc_dt::sc_uint<3>> straps, cs;
    sc_event reset_during_callback;
    bool inject_reset = false, repeated = false;
    unsigned errors = 0;

    SC_HAS_PROCESS(Bench);
    Bench(sc_module_name n, const char* usb_json, const char* bridge_json)
        : sc_module(n), hub("hub", usb_json), bridge("bridge", bridge_json) {
        host.bind(hub.upstream);
        hub.i2c.bind(tap);
        tap.register_b_transport(this, &Bench::segment);
        target.bind(bridge.i2c);
        bridge.spi.bind(spi);
        spi.register_b_transport(this, &Bench::spi_sink);
        bridge.rst_n(rst_n); bridge.addr_pins(straps); bridge.spi_csb(cs); bridge.irq_n(irq);
        SC_THREAD(run);
        SC_THREAD(reset_host);
    }

    void expect(bool success, const char* message) {
        if (!success) { ++errors; std::cerr << sc_time_stamp() << ": " << message << '\n'; }
    }

    void segment(tlm::tlm_generic_payload& tx, sc_time& delay) {
        repeated = tx.get_extension<i2c::Extension>()->repeated_start;
        if (inject_reset) {
            inject_reset = false;
            reset_during_callback.notify(sc_time(1, SC_US));
        }
        target->b_transport(tx, delay);
    }

    void spi_sink(tlm::tlm_generic_payload& tx, sc_time&) { tx.set_response_status(tlm::TLM_OK_RESPONSE); }

    usb::Handshake control(uint8_t address, uint8_t type, uint8_t command, uint16_t value,
                           uint16_t index = 0, uint8_t* data = nullptr, unsigned count = 0) {
        tlm::tlm_generic_payload tx;
        auto* frame = new usb::UsbExtension;
        tx.set_extension(frame);
        tx.set_command(tlm::TLM_WRITE_COMMAND);
        tx.set_data_ptr(data); tx.set_data_length(count);
        frame->device_address = address;
        frame->setup = {type, command, value, index, static_cast<uint16_t>(count)};
        sc_time delay = SC_ZERO_TIME;
        host->b_transport(tx, delay);
        return frame->handshake;
    }

    void start_session(bool address_hub) {
        if (address_hub) expect(control(0, 0, 5, 1) == usb::Handshake::ack, "SET_ADDRESS hub");
        expect(control(1, 0x23, 3, 4, 5) == usb::Handshake::ack, "HFC PORT_RESET");
        expect(control(0, 0, 5, 5) == usb::Handshake::ack, "SET_ADDRESS HFC");
        expect(control(5, 0x41, 0x70, 0) == usb::Handshake::ack, "enter HFC I2C mode");
    }

    usb::Handshake write(bool stop, unsigned address_offset = 0) {
        // F0 config command to the address latched by ConvertChip from straps.
        uint8_t bytes[] = {0xf0, 0x01};
        const uint16_t value = (stop ? 0x300 : 0x200) | ((bridge.status().address + address_offset) << 1);
        return control(5, 0x41, 0x71, value, 0, bytes, sizeof(bytes));
    }

    tlm::tlm_response_status explicit_i2c(unsigned offset, bool repeated_start, bool stop, bool combined = false) {
        // Address probe has no bytes to commit; a combined probe requests one result byte.
        tlm::tlm_generic_payload tx;
        i2c::init_payload(tx, tlm::TLM_WRITE_COMMAND, bridge.status().address + offset, nullptr, 0);
        auto* ext = new i2c::Extension;
        tx.set_extension(ext);
        ext->repeated_start = repeated_start;
        ext->stop = stop;
        ext->read_len = combined ? 1 : 0;
        sc_time delay = SC_ZERO_TIME;
        target->b_transport(tx, delay);
        return tx.get_response_status();
    }

    void reset_usb() {
        auto speed = usb::Speed::high;
        expect(usb::send_event(host, usb::BusEvent::reset, speed), "bus reset");
    }

    void reset_host() {
        wait(reset_during_callback);
        reset_usb();
    }

    void run() {
        wait(1, SC_US);
        rst_n.write(true);
        wait(2, SC_US);
        expect(explicit_i2c(1, false, false) == tlm::TLM_ADDRESS_ERROR_RESPONSE,
               "unmatched address without STOP");
        expect(explicit_i2c(0, true, true) == tlm::TLM_OK_RESPONSE,
               "same bus repeated START after address NACK");
        expect(explicit_i2c(1, false, true, true) == tlm::TLM_ADDRESS_ERROR_RESPONSE,
               "combined write/read aborted at first address");
        expect(explicit_i2c(0, false, true) == tlm::TLM_OK_RESPONSE,
               "aborted complete combined operation releases bus for a fresh START");
        start_session(true);
        expect(write(false, 1) == usb::Handshake::stall && !repeated, "HFC reports no-STOP address NACK");
        expect(write(false) == usb::Handshake::ack && !repeated, "fresh START");
        expect(write(false) == usb::Handshake::ack && repeated, "same-session repeated START");
        reset_usb();
        start_session(true);
        expect(write(false) == usb::Handshake::ack && !repeated, "fresh START after upstream USB reset");
        start_session(false);
        expect(write(true) == usb::Handshake::ack && !repeated, "fresh START after HFC port reset");
        wait(50, SC_US);
        inject_reset = true;
        expect(write(false) != usb::Handshake::ack, "in-flight transfer cancelled");
        start_session(true);
        expect(write(true) == usb::Handshake::ack && !repeated, "old callback could not reopen bus");
        sc_stop();
    }
};

int sc_main(int argc, char** argv) {
    if (argc != 3) return 2;
    // Select a clock supported by the RTL-derived target (100/400 kHz).
    std::ifstream input(argv[1]);
    auto config = nlohmann::json::parse(input);
    config["hfc_i2c_clock"]["value"] = 400000;
    char path[] = "/tmp/usb_reset_config_XXXXXX";
    const int fd = mkstemp(path);
    if (fd < 0) return 2;
    close(fd);
    std::ofstream(path) << config.dump();
    Bench bench("bench", path, argv[2]);
    std::remove(path);
    sc_start();
    return bench.errors ? 1 : 0;
}
