// One host enumerates two real hub models through their common USB interface.
#include "../usb.h"
#include "usb2514b.h"
#include "usb4604.h"
#include <iostream>
#include <tlm_utils/simple_initiator_socket.h>

namespace usb = interconnect::usb;
using namespace sc_core;

struct Rig : sc_module {
    USB2514B upstream;
    USB4604 downstream;
    tlm_utils::simple_initiator_socket<Rig> host{"host"};
    tlm_utils::simple_initiator_socket<Rig> smbus{"smbus"};
    tlm_utils::simple_target_socket<Rig> full_speed_function{"full_speed_function"};
    sc_signal<bool> reset_n, vbus, local_power, overcurrent_n[4], power[4], suspend, high_speed;
    uint8_t function_address = 0;
    int failures = 0;

    SC_HAS_PROCESS(Rig);
    Rig(sc_module_name name, const char* parent_config, const char* child_config)
        : sc_module(name), upstream("upstream", parent_config), downstream("downstream", child_config) {
        host.bind(upstream.upstream);
        smbus.bind(upstream.smbus);
        upstream.downstream[0].bind(downstream.upstream);
        downstream.downstream[0].bind(full_speed_function);
        full_speed_function.register_b_transport(this, &Rig::function_transfer);
        upstream.reset_n(reset_n);
        upstream.vbus_det(vbus);
        upstream.local_pwr(local_power);
        upstream.susp_ind(suspend);
        upstream.hs_ind(high_speed);
        reset_n.write(true);
        vbus.write(true);
        local_power.write(true);
        for (unsigned p = 0; p < USB2514B::kPorts; ++p) {
            upstream.ocs_n[p](overcurrent_n[p]);
            upstream.prtpwr[p](power[p]);
            overcurrent_n[p].write(true);
        }
        SC_THREAD(run);
    }

    void function_transfer(tlm::tlm_generic_payload& tx, sc_time& delay) {
        auto* ext = usb::begin(tx, delay);
        if (!ext) return;
        if (tx.get_command() == tlm::TLM_IGNORE_COMMAND) {
            if (ext->event() == usb::BusEvent::reset) function_address = 0;
            ext->speed = usb::Speed::full;
            usb::answer(tx, *ext, usb::Handshake::ack);
        } else if (ext->device_address != function_address) {
            usb::answer(tx, *ext, usb::Handshake::none);
        } else if (ext->type == usb::TransferType::control && ext->setup.bRequest == 5) {
            function_address = static_cast<uint8_t>(ext->setup.wValue);
            usb::answer(tx, *ext, usb::Handshake::ack);
        } else {
            usb::answer(tx, *ext, usb::Handshake::nak);
        }
    }

    void check(bool ok, const char* description) {
        if (!ok) {
            ++failures;
            std::cerr << sc_time_stamp() << ": " << description << '\n';
        }
    }

    usb::Handshake control(uint8_t address, uint8_t recipient, uint8_t request, uint16_t value,
                           uint16_t index = 0, uint8_t* data = nullptr, unsigned size = 0) {
        usb::UsbExtension ext;
        ext.device_address = address;
        ext.in = (recipient & 0x80) != 0;
        ext.setup = {recipient, request, value, index, static_cast<uint16_t>(size)};
        tlm::tlm_generic_payload tx;
        tx.set_command(ext.in ? tlm::TLM_READ_COMMAND : tlm::TLM_WRITE_COMMAND);
        tx.set_data_ptr(data);
        tx.set_data_length(size);
        tx.set_extension(&ext);
        sc_time delay = SC_ZERO_TIME;
        host->b_transport(tx, delay);
        tx.clear_extension(&ext);
        check(tx.is_response_ok() == (ext.handshake != usb::Handshake::none), "USB/TLM response mismatch");
        check(ext.actual_length <= size, "host buffer length exceeded");
        return ext.handshake;
    }

    void run() {
        wait(1, SC_MS);  // USB2514B strap sampling and attach
        auto speed = usb::Speed::high;
        check(usb::send_event(host, usb::BusEvent::reset, speed), "hub bus reset");
        const sc_time parent_start = sc_time_stamp();
        check(control(0, 0, 5, 3) == usb::Handshake::ack, "address parent");
        const sc_time direct_duration = sc_time_stamp() - parent_start;
        check(control(3, 0, 9, 1) == usb::Handshake::ack, "configure parent");
        check(control(3, 0x23, 3, 8, 1) == usb::Handshake::ack, "power downstream port");
        check(control(3, 0x23, 3, 4, 1) == usb::Handshake::ack, "reset downstream port");
        wait(11, SC_MS);  // port reset drives a bus event across the real socket
        const sc_time child_start = sc_time_stamp();
        check(control(0, 0, 5, 7) == usb::Handshake::ack && downstream.hub_address() == 7,
              "same host must address USB4604 through USB2514B");
        check(sc_time_stamp() - child_start == direct_duration + sc_time(upstream.get_latency(), SC_NS),
              "forwarded SET_ADDRESS must charge one serialization and one hub round trip");
        uint8_t reply[2]{};
        check(control(7, 0xA3, 0, 0, 5, reply, sizeof(reply)) == usb::Handshake::ack && (reply[0] & 1),
              "truncated child port status");
        check(control(7, 0x80, 6, 0x0100, 0, reply, sizeof(reply)) == usb::Handshake::stall,
              "unmodeled child descriptor returns USB STALL");
        check(control(12, 0, 9, 1) == usb::Handshake::none, "unattached USB address");
        // Both hubs inspect this address; only the root can occupy the wire.
        usb::UsbExtension in;
        in.device_address = 12;
        in.endpoint = 1;
        in.in = true;
        in.type = usb::TransferType::bulk;
        tlm::tlm_generic_payload absent;
        uint8_t buffer[1024]{};
        absent.set_command(tlm::TLM_READ_COMMAND);
        absent.set_data_ptr(buffer);
        absent.set_data_length(sizeof(buffer));
        absent.set_extension(&in);
        sc_time wire_delay = SC_ZERO_TIME;
        const auto start = sc_time_stamp();
        host->b_transport(absent, wire_delay);
        absent.clear_extension(&in);
        check(absent.get_response_status() == tlm::TLM_ADDRESS_ERROR_RESPONSE &&
              in.actual_length == 0 && in.handshake == usb::Handshake::none, "absent bulk IN");
        check(sc_time_stamp() - start == sc_time(40 * 8 / 480e6, SC_SEC),
              "unanswered bulk IN must only charge one empty upstream token slot");
        check(control(7, 0x23, 3, 8, 1) == usb::Handshake::ack, "power full-speed function");
        check(control(7, 0x23, 3, 4, 1) == usb::Handshake::ack, "reset full-speed function");
        check(control(0, 0, 5, 14) == usb::Handshake::ack && function_address == 14,
              "address full-speed function through both hubs");
        usb::UsbExtension out;
        out.type = usb::TransferType::bulk;
        out.device_address = 14;
        out.endpoint = 1;
        tlm::tlm_generic_payload write;
        write.set_command(tlm::TLM_WRITE_COMMAND);
        write.set_data_ptr(buffer);
        write.set_data_length(sizeof(buffer));
        write.set_extension(&out);
        const auto sent = sc_time_stamp();
        host->b_transport(write, wire_delay);
        write.clear_extension(&out);
        check(write.is_response_ok() && out.handshake == usb::Handshake::nak && out.actual_length == 0,
              "rejected bulk OUT must reach the full-speed function");
        // The TT translates one rejected 64-byte DATA packet. The high-speed
        // parent relays that same packet and adds its round trip.
        const auto expected = sc_time((64 + 40) * 8 / 480e6 + (64 + 16) * 8 / 12e6, SC_SEC)
                            + sc_time(upstream.get_latency(), SC_NS);
        const auto measured = sc_time_stamp() - sent;
        check(measured + sc_get_time_resolution() >= expected && measured <= expected + sc_get_time_resolution(),
              "both hubs must honor the full-speed function's first rejected packet size");
        check(control(3, 0x23, 3, 4, 1) == usb::Handshake::ack, "second port reset");
        wait(11, SC_MS);
        check(downstream.hub_address() == 0, "USB4604 reset restores its default address");
        tlm::tlm_generic_payload missing_extension;
        sc_time delay = SC_ZERO_TIME;
        host->b_transport(missing_extension, delay);
        check(missing_extension.get_response_status() == tlm::TLM_COMMAND_ERROR_RESPONSE,
              "missing USB extension must return an error");
        sc_stop();
    }
};

int sc_main(int argc, char** argv) {
    if (argc != 3) return 2;
    Rig rig("rig", argv[1], argv[2]);
    sc_start();
    return rig.failures == 0 ? 0 : 1;
}
