// All four hubs share one host. VBUS can precede or follow the parent hub's startup.
#include "usb4604.h"
#include "usb2514b.h"
#include "lan9514.h"
#include <iostream>

namespace usb = interconnect::usb;
using namespace sc_core;

struct Hub2514 : sc_module {
    USB2514B chip;
    tlm_utils::simple_initiator_socket<Hub2514> smbus{"smbus"};
    sc_signal<bool> reset, vbus, local, overcurrent[4], power[4], suspend, high_speed;

    Hub2514(sc_module_name name, const char* config) : sc_module(name), chip("chip", config) {
        smbus.bind(chip.smbus);
        chip.reset_n(reset); chip.vbus_det(vbus); chip.local_pwr(local);
        chip.susp_ind(suspend); chip.hs_ind(high_speed);
        reset.write(true); local.write(true);
        for (unsigned i = 0; i < 4; ++i) {
            chip.ocs_n[i](overcurrent[i]); chip.prtpwr[i](power[i]);
            overcurrent[i].write(true);
        }
    }
};

struct LanHub : sc_module {
    LAN9514 chip;
    tlm_utils::simple_initiator_socket<LanHub> eth_in{"eth_in"};
    tlm_utils::simple_target_socket<LanHub> eth_out{"eth_out"};
    sc_signal<bool> reset, vbus, link, overcurrent[4], power[4], fdx, lnk, spd;

    LanHub(sc_module_name name, const char* config) : sc_module(name), chip("chip", config) {
        eth_in.bind(chip.eth_rx); chip.eth_tx.bind(eth_out);
        eth_out.register_b_transport(this, &LanHub::receive);
        chip.nreset(reset); chip.vbus_det(vbus); chip.eth_link(link);
        chip.led_fdx_n(fdx); chip.led_lnk_n(lnk); chip.led_spd_n(spd);
        reset.write(true); vbus.write(true); link.write(true);
        for (unsigned i = 0; i < 4; ++i) {
            chip.ocs_n[i](overcurrent[i]); chip.prtpwr[i](power[i]);
            overcurrent[i].write(true);
        }
    }

    void receive(tlm::tlm_generic_payload& tx, sc_time&) { tx.set_response_status(tlm::TLM_OK_RESPONSE); }
};

struct Bench : sc_module {
    USB4604 root;
    Hub2514 middle;
    LanHub lan;
    Hub2514 leaf;
    tlm_utils::simple_initiator_socket<Bench> host{"host"};
    unsigned errors = 0;
    sc_event reset_interruption;
    bool remove_power = false;

    SC_HAS_PROCESS(Bench);
    Bench(sc_module_name name, char** configs)
        : sc_module(name), root("root", configs[0]), middle("middle", configs[1]),
          lan("lan", configs[2]), leaf("leaf", configs[1]) {
        host.bind(root.upstream);
        root.downstream[0].bind(middle.chip.upstream);
        middle.chip.downstream[0].bind(lan.chip.upstream);
        lan.chip.downstream[0].bind(leaf.chip.upstream); // external physical port 2
        SC_THREAD(run);
        SC_THREAD(interrupt_port_reset);
    }

    void check(bool ok, const char* message) {
        if (!ok) { ++errors; std::cerr << sc_time_stamp() << ": " << message << '\n'; }
    }

    usb::Handshake command(unsigned address, uint8_t kind, uint8_t request, uint16_t value,
                           uint16_t index = 0, uint8_t* output = nullptr, unsigned length = 0) {
        tlm::tlm_generic_payload tx;
        auto* ext = new usb::UsbExtension;
        tx.set_extension(ext);
        ext->device_address = address;
        ext->in = (kind & 0x80) != 0;
        ext->setup = {kind, request, value, index, static_cast<uint16_t>(length)};
        tx.set_command(ext->in ? tlm::TLM_READ_COMMAND : tlm::TLM_WRITE_COMMAND);
        tx.set_data_ptr(output); tx.set_data_length(length);
        sc_time delay = SC_ZERO_TIME;
        host->b_transport(tx, delay);
        return ext->handshake;
    }

    uint32_t port_status(unsigned hub, unsigned port) {
        uint8_t data[4]{};
        check(command(hub, 0xa3, 0, 0, port, data, sizeof(data)) == usb::Handshake::ack, "GET_STATUS(port)");
        return data[0] | (data[1] << 8) | (data[2] << 16) | (uint32_t(data[3]) << 24);
    }

    void configure_child(unsigned parent, unsigned port, unsigned address) {
        check(command(parent, 0x23, 3, 4, port) == usb::Handshake::ack, "reset attached port");
        wait(11, SC_MS);
        check((port_status(parent, port) & 3) == 3, "connected and enabled after reset");
        check(command(0, 0, 5, address) == usb::Handshake::ack, "address child through hub chain");
        check(command(address, 0, 9, 1) == usb::Handshake::ack, "configure previously unaddressed child");
    }

    void interrupt_port_reset() {
        for (;;) {
            wait(reset_interruption);
            wait(1, SC_MS); // The root is in its 10 ms PORT_RESET operation.
            if (remove_power) {
                check(command(1, 0x23, 1, 8, 1) == usb::Handshake::ack, "remove port power");
            } else {
                usb::Speed speed = usb::Speed::high;
                check(usb::send_event(host, usb::BusEvent::reset, speed), "upstream USB reset");
            }
        }
    }

    void run() {
        constexpr uint32_t changed = 1u << 16;
        check(command(0, 0, 5, 1) == usb::Handshake::ack, "address root");
        check(command(1, 0x23, 3, 8, 1) == usb::Handshake::ack, "power first port");
        check(!(port_status(1, 1) & 1), "unpowered child is offline");
        check(command(0, 0, 5, 2) == usb::Handshake::none, "offline child must not answer");
        check(command(1, 0x23, 3, 4, 1) == usb::Handshake::stall, "offline port cannot reset");

        middle.vbus.write(true);
        wait(1, SC_MS);
        check((port_status(1, 1) & (changed | 1)) == (changed | 1), "delayed middle hub attaches");
        configure_child(1, 1, 2);
        check(command(1, 0x23, 1, 16, 1) == usb::Handshake::ack, "clear connection change");
        check(!(port_status(1, 1) & changed), "stable connection stays acknowledged");

        check(command(2, 0x23, 3, 8, 1) == usb::Handshake::ack, "power middle port");
        check(port_status(2, 1) & 1, "LAN hub ready before its parent port is powered");
        configure_child(2, 1, 3);
        check(command(3, 0x23, 3, 8, 2) == usb::Handshake::ack, "power LAN external port");
        check(!(port_status(3, 2) & 1), "LAN port with offline child");
        leaf.vbus.write(true);
        wait(1, SC_MS);
        check(port_status(3, 2) & changed, "LAN observes late leaf");
        configure_child(3, 2, 4);
        check(leaf.chip.hub_address() == 4, "leaf reached through three other hubs");

        middle.vbus.write(false);
        wait(1, SC_US);
        check((port_status(1, 1) & (changed | 3)) == changed, "detach clears enable and latches change");
        check(command(2, 0, 9, 1) == usb::Handshake::none, "detached subtree cannot answer");
        middle.vbus.write(true);
        wait(1, SC_MS);
        check((port_status(1, 1) & (changed | 3)) == (changed | 1), "reattach needs new reset and keeps change");
        configure_child(1, 1, 2);

        // Both an upstream bus reset and loss of port power invalidate a
        // blocking downstream reset. The old call must never re-enable that port.
        for (bool power_loss : {true, false}) {
            check(command(1, 0x23, 1, 20, 1) == usb::Handshake::ack, "clear C_PORT_RESET");
            remove_power = power_loss;
            reset_interruption.notify(SC_ZERO_TIME);
            check(command(1, 0x23, 3, 4, 1) != usb::Handshake::ack, "interrupted reset cannot ACK");
            const unsigned root_address = power_loss ? 1 : 0;
            check(!(port_status(root_address, 1) & (2u | 16u | (16u << 16))),
                  "interrupted reset cannot enable port or report completion");
            if (power_loss)
                check(command(1, 0x23, 3, 8, 1) == usb::Handshake::ack, "restore port power");
        }
        sc_stop();
    }
};

int sc_main(int argc, char** argv) {
    if (argc != 4) return 2;
    Bench bench("bench", argv + 1);
    sc_start();
    return bench.errors ? 1 : 0;
}
