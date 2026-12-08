#ifndef INTERCONNECT_PROTOCOLS_USB_H
#define INTERCONNECT_PROTOCOLS_USB_H

#include <algorithm>
#include <cstdint>
#include <tlm>
#include <sysc/kernel/sc_spawn.h>

namespace interconnect::usb {

// One ordinary payload represents one USB transfer. A control transfer includes
// SETUP, data and status. The GP buffer contains only the data phase.
enum class TransferType { control, bulk, interrupt };
enum class Speed { high, full, low };
enum class Handshake { none, ack, nak, stall };
enum class BusEvent { none, reset, suspend, resume }; // IGNORE + none probes attachment.

struct SetupPacket {
    std::uint8_t bmRequestType = 0;
    std::uint8_t bRequest = 0;
    std::uint16_t wValue = 0;
    std::uint16_t wIndex = 0;
    std::uint16_t wLength = 0;
};

struct UsbExtension : tlm::tlm_extension<UsbExtension> {
    std::uint8_t device_address = 0;
    std::uint8_t endpoint = 0;
    TransferType type = TransferType::control;
    bool in = false;
    SetupPacket setup;
    BusEvent bus_event = BusEvent::none;
    bool bus_reset = false; // Legacy USB4604 reset flag on IGNORE commands.
    Speed speed = Speed::high; // Reset input: host capability. On return: device speed.
    Handshake handshake = Handshake::none;
    unsigned actual_length = 0;
    // Local, non-owning probe result. A device with a startup/disconnect lifecycle
    // can expose an event for its lifetime, even when it currently gives no ACK.
    const sc_core::sc_event* attachment_changed = nullptr;

    // A downstream hub may already have serialized this transfer on the shared
    // link. Only that serialization is credited, never device or relay latency.
    sc_core::sc_time serialized = sc_core::SC_ZERO_TIME;
    // Bulk OUT may put a DATA packet on the wire even when no bytes are
    // accepted. Carry its size through a cascade with different link speeds.
    unsigned rejected_out_bytes = 0;
    bool forwarded = false;

    BusEvent event() const { return bus_reset ? BusEvent::reset : bus_event; }
    tlm::tlm_extension_base* clone() const override { return new UsbExtension(*this); }
    void copy_from(const tlm::tlm_extension_base& other) override {
        *this = static_cast<const UsbExtension&>(other);
    }
};

// Check the shared envelope before accessing device registers or routing a transfer.
inline UsbExtension* begin(tlm::tlm_generic_payload& tx, sc_core::sc_time& delay) {
    auto* ext = tx.get_extension<UsbExtension>();
    if (!ext) {
        tx.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE);
        return nullptr;
    }
    ext->handshake = Handshake::none;
    ext->actual_length = 0;
    ext->serialized = sc_core::SC_ZERO_TIME;
    ext->attachment_changed = nullptr;
    ext->rejected_out_bytes = 0;
    if (tx.get_command() != tlm::TLM_IGNORE_COMMAND) {
        if (tx.get_command() != (ext->in ? tlm::TLM_READ_COMMAND : tlm::TLM_WRITE_COMMAND) ||
            (tx.get_data_length() && !tx.get_data_ptr())) {
            tx.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE);
            return nullptr;
        }
    }
    if (delay != sc_core::SC_ZERO_TIME) {
        sc_core::wait(delay);
        delay = sc_core::SC_ZERO_TIME;
    }
    return ext;
}

// ACK, NAK and STALL all mean that a device answered. No device is an address error.
inline void answer(tlm::tlm_generic_payload& tx, UsbExtension& ext, Handshake handshake) {
    ext.handshake = handshake;
    if (handshake != Handshake::ack) ext.actual_length = 0;
    tx.set_response_status(handshake == Handshake::none ? tlm::TLM_ADDRESS_ERROR_RESPONSE
                                                        : tlm::TLM_OK_RESPONSE);
}

// No device drives IN data at an unanswered bulk address. The root still
// charges one token slot. Other transfer shapes retain their existing cost.
inline unsigned unanswered_bytes(const UsbExtension& ext, unsigned requested) {
    return ext.type == TransferType::bulk && ext.in ? 0 : requested;
}

// A transfer-level handshake has no failed packet index. Model a bulk OUT
// NAK/STALL as rejecting its first DATA packet (USB 2.0 §8.5.2, Fig. 8-30).
inline unsigned forwarded_bytes(UsbExtension& ext, unsigned requested, Speed speed) {
    if (ext.handshake == Handshake::nak || ext.handshake == Handshake::stall) {
        if (ext.type != TransferType::bulk || ext.in || speed == Speed::low) return 0;
        const unsigned packet = std::min(requested, speed == Speed::high ? 512u : 64u);
        ext.rejected_out_bytes = ext.rejected_out_bytes ? std::min(ext.rejected_out_bytes, packet) : packet;
        return ext.rejected_out_bytes;
    }
    return ext.in ? std::min(requested, ext.actual_length) : requested;
}

// A forwarded lookup with no matching device consumes no additional bus slot.
// The root hub accounts for an unanswered transfer once after scanning its ports.
template <typename Socket>
void forward(Socket& socket, tlm::tlm_generic_payload& tx) {
    auto& ext = *tx.get_extension<UsbExtension>();
    struct RestoreFlag {
        bool& flag;
        bool previous;
        ~RestoreFlag() { flag = previous; }
    } restore{ext.forwarded, ext.forwarded};
    ext.forwarded = true;
    ext.serialized = sc_core::SC_ZERO_TIME;
    ext.rejected_out_bytes = 0;
    sc_core::sc_time delay = sc_core::SC_ZERO_TIME;
    socket->b_transport(tx, delay);
    if (delay != sc_core::SC_ZERO_TIME) sc_core::wait(delay);
}

// Credit overlapping serialization on this link. Queuing, device service,
// hub round trips and translator work all remain separately chargeable.
inline void reserve_link(UsbExtension& ext, sc_core::sc_time& upstream_free,
                         sc_core::sc_time* downstream_free, sc_core::sc_time wire,
                         sc_core::sc_time relay = sc_core::SC_ZERO_TIME) {
    const auto now = sc_core::sc_time_stamp();
    const auto credit = std::min(now, std::min(wire, ext.serialized));
    auto start = std::max(upstream_free, now - credit);
    if (downstream_free) start = std::max(start, *downstream_free);
    upstream_free = start + wire + relay;
    if (downstream_free) *downstream_free = upstream_free;
    if (upstream_free > now) sc_core::wait(upstream_free - now);
    ext.serialized = wire;
}

// Probes and bus events are zero-data operations. Device models must handle
// an unannotated probe without waiting (it may be issued at start_of_simulation).
template <typename Socket>
bool send_event(Socket& target, BusEvent event, Speed& speed,
                const sc_core::sc_event** attachment_changed = nullptr) {
    tlm::tlm_generic_payload tx;
    auto* ext = new UsbExtension;
    tx.set_extension(ext); // Owned by tx, including during exception unwinding.
    ext->bus_event = event;
    ext->bus_reset = event == BusEvent::reset;
    ext->speed = speed;
    tx.set_command(tlm::TLM_IGNORE_COMMAND);
    sc_core::sc_time delay = sc_core::SC_ZERO_TIME;
    target->b_transport(tx, delay);
    speed = ext->speed;
    if (attachment_changed) *attachment_changed = ext->attachment_changed;
    return tx.get_response_status() == tlm::TLM_OK_RESPONSE;
}

// The first probe samples the current state. If the device advertises a
// notification, install its listener in that same non-yielding kernel call.
template <typename Callback>
void watch_attachment(const sc_core::sc_event* changed, Callback refresh) {
    if (!changed) return;
    sc_core::sc_spawn_options options;
    options.spawn_method();
    options.dont_initialize();
    options.set_sensitivity(changed);
    sc_core::sc_spawn(refresh, sc_core::sc_gen_unique_name("usb_attachment"), &options);
}

} // namespace interconnect::usb
#endif
