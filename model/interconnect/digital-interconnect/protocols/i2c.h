// One message uses the generic payload's 7-bit address, READ/WRITE command and data.
// A write followed by a repeated START and read is one WRITE plus read_len and rx.
// An optional extension preserves segment boundaries and detailed ACK information.
#ifndef INTERCONNECT_PROTOCOLS_I2C_H
#define INTERCONNECT_PROTOCOLS_I2C_H

#include <cmath>
#include <memory>
#include <tlm>
#include <utility>
#include <vector>

namespace interconnect::i2c {

// A resettable master can retire a transaction sequence without generating a
// device reset or synthesizing a STOP that would commit a partially staged write.
struct ControllerSession {
    explicit ControllerSession(std::shared_ptr<const ControllerSession> owner = nullptr) : parent(std::move(owner)) {}
    bool cancelled = false;
    bool is_cancelled() const { return cancelled || (parent && parent->is_cancelled()); }

private:
    std::shared_ptr<const ControllerSession> parent;
};

struct Extension : tlm::tlm_extension<Extension> {
    std::shared_ptr<const ControllerSession> session;
    unsigned read_len = 0;
    std::vector<unsigned char> rx;
    bool combined_handled = false; // Target explicitly completed the repeated-start read.
    bool repeated_start = false;
    bool stop = true;
    bool last_ack = false;
    unsigned bits_in_last_byte = 8;

    double clock_hz = 0;       // 0 selects the target's configured SCL frequency.
    bool target_clocked = false; // Set by a target which accounts for wire time internally.
    double stretch_s = 0;       // Additional clock stretching for the initiator to apply.
    int nack_at = -1;           // Wire byte index, including both address phases; -1 if unspecified.

    Extension* clone() const override { return new Extension(*this); }
    void copy_from(const tlm::tlm_extension_base& other) override {
        *this = static_cast<const Extension&>(other);
    }
};

// An initiator's arrival offset applies even when device latency is disabled.
inline void consume_delay(sc_core::sc_time& delay) {
    if (delay != sc_core::SC_ZERO_TIME) sc_core::wait(delay);
    delay = sc_core::SC_ZERO_TIME;
}

// Ordinary targets support complete bytes. The RTL bridge also accepts truncated bytes.
inline bool valid(tlm::tlm_generic_payload& tx, bool partial_bytes = false) {
    tlm::tlm_response_status error = tlm::TLM_OK_RESPONSE;
    const auto* ext = tx.get_extension<Extension>();
    if (tx.get_address() > 0x7f) error = tlm::TLM_ADDRESS_ERROR_RESPONSE;
    else if (!tx.is_write() && !tx.is_read()) error = tlm::TLM_COMMAND_ERROR_RESPONSE;
    else if (tx.get_data_length() && !tx.get_data_ptr()) error = tlm::TLM_GENERIC_ERROR_RESPONSE;
    else if (tx.get_byte_enable_ptr()) error = tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE;
    else if (tx.get_streaming_width() && tx.get_streaming_width() < tx.get_data_length())
        error = tlm::TLM_BURST_ERROR_RESPONSE;
    else if (ext && (!std::isfinite(ext->clock_hz) || ext->clock_hz < 0 ||
                     ext->bits_in_last_byte < 1 || ext->bits_in_last_byte > 8 ||
                     (!partial_bytes && ext->bits_in_last_byte != 8)))
        error = tlm::TLM_COMMAND_ERROR_RESPONSE;
    if (error != tlm::TLM_OK_RESPONSE) tx.set_response_status(error);
    return error == tlm::TLM_OK_RESPONSE;
}

// Byte 0 is the address; data bytes start at 1. Keep the device-specific
// TLM error status so a master can distinguish an address NACK from a data NACK.
inline tlm::tlm_response_status nack(tlm::tlm_generic_payload& tx, int wire_byte,
                                     tlm::tlm_response_status status = tlm::TLM_GENERIC_ERROR_RESPONSE) {
    if (auto* ext = tx.get_extension<Extension>()) ext->nack_at = wire_byte;
    return status;
}

// The target owns byte timing, including NACKed addresses. Legacy untimed stubs
// leave target_clocked clear and a master can supply the missing wire time.
inline double target_clock(tlm::tlm_generic_payload& tx, double configured_hz, bool timed) {
    auto* ext = tx.get_extension<Extension>();
    if (!ext) return configured_hz;
    ext->target_clocked = timed;
    ext->nack_at = -1;
    return ext->clock_hz > 0 ? ext->clock_hz : configured_hz;
}

inline void init_payload(tlm::tlm_generic_payload& tx, tlm::tlm_command command,
                         sc_dt::uint64 address, unsigned char* data, unsigned size) {
    tx.set_command(command);
    tx.set_address(address);
    tx.set_data_ptr(data);
    tx.set_data_length(size);
    tx.set_streaming_width(size);
    tx.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
}

// Adapt combined transactions to a device's native pointer-write / read phases.
// Both callbacks complete before returning to the initiator; the write has no STOP.
template<class Callback>
bool split_write_read(tlm::tlm_generic_payload& tx, sc_core::sc_time& delay, Callback transfer) {
    auto* aggregate = tx.get_extension<Extension>();
    if (!aggregate || !tx.is_write() || aggregate->read_len == 0) return false;
    aggregate->combined_handled = false;
    aggregate->rx.assign(aggregate->read_len, 0);
    // A failed first phase has no matching read/STOP. If the caller asked for
    // STOP, retire this sub-sequence on return, including at a nonresponding target.
    // For an explicitly open message, the caller retains control of the bus.
    auto closed_transfer = aggregate->stop ? std::make_shared<ControllerSession>(aggregate->session) : nullptr;
    Extension segment;
    segment.session = closed_transfer ? closed_transfer : aggregate->session;
    segment.clock_hz = aggregate->clock_hz;
    segment.repeated_start = aggregate->repeated_start;
    segment.stop = false;
    tlm::tlm_generic_payload phase;
    init_payload(phase, tlm::TLM_WRITE_COMMAND, tx.get_address(), tx.get_data_ptr(), tx.get_data_length());
    phase.set_extension(&segment);
    try {
        transfer(phase, delay);
        aggregate->target_clocked = segment.target_clocked;
        aggregate->stretch_s = segment.stretch_s;
        aggregate->nack_at = segment.nack_at;
        if (phase.is_response_ok()) {
            segment.repeated_start = true;
            segment.stop = aggregate->stop;
            segment.last_ack = aggregate->last_ack;
            segment.bits_in_last_byte = aggregate->bits_in_last_byte;
            segment.stretch_s = 0;
            segment.nack_at = -1;
            init_payload(phase, tlm::TLM_READ_COMMAND, tx.get_address(), aggregate->rx.data(), aggregate->read_len);
            transfer(phase, delay);
            aggregate->target_clocked = aggregate->target_clocked || segment.target_clocked;
            aggregate->combined_handled = phase.is_response_ok();
            aggregate->stretch_s += segment.stretch_s;
            if (phase.get_response_status() == tlm::TLM_ADDRESS_ERROR_RESPONSE && segment.nack_at < 0)
                segment.nack_at = 0;
            if (segment.nack_at >= 0)
                aggregate->nack_at = static_cast<int>(tx.get_data_length() + 1) + segment.nack_at;
        }
        tx.set_response_status(phase.get_response_status());
    } catch (...) {
        if (closed_transfer) closed_transfer->cancelled = true;
        phase.clear_extension(&segment);
        throw;
    }
    if (closed_transfer) closed_transfer->cancelled = true;
    phase.clear_extension(&segment);
    return true;
}

} // namespace interconnect::i2c
#endif
