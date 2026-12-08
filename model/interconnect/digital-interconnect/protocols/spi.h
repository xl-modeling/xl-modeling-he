#ifndef XL_INTERCONNECT_SPI_H
#define XL_INTERCONNECT_SPI_H

#include <tlm.h>
#include <cmath>
#include <cstdint>
#include <vector>

namespace interconnect {
namespace spi {

// One transaction spans one chip-select interval. The initiator puts the
// active-high chip-select mask in address and MOSI bytes in data (WRITE).
// A selected target returns equally many MISO bytes. The initiator handles
// undriven MISO on an error. Device opcodes and register maps remain local.
struct Frame : tlm::tlm_extension<Frame> {
    unsigned mode = 0;  // CPOL:CPHA
    bool lsb_first = false;
    double sclk_hz = 0;
    std::vector<std::uint8_t> miso;

    // false: arrival at CS assertion, target advances the wire time.
    // true: initiator delivers a completed frame, including CS hold/interbyte gaps.
    // Register side effects in a completed frame are observed at delivery.
    bool wire_time_elapsed = false;

    tlm::tlm_extension_base* clone() const override { return new Frame(*this); }
    void copy_from(const tlm::tlm_extension_base& other) override {
        *this = static_cast<const Frame&>(other);
    }
};

// Attach a caller-owned extension only for the lifetime of a blocking call.
// In particular, a throwing target must never leave a stack object in the
// generic payload's list of owned extensions.
template<class Extension>
class BorrowedExtension {
public:
    BorrowedExtension(tlm::tlm_generic_payload& tx, Extension& extension)
        : tx_(tx), previous_(tx.set_extension(&extension)) {}
    ~BorrowedExtension() { tx_.set_extension(previous_); }
    BorrowedExtension(const BorrowedExtension&) = delete;
    BorrowedExtension& operator=(const BorrowedExtension&) = delete;

private:
    tlm::tlm_generic_payload& tx_;
    Extension* previous_;
};

// A zero input delay is normal for these blocking models. If a caller is
// temporally decoupled, synchronize at arrival before observing device state.
inline Frame* receive(tlm::tlm_generic_payload& tx, sc_core::sc_time& delay) {
    if (delay != sc_core::SC_ZERO_TIME) {
        sc_core::wait(delay);
        delay = sc_core::SC_ZERO_TIME;
    }
    auto* frame = tx.get_extension<Frame>();
    if (frame) frame->miso.clear();
    if (!frame || !std::isfinite(frame->sclk_hz) || frame->sclk_hz <= 0 ||
        frame->mode > 3 || (tx.get_data_length() && !tx.get_data_ptr())) {
        tx.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
        return nullptr;
    }
    if (frame->wire_time_elapsed && tx.get_address() == 0) {
        tx.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
        return nullptr;
    }
    if (!tx.is_write()) {
        tx.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE);
        return nullptr;
    }
    if (tx.get_byte_enable_ptr()) {
        tx.set_response_status(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE);
        return nullptr;
    }
    if (tx.get_streaming_width() && tx.get_streaming_width() < tx.get_data_length()) {
        tx.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE);
        return nullptr;
    }
    return frame;
}

} // namespace spi
} // namespace interconnect

#endif
