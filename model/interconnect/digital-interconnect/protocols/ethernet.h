#ifndef INTERCONNECT_PROTOCOLS_ETHERNET_H
#define INTERCONNECT_PROTOCOLS_ETHERNET_H

#include <cstdint>
#include <vector>
#include <tlm>

namespace interconnect {
namespace ethernet {

// A WRITE payload contains one complete frame from DA through FCS. A raw
// payload starts at its first bit (legacy traffic generators). A MAC that
// already serialized the frame delivers it at its last bit with this marker.
struct FrameEnd : tlm::tlm_extension<FrameEnd> {
    tlm::tlm_extension_base* clone() const override { return new FrameEnd(*this); }
    void copy_from(const tlm::tlm_extension_base&) override {}
};

// TLM delay denotes arrival relative to the caller's current simulation time.
inline bool begin_frame(tlm::tlm_generic_payload& payload, sc_core::sc_time& delay) {
    if (!payload.is_write() || !payload.get_data_ptr() || payload.get_data_length() == 0) {
        payload.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE);
        return false;
    }
    if (payload.get_byte_enable_ptr()) {
        payload.set_response_status(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE);
        return false;
    }
    if (payload.get_streaming_width() && payload.get_streaming_width() < payload.get_data_length()) {
        payload.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE);
        return false;
    }
    if (delay != sc_core::SC_ZERO_TIME) {
        sc_core::wait(delay);
        delay = sc_core::SC_ZERO_TIME;
    }
    return true;
}

inline bool at_frame_end(const tlm::tlm_generic_payload& payload) {
    return payload.get_extension<FrameEnd>() != nullptr;
}

// The sender accounts for its link and IFG. A frame-end receiver consumes
// the bytes synchronously without advancing the sender's simulation time.
template<class Socket>
void deliver_at_frame_end(Socket& destination, unsigned port, std::vector<std::uint8_t>& frame) {
    tlm::tlm_generic_payload payload;
    payload.set_command(tlm::TLM_WRITE_COMMAND);
    payload.set_address(port);
    payload.set_data_ptr(frame.data());
    payload.set_data_length(static_cast<unsigned>(frame.size()));
    payload.set_streaming_width(payload.get_data_length());
    payload.set_extension(new FrameEnd);  // owned and released by payload
    sc_core::sc_time delay = sc_core::SC_ZERO_TIME;
    destination->b_transport(payload, delay);
}

}  // namespace ethernet
}  // namespace interconnect

#endif
