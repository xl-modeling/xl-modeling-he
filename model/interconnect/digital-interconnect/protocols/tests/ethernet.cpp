#include "ksz9477.h"
#include "ksz9897s.h"
#include "../ethernet.h"
#include <array>
#include <iostream>

using namespace sc_core;
using namespace tlm;

struct SwitchPair : sc_module {
    KSZ9477 first;
    KSZ9897S second;
    tlm_utils::simple_initiator_socket<SwitchPair> host[13];
    tlm_utils::simple_target_socket_tagged<SwitchPair> sink[13];
    std::vector<sc_time> arrivals;
    bool contents_ok = true;

    SC_HAS_PROCESS(SwitchPair);
    SwitchPair(sc_module_name name, const char* first_config, const char* second_config)
        : sc_module(name), first("first", first_config), second("second", second_config) {
        first.egress[1].bind(second.ingress[0]);
        unsigned input = 0, output = 0;
        for (unsigned port = 0; port < first.kPorts; ++port) {
            host[input++].bind(first.ingress[port]);
            if (port != 1) bind_sink(first.egress[port], output++, false);
        }
        for (unsigned port = 0; port < second.kPorts; ++port) {
            if (port != 0) host[input++].bind(second.ingress[port]);
            bind_sink(second.egress[port], output++, port == 1);
        }
        SC_THREAD(send);
    }

    template<class Socket>
    void bind_sink(Socket& port, unsigned index, bool observe) {
        port.bind(sink[index]);
        sink[index].register_b_transport(this, &SwitchPair::receive, observe);
    }

    void send() {
        for (unsigned seq = 0; seq < 2; ++seq) {
            std::array<unsigned char, 64> frame = {255,255,255,255,255,255,2,0,0,0,0,1,8,0};
            frame[14] = seq;
            tlm_generic_payload payload;
            payload.set_command(TLM_WRITE_COMMAND);
            payload.set_data_ptr(frame.data());
            payload.set_data_length(frame.size());
            sc_time delay = SC_ZERO_TIME;
            host[0]->b_transport(payload, delay);  // unmarked traffic starts at first bit
            contents_ok &= payload.is_response_ok();
        }
    }

    void receive(int observe, tlm_generic_payload& payload, sc_time&) {
        if (observe) {
            contents_ok &= interconnect::ethernet::at_frame_end(payload)
                        && payload.get_data_length() == 64
                        && payload.get_data_ptr()[14] == arrivals.size();
            arrivals.push_back(sc_time_stamp());
        }
        payload.set_response_status(TLM_OK_RESPONSE);
    }
};

int sc_main(int argc, char** argv) {
    if (argc != 3) return 2;
    SwitchPair switches("switches", argv[1], argv[2]);
    sc_start(sc_time(5, SC_US));
    // 3 links × 576 ns + 324 ns of switching. The next frame is 576 + 96 ns behind.
    const std::vector<sc_time> expected{sc_time(2052, SC_NS), sc_time(2724, SC_NS)};
    for (auto time : switches.arrivals) std::cout << "received at " << time << '\n';
    return switches.contents_ok && switches.arrivals == expected ? 0 : 1;
}
