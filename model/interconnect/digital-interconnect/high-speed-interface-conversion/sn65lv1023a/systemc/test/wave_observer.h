#ifndef DIGITAL_INTERCONNECT_WAVE_OBSERVER_H
#define DIGITAL_INTERCONNECT_WAVE_OBSERVER_H
// Testbench-only observations. No waits, payload mutation, or DUT feedback.
// CSV timestamps are actual kernel time; same-time updates retain delta/order.
#include <systemc>
#include <tlm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace wave {
class Recorder {
    std::ofstream out_{"waveform.csv"};
    std::map<std::string, uint64_t> previous_;
    uint64_t order_ = 0;
public:
    std::map<std::string, uint64_t> calls, completed, active;
    Recorder() {
        if (!out_) throw std::runtime_error("Cannot create waveform.csv");
        out_ << "time_fs,delta,order,signal,width,value\n";
    }
    void put(const std::string& name, uint64_t v, unsigned width) {
        auto it = previous_.find(name);
        if (it != previous_.end() && it->second == v) return;
        previous_[name] = v;
        const auto tick_fs = static_cast<uint64_t>(std::llround(sc_core::sc_get_time_resolution().to_seconds() * 1e15));
        out_ << sc_core::sc_time_stamp().value() * tick_fs << ','
             << sc_core::sc_delta_count() << ',' << ++order_ << ','
             << name << ',' << width << ',' << v << '\n';
    }
};
inline Recorder& recorder() { static Recorder r; return r; }
inline void value(const std::string& name, uint64_t v, unsigned width = 32) {
    recorder().put(name, v, width);
}
inline void payload(const std::string& channel, const tlm::tlm_generic_payload& t, bool returning) {
    value(channel + ".command", static_cast<unsigned>(t.get_command()), 2);
    value(channel + ".address", t.get_address(), 64);
    value(channel + ".length", t.get_data_length());
    // Read buffers are not valid before the target supplies a successful response.
    if (t.is_read() && (!returning || !t.is_response_ok())) return;
    const auto* p = t.get_data_ptr();
    if (!p || !t.get_data_length()) return;
    uint32_t head = 0, hash = 2166136261u;
    for (unsigned i = 0; i < t.get_data_length(); ++i) {
        if (i < 4) head = (head << 8) | p[i];
        hash = (hash ^ p[i]) * 16777619u;
    }
    value(channel + ".data_head", head); // First <=4 bytes in wire-buffer order.
    value(channel + ".payload_hash", hash); // FNV-1a fingerprint, not a protocol CRC/ID.
}
class Call {
    std::string name_;
    tlm::tlm_generic_payload& tx_;
public:
    Call(std::string name, tlm::tlm_generic_payload& tx) : name_(std::move(name)), tx_(tx) {
        auto& r = recorder();
        value(name_ + ".call_count", ++r.calls[name_]);
        value(name_ + ".active_calls", ++r.active[name_], 16);
        value(name_ + ".active", 1, 1);
        payload(name_, tx_, false);
    }
    ~Call() {
        auto& r = recorder();
        payload(name_, tx_, true);
        value(name_ + ".response", static_cast<uint8_t>(tx_.get_response_status()), 8);
        value(name_ + ".done_count", ++r.completed[name_]);
        value(name_ + ".active_calls", --r.active[name_], 16);
        value(name_ + ".active", r.active[name_] != 0, 1);
    }
};
template<class Socket>
void transport(const std::string& name, Socket& socket, tlm::tlm_generic_payload& tx, sc_core::sc_time& delay) {
    Call observation(name, tx);
    value(name + ".delay_ticks", delay.value(), 64);
    socket->b_transport(tx, delay);
    value(name + ".delay_ticks", delay.value(), 64);
}

// Observe existing signal value-change events without polling or driving them.
class SignalObserver : public sc_core::sc_module {
    std::vector<std::function<void()>> readers_;
    template<class T> bool attach(sc_core::sc_object* o, unsigned width) {
        auto* s = dynamic_cast<sc_core::sc_signal_in_if<T>*>(o);
        if (!s) return false;
        std::string n = o->name();
        readers_.push_back([s,n,width] { value(n, static_cast<uint64_t>(s->read()), width); });
        events_.push_back(&s->value_changed_event());
        return true;
    }
    std::vector<const sc_core::sc_event*> events_;
    void discover(sc_core::sc_object* o) {
        const std::string kind = o->kind();
        if (kind == "sc_signal" || kind == "sc_buffer") {
            if (attach<bool>(o,1) || attach<sc_dt::sc_uint<2>>(o,2) ||
                attach<sc_dt::sc_uint<3>>(o,3) || attach<sc_dt::sc_uint<4>>(o,4) ||
                attach<sc_dt::sc_uint<5>>(o,5) || attach<sc_dt::sc_uint<8>>(o,8) ||
                attach<sc_dt::sc_uint<16>>(o,16) || attach<sc_dt::sc_uint<32>>(o,32) ||
                attach<unsigned>(o,32)) return;
        }
        for (auto* c : o->get_child_objects()) discover(c);
    }
    void sample() { for (const auto& read : readers_) read(); }
public:
    SC_HAS_PROCESS(SignalObserver);
    explicit SignalObserver(sc_core::sc_module_name name) : sc_module(name) {
        for (auto* o : sc_core::sc_get_top_level_objects()) if (o != this) discover(o);
        if (!readers_.empty()) {
            SC_METHOD(sample);
            for (auto* event : events_) sensitive << *event;
        }
    }
};
} // namespace wave
#endif
