#ifndef JXLLM3880_MONITOR_H
#define JXLLM3880_MONITOR_H

#include <systemc>

#include <string>
#include <utility>
#include <vector>

// ============================================================
// JXLLM3880 测试用事件记录器：记录 EN 与各路 FLAG 的每一次值变化（时刻, 新值）及 0 时刻的初值
// ============================================================
SC_MODULE(EdgeRecorder)
{
    using Events = std::vector<std::pair<sc_core::sc_time, bool>>;

    sc_core::sc_in<bool> in;
    sc_core::sc_vector<sc_core::sc_in<bool>> taps;

    Events in_events;
    std::vector<Events> tap_events;
    std::vector<bool> tap_initial;      // 各路 0 时刻的值

    SC_HAS_PROCESS(EdgeRecorder);
    EdgeRecorder(sc_core::sc_module_name nm, size_t n)
        : in("in"), taps("tap", n), tap_events(n), tap_initial(n, true)
    {
        SC_METHOD(on_in);
        sensitive << in;
        dont_initialize();
        SC_METHOD(on_taps);
        for(size_t k = 0; k < n; k++) sensitive << taps[k];
        dont_initialize();
        SC_METHOD(sample_initial);
    }

    // 事件列表转成便于打印的字符串，如 "40.4ms↑ 290.4ms↓"
    static std::string to_string(const Events& ev){
        std::string s;
        for(const auto& e : ev){
            if(!s.empty()) s += " ";
            char buf[32];
            std::snprintf(buf, sizeof(buf), "%gms%s", e.first.to_seconds() * 1e3, e.second ? "↑" : "↓");
            s += buf;
        }
        return s.empty() ? "（无）" : s;
    }

private:
    void on_in(){ in_events.emplace_back(sc_core::sc_time_stamp(), in.read()); }
    // 任一路变化时被唤醒：逐个检查本 delta 内发生变化的输出
    void on_taps(){
        for(size_t k = 0; k < taps.size(); k++)
            if(taps[k]->event()) tap_events[k].emplace_back(sc_core::sc_time_stamp(), taps[k].read());
    }
    void sample_initial(){
        for(size_t k = 0; k < taps.size(); k++) tap_initial[k] = taps[k].read();
    }
};

#endif // JXLLM3880_MONITOR_H
