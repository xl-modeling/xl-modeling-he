#include "JXLLM3880.h"
#include "JXLLM3880_monitor.h"

#include "utils/simulator.h"
#include "utils/verification.h"

#include <string>
#include <vector>

// ============================================================
// JXLLM3880 EN 中途翻转测试（时序未执行完时 EN 再次变化）
//   手册未规定 EN 在时序执行中翻转时的行为，模型按以下规则处理：
//     EN 的每次变化按（当前时刻 + 该路对应方向的延迟）入队；新事件入队时删除该路队列中所有比它晚到期的事件
//   各路延迟（手册取值）：上升 R = FLAG1 30.4 / FLAG2 60.4 / FLAG3 90.4ms，下降 F = FLAG1 90.4 / FLAG2 60.4 / FLAG3 30.4ms
//   激励与期望（时刻单位 ms，↑ 释放，↓ 拉低）：
//     情形 A：EN 10↑ 50↓（上电时序执行到一半时 EN 拉低）
//       FLAG1：↑40.4，↓50 + 90.4 = 140.4
//       FLAG2：↑70.4（在 EN 拉低后 20.4ms 才到期，按传输延迟照常释放），↓50 + 60.4 = 110.4
//       FLAG3：↑100.4 被 ↓50 + 30.4 = 80.4 删除（更早到期），FLAG3 始终为低
//     情形 B：EN 200↑ 205↓（5ms 短脉冲）
//       FLAG1：↑230.4，↓295.4；FLAG2：↑260.4，↓265.4；FLAG3：↑290.4 被 ↓235.4 删除，始终为低
//     情形 C：EN 400↑ 500↓ 520↑ 700↓（掉电时序执行到一半时 EN 重新拉高）
//       FLAG1：↑430.4；↓590.4 被 ↑520 + 30.4 = 550.4 删除，保持高；↓700 + 90.4 = 790.4
//       FLAG2：↑460.4；↓560.4，↑580.4（晚于 560.4，不删除）；↓760.4
//       FLAG3：↑490.4；↓530.4，↑610.4；↓730.4
//   检查：
//     1. 各路事件序列与上述期望完全一致
//     2. EN 保持低（或高）超过最长延迟 90.4ms 后，各路均为低（或高）：
//        150ms、300ms、900ms 时 EN 已为低超过 90.4ms → 全低；680ms 时 EN 已为高 160ms → 全高
// ============================================================
SC_MODULE(Simulator)
    , public AbstractSimulator
{
public:
    sc_core::sc_signal<bool> en;
    sc_core::sc_vector<sc_core::sc_signal<bool>> flags;

    SC_HAS_PROCESS(Simulator);
    explicit Simulator(sc_core::sc_module_name name)
        : sc_module(name)
        , en("en")
        , m_fail(0)
    {
        m_cfgs = JXLLM3880::get_configs_from_json("../../json/JXLLM3880.json");
        m_dut = new JXLLM3880(m_cfgs.module_name.c_str(), m_cfgs);
        flags.init(m_dut->outputs());
        m_dut->in(en);
        m_dut->taps(flags);

        m_rec = new EdgeRecorder("rec", m_dut->outputs());
        m_rec->in(en);
        m_rec->taps(flags);

        SC_THREAD(stimulus);
        SC_THREAD(testbench);
    }

    ~Simulator(){
        delete m_rec;
        delete m_dut;
    }

private:
    JXLLM3880::configs m_cfgs;
    JXLLM3880* m_dut;
    EdgeRecorder* m_rec;
    size_t m_fail;

    using Events = EdgeRecorder::Events;

    static sc_core::sc_time ms(double x){ return sc_core::sc_time(x, sc_core::SC_MS); }
    static constexpr double R[3] = {30.4, 60.4, 90.4};     // 上升延迟（手册取值）
    static constexpr double F[3] = {90.4, 60.4, 30.4};     // 下降延迟（手册取值）

    const sc_core::sc_time T_END = ms(900);

    // EN 变化序列（时刻 ms, 新值）
    const std::vector<std::pair<double, bool>> EN_SEQ = {
        {10, true}, {50, false},                            // 情形 A
        {200, true}, {205, false},                          // 情形 B
        {400, true}, {500, false}, {520, true}, {700, false} // 情形 C
    };

    void stimulus(){
        en.write(false);
        for(const auto& e : EN_SEQ){
            wait(ms(e.first) - sc_core::sc_time_stamp());
            en.write(e.second);
        }
    }

    // 某路在时刻 t 的值（按记录的事件序列）
    bool value_at(size_t k, sc_core::sc_time t) const {
        bool v = m_rec->tap_initial[k];
        for(const auto& e : m_rec->tap_events[k])
            if(e.first <= t) v = e.second;
        return v;
    }

    void testbench(){
        const size_t n = m_dut->outputs();
        wait(T_END);

        // 期望事件（见文件头推导）
        const std::vector<Events> exp = {
            // FLAG1
            { {ms(10) + ms(R[0]), true},  {ms(50) + ms(F[0]), false},
              {ms(200) + ms(R[0]), true}, {ms(205) + ms(F[0]), false},
              {ms(400) + ms(R[0]), true}, {ms(700) + ms(F[0]), false} },
            // FLAG2
            { {ms(10) + ms(R[1]), true},  {ms(50) + ms(F[1]), false},
              {ms(200) + ms(R[1]), true}, {ms(205) + ms(F[1]), false},
              {ms(400) + ms(R[1]), true}, {ms(500) + ms(F[1]), false}, {ms(520) + ms(R[1]), true}, {ms(700) + ms(F[1]), false} },
            // FLAG3
            { {ms(400) + ms(R[2]), true}, {ms(500) + ms(F[2]), false}, {ms(520) + ms(R[2]), true}, {ms(700) + ms(F[2]), false} },
        };

        info("EN：10↑ 50↓ | 200↑ 205↓ | 400↑ 500↓ 520↑ 700↓（ms）");
        check("EN 沿数", m_rec->in_events.size(), EN_SEQ.size(), 0, "", m_fail);
        for(size_t k = 0; k < n; k++){
            std::string s = "FLAG" + std::to_string(k + 1);
            info((s + " 实测: " + EdgeRecorder::to_string(m_rec->tap_events[k])).c_str());
            info((s + " 期望: " + EdgeRecorder::to_string(exp[k])).c_str());
            check((s + " 事件序列 = 期望").c_str(), m_rec->tap_events[k] == exp[k], 1, 0, "", m_fail);
        }

        info("情形 A / B：EN 在上电时序中途拉低，FLAG3 的释放事件被更早的拉低事件删除");
        size_t early = 0;
        for(const auto& e : m_rec->tap_events[2]) if(e.first < ms(400)) early++;
        check("FLAG3 在 0 ~ 400ms 内的事件数", early, 0, 0, "", m_fail);

        info("EN 保持超过最长延迟 90.4ms 后，各路状态跟随 EN（无卡死）");
        auto all = [&](sc_core::sc_time t, bool v){
            for(size_t k = 0; k < n; k++) if(value_at(k, t) != v) return false;
            return true;
        };
        check("150ms（EN 低 100ms）各路为低", all(ms(150), false), 1, 0, "", m_fail);
        check("300ms（EN 低 95ms）各路为低", all(ms(300), false), 1, 0, "", m_fail);
        check("680ms（EN 高 160ms）各路为高", all(ms(680), true), 1, 0, "", m_fail);
        check("900ms（EN 低 200ms）各路为低", all(ms(900), false), 1, 0, "", m_fail);

        info((std::string("FAIL 数量: ") + std::to_string(m_fail)).c_str());
    }
};

int sc_main(int argc, char* argv[]) {
    Simulator sim("sim");
    SIMULATOR_START(sim, 900.001, sc_core::SC_MS);
}
