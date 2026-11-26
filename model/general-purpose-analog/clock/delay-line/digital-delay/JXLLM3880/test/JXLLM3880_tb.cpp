#include "JXLLM3880.h"
#include "JXLLM3880_monitor.h"

#include "utils/simulator.h"
#include "utils/verification.h"

#include <algorithm>
#include <cmath>
#include <string>

// ============================================================
// JXLLM3880 功能测试（上电 / 掉电时序）
//   激励：EN 两个完整周期，10ms 上升、200ms 下降、400ms 上升、600ms 下降，仿真 800ms
//        （每次 EN 变化后保持 190ms 以上，长于最长延迟 90.4ms，时序可完整执行）
//   期望（手册图 1；td1 ~ td6 按手册取值，写死在本测试中，不从 json 读取，可同时核对 json）：
//     EN 上升后 FLAG1 / FLAG2 / FLAG3 依次在 td1、td1+td2、td1+td2+td3 后释放
//     EN 下降后 FLAG3 / FLAG2 / FLAG1 依次在 td4、td4+td5、td4+td5+td6 后拉低
//     td1 = td4 = 30.4ms（延时偏差率 (td(x) − 400µs) / td(x+1) ≈ 100%），td2 = td3 = td5 = td6 = 30ms
//   检查：
//     0. 模型信息接口 name / version / latency / power / area，输出路数 = 3
//     1. 上电时各路输出为低电平
//     2. 各路事件序列与期望完全一致（时刻精确到 sc_time 分辨率 1ps）
//     3. 上电顺序 FLAG1 → FLAG2 → FLAG3、掉电顺序 FLAG3 → FLAG2 → FLAG1，各级间隔 = td1 ~ td6
//     4. 手册表 1：各级延时在 30ms 的 ±20%（td2/3/5/6）/ ±25%（td1/4）内，延时偏差率在 95% ~ 105% 内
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
        m_tf = sc_core::sc_create_vcd_trace_file("wave");

        m_cfgs = JXLLM3880::get_configs_from_json("../../json/JXLLM3880.json");
        m_dut = new JXLLM3880(m_cfgs.module_name.c_str(), m_cfgs);
        flags.init(m_dut->outputs());
        m_dut->in(en);
        m_dut->taps(flags);

        m_rec = new EdgeRecorder("rec", m_dut->outputs());
        m_rec->in(en);
        m_rec->taps(flags);

        m_dut->trace_me(m_tf);

        SC_THREAD(stimulus);
        SC_THREAD(testbench);
    }

    ~Simulator(){
        sc_core::sc_close_vcd_trace_file(m_tf);
        delete m_rec;
        delete m_dut;
    }

private:
    sc_core::sc_trace_file* m_tf;
    JXLLM3880::configs m_cfgs;
    JXLLM3880* m_dut;
    EdgeRecorder* m_rec;
    size_t m_fail;

    using Events = EdgeRecorder::Events;

    // 手册取值（ms）
    static constexpr double TD[6] = {30.4, 30.0, 30.0, 30.4, 30.0, 30.0};
    static sc_core::sc_time ms(double x){ return sc_core::sc_time(x, sc_core::SC_MS); }

    const sc_core::sc_time T_END = ms(800);
    const sc_core::sc_time EN_RISE[2] = {ms(10), ms(400)};
    const sc_core::sc_time EN_FALL[2] = {ms(200), ms(600)};

    void stimulus(){
        en.write(false);
        for(int i = 0; i < 2; i++){
            wait(EN_RISE[i] - sc_core::sc_time_stamp()); en.write(true);
            wait(EN_FALL[i] - sc_core::sc_time_stamp()); en.write(false);
        }
    }

    // FLAGk（k = 0..2）的上升延迟 td1 + ... + td(k+1)，下降延迟 td4 + ... + td(6-k)
    static double rise_ms(size_t k){ double s = 0; for(size_t i = 0; i <= k; i++) s += TD[i]; return s; }
    static double fall_ms(size_t k){ double s = 0; for(size_t i = 3; i < 6 - k; i++) s += TD[i]; return s; }

    // 第 c 个 EN 周期中 FLAGk 的上升 / 下降时刻（实测）
    sc_core::sc_time flag_time(size_t k, size_t c, bool rise) const {
        return m_rec->tap_events[k][2 * c + (rise ? 0 : 1)].first;
    }
    static double gap_ms(sc_core::sc_time a, sc_core::sc_time b){ return (b - a).to_seconds() * 1e3; }

    void testbench(){
        const size_t n = m_dut->outputs();
        {
            info("模型信息接口");
            info((std::string("name: ") + m_dut->get_name()).c_str());
            check("version", m_dut->get_version(), m_cfgs.version, 0, "", m_fail);
            check("latency（最长延迟）", m_dut->get_latency(), m_cfgs.latency_ms, 0, "ms", m_fail);
            check("power", m_dut->get_power(), m_cfgs.power_mw, 0, "mW", m_fail);
            check("area", m_dut->get_area(), m_cfgs.area_mm2, 0, "mm2", m_fail);
            check("输出路数（FLAG1 ~ FLAG3）", n, 3, 0, "", m_fail);
        }

        wait(T_END);

        {
            info("上电：各路输出为低电平");
            bool all_low = true;
            for(size_t k = 0; k < n; k++) all_low = all_low && !m_rec->tap_initial[k];
            check("FLAG1 ~ FLAG3 初始电平为低", all_low, 1, 0, "", m_fail);
        }

        info("EN：10ms↑ 200ms↓ 400ms↑ 600ms↓，各路事件序列与手册时序一致");
        check("EN 沿数", m_rec->in_events.size(), 4, 0, "", m_fail);
        for(size_t k = 0; k < n; k++){
            Events exp;
            for(int c = 0; c < 2; c++){
                exp.emplace_back(EN_RISE[c] + ms(rise_ms(k)), true);
                exp.emplace_back(EN_FALL[c] + ms(fall_ms(k)), false);
            }
            std::string s = "FLAG" + std::to_string(k + 1);
            info((s + " 实测: " + EdgeRecorder::to_string(m_rec->tap_events[k])).c_str());
            check((s + " 事件序列 = 期望").c_str(), m_rec->tap_events[k] == exp, 1, 0, "", m_fail);
        }

        // 以下按实测时刻计算（事件序列已核对，此处给出可读的时序参数）
        if(m_rec->tap_events[0].size() == 4 && m_rec->tap_events[1].size() == 4 && m_rec->tap_events[2].size() == 4){
            info("上电时序（第 1 个 EN 周期）：FLAG1 → FLAG2 → FLAG3");
            const double td1 = gap_ms(EN_RISE[0], flag_time(0, 0, true));
            const double td2 = gap_ms(flag_time(0, 0, true), flag_time(1, 0, true));
            const double td3 = gap_ms(flag_time(1, 0, true), flag_time(2, 0, true));
            check("td1（EN↑ → FLAG1↑）", td1, TD[0], 1e-6, "ms", m_fail);
            check("td2（FLAG1↑ → FLAG2↑）", td2, TD[1], 1e-6, "ms", m_fail);
            check("td3（FLAG2↑ → FLAG3↑）", td3, TD[2], 1e-6, "ms", m_fail);

            info("掉电时序（第 1 个 EN 周期）：FLAG3 → FLAG2 → FLAG1");
            const double td4 = gap_ms(EN_FALL[0], flag_time(2, 0, false));
            const double td5 = gap_ms(flag_time(2, 0, false), flag_time(1, 0, false));
            const double td6 = gap_ms(flag_time(1, 0, false), flag_time(0, 0, false));
            check("td4（EN↓ → FLAG3↓）", td4, TD[3], 1e-6, "ms", m_fail);
            check("td5（FLAG3↓ → FLAG2↓）", td5, TD[4], 1e-6, "ms", m_fail);
            check("td6（FLAG2↓ → FLAG1↓）", td6, TD[5], 1e-6, "ms", m_fail);

            info("手册表 1：延时时间与延时偏差率");
            check("td2/3/5/6 相对 30ms 偏差 ∈ ±20%",
                  std::max({std::abs(td2 - 30), std::abs(td3 - 30), std::abs(td5 - 30), std::abs(td6 - 30)}) / 30 * 100,
                  0.0, 20.0, "%", m_fail);
            check("td1/4 相对 30ms 偏差 ∈ ±25%", std::max(std::abs(td1 - 30), std::abs(td4 - 30)) / 30 * 100, 0.0, 25.0, "%", m_fail);
            check("(td1 − 400µs) / td2 ∈ 95% ~ 105%", (td1 - 0.4) / td2 * 100, 100.0, 5.0, "%", m_fail);
            check("(td4 − 400µs) / td5 ∈ 95% ~ 105%", (td4 - 0.4) / td5 * 100, 100.0, 5.0, "%", m_fail);
            check("td2 / td3 ∈ 95% ~ 105%", td2 / td3 * 100, 100.0, 5.0, "%", m_fail);
            check("td5 / td6 ∈ 95% ~ 105%", td5 / td6 * 100, 100.0, 5.0, "%", m_fail);
        } else {
            info("事件数不足，跳过时序参数检查");
            m_fail++;
        }

        info((std::string("FAIL 数量: ") + std::to_string(m_fail)).c_str());
    }
};

int sc_main(int argc, char* argv[]) {
    Simulator sim("sim");
    SIMULATOR_START(sim, 800.001, sc_core::SC_MS);  // 略长于 T_END，保证 testbench 在 T_END 处的检查得以执行
}
