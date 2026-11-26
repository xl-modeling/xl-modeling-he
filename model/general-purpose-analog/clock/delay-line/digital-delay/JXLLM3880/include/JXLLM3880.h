#ifndef JXLLM3880_H
#define JXLLM3880_H

#include <systemc>

#include <deque>
#include <utility>
#include <vector>

#include "utils/configurable.h"
#include "utils/traceable.h"

// ============================================================
// JXLLM3880 电源时序控制芯粒
//   - 1 个使能输入 EN（端口 in），N 路输出 FLAG1 ~ FLAGN（端口 taps[0..N-1]）
//   - 每路输出的上升延迟、下降延迟分别配置（json：rise_delays_ms / fall_delays_ms，长度 = 输出路数）
//     JXLLM3880：EN 上升后 FLAG1 → FLAG2 → FLAG3 依次释放（td1、td1+td2、td1+td2+td3），
//                EN 下降后 FLAG3 → FLAG2 → FLAG1 依次拉低（td4、td4+td5、td4+td5+td6）
//   - 传输延迟：EN 的每次变化按（当前时刻 + 该路对应方向的延迟）入队，到时刻后写出
//   - 前后沿延迟不同，新事件可能比已入队的事件更早到期（如 FLAG3 上升延迟 90.4ms、下降延迟 30.4ms，
//     EN 上升后不久又拉低）：新事件入队时，删除该路队列中所有比它晚到期的事件，
//     保证各路最终状态跟随 EN，不会出现 EN 已为低而 FLAG 被晚到的上升事件拉高并保持
//   - 输出为逻辑电平：高 = 开漏输出释放（需外接上拉），低 = 开漏输出拉低；上电时各路输出为低
//   - 对外提供 name / version / latency / power / area 读取接口（数值来自 json）
//
// 数据来源：JXLLM3880 型芯粒手册 V1.0（中国电子科技集团公司第五十八研究所，2025-04-08，doc/JXLLM3880型芯粒手册.pdf）
//   - EN 与 FLAG1 ~ 3 的时序关系：图 1 时序参数波形图、图 4 功能框图
//   - 各级延时 30ms（典型值）；td1、td4 按延时偏差率 (td(x) − 400µs) / td(x+1) ≈ 100% 取 30.4ms，
//     td2、td3、td5、td6 取 30ms：表 1 电特性
//   - 功耗 3.3V × 静态电流 IQ 最大值 80µA = 0.264mW：表 1；面积 2.0 × 2.0mm（芯粒尺寸）：4.1 器件外形
//   - 未建模：EN 阈值 1.0 ~ 1.4V 与上拉电流（EN 按逻辑电平处理）、开漏输出电气特性、延时容差与反熔丝 PROM 配置
// ============================================================
SC_MODULE(JXLLM3880)
    , public Configurable<JXLLM3880>
    , public TraceableSC
{
    sc_core::sc_in<bool> in;                            // 使能输入 EN
    sc_core::sc_vector<sc_core::sc_out<bool>> taps;     // 输出 FLAG1 ~ FLAGN

    CFGS_DECLARE(
        std::string module_name;
        double version;
        double latency_ms;                  // 最长延迟 (ms)
        double power_mw;                    // 功耗 (mW)
        double area_mm2;                    // 面积 (mm²)
        std::vector<double> rise_delays_ms; // 各路上升延迟（EN 上升 → FLAGk 释放）
        std::vector<double> fall_delays_ms; // 各路下降延迟（EN 下降 → FLAGk 拉低）
    );

    // json 为扁平格式（各字段 {type, value, unit, editable}），不含 meta/parameter/configuration，
    // 因此不使用 CFGS_BEGIN/CFGS_END，直接读取顶层字段
    CFGS_FUNC_DECLARE{
        std::ifstream f(json_path, std::ios::in);
        if (!f.is_open())
            throw std::runtime_error(std::string("Cannot open file: ") + json_path);

        nlohmann::json j = nlohmann::json::parse(f);
        configs cfgs;
        cfgs.module_name = j.at("name").at("value");
        cfgs.version = j.at("version").at("value");
        cfgs.latency_ms = j.at("latency").at("value");
        cfgs.power_mw = j.at("power").at("value");
        cfgs.area_mm2 = j.at("area").at("value");
        cfgs.rise_delays_ms = j.at("rise_delays_ms").at("value").get<std::vector<double>>();
        cfgs.fall_delays_ms = j.at("fall_delays_ms").at("value").get<std::vector<double>>();
        if (cfgs.rise_delays_ms.empty() || cfgs.rise_delays_ms.size() != cfgs.fall_delays_ms.size())
            throw std::runtime_error("rise_delays_ms / fall_delays_ms must be non-empty and of equal length");
        return cfgs;
    }

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ms; }   // ms
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²
    size_t outputs() const { return m_cfgs.rise_delays_ms.size(); }

    SC_HAS_PROCESS(JXLLM3880);
    JXLLM3880(sc_core::sc_module_name name, const configs& cfgs)
        : in("in")
        , taps("tap", cfgs.rise_delays_ms.size())
        , m_cfgs(cfgs)
        , m_queues(cfgs.rise_delays_ms.size())
    {
        for(size_t k = 0; k < cfgs.rise_delays_ms.size(); k++){
            m_rise.push_back(sc_core::sc_time(cfgs.rise_delays_ms[k], sc_core::SC_MS));
            m_fall.push_back(sc_core::sc_time(cfgs.fall_delays_ms[k], sc_core::SC_MS));
        }

        SC_METHOD(on_input);
        sensitive << in;        // 端口敏感（值变化），绑定后生效

        SC_METHOD(on_output);
        sensitive << m_eq;
        dont_initialize();
    }

    ~JXLLM3880() {}

    void trace_me(sc_core::sc_trace_file* tf) override{
        TRACE_SC_SIGNAL(in);
        for(const auto& tap : taps)
            sc_core::sc_trace(tf, tap, tap.name());
    }

private:
    // EN 变化（含初始化时的初值）：各路按对应方向的延迟入队，并删除比新事件晚到期的事件
    void on_input(){
        const sc_core::sc_time now = sc_core::sc_time_stamp();
        const bool v = in.read();
        for(size_t k = 0; k < m_queues.size(); k++){
            const sc_core::sc_time d = v ? m_rise[k] : m_fall[k];
            auto& q = m_queues[k];
            while(!q.empty() && q.back().first > now + d)
                q.pop_back();
            q.emplace_back(now + d, v);
            m_eq.notify(d);
        }
    }

    // 到期：各路写出所有已到时刻的值（队列按到期时刻递增；同一时刻多个值时最后一个生效）
    void on_output(){
        const sc_core::sc_time now = sc_core::sc_time_stamp();
        for(size_t k = 0; k < m_queues.size(); k++){
            auto& q = m_queues[k];
            while(!q.empty() && q.front().first <= now){
                taps[k].write(q.front().second);
                q.pop_front();
            }
        }
    }

    configs m_cfgs;
    std::vector<sc_core::sc_time> m_rise;                                   // 各路上升延迟
    std::vector<sc_core::sc_time> m_fall;                                   // 各路下降延迟
    std::vector<std::deque<std::pair<sc_core::sc_time, bool>>> m_queues;    // 各路待输出的（时刻, 值）
    sc_core::sc_event_queue m_eq;                                           // 到期事件（已删除事件的通知到期时不写出任何值）
};

#endif // JXLLM3880_H
