#ifndef DSP_MAC16_FC_H
#define DSP_MAC16_FC_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <memory>
#include <stdexcept>
#include <string>

#include "utils/configurable.h"

// ============================================================
// DSP-MAC16-FC 定点乘累加芯粒（处理类-数字信号处理器DSP-定点型）
//   - 数据通路：16 位有符号操作数相乘，40 位二补码累加，结果按模 2^40 截断
//   - 操作码：0 CLR 清零，1 MUL 乘法，2 MAC 乘加，3 MSUB 乘减
//   - 接口：一个 TLM-2.0 target socket（阻塞传输）
//       WRITE 0x00  提交一拍输入（24 字节），每次有效提交推进一拍，返回时间累加 cycle_period_ns
//       READ  0x20  读取上一拍边沿前锁存的握手与结果（12 字节），不推进模型
//   - 时序：命令接受后第 pipeline_cycles 个边沿结果有效（默认 5 × 25 ns = 125 ns）
//   - 数据来源：功能与时序依据 DSP-MAC16-FC 产品数据手册（doc/dsp_mac16_fc_datasheet.pdf）
//     核心算法沿用 verilog-dsp 归档实现（doc/provenance.json）
//
// 输入字节（WRITE 0x00，24 字节，多字节小端）
//   0 reset_n  1 in_valid  2 out_ready  3 opcode  4-5 a  6-7 b  8-16 像素窗口（9 字节）  17-23 保留写 0
// 输出字节（READ 0x20，12 字节）
//   0 in_ready  1 out_valid  2-3 保留读 0  4-11 result（小端 64 位，out_valid 为 1 时有效）
// ============================================================
class DspMac16Fc final
    : public sc_core::sc_module
    , public Configurable<DspMac16Fc>
{
public:
    tlm_utils::simple_target_socket<DspMac16Fc, 32> target_socket{"target_socket"};

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        double cycle_period_ns;         // 时钟周期 (ns)，即每个有效提交推进的仿真时间
        unsigned operand_bits;          // 操作数位宽
        unsigned product_bits;          // 乘积位宽
        unsigned result_bits;           // 累加结果位宽
        unsigned pipeline_cycles;       // 接受到结果有效的周期数
        unsigned tlm_bus_width_bits;    // TLM 总线位宽
        double latency_ns;              // 单次运算延迟 (ns) = pipeline_cycles × cycle_period_ns
        double power_mw;                // 功耗 (mW)
        double area_mm2;                // 面积 (mm²)
    );

    // json 为扁平格式（各字段 {type, value, unit, editable, source}），直接读取顶层字段
    CFGS_FUNC_DECLARE{
        std::ifstream f(json_path, std::ios::in);
        if (!f.is_open())
            throw std::runtime_error(std::string("Cannot open file: ") + json_path);

        nlohmann::json j = nlohmann::json::parse(f);
        configs cfgs;
        cfgs.module_name = j.at("name").at("value");
        cfgs.version = j.at("version").at("value");
        cfgs.category = j.at("category").at("value");
        cfgs.cycle_period_ns = j.at("cycle_period_ns").at("value");
        cfgs.operand_bits = j.at("operand_bits").at("value");
        cfgs.product_bits = j.at("product_bits").at("value");
        cfgs.result_bits = j.at("result_bits").at("value");
        cfgs.pipeline_cycles = j.at("pipeline_cycles").at("value");
        cfgs.tlm_bus_width_bits = j.at("tlm_bus_width_bits").at("value");
        cfgs.latency_ns = j.at("latency").at("value");
        cfgs.power_mw = j.at("power").at("value");
        cfgs.area_mm2 = j.at("area").at("value");
        return cfgs;
    }

    DspMac16Fc(sc_core::sc_module_name name, const configs& cfgs);
    DspMac16Fc(sc_core::sc_module_name name, const std::string& config_file);
    ~DspMac16Fc() override;

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }   // ns / 次运算
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²
    const configs& get_configs() const { return m_cfgs; }

private:
    struct Impl;
    configs m_cfgs;
    sc_core::sc_time cycle_period_;
    std::unique_ptr<Impl> impl_;

    void transport(tlm::tlm_generic_payload& payload, sc_core::sc_time& delay);
};

#endif // DSP_MAC16_FC_H
