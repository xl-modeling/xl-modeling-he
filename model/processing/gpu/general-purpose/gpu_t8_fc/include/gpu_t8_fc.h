#ifndef GPU_T8_FC_H
#define GPU_T8_FC_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <cstdint>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>

#include "utils/configurable.h"

// ============================================================
// GPU-T8-FC 图形处理器芯粒（处理类-图形处理器GPU，虚拟芯粒，8 位整数 SIMD 指令功能模型）
//   - 结构：2 个计算核心，每核心 4 线程；16 位指令，每线程 13 个可写寄存器及 3 个只读线程标识
//   - 核心：include/detail/gpu_model.hpp 中的逐线程指令解释器（归档 tiny-gpu 指令语义）
//   - 接口：一个 tlm_utils::simple_target_socket（target_socket），32 位总线，阻塞传输 b_transport
//   - 时序：每条指令 1 ns 调度步长，不代表硬件周期；START 事务消耗发起端的时间注释
//
// 地址映射（字节地址，小端）
//   0x0000 ~ 0x01FF  程序空间，256 条 16 位指令（读写）
//   0x1000 ~ 0x10FF  数据空间，256 字节（读写）
//   0x2000           线程数，4/8/12/16，受 max_threads 限制（读写）
//   0x2004           START，写 1 启动一次运行（写）
//   0x2008           STATUS：bit0 忙，bit1 完成，bit2 运行错误（读）
//   0x200C           最近一次成功运行的写事件数量（读）
//   0x3000 + 4*i     第 i 次写事件：低 8 位地址，随后 8 位数据（读）
// ============================================================
namespace xl {

class GpuT8Fc final : public sc_core::sc_module
    , public Configurable<GpuT8Fc> {
public:
    tlm_utils::simple_target_socket<GpuT8Fc, 32> target_socket{"target_socket"};

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        unsigned max_threads;           // 线程数上限，4 的倍数，4 ~ 16
        unsigned instruction_words;     // 程序空间指令数
        unsigned data_bytes;            // 数据空间字节数
        double instruction_step_ns;     // 每条指令的调度步长 (ns)
        unsigned tlm_bus_width_bits;    // TLM 总线位宽 (bit)
        double latency_ns;              // 时延参考值 (ns)
        double power_mw;                // 功耗 (mW)
        double area_mm2;                // 面积 (mm²)
    );

    // json 为扁平格式（各字段 {type, value, unit, editable}），直接读取顶层字段
    CFGS_FUNC_DECLARE{
        std::ifstream f(json_path, std::ios::in);
        if (!f.is_open())
            throw std::runtime_error(std::string("Cannot open file: ") + json_path);

        nlohmann::json j = nlohmann::json::parse(f);
        configs cfgs;
        cfgs.module_name = j.at("name").at("value").get<std::string>();
        cfgs.version = j.at("version").at("value").get<double>();
        cfgs.category = j.at("category").at("value").get<std::string>();
        cfgs.max_threads = j.at("max_threads").at("value").get<unsigned>();
        cfgs.instruction_words = j.at("instruction_words").at("value").get<unsigned>();
        cfgs.data_bytes = j.at("data_bytes").at("value").get<unsigned>();
        cfgs.instruction_step_ns = j.at("instruction_step_ns").at("value").get<double>();
        cfgs.tlm_bus_width_bits = j.at("tlm_bus_width_bits").at("value").get<unsigned>();
        cfgs.latency_ns = j.at("latency").at("value").get<double>();
        cfgs.power_mw = j.at("power").at("value").get<double>();
        cfgs.area_mm2 = j.at("area").at("value").get<double>();
        return cfgs;
    }

    GpuT8Fc(sc_core::sc_module_name name, const configs& cfgs);
    GpuT8Fc(sc_core::sc_module_name name, const std::string& config_file);
    ~GpuT8Fc() override;

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }   // ns，时延参考值
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²
    const configs& get_configs() const { return m_cfgs; }

private:
    struct Impl;
    configs m_cfgs;
    std::unique_ptr<Impl> impl_;

    void transport(tlm::tlm_generic_payload& payload, sc_core::sc_time& delay);
};

} // namespace xl

#endif // GPU_T8_FC_H
