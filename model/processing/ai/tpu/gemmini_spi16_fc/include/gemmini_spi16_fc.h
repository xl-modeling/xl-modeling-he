#ifndef GEMMINI_SPI16_FC_H
#define GEMMINI_SPI16_FC_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <fstream>
#include <stdexcept>
#include <string>

#include "detail/gemmini_functional.hpp"
#include "utils/configurable.h"

// ============================================================
// GEMMINI-SPI16-FC 矩阵 AI 芯粒（处理类-AI专用处理器）
//   - 计算核心：16×16 INT8 阵列，INT32 累加，4 KiB 暂存区与 4 KiB 累加区；
//     支持 WS 矩阵乘、数据搬运、转置、饱和与 ReLU（功能边界见 doc/CONTRACT.md）
//   - 接口：
//       target_socket   寄存器访问，32 位小端、对齐的阻塞事务（TLM 字节地址 = SPI 字地址 × 4）
//       memory_socket   外部内存 DMA 字节块读写（由测试夹具或上层系统提供数据）
//   - 寄存器（TLM 字节地址）
//       0x000 读  ID = 0x474D3136（"GM16"）
//       0x004 读  STATUS：bit0 待接收命令，bit4 忙，bit7 错误
//       0x008 写  bit0 提交命令快照
//       0x040-0x054 写  funct、rs1 低/高字、rs2 低/高字、FLAGS
//       0x400 写  写 1 复位控制状态（保留已写入的本地数据）
//   - 时序：内部调度步 worker_step_ns（25 ns）；每次寄存器事务在 delay 上累加 access_latency_ns
//   - 数据来源：功能边界依据 GEMMINI-SPI16-FC 产品数据手册（doc/gemmini_spi16_fc_datasheet.pdf）
//     与 doc/CONTRACT.md；核心实现为手写 SystemC 功能模型（detail/gemmini_functional.hpp）
// ============================================================
class GemminiSpi16Fc
    : public sc_core::sc_module
    , public Configurable<GemminiSpi16Fc>
{
public:
    tlm_utils::simple_target_socket<GemminiSpi16Fc> target_socket{"target_socket"};
    tlm::tlm_initiator_socket<> memory_socket{"memory_socket"};

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        unsigned array_rows;            // 阵列行数 (PE)
        unsigned array_columns;         // 阵列列数 (PE)
        unsigned input_bits;            // 输入位宽
        unsigned accumulator_bits;      // 累加位宽
        unsigned scratch_bytes;         // 暂存区容量 (byte)
        unsigned accumulator_bytes;     // 累加区容量 (byte)
        unsigned worker_step_ns;        // 内部调度步长 (ns)
        double access_latency_ns;       // 单次寄存器事务的总线延迟 (ns)
        double latency_ns;              // 单个调度步延迟 (ns)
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
        cfgs.array_rows = j.at("array_rows").at("value");
        cfgs.array_columns = j.at("array_columns").at("value");
        cfgs.input_bits = j.at("input_bits").at("value");
        cfgs.accumulator_bits = j.at("accumulator_bits").at("value");
        cfgs.scratch_bytes = j.at("scratch_bytes").at("value");
        cfgs.accumulator_bytes = j.at("accumulator_bytes").at("value");
        cfgs.worker_step_ns = j.at("worker_step_ns").at("value");
        cfgs.access_latency_ns = j.at("access_latency").at("value");
        cfgs.latency_ns = j.at("latency").at("value");
        cfgs.power_mw = j.at("power").at("value");
        cfgs.area_mm2 = j.at("area").at("value");
        return cfgs;
    }

    GemminiSpi16Fc(sc_core::sc_module_name name, const configs& cfgs);
    GemminiSpi16Fc(sc_core::sc_module_name name, const std::string& config_file);

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }   // ns / 调度步
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²
    const configs& get_configs() const { return m_cfgs; }

    // 功能核心的诊断信息（测试台使用）
    const gemmini::FunctionalModel& diagnostics() const { return core_; }

private:
    configs m_cfgs;
    gemmini::FunctionalModel core_{"functional_core"};
    tlm_utils::simple_initiator_socket<GemminiSpi16Fc> register_bus_{"register_bus"};

    void transport(tlm::tlm_generic_payload& payload, sc_core::sc_time& delay);
};

#endif // GEMMINI_SPI16_FC_H
