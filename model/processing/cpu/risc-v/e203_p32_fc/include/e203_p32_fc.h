#ifndef E203_P32_FC_H
#define E203_P32_FC_H

#include "e203_isa.hpp"
#include "utils/configurable.h"

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <string>

// ============================================================
// E203-P32-FC 处理器芯粒（处理类-通用计算器CPU，RV32IMAC 单核）
//   - 模型：手写 RV32IMAC 指令功能模型 include/e203_isa.hpp（不链接 RTL 或仿真器）
//   - 接口：一个 TLM-2.0 target socket（阻塞传输），4 字节小端事务，字节使能为空
//           0x80000000 ~ 0x8000FFFC 为外部程序/数据存储夹具，0x00 ~ 0x1C 为控制寄存器
//   - 时序：每条指令后等待 instruction_step_ns（SystemC 调度步长，不是硬件周期）；
//           latency 字段为一个系统时钟周期 25 ns（数据手册 40 MHz 约束）
//   - 对外提供 name / version / latency / power / area 读取接口（数值来自 json）
//
// 控制寄存器（字节地址，32 位小端）
//   0x00 IDENTITY 读：标识 0x45323033
//   0x04 CONTROL  写：1 清除状态和存储，2 从空闲状态启动
//   0x08 STATE    读：0 空闲，1 运行，2 通过，3 失败
//   0x0C RESULT   读：完成邮箱值
//   0x10 ~ 0x1C   读：指令、压缩指令、加载、存储计数
// ============================================================
class E203P32Fc : public sc_core::sc_module
    , public Configurable<E203P32Fc> {
public:
    tlm_utils::simple_target_socket<E203P32Fc> target_socket{"target_socket"};

    enum class State : std::uint32_t { idle, running, passed, failed };
    static constexpr std::uint32_t memory_base = 0x80000000;
    static constexpr std::uint32_t memory_bytes = 65536;
    static constexpr std::uint32_t identity = 0x45323033;

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        std::string isa;
        std::uint32_t memory_base;      // 外部存储基地址
        std::uint32_t memory_bytes;     // 外部存储容量 (byte)
        unsigned instruction_step_ns;   // 每条指令的调度步长 (ns)
        unsigned instruction_budget;    // 指令预算
        double latency_ns;              // 单条指令时延 (ns)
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
        cfgs.isa = j.at("isa").at("value").get<std::string>();
        cfgs.memory_base = j.at("memory_base").at("value").get<std::uint32_t>();
        cfgs.memory_bytes = j.at("memory_bytes").at("value").get<std::uint32_t>();
        cfgs.instruction_step_ns = j.at("instruction_step_ns").at("value").get<unsigned>();
        cfgs.instruction_budget = j.at("instruction_budget").at("value").get<unsigned>();
        cfgs.latency_ns = j.at("latency").at("value").get<double>();
        cfgs.power_mw = j.at("power").at("value").get<double>();
        cfgs.area_mm2 = j.at("area").at("value").get<double>();
        return cfgs;
    }

    enum Registers : std::uint32_t {
        REG_IDENTITY = 0x00,
        REG_CONTROL  = 0x04,
        REG_STATE    = 0x08,
        REG_RESULT   = 0x0c,
        REG_INSTRUCTIONS = 0x10,
        REG_COMPRESSED   = 0x14,
        REG_LOADS        = 0x18,
        REG_STORES       = 0x1c
    };

    SC_HAS_PROCESS(E203P32Fc);
    E203P32Fc(sc_core::sc_module_name name, const configs& cfgs);
    E203P32Fc(sc_core::sc_module_name name, const std::string& config_file);

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }   // ns / 指令（一个时钟周期）
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²
    const configs& get_configs() const { return m_cfgs; }

private:
    configs m_cfgs;
    sc_core::sc_time instruction_step_;
    std::uint32_t instruction_budget_;
    E203Isa isa_;
    State state_ = State::idle;
    sc_core::sc_event start_;

    void reset();
    void run();
    void transport(tlm::tlm_generic_payload& payload, sc_core::sc_time& delay);
};

#endif // E203_P32_FC_H
