#ifndef RV32I_H
#define RV32I_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <cstdint>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>

#include "utils/configurable.h"

class Vrv32i_cpu_bench_soc;

// ============================================================
// RV32I 通用计算器 CPU（虚拟芯粒，处理类-通用计算器CPU-RISC-V）
//   - 指令集：RV32I，单核、单硬件线程，64 KiB 指令存储、64 KiB 数据存储，无缓存
//   - 核心：mid_test 原 RTL（见 doc/provenance.json）经 Verilator 5.020 生成的 SystemC 周期模型
//           （source/generated/），本类在其外层提供 TLM-2.0 控制接口
//   - 接口：一个 tlm_utils::simple_target_socket（control），阻塞传输 b_transport，
//           4 字节小端对齐事务；寄存器地址见下表
//   - 时序：参考时钟 clock_hz（10 MHz，100 ns 周期），CPU 状态仅随真实时钟推进；
//           目标先消耗发起端给出的到达时间注释，再更新信号
//
// 寄存器（字节地址，32 位小端）
//   0x00 RESET   读写：低有效复位，写 0 复位、写 1 释放
//   0x04 RUN     读写：运行使能，0 暂停、1 运行
//   0x08 LOAD    读写：4 位程序装载数据（0 ~ 15）
//   0x0C WE      读写：程序装载写使能
//   0x10 STATUS  只读：bit0 停机 halted，bit1 异常 trap
//   0x14 GPIO    只读：4 位 GPIO
//   0x18 RESULT  只读：32 位程序结果
//   0x1C CONSOLE 只读：bit7:0 控制台字节，bit8 字节有效
// ============================================================
class Rv32i : public sc_core::sc_module
    , public Configurable<Rv32i> {
public:
    static constexpr unsigned imem_words = 16384;
    static constexpr unsigned dmem_words = 16384;

    tlm_utils::simple_target_socket<Rv32i> control{"control"};

    // 内部信号仅用于定向测试的可观测性，外部体系结构接口是 control 套接字
    sc_core::sc_clock clk;
    sc_core::sc_signal<bool> reset_n{"reset_n"}, run_en{"run_en"}, prog_we{"prog_we"};
    sc_core::sc_signal<bool> halted{"halted"}, trap{"trap"}, console_valid{"console_valid"};
    sc_core::sc_signal<sc_dt::sc_uint<4>> prog_data{"prog_data"}, gpio{"gpio"};
    sc_core::sc_signal<sc_dt::sc_uint<8>> console_data{"console_data"};
    sc_core::sc_signal<sc_dt::sc_uint<32>> result{"result"};
    std::uint64_t transactions = 0;
    std::uint64_t rejected_transactions = 0;

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        std::string isa;
        unsigned cores;
        unsigned hardware_threads;
        unsigned imem_bytes;            // 指令存储容量 (byte)
        unsigned dmem_bytes;            // 数据存储容量 (byte)
        unsigned tlm_bus_width_bits;    // TLM 总线位宽 (bit)
        double clock_hz;                // 参考仿真时钟 (Hz)
        double latency_ns;              // 单周期时延 (ns)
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
        cfgs.cores = j.at("cores").at("value").get<unsigned>();
        cfgs.hardware_threads = j.at("hardware_threads").at("value").get<unsigned>();
        cfgs.imem_bytes = j.at("imem_bytes").at("value").get<unsigned>();
        cfgs.dmem_bytes = j.at("dmem_bytes").at("value").get<unsigned>();
        cfgs.tlm_bus_width_bits = j.at("tlm_bus_width_bits").at("value").get<unsigned>();
        cfgs.clock_hz = j.at("clock_hz").at("value").get<double>();
        cfgs.latency_ns = j.at("latency").at("value").get<double>();
        cfgs.power_mw = j.at("power").at("value").get<double>();
        cfgs.area_mm2 = j.at("area").at("value").get<double>();
        return cfgs;
    }

    Rv32i(sc_core::sc_module_name name, const configs& cfgs);
    Rv32i(sc_core::sc_module_name name, const std::string& config_file);
    ~Rv32i() override;

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }   // ns / 周期
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²
    const configs& get_configs() const { return m_cfgs; }

    void finalize();

private:
    configs m_cfgs;
    std::unique_ptr<Vrv32i_cpu_bench_soc> dut_;

    void b_transport(tlm::tlm_generic_payload& transaction, sc_core::sc_time& delay);
};

#endif // RV32I_H
