#ifndef CGRA_4X4_FC_H
#define CGRA_4X4_FC_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <array>
#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

#include "utils/configurable.h"

// ============================================================
// 4×4 粗粒度可重构阵列 CGRA（虚拟芯粒，处理类-可重构计算器FPGA）
//
// 阵列结构
//   - 16 个 PE，编号 pe = row × 4 + col（row、col ∈ 0..3）。
//   - 每个 PE 有 N、S、E、W 四个邻居连线，以及常数寄存器 CONST 与累加器 ACC。
//   - 边界：第 0 行的 N 来自北侧输入流第 col 列；第 0 列的 W 来自西侧输入流第 row 行；
//           第 3 行的 S 与第 3 列的 E 读为 0。
//   - 输出：东侧边缘为第 3 列 PE 的输出，逐拍采集第 0~3 行。
//
// 配置字（每个 PE 一个 32 位字，寄存器地址 0x0100 + 4·pe）
//   bits[3:0]   OPCODE  0 NOP  1 ADD  2 SUB  3 MUL  4 AND  5 OR  6 XOR  7 SHL  8 SHR
//                       9 MIN  10 MAX  11 PASS  12 MAC
//   bits[6:4]   SRC_A   0 N  1 S  2 E  3 W  4 CONST  5 ACC
//   bits[9:7]   SRC_B   同 SRC_A 编码
//   bits[31:10] 保留，必须为 0
//   非法 OPCODE（13~15）、非法来源（6~7）或保留位非零视为非法配置。
//
// 语义（逐拍，所有 PE 同步）
//   - 第 t 拍，每个 PE 用上一拍（t−1）邻居的输出值（或边界输入流的第 t 拍值、CONST、上一拍 ACC）
//     作为操作数 A、B，计算结果并在本拍末寄存为输出。输出初值（第 0 拍之前）为 0。
//   - 运算均为 32 位补码，乘法、加减结果取低 32 位（回绕）。
//       ADD: A+B    SUB: A−B    MUL: A×B（低 32 位）
//       AND/OR/XOR: 按位运算
//       SHL: A << (B & 31)     SHR: 算术右移 A >> (B & 31)
//       MIN/MAX: 有符号比较    PASS: A（忽略 B）    NOP: 0
//       MAC: ACC ← ACC + A×B（回绕），输出为新的 ACC；ACC 仅 MAC 更新，每次 START 清零。
//   - 边界输入流 A 或 B 未被使用时不影响结果。
//
// 输入/输出数据布局（每拍 8 个输入、4 个输出，均为 32 位小端字）
//   输入字 index = t·8 + r      为西侧第 r 行第 t 拍的输入（r = 0..3）
//   输入字 index = t·8 + 4 + c  为北侧第 c 列第 t 拍的输入（c = 0..3）
//   输出字 index = t·4 + r      为东侧第 r 行第 t 拍的输出（r = 0..3）
//
// 寄存器（偏移地址；控制/状态/参数寄存器为 32 位小端，只允许 4 字节对齐访问）
//   0x0000 CONTROL     写：bit0 START 启动运行，bit1 RESET 清空配置、缓冲区与状态
//   0x0004 STATUS      读：IDLE(1) / READY(2) / BUSY(4) / DONE(8) / ERROR(16)，见 StatusBits
//   0x0008 RUN_CYCLES  读写：运行拍数 N，范围 1 ~ max_run_cycles（默认 0，未设置时不可启动）
//   0x000C CYCLES      读：最近一次启动的总耗时拍数 N + config_overhead_cycles，RESET 后为 0
//   0x0100 CFG[pe]     读写：PE 配置字，pe = 0..15（写非法值置 ERROR）
//   0x0140 CONST[pe]   读写：PE 常数寄存器，pe = 0..15（任意 32 位值）
//   0x1000 IN          读写：输入流缓冲区，容量 input_buffer_bytes，任意偏移与长度，越界返回地址错误
//   0x2000 OUT         读：输出缓冲区，仅 DONE 时可读，有效长度 16·N 字节，超出返回地址错误
//
// 状态与访问规则
//   - 启动需要：已写入配置或常数（已配置）、RUN_CYCLES 合法（非 0）、无 ERROR、非 BUSY。
//   - START 后进入 BUSY，耗时 (N + config_overhead_cycles) / clock_frequency，之后进入 DONE。
//   - 任何合法的程序写入（CFG、CONST、RUN_CYCLES、IN）在 DONE 时使结果失效，回到 READY。
//   - 参数非法（非法 CFG 字、RUN_CYCLES 超范围）返回地址错误并置 ERROR，ERROR 仅由 RESET 清除，
//     此后所有启动被拒绝。
//   - BUSY 期间拒绝 CFG、CONST、RUN_CYCLES、IN 的写入与 START（返回地址错误），允许读 STATUS 与 CYCLES。
//   - RESET 在 BUSY 时立即中止运行，不产生 DONE。
//   - 非法地址、非 4 字节的寄存器访问、写只读寄存器、非 DONE 时读 OUT 返回 TLM_ADDRESS_ERROR_RESPONSE；
//     带字节使能、数据指针为空或零长度返回 TLM_GENERIC_ERROR_RESPONSE。
//   - 每次访问在返回的 delay 上累加 access_latency。
// ============================================================
class Cgra4x4Fc
    : public sc_core::sc_module
    , public Configurable<Cgra4x4Fc>
{
public:
    tlm_utils::simple_target_socket<Cgra4x4Fc> target_socket;

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        unsigned pe_rows;
        unsigned pe_cols;
        unsigned max_run_cycles;        // 一次运行的最大拍数
        unsigned input_buffer_bytes;    // 输入流缓冲区容量 (byte)
        unsigned output_buffer_bytes;   // 输出缓冲区容量 (byte)
        double clock_frequency_mhz;     // 阵列时钟 (MHz)
        unsigned config_overhead_cycles;// 每次启动的配置开销 (cycle)
        double access_latency_ns;       // 单次寄存器访问的总线延迟 (ns)
        double latency_ns;              // 每拍（一个时钟周期）的延迟 (ns)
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
        cfgs.pe_rows = j.at("pe_rows").at("value");
        cfgs.pe_cols = j.at("pe_cols").at("value");
        cfgs.max_run_cycles = j.at("max_run_cycles").at("value");
        cfgs.input_buffer_bytes = j.at("input_buffer_bytes").at("value");
        cfgs.output_buffer_bytes = j.at("output_buffer_bytes").at("value");
        cfgs.clock_frequency_mhz = j.at("clock_frequency").at("value");
        cfgs.config_overhead_cycles = j.at("config_overhead_cycles").at("value");
        cfgs.access_latency_ns = j.at("access_latency").at("value");
        cfgs.latency_ns = j.at("latency").at("value");
        cfgs.power_mw = j.at("power").at("value");
        cfgs.area_mm2 = j.at("area").at("value");
        return cfgs;
    }

    enum Registers : uint32_t {
        REG_CONTROL     = 0x0000,
        REG_STATUS      = 0x0004,
        REG_RUN_CYCLES  = 0x0008,
        REG_CYCLES      = 0x000C,
        REG_CFG         = 0x0100,   // 16 个字，0x0100 ~ 0x013C
        REG_CONST       = 0x0140,   // 16 个字，0x0140 ~ 0x017C
        BUF_IN          = 0x1000,
        BUF_OUT         = 0x2000
    };

    enum ControlBits : uint32_t {
        CONTROL_START = 0x01,     // 启动运行
        CONTROL_RESET = 0x02      // 清空配置、缓冲区与状态
    };

    enum StatusBits : uint32_t {
        STATUS_IDLE  = 0x01,      // 未写入配置
        STATUS_READY = 0x02,      // 已配置，可启动
        STATUS_BUSY  = 0x04,      // 运行中
        STATUS_DONE  = 0x08,      // 输出可读
        STATUS_ERROR = 0x10       // 参数非法，需 RESET 清除
    };

    enum Opcode : uint32_t {
        OP_NOP = 0, OP_ADD, OP_SUB, OP_MUL, OP_AND, OP_OR, OP_XOR,
        OP_SHL, OP_SHR, OP_MIN, OP_MAX, OP_PASS, OP_MAC, OP_COUNT
    };

    enum SrcCode : uint32_t {
        SRC_N = 0, SRC_S, SRC_E, SRC_W, SRC_CONST, SRC_ACC, SRC_COUNT
    };

    static constexpr unsigned PE_COUNT = 16;
    static constexpr unsigned IN_WORDS_PER_CYCLE = 8;     // 4 行西侧 + 4 列北侧
    static constexpr unsigned OUT_WORDS_PER_CYCLE = 4;    // 东侧 4 行

    // 配置字编码与合法性检查（测试台与参考模型共用）
    static constexpr uint32_t encode(uint32_t op, uint32_t src_a, uint32_t src_b) {
        return (op & 0xF) | ((src_a & 0x7) << 4) | ((src_b & 0x7) << 7);
    }
    static bool config_valid(uint32_t word) {
        return (word & 0xFFFFFC00u) == 0 && (word & 0xF) < OP_COUNT &&
               ((word >> 4) & 0x7) < SRC_COUNT && ((word >> 7) & 0x7) < SRC_COUNT;
    }

    SC_HAS_PROCESS(Cgra4x4Fc);
    Cgra4x4Fc(sc_core::sc_module_name name, const configs& cfgs);
    Cgra4x4Fc(sc_core::sc_module_name name, const std::string& config_file);

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }   // ns / 拍
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²
    const configs& get_configs() const { return m_cfgs; }

    // 运行 N 拍的总耗时拍数
    static uint64_t run_cycles(uint32_t n, unsigned overhead_cycles) { return uint64_t(n) + overhead_cycles; }

private:
    configs m_cfgs;
    std::array<uint32_t, PE_COUNT> m_cfg;      // 配置字（默认 NOP）
    std::array<uint32_t, PE_COUNT> m_const;    // 常数寄存器
    uint32_t m_run_cycles;                     // RUN_CYCLES 寄存器
    uint32_t m_cycles;                         // 最近一次启动的总拍数
    bool m_configured, m_error, m_busy, m_done;
    uint64_t m_run_id;                         // START 与 RESET 都递增，用于识别被中止的运行
    std::vector<uint8_t> m_in, m_out;
    sc_core::sc_event m_start_event;
    sc_core::sc_event m_reset_event;

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);
    bool write_reg(uint64_t addr, const unsigned char* data, unsigned len);
    bool read_reg(uint64_t addr, unsigned char* data, unsigned len);
    uint32_t status() const;
    // 按快照的配置逐拍执行 n 拍，结果写入 out（4·n 个 32 位小端字）
    static void execute(uint32_t n, const std::array<uint32_t, PE_COUNT>& cfg,
                        const std::array<uint32_t, PE_COUNT>& cst,
                        const std::vector<uint8_t>& in, std::vector<uint8_t>& out);
    void computation_thread();
    void reset();
};

#endif // CGRA_4X4_FC_H
