#ifndef DSP_FP32_FC_H
#define DSP_FP32_FC_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <cstdint>
#include <string>
#include <vector>

#include "utils/configurable.h"

// ============================================================
// FP32 浮点 DSP 芯粒（虚拟芯粒，处理-数字信号处理器DSP）
//   - 数据格式：IEEE 754 binary32，数据存储器按 32 位字编址，容量 mem_words 字（json 配置，默认 16K 字）
//   - 运算单元：mac_units 个 FP32 乘加单元，每周期完成一次乘加
//   - 接口：一个 TLM-2.0 target socket（阻塞传输），按 "写描述符 -> 写数据 -> 启动 -> 查询完成 -> 读结果" 交互
//   - 描述符：OPCODE、SRC（源地址，字）、COEF（系数/旋转因子地址）、DST（目的地址）、
//             LENGTH（长度，FFT 为复数点数）、TAPS（FIR 抽头数）、SCALAR（标量，FP32 位型）
//   - 运算（N = LENGTH，地址均为字地址）：
//       FIR  (1)  y[n] = sum_{k=0}^{taps-1} h[k]·x[n-k]，n = 0..N-1，x[<0] = 0；x 为 SRC 起 N 字，h 为 COEF 起 taps 字，y 写 DST
//       DOT  (2)  r = sum_{i=0}^{N-1} x[i]·y[i]，x 为 SRC，y 为 COEF，结果进 RESULT 寄存器
//       VADD (3)  z[i] = x[i] + y[i]（x 为 SRC，y 为 COEF，z 写 DST）
//       VMUL (4)  z[i] = x[i] · y[i]
//       SCALE(5)  z[i] = x[i] · SCALAR
//       FFT  (6)  基 2 DIT 复数 FFT，N = 2^k，2 <= N <= 2^max_fft_log2。SRC 为 2N 字（re,im 交织），
//                 COEF 为 N 字的旋转因子表 W^t = exp(-2πi t/N)，t = 0..N/2-1（re,im 交织，由主机写入），DST 为 2N 字
//       IFFT (7)  同 FFT，旋转因子取共轭，输出再乘 1/N（1/N 为 2 的幂，缩放本身无舍入误差）
//   - 定点规则：FP32 按 IEEE 754 round-to-nearest 逐操作舍入；累加顺序固定为上式的索引顺序（FIR 按 k 递增，
//     DOT 按 i 递增）；不使用 FMA。浮点中间结果不饱和。
//
// 时序（周期数，T = 1 / clock_frequency，每周期 latency）：
//   FIR           cycles = ceil(N·taps / mac_units) + pipeline_cycles
//   DOT/VADD/VMUL/SCALE  cycles = ceil(N / mac_units) + pipeline_cycles
//   FFT/IFFT      cycles = k · ceil(2N / mac_units) + pipeline_cycles，k = log2(N)
//   完成时刻 = 启动时刻 + cycles × latency（每个分组周期 latency = T）
//   错误码 ERR_CODE：1 非法 opcode，2 长度为 0 或超过存储器，3 地址越界，4 taps 为 0 或超过 max_taps，
//                    5 FFT 点数不是 2 的幂或超过 2^max_fft_log2
//
// 寄存器（偏移地址，控制/状态/描述符寄存器均为 32 位小端，访问长度必须为 4）
//   0x0000 CONTROL   写：bit0 START 启动计算，bit1 RESET 清空存储器与全部状态（计算中可中止）
//   0x0004 STATUS    读：IDLE / READY / BUSY / DONE / ERROR，见 StatusBits
//   0x0008 OPCODE   读写：运算类型，见 Opcode
//   0x000C SRC      读写：源地址（字）
//   0x0010 COEF     读写：系数地址（字）
//   0x0014 DST      读写：目的地址（字）
//   0x0018 LENGTH   读写：长度 N（FFT 为复数点数）
//   0x001C TAPS     读写：FIR 抽头数
//   0x0020 SCALAR   读写：标量（FP32 位型）
//   0x0024 RESULT   读：DOT 结果（FP32 位型），仅 DONE 时可读
//   0x0028 CYCLES   读：最近一次启动运算的周期数
//   0x002C ERR_CODE 读：最近一次错误码
//   0x1000 DATA     读写：数据存储器窗口（字对齐，长度为 4 的倍数），计算中访问返回地址错误
//
// 状态流转：写任一描述符或数据 -> READY；START（仅 READY 时有效）-> BUSY 或 ERROR；
//           计算完成 -> DONE；写描述符/数据 -> READY；RESET 回到 IDLE。
//           START 发现描述符非法时进入 ERROR，写描述符或数据后清除 ERROR。
// ============================================================
class Dsp32Fc
    : public sc_core::sc_module
    , public Configurable<Dsp32Fc>
{
public:
    tlm_utils::simple_target_socket<Dsp32Fc> target_socket;

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        double clock_frequency_mhz;     // 核心时钟 (MHz)
        unsigned mem_words;             // 数据存储器容量 (32 位字)
        unsigned mac_units;             // FP32 乘加单元数
        unsigned pipeline_cycles;       // 每次运算的流水/启动开销 (周期)
        unsigned max_taps;              // FIR 最大抽头数
        unsigned max_fft_log2;          // FFT 最大 log2 点数
        double access_latency_ns;       // 单次寄存器访问的总线延迟 (ns)
        double latency_ns;              // 每个时钟周期的时间 (ns)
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
        cfgs.module_name = j.at("name").at("value");
        cfgs.version = j.at("version").at("value");
        cfgs.category = j.at("category").at("value");
        cfgs.clock_frequency_mhz = j.at("clock_frequency").at("value");
        cfgs.mem_words = j.at("mem_words").at("value");
        cfgs.mac_units = j.at("mac_units").at("value");
        cfgs.pipeline_cycles = j.at("pipeline_cycles").at("value");
        cfgs.max_taps = j.at("max_taps").at("value");
        cfgs.max_fft_log2 = j.at("max_fft_log2").at("value");
        cfgs.access_latency_ns = j.at("access_latency").at("value");
        cfgs.latency_ns = j.at("latency").at("value");
        cfgs.power_mw = j.at("power").at("value");
        cfgs.area_mm2 = j.at("area").at("value");
        return cfgs;
    }

    enum Registers : uint32_t {
        REG_CONTROL  = 0x0000,
        REG_STATUS   = 0x0004,
        REG_OPCODE   = 0x0008,
        REG_SRC      = 0x000C,
        REG_COEF     = 0x0010,
        REG_DST      = 0x0014,
        REG_LENGTH   = 0x0018,
        REG_TAPS     = 0x001C,
        REG_SCALAR   = 0x0020,
        REG_RESULT   = 0x0024,
        REG_CYCLES   = 0x0028,
        REG_ERR_CODE = 0x002C,
        REG_MEM      = 0x1000
    };

    enum Opcode : uint32_t {
        OP_NONE = 0,
        OP_FIR  = 1,
        OP_DOT  = 2,
        OP_VADD = 3,
        OP_VMUL = 4,
        OP_SCALE = 5,
        OP_FFT  = 6,
        OP_IFFT = 7
    };

    enum ControlBits : uint32_t {
        CONTROL_START = 0x01,     // 启动计算
        CONTROL_RESET = 0x02      // 清空存储器与状态，中止计算
    };

    enum StatusBits : uint32_t {
        STATUS_IDLE  = 0x01,      // 空闲
        STATUS_READY = 0x02,      // 描述符/数据已写入，等待启动
        STATUS_BUSY  = 0x04,      // 计算中
        STATUS_DONE  = 0x08,      // 结果可读
        STATUS_ERROR = 0x10       // 描述符非法，见 ERR_CODE
    };

    enum ErrorCode : uint32_t {
        ERR_NONE       = 0,
        ERR_OPCODE     = 1,       // 非法 opcode
        ERR_LENGTH     = 2,       // 长度为 0 或超过存储器
        ERR_ADDRESS    = 3,       // 源/系数/目的区域越界
        ERR_TAPS       = 4,       // FIR 抽头数为 0 或超过 max_taps
        ERR_FFT_POINTS = 5        // FFT 点数不是 2 的幂或超过 2^max_fft_log2
    };

    SC_HAS_PROCESS(Dsp32Fc);
    Dsp32Fc(sc_core::sc_module_name name, const configs& cfgs);
    Dsp32Fc(sc_core::sc_module_name name, const std::string& config_file);

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }   // ns / 周期
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²
    const configs& get_configs() const { return m_cfgs; }

    // 周期数公式（与 README 一致），供测试台和上层模型使用
    static uint64_t op_cycles(uint32_t opcode, uint32_t n, uint32_t taps, unsigned mac_units, unsigned pipeline_cycles);

private:
    configs m_cfgs;
    std::vector<uint32_t> m_mem;          // 数据存储器（字）
    uint32_t m_opcode = OP_NONE;
    uint32_t m_src = 0, m_coef = 0, m_dst = 0;
    uint32_t m_length = 0, m_taps = 0;
    uint32_t m_scalar = 0;                // FP32 位型
    uint32_t m_result = 0;                // FP32 位型
    uint32_t m_err_code = ERR_NONE;
    uint64_t m_cycles = 0;
    uint64_t m_run_id = 0;                // RESET 时递增，用于中止旧计算
    bool m_ready = false, m_busy = false, m_done = false, m_error = false;
    sc_core::sc_event m_start_event;
    sc_core::sc_event m_reset_event;

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);
    bool write_reg(uint64_t addr, const unsigned char* data, unsigned len);
    bool read_reg(uint64_t addr, unsigned char* data, unsigned len);
    bool set_field(uint32_t& field, uint32_t value);
    void accept_descriptor();
    uint32_t status() const;
    uint32_t validate() const;
    void execute();
    void computation_thread();
    void reset();
};

#endif // DSP_FP32_FC_H
