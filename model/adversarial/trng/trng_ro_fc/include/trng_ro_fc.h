#ifndef TRNG_RO_FC_H
#define TRNG_RO_FC_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <array>
#include <cstdint>
#include <deque>
#include <random>
#include <string>
#include <vector>

#include "utils/configurable.h"

// ============================================================
// 环形振荡器真随机数发生器芯粒（虚拟芯粒，对抗类-真随机数发生器TRNG）
//   - 熵源（仿真模型）：ro_count 个环形振荡器，名义频率 ro_base_mhz，器件失配 ±ro_mismatch（由 device_seed 确定）。
//     每个采样时钟周期对各振荡器的相位做累加并叠加高斯抖动（jitter_rms_cycles），
//     取相位小数部分与占空比阈值比较得到单路比特，各路比特异或得到原始比特（每采样 1 比特）。
//     仿真中用确定性伪随机过程（mt19937_64，种子 SEED 寄存器）替代物理噪声，不代表真实熵质量。
//   - 健康测试（NIST SP 800-90B 4.4）作用于原始比特：
//       RCT：连续相同比特数达到 C = 1 + ceil(alpha_exp / H) 时报警，alpha = 2^-alpha_exp；
//       APT：二值窗口 W = apt_window，窗口内与首个样本相同的计数达到 C_apt 时报警，
//            C_apt 为满足 P[X >= C] <= alpha 的最小整数，X ~ Binomial(W, 2^-H)。
//     H = entropy_claim_h（每比特最小熵假定），alpha = 2^-20。
//   - 调理：每 raw_bits_per_output 个原始比特打包后经 SHA-256 压缩为 256 位，拆成 8 个 32 位字写入输出 FIFO。
//   - 故障注入：FAULT_MODE 可强制输出固定 0、固定 1，或以 fault_bias_p1 的概率输出 1（高偏置），用于验证健康测试。
//   - 时序：每个原始比特占一个采样周期 T_s = 1/sample_clock；调理期间暂停采样，因此每个 256 位输出的间隔为
//           raw_bits_per_output × T_s + 调理时间（SHA-256 分组数 × cycles_per_block / conditioner_clock）。
//   - 健康报警后输出停止，FIFO 清空，置 HEALTH_FAIL，必须 RESET 才能恢复。
//   - 对外提供 name / version / latency / power / area 读取接口（数值来自 json）。
//
// 寄存器（偏移地址，控制/状态类寄存器均为 32 位小端）
//   0x0000 CONTROL     写：bit0 START 启动采样（需 IDLE），bit1 RESET 停止、清空 FIFO、恢复默认配置
//   0x0004 STATUS      读：IDLE / RUN / DATA_VALID / FIFO_FULL / HEALTH_FAIL，见 StatusBits
//   0x0008 FIFO_COUNT  读：FIFO 中的 32 位字数
//   0x000C RAW_BITS    读：已采样的原始比特数（按分组更新）
//   0x0010 FAULT_MODE  读写：0 NONE，1 STUCK0，2 STUCK1，3 HIGH_BIAS；运行中写入返回地址错误
//   0x0014 SEED        读写：噪声过程种子，运行中写入返回地址错误；START 时生效
//   0x0018 ALARM_CODE  读：0 无报警，1 RCT，2 APT
//   0x001C ALARM_POS   读：报警时的原始比特序号（从 1 计）
//   0x0020 CUTOFF_RCT  读：RCT 截止值 C
//   0x0024 CUTOFF_APT  读：APT 截止值 C_apt
//   0x0040 RANDOM      读 32 位：弹出 FIFO 一个字；FIFO 空或健康报警后读取返回地址错误
// ============================================================
class TrngRoFc
    : public sc_core::sc_module
    , public Configurable<TrngRoFc>
{
public:
    tlm_utils::simple_target_socket<TrngRoFc> target_socket;

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        unsigned ro_count;              // 环形振荡器个数
        double ro_base_mhz;             // 环振名义频率 (MHz)
        double ro_mismatch;             // 环振频率失配幅度（相对值，均匀分布 ±）
        uint32_t device_seed;           // 器件失配的确定性种子（仿真参数）
        double jitter_rms_cycles;       // 每采样周期累积相位抖动 RMS（振荡周期）
        double duty_bias;               // 占空比相对 50% 的偏移（偏置）
        double sample_clock_mhz;        // 采样频率 (MHz)
        unsigned raw_bits_per_output;   // 每个 256 位输出所用的原始比特数 N
        unsigned fifo_depth_words;      // 输出 FIFO 深度（32 位字）
        double entropy_h;               // 健康测试假定的每比特最小熵 H
        unsigned apt_window;            // APT 窗口 W（二值）
        unsigned alpha_exp;             // 健康测试误报率 alpha = 2^-alpha_exp
        double fault_bias_p1;           // HIGH_BIAS 故障模式下输出 1 的概率
        uint32_t default_seed;          // RESET 后的默认种子
        double conditioner_clock_mhz;   // 调理器时钟 (MHz)
        unsigned conditioner_cycles_per_block; // SHA-256 每个 512 位分组的周期数
        double access_latency_ns;       // 单次寄存器访问的总线延迟 (ns)
        double latency_ns;              // 每个 256 位输出的耗时 (ns)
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
        cfgs.ro_count = j.at("ro_count").at("value");
        cfgs.ro_base_mhz = j.at("ro_base_frequency").at("value");
        cfgs.ro_mismatch = j.at("ro_mismatch").at("value");
        cfgs.device_seed = j.at("device_seed").at("value");
        cfgs.jitter_rms_cycles = j.at("jitter_rms").at("value");
        cfgs.duty_bias = j.at("duty_bias").at("value");
        cfgs.sample_clock_mhz = j.at("sample_clock").at("value");
        cfgs.raw_bits_per_output = j.at("raw_bits_per_output").at("value");
        cfgs.fifo_depth_words = j.at("fifo_depth_words").at("value");
        cfgs.entropy_h = j.at("entropy_claim_h").at("value");
        cfgs.apt_window = j.at("apt_window").at("value");
        cfgs.alpha_exp = j.at("alpha_exp").at("value");
        cfgs.fault_bias_p1 = j.at("fault_bias_p1").at("value");
        cfgs.default_seed = j.at("default_seed").at("value");
        cfgs.conditioner_clock_mhz = j.at("conditioner_clock").at("value");
        cfgs.conditioner_cycles_per_block = j.at("conditioner_cycles_per_block").at("value");
        cfgs.access_latency_ns = j.at("access_latency").at("value");
        cfgs.latency_ns = j.at("latency").at("value");
        cfgs.power_mw = j.at("power").at("value");
        cfgs.area_mm2 = j.at("area").at("value");
        return cfgs;
    }

    enum Registers : uint32_t {
        REG_CONTROL     = 0x0000,
        REG_STATUS      = 0x0004,
        REG_FIFO_COUNT  = 0x0008,
        REG_RAW_BITS    = 0x000C,
        REG_FAULT_MODE  = 0x0010,
        REG_SEED        = 0x0014,
        REG_ALARM_CODE  = 0x0018,
        REG_ALARM_POS   = 0x001C,
        REG_CUTOFF_RCT  = 0x0020,
        REG_CUTOFF_APT  = 0x0024,
        REG_RANDOM      = 0x0040
    };

    enum ControlBits : uint32_t {
        CONTROL_START = 0x01,     // 启动采样
        CONTROL_RESET = 0x02      // 停止、清空 FIFO、恢复默认配置
    };

    enum StatusBits : uint32_t {
        STATUS_IDLE        = 0x01,   // 未运行、无报警
        STATUS_RUN         = 0x02,   // 采样运行中
        STATUS_DATA_VALID  = 0x04,   // FIFO 非空
        STATUS_FIFO_FULL   = 0x08,   // FIFO 满，采样暂停
        STATUS_HEALTH_FAIL = 0x10    // 健康测试报警，输出已停止，需 RESET
    };

    enum FaultMode : uint32_t {
        FAULT_NONE      = 0,
        FAULT_STUCK0    = 1,
        FAULT_STUCK1    = 2,
        FAULT_HIGH_BIAS = 3
    };

    enum AlarmCode : uint32_t {
        ALARM_NONE = 0,
        ALARM_RCT  = 1,
        ALARM_APT  = 2
    };

    static constexpr unsigned OUTPUT_BITS = 256;     // 每个调理输出的位数（SHA-256）
    static constexpr unsigned WORDS_PER_OUTPUT = OUTPUT_BITS / 32;

    SC_HAS_PROCESS(TrngRoFc);
    TrngRoFc(sc_core::sc_module_name name, const configs& cfgs);
    TrngRoFc(sc_core::sc_module_name name, const std::string& config_file);

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }   // ns / 256 位输出
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²
    const configs& get_configs() const { return m_cfgs; }

    // 由配置计算的理论值（供测试台和报告核对）
    double sample_period_ns() const { return 1e3 / m_cfgs.sample_clock_mhz; }
    double conditioning_time_ns() const;
    double output_period_ns() const;                       // N × T_s + 调理时间
    static unsigned rct_cutoff(double h, unsigned alpha_exp);
    static unsigned apt_cutoff(unsigned window, double h, unsigned alpha_exp);
    // SHA-256 调理（与 sha256_fc 相同的算法实现）
    static std::array<uint8_t, 32> condition(const uint8_t* packed, size_t len);

private:
    configs m_cfgs;
    unsigned m_cutoff_rct;
    unsigned m_cutoff_apt;
    std::vector<double> m_ro_step;      // 各环振每采样周期的振荡周期数（名义值）
    std::vector<double> m_phase;        // 各环振当前相位（周期小数部分）
    std::mt19937_64 m_rng;              // 噪声过程
    std::deque<uint32_t> m_fifo;
    uint32_t m_seed;
    uint32_t m_fault_mode;
    bool m_run;
    bool m_error;
    uint64_t m_raw_bits;
    uint32_t m_alarm_code;
    uint64_t m_alarm_pos;
    // 健康测试状态
    unsigned m_rct_run;
    int m_rct_last;
    unsigned m_apt_pos;
    unsigned m_apt_count;
    uint8_t m_apt_ref;
    sc_core::sc_event m_start_event;
    sc_core::sc_event m_reset_event;
    sc_core::sc_event m_pop_event;

    double u01();                       // [0, 1) 均匀分布（由 mt19937_64 直接构造，与平台无关）
    double gauss();                     // 标准正态（Box-Muller）
    uint8_t sample_bit();               // 采样一个原始比特（含故障注入）
    uint32_t health_feed(uint8_t bit);  // 健康测试，返回报警码
    void init_entropy();

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);
    bool write_reg(uint64_t addr, const unsigned char* data, unsigned len);
    bool read_reg(uint64_t addr, unsigned char* data, unsigned len);
    uint32_t status() const;
    void generation_thread();
    void reset();
};

#endif // TRNG_RO_FC_H
