#ifndef SHA3_FC_H
#define SHA3_FC_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "utils/configurable.h"

// ============================================================
// SHA-3 杂凑 / 可扩展输出函数芯粒（虚拟芯粒，对抗类-加解密-杂凑算法-SHA-3）
//   - 算法：FIPS 202，基于 Keccak-f[1600] 海绵结构
//       模式 0 SHA3-224、1 SHA3-256、2 SHA3-384、3 SHA3-512（域分隔后缀 0x06）
//       模式 4 SHAKE128、5 SHAKE256（域分隔后缀 0x1F，输出长度由 OUT_LEN 设定，上限 max_output_bytes）
//   - 海绵参数：rate = 1600 - 2 × 安全强度（字节 = 144/136/104/72 与 168/136）
//   - 时序：每次 Keccak-f[1600] 置换（24 轮 + overhead 拍）计为一个 rate 分组，耗时 latency；
//           吸收阶段 floor(len/rate)+1 次置换，挤压阶段额外 ceil(out/rate)-1 次置换
//   - 接口：一个 TLM-2.0 target socket（阻塞传输），按 "设模式 -> 写消息 -> 写长度 -> 启动 -> 查询完成 -> 读摘要" 交互
//   - 对外提供 name / version / latency / power / area 读取接口（数值来自 json）
//
// 寄存器（偏移地址，控制/状态类寄存器均为 32 位小端）
//   0x0000 CONTROL   写：bit0 START 启动计算，bit1 RESET 清空缓冲区并恢复默认模式
//   0x0004 STATUS    读：IDLE / READY / BUSY / DONE / ERROR，见 StatusBits
//   0x0008 MSG_LEN   读写：消息字节数，范围 0 ~ max_message_bytes
//   0x000C BLOCKS    读：最近一次计算的置换次数（rate 分组数，含吸收与挤压）
//   0x0010 MODE      读写：0 SHA3-224，1 SHA3-256，2 SHA3-384，3 SHA3-512，4 SHAKE128，5 SHAKE256
//   0x0014 OUT_LEN   读写：SHAKE 输出字节数，范围 1 ~ max_output_bytes；SHA3 模式下忽略其值
//   0x0040 DIGEST    读：摘要 / XOF 输出，字节数为有效输出长度，DONE 时可读，窗口上限 256 字节
//   0x1000 DATA_IN   写：消息缓冲区，可从 DATA_IN + offset 起写任意长度，越界返回地址错误
// ============================================================
class Sha3Fc
    : public sc_core::sc_module
    , public Configurable<Sha3Fc>
{
public:
    tlm_utils::simple_target_socket<Sha3Fc> target_socket;

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        double clock_frequency_mhz;     // 核心时钟 (MHz)
        unsigned cycles_per_block;      // 每个 rate 分组（一次 Keccak-f 置换）的时钟周期数
        unsigned max_message_bytes;     // 消息缓冲区容量 (byte)
        unsigned max_output_bytes;      // SHAKE 最大输出长度 (byte)
        double access_latency_ns;       // 单次寄存器访问的总线延迟 (ns)
        double latency_ns;              // 单个 rate 分组的计算延迟 (ns)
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
        cfgs.cycles_per_block = j.at("cycles_per_block").at("value");
        cfgs.max_message_bytes = j.at("max_message_bytes").at("value");
        cfgs.max_output_bytes = j.at("max_output_bytes").at("value");
        cfgs.access_latency_ns = j.at("access_latency").at("value");
        cfgs.latency_ns = j.at("latency").at("value");
        cfgs.power_mw = j.at("power").at("value");
        cfgs.area_mm2 = j.at("area").at("value");
        return cfgs;
    }

    enum Registers : uint32_t {
        REG_CONTROL = 0x0000,
        REG_STATUS  = 0x0004,
        REG_MSG_LEN = 0x0008,
        REG_BLOCKS  = 0x000C,
        REG_MODE    = 0x0010,
        REG_OUT_LEN = 0x0014,
        REG_DIGEST  = 0x0040,
        REG_DATA_IN = 0x1000
    };

    enum ControlBits : uint32_t {
        CONTROL_START = 0x01,     // 启动计算
        CONTROL_RESET = 0x02      // 清空缓冲区、恢复默认模式与输出长度
    };

    enum StatusBits : uint32_t {
        STATUS_IDLE  = 0x01,      // 空闲
        STATUS_READY = 0x02,      // 消息已写入，等待启动
        STATUS_BUSY  = 0x04,      // 置换计算中
        STATUS_DONE  = 0x08,      // 摘要 / XOF 输出可读
        STATUS_ERROR = 0x10       // 参数错误（消息长度、模式或输出长度非法），需 RESET 或改正参数
    };

    enum Mode : uint32_t {
        MODE_SHA3_224 = 0,
        MODE_SHA3_256 = 1,
        MODE_SHA3_384 = 2,
        MODE_SHA3_512 = 3,
        MODE_SHAKE128 = 4,
        MODE_SHAKE256 = 5
    };

    static constexpr uint32_t DEFAULT_MODE = MODE_SHA3_256;
    static constexpr uint32_t DEFAULT_OUT_LEN = 32;
    static constexpr unsigned DIGEST_WINDOW_BYTES = 256;   // DIGEST 寄存器窗口大小

    SC_HAS_PROCESS(Sha3Fc);
    Sha3Fc(sc_core::sc_module_name name, const configs& cfgs);
    Sha3Fc(sc_core::sc_module_name name, const std::string& config_file);

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }   // ns / rate 分组
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²
    const configs& get_configs() const { return m_cfgs; }

    // 纯算法实现，供测试台和其他模型复用
    static bool valid_mode(uint32_t mode) { return mode <= MODE_SHAKE256; }
    static bool is_shake(uint32_t mode) { return mode == MODE_SHAKE128 || mode == MODE_SHAKE256; }
    static size_t rate_bytes(uint32_t mode);
    static size_t fixed_out_bytes(uint32_t mode);            // SHA3 的摘要字节数；SHAKE 返回 0
    // 返回输出，permutations 可选地返回 Keccak-f 置换次数
    static std::vector<uint8_t> sha3(uint32_t mode, const uint8_t* msg, size_t len, size_t out_len,
                                     unsigned* permutations = nullptr);
    static void keccak_f1600(uint64_t state[25]);

private:
    configs m_cfgs;
    std::vector<uint8_t> m_buffer;
    std::vector<uint8_t> m_digest;
    uint32_t m_msg_len;
    uint32_t m_mode;
    uint32_t m_out_len;
    uint32_t m_blocks;
    bool m_err_len, m_err_mode, m_err_out;
    bool m_ready, m_busy, m_done;
    sc_core::sc_event m_start_event;
    sc_core::sc_event m_reset_event;

    bool error() const { return m_err_len || m_err_mode || m_err_out; }
    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);
    bool write_reg(uint64_t addr, const unsigned char* data, unsigned len);
    bool read_reg(uint64_t addr, unsigned char* data, unsigned len);
    uint32_t status() const;
    void computation_thread();
    void reset();
};

#endif // SHA3_FC_H
