#ifndef SHA1_FC_H
#define SHA1_FC_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "utils/configurable.h"

// ============================================================
// SHA-1 杂凑芯粒（虚拟芯粒，对抗类-加解密-杂凑算法-SHA-1）
//   - 算法：FIPS 180-4 SHA-1，消息填充在芯粒内部完成
//   - 注意：SHA-1 已不推荐用于数字签名（NIST SP 800-131A），本模型仅用于对比与兼容性验证
//   - 接口：一个 TLM-2.0 target socket（阻塞传输），按 "写消息 -> 写长度 -> 启动 -> 查询完成 -> 读摘要" 交互
//   - 时序：每个 512 位分组耗时 latency（= cycles_per_block / clock_frequency，80 轮 + 1 拍），完成时刻 = 启动时刻 + 分组数 × latency
//   - 对外提供 name / version / latency / power / area 读取接口（数值来自 json）
//
// 寄存器（偏移地址，控制/状态类寄存器均为 32 位小端）
//   0x0000 CONTROL   写：bit0 START 启动计算，bit1 RESET 清空缓冲区与状态
//   0x0004 STATUS    读：IDLE / READY / BUSY / DONE / ERROR，见 StatusBits
//   0x0008 MSG_LEN   读写：消息字节数，范围 0 ~ max_message_bytes
//   0x000C BLOCKS    读：最近一次计算的分组数（含填充）
//   0x0040 DIGEST    读：20 字节摘要，按 FIPS 180-4 的大端字节序输出
//   0x1000 DATA_IN   写：消息缓冲区，可从 DATA_IN + offset 起写任意长度，越界返回地址错误
// ============================================================
class Sha1Fc
    : public sc_core::sc_module
    , public Configurable<Sha1Fc>
{
public:
    tlm_utils::simple_target_socket<Sha1Fc> target_socket;

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        double clock_frequency_mhz;     // 核心时钟 (MHz)
        unsigned cycles_per_block;      // 每个 512 位分组的时钟周期数
        unsigned max_message_bytes;     // 消息缓冲区容量 (byte)
        double access_latency_ns;       // 单次寄存器访问的总线延迟 (ns)
        double latency_ns;              // 单个分组的计算延迟 (ns)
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
        REG_DIGEST  = 0x0040,
        REG_DATA_IN = 0x1000
    };

    enum ControlBits : uint32_t {
        CONTROL_START = 0x01,     // 启动计算
        CONTROL_RESET = 0x02      // 清空缓冲区与状态
    };

    enum StatusBits : uint32_t {
        STATUS_IDLE  = 0x01,      // 空闲
        STATUS_READY = 0x02,      // 消息已写入，等待启动
        STATUS_BUSY  = 0x04,      // 计算中
        STATUS_DONE  = 0x08,      // 摘要可读
        STATUS_ERROR = 0x10       // 参数错误（消息长度越界），需 RESET 或重新写长度
    };

    static constexpr unsigned DIGEST_BYTES = 20;

    SC_HAS_PROCESS(Sha1Fc);
    Sha1Fc(sc_core::sc_module_name name, const configs& cfgs);
    Sha1Fc(sc_core::sc_module_name name, const std::string& config_file);

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }   // ns / 分组
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²
    const configs& get_configs() const { return m_cfgs; }

    // 纯算法实现，供测试台和其他模型复用
    static std::array<uint8_t, DIGEST_BYTES> sha1(const uint8_t* msg, size_t len);
    static size_t padded_blocks(size_t len) { return (len + 8) / 64 + 1; }

private:
    configs m_cfgs;
    std::vector<uint8_t> m_buffer;
    std::array<uint8_t, DIGEST_BYTES> m_digest;
    uint32_t m_msg_len;
    uint32_t m_blocks;
    bool m_ready, m_busy, m_done, m_error;
    sc_core::sc_event m_start_event;
    sc_core::sc_event m_reset_event;

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);
    bool write_reg(uint64_t addr, const unsigned char* data, unsigned len);
    bool read_reg(uint64_t addr, unsigned char* data, unsigned len);
    uint32_t status() const;
    void computation_thread();
    void reset();
};

#endif // SHA1_FC_H
