#ifndef TDES_FC_H
#define TDES_FC_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

#include "utils/configurable.h"

// ============================================================
// 3DES（TDEA）分组密码芯粒（虚拟芯粒，对抗类-加解密-对称算法-3DES）
//   - 算法：TDEA EDE（NIST SP 800-67），64 位分组，三个 56 位有效密钥（每字节的奇偶校验位被忽略）
//     加密 C = E_K1(D_K2(E_K3(P)))，解密 P = D_K3(E_K2(D_K1(C)))，单级 DES 核心复用三次
//   - keying option（CONFIG 的 bit3:2）：
//       1：K1、K2、K3 独立（使用寄存器全部 24 字节）
//       2：K3 = K1（使用 K1、K2，寄存器中的 K3 字节被忽略）
//       3：K1 = K2 = K3（等效单 DES，使用寄存器中的 K1，K2、K3 字节被忽略）
//   - 工作模式：ECB / CBC，加密 / 解密，由 CONFIG 寄存器选择
//   - 接口：一个 TLM-2.0 target socket（阻塞传输），按
//           "写配置 -> 写密钥 -> 写 IV（CBC）-> 写长度 -> 写数据 -> 启动 -> 查询完成 -> 读输出" 交互
//   - 数据：消息长度须为 8 字节整数倍，芯粒内部按分组顺序处理，结果写入输出缓冲区
//   - 时序：三次 DES 迭代串行，每分组 3 × 17 = 51 拍（cycles_per_block），
//           每分组延迟 latency = cycles_per_block / clock_frequency；完成时刻 = 启动时刻 + 分组数 × latency
//   - 对外提供 name / version / latency / power / area 读取接口（数值来自 json）
//
// 寄存器（偏移地址，控制/状态/配置/长度寄存器均为 32 位小端）
//   0x0000 CONTROL  写：bit0 START 启动计算，bit1 RESET 清空缓冲区、输出、密钥、IV 与状态（CONFIG 恢复默认）
//   0x0004 STATUS   读：IDLE / READY / BUSY / DONE / ERROR，见 StatusBits
//   0x0008 CONFIG   读写：bit0 CBC（0 ECB，1 CBC），bit1 DECRYPT（0 加密，1 解密），
//                        bit3:2 keying option（1/2/3，0 非法），其余位须为 0；复位后默认 keying option 1
//   0x000C LEN      读写：消息字节数，须为 8 的正整数倍且不超过 max_message_bytes
//   0x0010 BLOCKS   读：最近一次计算的分组数
//   0x0020 KEY      写：24 字节密钥 K1|K2|K3，须整体写入（一次 24 字节访问），读返回地址错误
//   0x0040 IV       读写：8 字节 CBC 初始向量，须整体写入
//   0x1000 DATA_IN  写：消息缓冲区，可从 DATA_IN + offset 起写任意长度，越界返回地址错误
//   0x2000 DATA_OUT 读：输出缓冲区，DONE 时可读，未就绪或越界返回地址错误
//
// 状态与错误：
//   READY 要求密钥已写入且长度合法；BUSY 计算中；DONE 输出可读；
//   ERROR 表示 LEN 或 CONFIG 参数非法（LEN 为 0、非 8 的整数倍或超限；CONFIG 含未定义位或 keying option 为 0），
//         ERROR 下 START 无效，写入合法的 LEN 或 CONFIG 或 RESET 可清除。
// ============================================================
class TdesFc
    : public sc_core::sc_module
    , public Configurable<TdesFc>
{
public:
    tlm_utils::simple_target_socket<TdesFc> target_socket;

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        double clock_frequency_mhz;     // 核心时钟 (MHz)
        unsigned cycles_per_block;      // 每个 64 位分组的时钟周期数（3 × 17 拍）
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
        REG_CONTROL  = 0x0000,
        REG_STATUS   = 0x0004,
        REG_CONFIG   = 0x0008,
        REG_LEN      = 0x000C,
        REG_BLOCKS   = 0x0010,
        REG_KEY      = 0x0020,
        REG_IV       = 0x0040,
        REG_DATA_IN  = 0x1000,
        REG_DATA_OUT = 0x2000
    };

    enum ControlBits : uint32_t {
        CONTROL_START = 0x01,     // 启动计算
        CONTROL_RESET = 0x02      // 清空缓冲区、输出、密钥、IV 与状态
    };

    enum ConfigBits : uint32_t {
        CONFIG_CBC         = 0x01,    // 1: CBC，0: ECB
        CONFIG_DECRYPT     = 0x02,    // 1: 解密，0: 加密
        CONFIG_KEYING_MASK = 0x0C,    // bit3:2 keying option
        KEYING_OPT1        = 0x04,    // 字段值 1：K1、K2、K3 独立
        KEYING_OPT2        = 0x08,    // 字段值 2：K3 = K1
        KEYING_OPT3        = 0x0C     // 字段值 3：K1 = K2 = K3
    };

    enum StatusBits : uint32_t {
        STATUS_IDLE  = 0x01,      // 空闲
        STATUS_READY = 0x02,      // 密钥与长度就绪，等待启动
        STATUS_BUSY  = 0x04,      // 计算中
        STATUS_DONE  = 0x08,      // 输出可读
        STATUS_ERROR = 0x10       // 参数非法
    };

    static constexpr unsigned BLOCK_BYTES = 8;
    static constexpr unsigned KEY_BYTES = 24;
    static constexpr unsigned IV_BYTES = 8;

    SC_HAS_PROCESS(TdesFc);
    TdesFc(sc_core::sc_module_name name, const configs& cfgs);
    TdesFc(sc_core::sc_module_name name, const std::string& config_file);

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }   // ns / 分组
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²
    const configs& get_configs() const { return m_cfgs; }

private:
    configs m_cfgs;
    std::vector<uint8_t> m_buffer;   // 输入消息缓冲区
    std::vector<uint8_t> m_out;      // 输出缓冲区（长度等于 LEN）
    uint8_t m_key[KEY_BYTES];
    uint8_t m_iv[IV_BYTES];
    uint32_t m_config;
    uint32_t m_len;
    uint32_t m_blocks;
    bool m_key_set, m_len_valid, m_busy, m_done, m_error;
    sc_core::sc_event m_start_event;
    sc_core::sc_event m_reset_event;

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);
    bool write_reg(uint64_t addr, const unsigned char* data, unsigned len);
    bool read_reg(uint64_t addr, unsigned char* data, unsigned len);
    uint32_t status() const;
    bool config_valid(uint32_t value) const;
    bool len_valid(uint32_t value) const;
    std::vector<uint8_t> process(const std::vector<uint8_t>& in) const;
    void computation_thread();
    void reset();
};

#endif // TDES_FC_H
