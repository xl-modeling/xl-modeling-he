#ifndef AES_SPI256_H
#define AES_SPI256_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <array>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>

#include "utils/configurable.h"

// ============================================================
// AES-SPI256 芯粒架构模型（对抗类-加解密-分组密码-AES）
//   - 型号：AES-SPI256（WLCSP-16），模型版本 AES-SPI256-TLM-v1.1，依据数据手册 Rev 1.2（doc/）
//   - 算法：AES-128 / AES-256，128 位分组，支持加密与解密；INIT 完成密钥扩展，NEXT 处理一个分组
//   - 接口：一个 TLM-2.0 target socket（阻塞传输），是 SPI 从机寄存器访问的事务级抽象。
//           TLM 字节地址 = SPI 字地址 × 4，每个 32 位寄存器字按小端编码
//   - 时序：INIT 事件延迟 init_latency、NEXT 事件延迟 latency（json 中给定，单位 ns），
//           只保证事件先后顺序，不代表硅片或 SPI 引脚时序，详见 json 中 timing_scope 说明
//   - 功耗：typical_power 对应 json 的 power（典型工况 mW 及适用条件），由门级功耗分析得到
//
// 寄存器（字索引；TLM 字节地址 = 字索引 × 4）
//   0  NAME0 / 1 NAME1 / 2 VERSION   读：身份字 0x61657320、0x20202020、0x302E3630（复位后恒定）
//   8  CONTROL   写：bit0 INIT 展开密钥，bit1 NEXT 处理一个分组；读：bit2 方向，bit3 密钥长度（镜像 CONFIG）
//   9  STATUS    读：bit0 READY 空闲，bit1 VALID 结果有效
//   10 CONFIG    写：bit0 方向（1 加密，0 解密），bit1 密钥长度（1 为 AES-256）；读回 0
//   16~23 KEY0~7 写：密钥字，AES-128 只用 KEY0~KEY3；读回 0
//   32~35 BLOCK0~3 写：输入分组字；读回 0
//   48~51 RESULT0~3 读：输出分组字，INIT/复位后为 0
//   其他地址：读回 0、写入忽略；越界、非对齐、非法操作返回 TLM_ADDRESS_ERROR_RESPONSE
// ============================================================
class AesSpi256
    : public sc_core::sc_module
    , public Configurable<AesSpi256>
{
public:
    tlm_utils::simple_target_socket<AesSpi256> target_socket;

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        std::string model_revision;
        unsigned default_key_bits;      // 复位后默认密钥长度 (128 / 256)
        unsigned default_encrypt;       // 复位后默认方向 (1 加密，0 解密)
        double init_latency_ns;         // INIT 事件延迟 (ns)
        double latency_ns;              // NEXT 事件延迟 (ns)，即每个分组的运算耗时
        double power_mw;                // 典型工况功耗 (mW)
        std::string power_process_corner;
        double power_temperature_c;     // ℃
        double power_core_vdd_v;        // V
        double power_io_vddd_v;         // V
        double power_core_clock_mhz;    // MHz
        double power_spi_clock_mhz;     // MHz
        double power_miso_load_pf;      // pF
        double area_mm2;                // 面积 (mm²)
    );

    // json 为扁平格式（各字段 {type, value, unit, editable, source}），直接读取顶层字段
    CFGS_FUNC_DECLARE{
        std::ifstream f(json_path, std::ios::in);
        if (!f.is_open())
            throw std::runtime_error(std::string("Cannot open file: ") + json_path);
        std::string text((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        return from_json_text(text);
    }

    // 严格解析：拒绝重复键、未知字段、缺项、类型错误、非有限数值与超范围值，全部以 CONFIG_ERROR 报告
    static configs from_json_text(const std::string& text);
    static configs parse_configs(const nlohmann::json& j);

    enum Registers : unsigned {
        REG_NAME0 = 0,
        REG_NAME1 = 1,
        REG_VERSION = 2,
        REG_CONTROL = 8,
        REG_STATUS = 9,
        REG_CONFIG = 10,
        REG_KEY0 = 16,
        REG_BLOCK0 = 32,
        REG_RESULT0 = 48
    };

    enum ControlBits : uint32_t {
        CONTROL_INIT = 0x01,       // 展开密钥
        CONTROL_NEXT = 0x02        // 处理一个分组
    };

    enum StatusBits : uint32_t {
        STATUS_READY = 0x01,       // 空闲
        STATUS_VALID = 0x02        // 结果有效
    };

    static constexpr unsigned WORD_BYTES = 4;

    SC_HAS_PROCESS(AesSpi256);
    AesSpi256(sc_core::sc_module_name name, const configs& cfgs);
    AesSpi256(sc_core::sc_module_name name, const std::string& config_file);

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }        // ns / 分组（NEXT）
    double get_init_latency() const { return m_cfgs.init_latency_ns; } // ns（INIT）
    double get_power() const { return m_cfgs.power_mw; }            // mW，典型工况
    double get_area() const { return m_cfgs.area_mm2; }             // mm²
    const configs& get_configs() const { return m_cfgs; }

    // 复位：清空密钥、分组、结果与状态，方向和密钥长度恢复为 json 中的默认值
    void reset();

private:
    configs m_cfgs;
    std::array<uint32_t, 8> m_key{};
    std::array<uint32_t, 4> m_block{};
    std::array<uint8_t, 16> m_result{};
    std::array<uint8_t, 240> m_expanded{};
    bool m_enc = false;
    bool m_key256 = false;
    bool m_expanded256 = false;
    bool m_initialized = false;
    bool m_busy = false;
    bool m_valid = false;
    unsigned m_epoch = 0;          // 复位代数，用于丢弃复位前启动的运算
    int m_operation = 0;           // 1 INIT，2 NEXT
    sc_core::sc_event m_event;         // 启动运算
    sc_core::sc_event m_reset_event;   // 复位时中止正在计时的运算

    void transport(tlm::tlm_generic_payload& p, sc_core::sc_time& delay);
    uint32_t read(unsigned word) const;
    bool write(unsigned word, uint32_t value);
    void worker();
};

#endif // AES_SPI256_H
