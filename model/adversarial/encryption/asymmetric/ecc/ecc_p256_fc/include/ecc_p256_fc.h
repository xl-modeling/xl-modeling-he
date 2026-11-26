#ifndef ECC_P256_FC_H
#define ECC_P256_FC_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <array>
#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <string>

#include "utils/configurable.h"

// ============================================================
// ECC P-256 椭圆曲线芯粒（虚拟芯粒，对抗类-加解密-非对称算法-ECC）
//   - 曲线：NIST P-256（secp256r1），FIPS 186-5 / SEC 2；大数与点运算由 p256_arith 自行实现
//   - 操作：PUBKEY 公钥 Q = d·G；ECDH 共享密钥 x(d·Q_peer)；SIGN ECDSA 签名；
//           VERIFY ECDSA 验签；POINT_CHECK 曲线点校验
//   - 接口：一个 TLM-2.0 target socket（阻塞传输），按 "写操作码与操作数 -> 启动 -> 查询完成 -> 读结果" 交互
//   - 时序：每种操作耗时 = 周期数 / clock_frequency，完成时刻 = 启动时刻 + 该耗时
//   - 参数错误（d、k 不在 [1, n-1]，对端点不在曲线上或为无穷远点，操作码非法）在启动时置 ERROR，不占用计算时间；
//     SIGN 得到 r = 0 或 s = 0 时在计算结束时置 ERROR；VERIFY 的签名不匹配不是错误，结果写入 RESULT
//   - 安全说明：本模型为功能建模，不是常数时间实现，不做侧信道防护
//
// 寄存器（偏移地址，控制/状态/操作码/结果寄存器均为 32 位小端，只允许 4 字节访问）
//   0x0000 CONTROL   写：bit0 START 启动当前操作码对应的运算，bit1 RESET 清空全部状态与操作数
//   0x0004 STATUS    读：IDLE / READY / BUSY / DONE / ERROR，见 StatusBits
//   0x0008 OPCODE    读写：操作码，见 Opcode；写入会清除 ERROR 并置 READY
//   0x000C RESULT    读：VERIFY / POINT_CHECK 结果，1 为有效或在曲线上，0 为无效
//   0x0010 CYCLES    读：最近一次启动的运算周期数
//   0x0100 D         写：私钥 d，32 字节大端（PUBKEY、ECDH、SIGN）
//   0x0120 K         写：ECDSA 随机数 k，32 字节大端（SIGN）
//   0x0140 E         写：杂凑 e，32 字节大端（SIGN、VERIFY）
//   0x0160 QX        写：公钥 Qx 或对端公钥 Qx（ECDH、VERIFY、POINT_CHECK）
//   0x0180 QY        写：公钥 Qy 或对端公钥 Qy
//   0x01A0 R         写：签名 r（VERIFY）
//   0x01C0 S         写：签名 s（VERIFY）
//   0x0200 OUT_X     读：PUBKEY 输出 Qx，ECDH 输出共享密钥 x（DONE 后可读）
//   0x0220 OUT_Y     读：PUBKEY 输出 Qy
//   0x0240 OUT_R     读：SIGN 输出 r
//   0x0260 OUT_S     读：SIGN 输出 s
//   操作数窗口只写，读取返回地址错误；输出窗口只在 DONE 时可读，不适用的输出为全 0。
// ============================================================
class EccP256Fc
    : public sc_core::sc_module
    , public Configurable<EccP256Fc>
{
public:
    tlm_utils::simple_target_socket<EccP256Fc> target_socket;

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        double clock_frequency_mhz;     // 核心时钟 (MHz)
        unsigned cycles_point_check;    // 点在曲线上校验的周期数
        unsigned cycles_pubkey;         // 标量乘 d·G 的周期数
        unsigned cycles_ecdh;           // 对端公钥校验 + 标量乘的周期数
        unsigned cycles_sign;           // 标量乘 k·G + 模 n 求逆的周期数
        unsigned cycles_verify;         // 两次标量乘 + 模 n 求逆的周期数
        double access_latency_ns;       // 单次寄存器访问的总线延迟 (ns)
        double latency_ns;              // 单次标量乘（PUBKEY）耗时 (ns)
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
        cfgs.cycles_point_check = j.at("cycles_point_check").at("value");
        cfgs.cycles_pubkey = j.at("cycles_pubkey").at("value");
        cfgs.cycles_ecdh = j.at("cycles_ecdh").at("value");
        cfgs.cycles_sign = j.at("cycles_sign").at("value");
        cfgs.cycles_verify = j.at("cycles_verify").at("value");
        cfgs.access_latency_ns = j.at("access_latency").at("value");
        cfgs.latency_ns = j.at("latency").at("value");
        cfgs.power_mw = j.at("power").at("value");
        cfgs.area_mm2 = j.at("area").at("value");
        return cfgs;
    }

    enum Registers : uint32_t {
        REG_CONTROL = 0x0000,
        REG_STATUS  = 0x0004,
        REG_OPCODE  = 0x0008,
        REG_RESULT  = 0x000C,
        REG_CYCLES  = 0x0010,
        WIN_D       = 0x0100,
        WIN_K       = 0x0120,
        WIN_E       = 0x0140,
        WIN_QX      = 0x0160,
        WIN_QY      = 0x0180,
        WIN_R       = 0x01A0,
        WIN_S       = 0x01C0,
        WIN_OUT_X   = 0x0200,
        WIN_OUT_Y   = 0x0220,
        WIN_OUT_R   = 0x0240,
        WIN_OUT_S   = 0x0260
    };

    enum ControlBits : uint32_t {
        CONTROL_START = 0x01,     // 启动当前操作码对应的运算
        CONTROL_RESET = 0x02      // 清空操作数、输出与状态
    };

    enum StatusBits : uint32_t {
        STATUS_IDLE  = 0x01,      // 复位后未装载操作码
        STATUS_READY = 0x02,      // 操作码已装载，等待启动
        STATUS_BUSY  = 0x04,      // 计算中
        STATUS_DONE  = 0x08,      // 结果可读
        STATUS_ERROR = 0x10       // 参数错误，需写 OPCODE 或 RESET 清除
    };

    enum Opcode : uint32_t {
        OP_PUBKEY      = 1,       // Q = d·G
        OP_ECDH        = 2,       // x(d·Q_peer)
        OP_SIGN        = 3,       // ECDSA 签名 (r, s)
        OP_VERIFY      = 4,       // ECDSA 验签，结果写 RESULT
        OP_POINT_CHECK = 5        // 曲线点校验，结果写 RESULT
    };

    // 操作数与输出窗口的下标，与窗口地址的顺序一致
    enum Operand : unsigned { IN_D, IN_K, IN_E, IN_QX, IN_QY, IN_R, IN_S, IN_COUNT };
    enum Output : unsigned { OUT_X, OUT_Y, OUT_R, OUT_S, OUT_COUNT };

    static constexpr unsigned OPERAND_BYTES = 32;

    SC_HAS_PROCESS(EccP256Fc);
    EccP256Fc(sc_core::sc_module_name name, const configs& cfgs);
    EccP256Fc(sc_core::sc_module_name name, const std::string& config_file);

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }   // ns / 次标量乘（PUBKEY）
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²
    const configs& get_configs() const { return m_cfgs; }

private:
    configs m_cfgs;
    std::array<std::array<uint8_t, OPERAND_BYTES>, IN_COUNT> m_in{};
    std::array<std::array<uint8_t, OPERAND_BYTES>, OUT_COUNT> m_out{};
    uint32_t m_opcode = 0;
    uint32_t m_result = 0;
    uint32_t m_cycles = 0;
    uint64_t m_job = 0;            // 每次 START / RESET 递增，用于作废被复位中断的运算
    bool m_ready = false, m_busy = false, m_done = false, m_error = false;
    double m_period_ns = 5.0;
    sc_core::sc_event m_start_event;
    sc_core::sc_event m_reset_event;

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);
    bool write_reg(uint64_t addr, const unsigned char* data, unsigned len);
    bool read_reg(uint64_t addr, unsigned char* data, unsigned len);
    uint32_t status() const;
    unsigned cycles_of(uint32_t opcode) const;
    bool operand_in_range(unsigned idx) const;   // 0 < v < n
    bool check_operands() const;                 // 启动前的参数检查
    void start_operation();
    bool execute();                              // 计算结果，返回 false 表示计算阶段的参数错误
    void computation_thread();
    void reset();
};

#endif // ECC_P256_FC_H
