#ifndef RNG90_H
#define RNG90_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <array>
#include <cstdint>
#include <fstream>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>

#include "utils/configurable.h"

// ============================================================
// RNG90 真随机数发生器（虚拟芯粒，对抗类-真随机数发生器TRNG）
//   - 参考器件：Microchip RNG90（DS40002499A），仅建模 Random 命令的架构级行为
//   - 接口：一个 TLM-2.0 target socket（阻塞传输），四个寄存器地址，见 Port
//   - 命令：Random（操作码 0x16，Param1=0x00，Param2=0x0000，随后 20 字节数据）
//           合法命令返回 32 字节随机块，格式错误返回 1 字节错误码 0x03，外部数据源无数据返回 0x0F
//   - 时序：首次执行 first_latency（含自检），后续执行 latency（典型值或最大值见 json）
//           完成时刻 = 命令接收时刻 + 执行时间，忙时拒绝新命令
//   - 熵源：物理熵源与厂商内部 DRBG 不建模，由外部数据源回调 BlockSource 提供结果块
//   - 对外提供 name / version / latency / first_latency / power / area / get_configs 接口
//
// 寄存器地址（TLM 字节地址）
//   0x00 COMMAND   写 24 字节：16 00 00 00 + 20 字节数据；忙时拒绝写入
//   0x04 STATUS    读 1 字节：0 空闲、1 忙、2 成功结果就绪、3 错误结果就绪（State）
//   0x08 RESPONSE  读 32 字节（成功）或 1 字节（错误码）；空闲或忙时拒绝读取
//   0x0C RESTART   写 1 字节 0x01：开始新的仿真会话，清除结果并取消未完成的操作
// ============================================================

namespace rng90 {

using RandomBlock = std::array<std::uint8_t, 32>;
// Supply an already generated block at completion, or nullopt if it is unavailable.
// Called in a SystemC process without a permitted wait. The source owns its own state.
using BlockSource = std::function<std::optional<RandomBlock>()>;

struct Timing {
    sc_core::sc_time first{57000, sc_core::SC_US};
    sc_core::sc_time subsequent{20200, sc_core::SC_US};
};

// Command-level model of RNG90 Random. The TLM addresses are simulation interfaces.
class Rng90 : public sc_core::sc_module
    , public Configurable<Rng90> {
public:
    enum Port : std::uint64_t { command = 0x00, status = 0x04, response = 0x08, restart = 0x0c };
    enum class State : std::uint8_t { idle, busy, ready, error };

    tlm_utils::simple_target_socket<Rng90> socket{"socket"};

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        std::string reference_device;   // 参考器件型号
        std::string timing_profile;     // "typical" 或 "maximum"，仅作标注
        double first_latency_ns;        // 首次 Random 执行时间（含自检）(ns)
        double latency_ns;              // 后续 Random 执行时间 (ns)
        double power_mw;                // 连续执行 Random 时的功耗 (mW)
        double area_mm2;                // 封装占用面积 (mm²)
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
        cfgs.reference_device = j.at("reference_device").at("value");
        cfgs.timing_profile = j.at("timing_profile").at("value");
        cfgs.first_latency_ns = j.at("first_latency").at("value");
        cfgs.latency_ns = j.at("latency").at("value");
        cfgs.power_mw = j.at("power").at("value");
        cfgs.area_mm2 = j.at("area").at("value");
        return cfgs;
    }

    SC_HAS_PROCESS(Rng90);

    // 原有接口：直接给定数据源与执行时间，timings 省略时采用典型值
    Rng90(sc_core::sc_module_name name, BlockSource source, Timing timings = {});
    // 配置接口：执行时间与标注信息来自 json；数据源仍由调用者提供
    Rng90(sc_core::sc_module_name name, const configs& cfgs, BlockSource source);
    Rng90(sc_core::sc_module_name name, const std::string& config_file, BlockSource source);

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }             // ns，后续执行时间
    double get_first_latency() const { return m_cfgs.first_latency_ns; } // ns，首次执行时间
    double get_power() const { return m_cfgs.power_mw; }                 // mW
    double get_area() const { return m_cfgs.area_mm2; }                  // mm²
    const configs& get_configs() const { return m_cfgs; }

private:
    void init(const Timing& timing);
    void transport(tlm::tlm_generic_payload& payload, sc_core::sc_time& delay);
    tlm::tlm_response_status submit(const unsigned char* data, unsigned length);
    tlm::tlm_response_status read_response(unsigned char* data, unsigned length) const;
    void complete_if_due();
    void start_new_session();

    configs m_cfgs;
    BlockSource source_;
    const Timing timings_;
    State state_ = State::idle;
    bool first_ = true;
    std::uint8_t error_ = 0;
    RandomBlock block_{};
    sc_core::sc_event completion_;
    sc_core::sc_time deadline_ = sc_core::SC_ZERO_TIME;
};

}  // namespace rng90

#endif // RNG90_H
