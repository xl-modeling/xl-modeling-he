#ifndef NPU_CONV8_FC_H
#define NPU_CONV8_FC_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

#include "utils/configurable.h"

// ============================================================
// INT8 卷积神经网络处理器 NPU（虚拟芯粒，处理类-AI专用处理器）
//   - 功能：单层 INT8 卷积，输入 H×W×Cin（HWC 布局），卷积核 K×K（K=1 或 3），
//           输出通道 Cout，stride 1/2，padding 0/1，int32 偏置。
//   - 累加：acc = bias + Σ IFM × WGT，int32 补码回绕；padding 位置的 IFM 视为 0，不参与乘加。
//   - 重量化（round-half-up，中间结果以 int64 计算，>> 为算术右移）：
//           p = acc × REQ_MULT；r = (p + 2^(REQ_SHIFT−1)) >> REQ_SHIFT（REQ_SHIFT = 0 时 r = p）；
//           v = saturate_int8(r + OUT_ZP)；若 ReLU 使能则 v = max(v, 0)（在 int8 数值域上）。
//   - 池化：若 POOL 使能，对 ReLU 后的结果做 2×2 最大池化，步长 2，奇数尾行/列丢弃。
//   - 输出尺寸：Ho = floor((H + 2P − K) / S) + 1，Wo 同理；POOL 时再 ÷2 向下取整。
//   - 时序：MAC 数 = Ho × Wo × Cout × K × K × Cin（池化前卷积 MAC，池化与 ReLU 不计 MAC）；
//           周期数 = ceil(MAC / pe_macs_per_cycle) + fixed_overhead_cycles；
//           在 START 时刻 t0 启动，完成时刻 = t0 + 周期数 × (1 / clock_frequency)。
//   - 接口：一个 TLM-2.0 target socket（阻塞传输），按 "写层描述 → 写 IFM/WGT/BIAS →
//           START → 查询 STATUS → 读 OFM" 的顺序访问。
//
// 数据布局（缓冲区内字节偏移从 0 起）
//   IFM  ：[(y × W + x) × Cin + c]，有符号 INT8
//   WGT  ：[((co × K + ky) × K + kx) × Cin + ci]，有符号 INT8
//   BIAS ：[co]，int32 小端，每个 4 字节
//   OFM  ：[(oy × OFM_W + ox) × Cout + co]，有符号 INT8（OFM_H、OFM_W 为池化后尺寸）
//
// 寄存器（偏移地址；控制/状态/层描述寄存器为 32 位小端，只允许 4 字节对齐访问）
//   0x0000 CONTROL     写：bit0 START 启动计算，bit1 RESET 清空缓冲区、层描述与状态
//   0x0004 STATUS      读：IDLE(1) / READY(2) / BUSY(4) / DONE(8) / ERROR(16)，见 StatusBits
//   0x0010 IN_H        读写：输入高度 H，范围 1 ~ max_h
//   0x0014 IN_W        读写：输入宽度 W，范围 1 ~ max_w
//   0x0018 IN_C        读写：输入通道 Cin，范围 1 ~ max_cin
//   0x001C OUT_C       读写：输出通道 Cout，范围 1 ~ max_cout
//   0x0020 KSIZE       读写：卷积核尺寸 K，取 1 或 3（且 ≤ max_kernel）
//   0x0024 STRIDE      读写：步长 S，取 1 或 2（且 ≤ max_stride）
//   0x0028 PAD         读写：padding P，取 0 或 1（且 ≤ max_pad）
//   0x002C FLAGS       读写：bit0 RELU，bit1 POOL2X2，其余位须为 0
//   0x0030 REQ_MULT    读写：重量化乘子（int32，有效范围 1 ~ 2^31−1）
//   0x0034 REQ_SHIFT   读写：重量化右移位数，范围 0 ~ 31
//   0x0038 OUT_ZP      读写：输出零点，范围 −128 ~ 127（32 位补码）
//   0x003C OFM_H       读：当前层描述的输出高度（POOL 之后），描述非法时为 0
//   0x0040 OFM_W       读：当前层描述的输出宽度（POOL 之后），描述非法时为 0
//   0x0044 CYCLES      读：当前层描述的总周期数，描述非法时为 0
//   0x1000 IFM         读写：输入特征图缓冲区，容量 ifm_buffer_bytes，任意偏移与长度，越界返回地址错误
//   0x8000 WGT         读写：权重缓冲区，容量 wgt_buffer_bytes
//   0xA000 BIAS        读写：偏置缓冲区，容量 bias_buffer_bytes
//   0xC000 OFM         读：输出特征图缓冲区，仅 DONE 状态可读，读取范围须在 OFM_H×OFM_W×OUT_C 内
//
// 状态与访问规则
//   - 参数写满后（任一层描述寄存器被写过）进入 READY 或 ERROR：层描述非法（越界、K/S/P 取值非法、
//     POOL 时输出过小、保留位非零等）为 ERROR；合法为 READY。未写过任何层描述时为 IDLE。
//   - START 仅在 READY/DONE 且不忙时有效，否则返回地址错误；启动后进入 BUSY，完成后进入 DONE。
//   - BUSY 期间拒绝层描述写入与缓冲区写入（返回地址错误）；读取 STATUS 正常。
//   - 层描述或缓冲区写入会使已完成结果失效（DONE 回到 READY）。
//   - 非法地址、非 4 字节的寄存器访问、写只读寄存器、非 DONE 时读 OFM 均返回 TLM_ADDRESS_ERROR_RESPONSE；
//     带字节使能或数据指针为空、零长度返回 TLM_GENERIC_ERROR_RESPONSE。
//   - 每次访问在返回的 delay 上累加 access_latency。
// ============================================================
class NpuConv8Fc
    : public sc_core::sc_module
    , public Configurable<NpuConv8Fc>
{
public:
    tlm_utils::simple_target_socket<NpuConv8Fc> target_socket;

    CFGS_DECLARE(
        std::string module_name;
        double version;
        std::string category;
        unsigned max_h;
        unsigned max_w;
        unsigned max_cin;
        unsigned max_cout;
        unsigned max_kernel;
        unsigned max_stride;
        unsigned max_pad;
        unsigned ifm_buffer_bytes;
        unsigned wgt_buffer_bytes;
        unsigned bias_buffer_bytes;
        unsigned ofm_buffer_bytes;
        double clock_frequency_mhz;     // 核心时钟 (MHz)
        unsigned pe_macs_per_cycle;     // 每周期完成的 MAC 次数
        unsigned fixed_overhead_cycles; // 每层固定开销周期数
        double access_latency_ns;       // 单次寄存器访问的总线延迟 (ns)
        double latency_ns;              // 每次运算（典型层）的延迟 (ns)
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
        cfgs.max_h = j.at("max_h").at("value");
        cfgs.max_w = j.at("max_w").at("value");
        cfgs.max_cin = j.at("max_cin").at("value");
        cfgs.max_cout = j.at("max_cout").at("value");
        cfgs.max_kernel = j.at("max_kernel").at("value");
        cfgs.max_stride = j.at("max_stride").at("value");
        cfgs.max_pad = j.at("max_pad").at("value");
        cfgs.ifm_buffer_bytes = j.at("ifm_buffer_bytes").at("value");
        cfgs.wgt_buffer_bytes = j.at("wgt_buffer_bytes").at("value");
        cfgs.bias_buffer_bytes = j.at("bias_buffer_bytes").at("value");
        cfgs.ofm_buffer_bytes = j.at("ofm_buffer_bytes").at("value");
        cfgs.clock_frequency_mhz = j.at("clock_frequency").at("value");
        cfgs.pe_macs_per_cycle = j.at("pe_macs_per_cycle").at("value");
        cfgs.fixed_overhead_cycles = j.at("fixed_overhead_cycles").at("value");
        cfgs.access_latency_ns = j.at("access_latency").at("value");
        cfgs.latency_ns = j.at("latency").at("value");
        cfgs.power_mw = j.at("power").at("value");
        cfgs.area_mm2 = j.at("area").at("value");
        return cfgs;
    }

    enum Registers : uint32_t {
        REG_CONTROL   = 0x0000,
        REG_STATUS    = 0x0004,
        REG_IN_H      = 0x0010,
        REG_IN_W      = 0x0014,
        REG_IN_C      = 0x0018,
        REG_OUT_C     = 0x001C,
        REG_KSIZE     = 0x0020,
        REG_STRIDE    = 0x0024,
        REG_PAD       = 0x0028,
        REG_FLAGS     = 0x002C,
        REG_REQ_MULT  = 0x0030,
        REG_REQ_SHIFT = 0x0034,
        REG_OUT_ZP    = 0x0038,
        REG_OFM_H     = 0x003C,
        REG_OFM_W     = 0x0040,
        REG_CYCLES    = 0x0044,
        BUF_IFM       = 0x1000,
        BUF_WGT       = 0x8000,
        BUF_BIAS      = 0xA000,
        BUF_OFM       = 0xC000
    };

    enum ControlBits : uint32_t {
        CONTROL_START = 0x01,     // 启动计算
        CONTROL_RESET = 0x02      // 清空缓冲区、层描述与状态
    };

    enum StatusBits : uint32_t {
        STATUS_IDLE  = 0x01,      // 未写入层描述
        STATUS_READY = 0x02,      // 层描述合法，可启动
        STATUS_BUSY  = 0x04,      // 计算中
        STATUS_DONE  = 0x08,      // 输出可读
        STATUS_ERROR = 0x10       // 层描述非法，需修正或 RESET
    };

    enum FlagBits : uint32_t {
        FLAG_RELU = 0x01,         // ReLU
        FLAG_POOL = 0x02          // 2×2 最大池化
    };

    // 层描述寄存器内容（有符号字段按 32 位补码保存）
    struct Layer {
        uint32_t h = 0, w = 0, cin = 0, cout = 0;
        uint32_t k = 1, s = 1, p = 0, flags = 0;
        int32_t mult = 1;
        uint32_t shift = 0;
        int32_t zp_out = 0;
    };

    SC_HAS_PROCESS(NpuConv8Fc);
    NpuConv8Fc(sc_core::sc_module_name name, const configs& cfgs);
    NpuConv8Fc(sc_core::sc_module_name name, const std::string& config_file);

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_ns; }   // ns / 每次运算（典型层）
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²
    const configs& get_configs() const { return m_cfgs; }

    // 按公式计算一层的周期数（供测试台和其他模型复用）
    static uint64_t layer_cycles(const Layer& L, unsigned pe_macs_per_cycle, unsigned overhead_cycles);

private:
    configs m_cfgs;
    Layer m_layer;                       // 寄存器中当前的层描述
    bool m_configured;                   // 是否写过任一层描述寄存器
    bool m_busy, m_done;
    bool m_pending;                      // START 已受理，等待计算线程取走
    uint64_t m_run_id;                   // START 与 RESET 都会递增，用于识别被中止的计算
    std::vector<uint8_t> m_ifm, m_wgt, m_bias, m_ofm;
    sc_core::sc_event m_start_event;
    sc_core::sc_event m_reset_event;

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);
    bool write_reg(uint64_t addr, const unsigned char* data, unsigned len);
    bool read_reg(uint64_t addr, unsigned char* data, unsigned len);
    bool layer_valid(uint32_t& ofm_h, uint32_t& ofm_w) const;
    uint32_t status() const;
    void compute(const Layer& L);
    void computation_thread();
    void reset();
};

#endif // NPU_CONV8_FC_H
