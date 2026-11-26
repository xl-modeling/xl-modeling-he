#include "npu_conv8_fc.h"

#include <algorithm>
#include <cstring>
#include <stdexcept>

namespace {

// 寄存器窗口容量（字节），与头文件地址映射一致
constexpr uint32_t WIN_IFM  = 0x4000;   // 0x1000 ~ 0x4FFF
constexpr uint32_t WIN_WGT  = 0x1000;   // 0x8000 ~ 0x8FFF
constexpr uint32_t WIN_BIAS = 0x0100;   // 0xA000 ~ 0xA0FF
constexpr uint32_t WIN_OFM  = 0x4000;   // 0xC000 ~ 0xFFFF
constexpr uint32_t REG_LIMIT = 0x1000;  // 寄存器区 0x0000 ~ 0x0FFF

inline int32_t to_i32(uint32_t v) { return static_cast<int32_t>(v); }

} // namespace


uint64_t NpuConv8Fc::layer_cycles(const Layer& L, unsigned pe_macs_per_cycle, unsigned overhead_cycles) {
    const uint64_t oh = (L.h + 2ull * L.p - L.k) / L.s + 1;
    const uint64_t ow = (L.w + 2ull * L.p - L.k) / L.s + 1;
    const uint64_t macs = oh * ow * L.cout * L.k * L.k * L.cin;
    return (macs + pe_macs_per_cycle - 1) / pe_macs_per_cycle + overhead_cycles;
}


NpuConv8Fc::NpuConv8Fc(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name)
    , target_socket("target_socket")
    , m_cfgs(cfgs)
    , m_configured(false)
    , m_busy(false)
    , m_done(false)
    , m_pending(false)
    , m_run_id(0)
    , m_ifm(WIN_IFM, 0)
    , m_wgt(WIN_WGT, 0)
    , m_bias(WIN_BIAS, 0)
    , m_ofm(WIN_OFM, 0)
{
    if (cfgs.max_h * cfgs.max_w * cfgs.max_cin > cfgs.ifm_buffer_bytes ||
        cfgs.ifm_buffer_bytes > WIN_IFM)
        throw std::runtime_error("npu_conv8_fc: IFM 缓冲区容量不足或超出窗口");
    if (cfgs.max_cout * cfgs.max_kernel * cfgs.max_kernel * cfgs.max_cin > cfgs.wgt_buffer_bytes ||
        cfgs.wgt_buffer_bytes > WIN_WGT)
        throw std::runtime_error("npu_conv8_fc: WGT 缓冲区容量不足或超出窗口");
    if (cfgs.max_cout * 4 > cfgs.bias_buffer_bytes || cfgs.bias_buffer_bytes > WIN_BIAS)
        throw std::runtime_error("npu_conv8_fc: BIAS 缓冲区容量不足或超出窗口");
    if (cfgs.max_h * cfgs.max_w * cfgs.max_cout > cfgs.ofm_buffer_bytes ||
        cfgs.ofm_buffer_bytes > WIN_OFM)
        throw std::runtime_error("npu_conv8_fc: OFM 缓冲区容量不足或超出窗口");
    if (cfgs.max_kernel != 1 && cfgs.max_kernel != 3)
        throw std::runtime_error("npu_conv8_fc: max_kernel 只能为 1 或 3");
    if (cfgs.pe_macs_per_cycle == 0)
        throw std::runtime_error("npu_conv8_fc: pe_macs_per_cycle 不能为 0");

    reset();
    target_socket.register_b_transport(this, &NpuConv8Fc::b_transport);
    SC_THREAD(computation_thread);
}

NpuConv8Fc::NpuConv8Fc(sc_core::sc_module_name name, const std::string& config_file)
    : NpuConv8Fc(name, get_configs_from_json(config_file.c_str()))
{}


// 层描述合法性检查；合法时给出池化后的输出尺寸
bool NpuConv8Fc::layer_valid(uint32_t& ofm_h, uint32_t& ofm_w) const {
    ofm_h = ofm_w = 0;
    const Layer& L = m_layer;
    if (L.h < 1 || L.h > m_cfgs.max_h) return false;
    if (L.w < 1 || L.w > m_cfgs.max_w) return false;
    if (L.cin < 1 || L.cin > m_cfgs.max_cin) return false;
    if (L.cout < 1 || L.cout > m_cfgs.max_cout) return false;
    if (L.k != 1 && L.k != 3) return false;
    if (L.k > m_cfgs.max_kernel) return false;
    if (L.s < 1 || L.s > m_cfgs.max_stride) return false;
    if (L.p > m_cfgs.max_pad) return false;
    if (L.flags & ~uint32_t(FLAG_RELU | FLAG_POOL)) return false;
    if (L.shift > 31) return false;
    if (L.mult < 1) return false;
    if (L.zp_out < -128 || L.zp_out > 127) return false;
    if (L.h + 2 * L.p < L.k || L.w + 2 * L.p < L.k) return false;

    uint32_t oh = (L.h + 2 * L.p - L.k) / L.s + 1;
    uint32_t ow = (L.w + 2 * L.p - L.k) / L.s + 1;
    if (L.flags & FLAG_POOL) {
        if (oh < 2 || ow < 2) return false;
        oh /= 2;
        ow /= 2;
    }
    ofm_h = oh;
    ofm_w = ow;
    return true;
}


uint32_t NpuConv8Fc::status() const {
    if (m_busy) return STATUS_BUSY;
    if (!m_configured) return STATUS_IDLE;
    uint32_t oh, ow;
    if (!layer_valid(oh, ow)) return STATUS_ERROR;
    return m_done ? STATUS_DONE : STATUS_READY;
}


void NpuConv8Fc::b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay) {
    const uint64_t addr = trans.get_address();
    unsigned char* data = trans.get_data_ptr();
    const unsigned len = trans.get_data_length();

    if (trans.get_byte_enable_ptr() != nullptr || trans.get_streaming_width() < len || data == nullptr || len == 0) {
        trans.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
        return;
    }

    bool ok = false;
    if (trans.is_read())
        ok = read_reg(addr, data, len);
    else if (trans.is_write())
        ok = write_reg(addr, data, len);
    else {
        trans.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE);
        return;
    }

    delay += sc_core::sc_time(m_cfgs.access_latency_ns, sc_core::SC_NS);
    trans.set_response_status(ok ? tlm::TLM_OK_RESPONSE : tlm::TLM_ADDRESS_ERROR_RESPONSE);
}


bool NpuConv8Fc::write_reg(uint64_t addr, const unsigned char* data, unsigned len) {
    auto write_buf = [&](std::vector<uint8_t>& buf, uint64_t off, uint32_t cap) {
        if (m_busy || off + len > cap) return false;
        std::memcpy(buf.data() + off, data, len);
        m_done = false;
        return true;
    };

    if (addr >= BUF_IFM && addr < BUF_IFM + WIN_IFM)
        return write_buf(m_ifm, addr - BUF_IFM, m_cfgs.ifm_buffer_bytes);
    if (addr >= BUF_WGT && addr < BUF_WGT + WIN_WGT)
        return write_buf(m_wgt, addr - BUF_WGT, m_cfgs.wgt_buffer_bytes);
    if (addr >= BUF_BIAS && addr < BUF_BIAS + WIN_BIAS)
        return write_buf(m_bias, addr - BUF_BIAS, m_cfgs.bias_buffer_bytes);
    if (addr >= REG_LIMIT)
        return false;                       // OFM 为只读窗口，其余为空洞

    if (len != 4 || addr % 4 != 0) return false;
    uint32_t value;
    std::memcpy(&value, data, 4);

    if (addr == REG_CONTROL) {
        if (value & CONTROL_RESET) {
            reset();
            return true;
        }
        if (value & CONTROL_START) {
            uint32_t oh, ow;
            if (m_busy || !m_configured || !layer_valid(oh, ow)) return false;
            m_busy = true;
            m_done = false;
            m_pending = true;
            ++m_run_id;
            m_start_event.notify(sc_core::SC_ZERO_TIME);
        }
        return true;
    }

    // 层描述寄存器：计算中不可修改
    if (m_busy) return false;
    switch (addr) {
    case REG_IN_H:      m_layer.h = value; break;
    case REG_IN_W:      m_layer.w = value; break;
    case REG_IN_C:      m_layer.cin = value; break;
    case REG_OUT_C:     m_layer.cout = value; break;
    case REG_KSIZE:     m_layer.k = value; break;
    case REG_STRIDE:    m_layer.s = value; break;
    case REG_PAD:       m_layer.p = value; break;
    case REG_FLAGS:     m_layer.flags = value; break;
    case REG_REQ_MULT:  m_layer.mult = to_i32(value); break;
    case REG_REQ_SHIFT: m_layer.shift = value; break;
    case REG_OUT_ZP:    m_layer.zp_out = to_i32(value); break;
    default:
        return false;                       // STATUS、OFM_H、OFM_W、CYCLES 为只读
    }
    m_configured = true;
    m_done = false;
    return true;
}


bool NpuConv8Fc::read_reg(uint64_t addr, unsigned char* data, unsigned len) {
    auto read_buf = [&](const std::vector<uint8_t>& buf, uint64_t off, uint32_t cap) {
        if (m_busy || off + len > cap) return false;
        std::memcpy(data, buf.data() + off, len);
        return true;
    };

    if (addr >= BUF_IFM && addr < BUF_IFM + WIN_IFM)
        return read_buf(m_ifm, addr - BUF_IFM, m_cfgs.ifm_buffer_bytes);
    if (addr >= BUF_WGT && addr < BUF_WGT + WIN_WGT)
        return read_buf(m_wgt, addr - BUF_WGT, m_cfgs.wgt_buffer_bytes);
    if (addr >= BUF_BIAS && addr < BUF_BIAS + WIN_BIAS)
        return read_buf(m_bias, addr - BUF_BIAS, m_cfgs.bias_buffer_bytes);
    if (addr >= BUF_OFM && addr < BUF_OFM + WIN_OFM) {
        uint32_t oh, ow;
        if (!m_done || !layer_valid(oh, ow)) return false;   // 仅 DONE 时输出有效
        const uint64_t valid = uint64_t(oh) * ow * m_layer.cout;
        const uint64_t off = addr - BUF_OFM;
        if (off + len > valid) return false;
        std::memcpy(data, m_ofm.data() + off, len);
        return true;
    }
    if (addr >= REG_LIMIT || len != 4 || addr % 4 != 0) return false;

    uint32_t value = 0;
    uint32_t oh = 0, ow = 0;
    const bool valid = layer_valid(oh, ow);
    switch (addr) {
    case REG_CONTROL:   value = 0; break;
    case REG_STATUS:    value = status(); break;
    case REG_IN_H:      value = m_layer.h; break;
    case REG_IN_W:      value = m_layer.w; break;
    case REG_IN_C:      value = m_layer.cin; break;
    case REG_OUT_C:     value = m_layer.cout; break;
    case REG_KSIZE:     value = m_layer.k; break;
    case REG_STRIDE:    value = m_layer.s; break;
    case REG_PAD:       value = m_layer.p; break;
    case REG_FLAGS:     value = m_layer.flags; break;
    case REG_REQ_MULT:  value = static_cast<uint32_t>(m_layer.mult); break;
    case REG_REQ_SHIFT: value = m_layer.shift; break;
    case REG_OUT_ZP:    value = static_cast<uint32_t>(m_layer.zp_out); break;
    case REG_OFM_H:     value = valid ? oh : 0; break;
    case REG_OFM_W:     value = valid ? ow : 0; break;
    case REG_CYCLES:
        value = valid ? static_cast<uint32_t>(layer_cycles(m_layer, m_cfgs.pe_macs_per_cycle,
                                                           m_cfgs.fixed_overhead_cycles)) : 0;
        break;
    default:
        return false;
    }
    std::memcpy(data, &value, 4);
    return true;
}


// 参考实现：整数卷积 + 重量化 + ReLU + 2×2 最大池化，结果写入 m_ofm（HWC）
void NpuConv8Fc::compute(const Layer& L) {
    const int H = static_cast<int>(L.h), W = static_cast<int>(L.w);
    const int CIN = static_cast<int>(L.cin), COUT = static_cast<int>(L.cout);
    const int K = static_cast<int>(L.k), S = static_cast<int>(L.s), P = static_cast<int>(L.p);
    const int OHC = (H + 2 * P - K) / S + 1;
    const int OWC = (W + 2 * P - K) / S + 1;
    const bool relu = (L.flags & FLAG_RELU) != 0;
    const bool pool = (L.flags & FLAG_POOL) != 0;

    // 卷积 + 重量化 + ReLU，结果放在 conv（HWC，池化前）
    std::vector<int8_t> conv(static_cast<size_t>(OHC) * OWC * COUT, 0);
    for (int oy = 0; oy < OHC; ++oy)
        for (int ox = 0; ox < OWC; ++ox)
            for (int co = 0; co < COUT; ++co) {
                const size_t bi = static_cast<size_t>(co) * 4;
                uint32_t acc = uint32_t(m_bias[bi]) | (uint32_t(m_bias[bi + 1]) << 8) |
                               (uint32_t(m_bias[bi + 2]) << 16) | (uint32_t(m_bias[bi + 3]) << 24);
                for (int ky = 0; ky < K; ++ky)
                    for (int kx = 0; kx < K; ++kx) {
                        const int iy = oy * S - P + ky;
                        const int ix = ox * S - P + kx;
                        if (iy < 0 || iy >= H || ix < 0 || ix >= W) continue;   // padding 贡献 0
                        for (int ci = 0; ci < CIN; ++ci) {
                            const int x = static_cast<int8_t>(m_ifm[(static_cast<size_t>(iy) * W + ix) * CIN + ci]);
                            const int w = static_cast<int8_t>(m_wgt[((static_cast<size_t>(co) * K + ky) * K + kx) * CIN + ci]);
                            acc += static_cast<uint32_t>(x * w);
                        }
                    }
                // 重量化：乘 multiplier，算术右移 shift（round-half-up），加 OUT_ZP，饱和到 int8
                const int64_t p = static_cast<int64_t>(to_i32(acc)) * L.mult;
                const int64_t r = (L.shift == 0) ? p : ((p + (int64_t(1) << (L.shift - 1))) >> L.shift);
                int64_t v = std::clamp<int64_t>(r + L.zp_out, -128, 127);
                if (relu && v < 0) v = 0;
                conv[(static_cast<size_t>(oy) * OWC + ox) * COUT + co] = static_cast<int8_t>(v);
            }

    // 输出：可选 2×2 最大池化（步长 2，奇数尾部丢弃）
    const int OH = pool ? OHC / 2 : OHC;
    const int OW = pool ? OWC / 2 : OWC;
    std::fill(m_ofm.begin(), m_ofm.end(), 0);
    for (int y = 0; y < OH; ++y)
        for (int x = 0; x < OW; ++x)
            for (int co = 0; co < COUT; ++co) {
                int8_t v;
                if (pool) {
                    v = -128;
                    for (int dy = 0; dy < 2; ++dy)
                        for (int dx = 0; dx < 2; ++dx)
                            v = std::max(v, conv[(static_cast<size_t>(2 * y + dy) * OWC + (2 * x + dx)) * COUT + co]);
                } else {
                    v = conv[(static_cast<size_t>(y) * OWC + x) * COUT + co];
                }
                m_ofm[(static_cast<size_t>(y) * OW + x) * COUT + co] = static_cast<uint8_t>(v);
            }
}


void NpuConv8Fc::computation_thread() {
    while (true) {
        while (!m_pending) wait(m_start_event);
        m_pending = false;
        const uint64_t id = m_run_id;
        const Layer L = m_layer;
        const uint64_t cycles = layer_cycles(L, m_cfgs.pe_macs_per_cycle, m_cfgs.fixed_overhead_cycles);

        // 完成时刻 = 启动时刻 + 周期数 / 时钟频率；RESET 会通过 m_reset_event 中止计算
        wait(sc_core::sc_time(static_cast<double>(cycles) * 1.0e3 / m_cfgs.clock_frequency_mhz, sc_core::SC_NS),
             m_reset_event);
        if (id != m_run_id) continue;       // 已被 RESET 中止，丢弃结果

        compute(L);
        m_busy = false;
        m_done = true;
    }
}


void NpuConv8Fc::reset() {
    std::fill(m_ifm.begin(), m_ifm.end(), 0);
    std::fill(m_wgt.begin(), m_wgt.end(), 0);
    std::fill(m_bias.begin(), m_bias.end(), 0);
    std::fill(m_ofm.begin(), m_ofm.end(), 0);
    m_layer = Layer{};
    m_configured = false;
    m_busy = false;
    m_done = false;
    m_pending = false;
    ++m_run_id;
    m_reset_event.notify(sc_core::SC_ZERO_TIME);
}
