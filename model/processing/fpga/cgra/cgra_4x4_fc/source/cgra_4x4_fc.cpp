#include "cgra_4x4_fc.h"

#include <algorithm>
#include <cstring>
#include <stdexcept>

namespace {

inline uint32_t load_word(const std::vector<uint8_t>& buf, size_t word_index) {
    uint32_t v = 0;
    std::memcpy(&v, buf.data() + 4 * word_index, 4);     // 主机为小端，与寄存器格式一致
    return v;
}

inline void store_word(std::vector<uint8_t>& buf, size_t word_index, uint32_t v) {
    std::memcpy(buf.data() + 4 * word_index, &v, 4);
}

// 算术右移（不依赖实现定义的有符号右移）
inline uint32_t sar(uint32_t a, unsigned s) {
    return (a & 0x80000000u) ? ~((~a) >> s) : (a >> s);
}

} // namespace


Cgra4x4Fc::Cgra4x4Fc(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name)
    , target_socket("target_socket")
    , m_cfgs(cfgs)
    , m_run_cycles(0)
    , m_cycles(0)
    , m_configured(false)
    , m_error(false)
    , m_busy(false)
    , m_done(false)
    , m_run_id(0)
{
    if (cfgs.pe_rows != 4 || cfgs.pe_cols != 4)
        throw std::runtime_error("cgra_4x4_fc: 当前实现固定为 4x4 阵列");
    if (cfgs.max_run_cycles == 0 || cfgs.max_run_cycles > 1024)
        throw std::runtime_error("cgra_4x4_fc: max_run_cycles 超出 1..1024");
    if (cfgs.input_buffer_bytes < 4 * IN_WORDS_PER_CYCLE * cfgs.max_run_cycles ||
        cfgs.input_buffer_bytes > 0x1000)
        throw std::runtime_error("cgra_4x4_fc: 输入缓冲区不足以容纳 max_run_cycles 拍或超出窗口");
    if (cfgs.output_buffer_bytes < 4 * OUT_WORDS_PER_CYCLE * cfgs.max_run_cycles ||
        cfgs.output_buffer_bytes > 0x1000)
        throw std::runtime_error("cgra_4x4_fc: 输出缓冲区不足以容纳 max_run_cycles 拍或超出窗口");

    m_cfg.fill(encode(OP_NOP, SRC_N, SRC_N));
    m_const.fill(0);
    m_in.assign(cfgs.input_buffer_bytes, 0);
    m_out.assign(cfgs.output_buffer_bytes, 0);
    target_socket.register_b_transport(this, &Cgra4x4Fc::b_transport);
    SC_THREAD(computation_thread);
}

Cgra4x4Fc::Cgra4x4Fc(sc_core::sc_module_name name, const std::string& config_file)
    : Cgra4x4Fc(name, get_configs_from_json(config_file.c_str()))
{}


void Cgra4x4Fc::execute(uint32_t n, const std::array<uint32_t, PE_COUNT>& cfg,
                        const std::array<uint32_t, PE_COUNT>& cst,
                        const std::vector<uint8_t>& in, std::vector<uint8_t>& out) {
    // 调用方保证 out 容量不小于 4·n·4 字节，所有 4·n 个输出字都会被写入
    uint32_t prev[4][4] = {};        // 上一拍各 PE 输出
    uint32_t cur[4][4] = {};
    uint32_t acc[4][4] = {};         // ACC，仅 MAC 更新

    for (uint32_t t = 0; t < n; ++t) {
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c) {
                const uint32_t w = cfg[r * 4 + c];
                const uint32_t op = w & 0xF;
                auto fetch = [&](uint32_t code) -> uint32_t {
                    switch (code) {
                    case SRC_N:     return r == 0 ? load_word(in, t * IN_WORDS_PER_CYCLE + 4 + c) : prev[r - 1][c];
                    case SRC_S:     return r == 3 ? 0u : prev[r + 1][c];
                    case SRC_E:     return c == 3 ? 0u : prev[r][c + 1];
                    case SRC_W:     return c == 0 ? load_word(in, t * IN_WORDS_PER_CYCLE + r) : prev[r][c - 1];
                    case SRC_CONST: return cst[r * 4 + c];
                    default:        return acc[r][c];          // SRC_ACC
                    }
                };
                const uint32_t a = fetch((w >> 4) & 0x7);
                const uint32_t b = fetch((w >> 7) & 0x7);
                const int32_t sa = static_cast<int32_t>(a), sb = static_cast<int32_t>(b);
                uint32_t res = 0;
                switch (op) {
                case OP_NOP:  res = 0; break;
                case OP_ADD:  res = a + b; break;
                case OP_SUB:  res = a - b; break;
                case OP_MUL:  res = static_cast<uint32_t>(static_cast<int64_t>(sa) * static_cast<int64_t>(sb)); break;
                case OP_AND:  res = a & b; break;
                case OP_OR:   res = a | b; break;
                case OP_XOR:  res = a ^ b; break;
                case OP_SHL:  res = a << (b & 31); break;
                case OP_SHR:  res = sar(a, b & 31); break;
                case OP_MIN:  res = static_cast<uint32_t>(std::min(sa, sb)); break;
                case OP_MAX:  res = static_cast<uint32_t>(std::max(sa, sb)); break;
                case OP_PASS: res = a; break;
                default:      // OP_MAC
                    acc[r][c] = acc[r][c] + static_cast<uint32_t>(static_cast<int64_t>(sa) * static_cast<int64_t>(sb));
                    res = acc[r][c];
                    break;
                }
                cur[r][c] = res;
            }
        for (int r = 0; r < 4; ++r) {
            store_word(out, t * OUT_WORDS_PER_CYCLE + r, cur[r][3]);
            for (int c = 0; c < 4; ++c) prev[r][c] = cur[r][c];
        }
    }
}


void Cgra4x4Fc::b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay) {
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


bool Cgra4x4Fc::write_reg(uint64_t addr, const unsigned char* data, unsigned len) {
    // 输入流缓冲区：任意偏移与长度，越界报错
    if (addr >= BUF_IN && addr < BUF_IN + m_cfgs.input_buffer_bytes) {
        const uint64_t off = addr - BUF_IN;
        if (m_busy || off + len > m_in.size()) return false;
        std::memcpy(m_in.data() + off, data, len);
        m_done = false;
        return true;
    }
    if (addr >= REG_CFG && addr < REG_CFG + 4 * PE_COUNT + 4 * PE_COUNT) {
        if (len != 4 || addr % 4 != 0 || m_busy) return false;
        uint32_t value;
        std::memcpy(&value, data, 4);
        if (addr < REG_CONST) {
            const size_t pe = (addr - REG_CFG) / 4;
            if (!config_valid(value)) {
                m_error = true;                      // 非法配置字：置 ERROR，直到 RESET
                return false;
            }
            m_cfg[pe] = value;
        } else {
            const size_t pe = (addr - REG_CONST) / 4;
            m_const[pe] = value;
        }
        m_configured = true;
        m_done = false;
        return true;
    }
    if (addr >= REG_CONST + 4 * PE_COUNT && addr < BUF_IN)
        return false;                                // 配置区内的空洞

    if (addr >= BUF_OUT) return false;               // 输出缓冲区为只读
    if (len != 4 || addr % 4 != 0) return false;
    uint32_t value;
    std::memcpy(&value, data, 4);

    switch (addr) {
    case REG_CONTROL:
        if (value & CONTROL_RESET) {
            reset();
            return true;
        }
        if (value & CONTROL_START) {
            if (m_busy || m_error || !m_configured || m_run_cycles == 0) return false;
            m_busy = true;
            m_done = false;
            ++m_run_id;
            m_cycles = static_cast<uint32_t>(run_cycles(m_run_cycles, m_cfgs.config_overhead_cycles));
            m_start_event.notify(sc_core::SC_ZERO_TIME);
        }
        return true;
    case REG_RUN_CYCLES:
        if (m_busy) return false;
        if (value < 1 || value > m_cfgs.max_run_cycles) {
            m_error = true;                          // 运行拍数越界：置 ERROR
            return false;
        }
        m_run_cycles = value;
        m_configured = true;
        m_done = false;
        return true;
    default:
        return false;                                // STATUS、CYCLES 为只读
    }
}


bool Cgra4x4Fc::read_reg(uint64_t addr, unsigned char* data, unsigned len) {
    if (addr >= BUF_OUT && addr < BUF_OUT + m_cfgs.output_buffer_bytes) {
        const uint64_t off = addr - BUF_OUT;
        const uint64_t valid = static_cast<uint64_t>(OUT_WORDS_PER_CYCLE) * 4 * m_run_cycles;
        if (!m_done || off + len > valid) return false;
        std::memcpy(data, m_out.data() + off, len);
        return true;
    }
    if (addr >= BUF_IN && addr < BUF_IN + m_cfgs.input_buffer_bytes) {
        const uint64_t off = addr - BUF_IN;
        if (m_busy || off + len > m_in.size()) return false;
        std::memcpy(data, m_in.data() + off, len);
        return true;
    }
    if (len != 4 || addr % 4 != 0) return false;

    uint32_t value = 0;
    if (addr >= REG_CFG && addr < REG_CFG + 4 * PE_COUNT) {
        if (m_busy) return false;
        value = m_cfg[(addr - REG_CFG) / 4];
    } else if (addr >= REG_CONST && addr < REG_CONST + 4 * PE_COUNT) {
        if (m_busy) return false;
        value = m_const[(addr - REG_CONST) / 4];
    } else {
        switch (addr) {
        case REG_CONTROL:    value = 0; break;
        case REG_STATUS:     value = status(); break;
        case REG_RUN_CYCLES: value = m_run_cycles; break;
        case REG_CYCLES:     value = m_cycles; break;
        default:             return false;
        }
    }
    std::memcpy(data, &value, 4);
    return true;
}


uint32_t Cgra4x4Fc::status() const {
    if (m_error) return STATUS_ERROR;
    if (m_busy)  return STATUS_BUSY;
    if (m_done)  return STATUS_DONE;
    if (m_configured) return STATUS_READY;
    return STATUS_IDLE;
}


void Cgra4x4Fc::computation_thread() {
    while (true) {
        wait(m_start_event);
        const uint64_t id = m_run_id;
        const uint32_t n = m_run_cycles;
        const auto cfg_snap = m_cfg;
        const auto const_snap = m_const;
        const auto in_snap = m_in;
        const uint64_t cycles = run_cycles(n, m_cfgs.config_overhead_cycles);

        // 完成时刻 = 启动时刻 + 总拍数 / 时钟频率；RESET 通过 m_reset_event 中止运行
        wait(sc_core::sc_time(static_cast<double>(cycles) * 1.0e3 / m_cfgs.clock_frequency_mhz, sc_core::SC_NS),
             m_reset_event);
        if (id != m_run_id) continue;            // 已被 RESET 中止，丢弃结果

        execute(n, cfg_snap, const_snap, in_snap, m_out);
        m_busy = false;
        m_done = true;
    }
}


void Cgra4x4Fc::reset() {
    m_cfg.fill(encode(OP_NOP, SRC_N, SRC_N));
    m_const.fill(0);
    std::fill(m_in.begin(), m_in.end(), 0);
    std::fill(m_out.begin(), m_out.end(), 0);
    m_run_cycles = 0;
    m_cycles = 0;
    m_configured = false;
    m_error = false;
    m_busy = false;
    m_done = false;
    ++m_run_id;
    m_reset_event.notify(sc_core::SC_ZERO_TIME);
}
