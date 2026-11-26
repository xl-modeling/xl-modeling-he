#include "dsp_fp32_fc.h"

#include <algorithm>
#include <cstring>

namespace {

inline float bits_to_float(uint32_t v) { float f; std::memcpy(&f, &v, 4); return f; }
inline uint32_t float_to_bits(float f) { uint32_t v; std::memcpy(&v, &f, 4); return v; }
inline bool is_pow2(uint32_t n) { return n != 0 && (n & (n - 1)) == 0; }

// n 为 2 的幂时返回 log2(n)
inline unsigned log2_pow2(uint32_t n) {
    unsigned k = 0;
    while ((1ull << k) < n) ++k;
    return k;
}

inline uint64_t ceil_div(uint64_t a, uint64_t b) { return (a + b - 1) / b; }

struct Cpx { float re, im; };

} // namespace


Dsp32Fc::Dsp32Fc(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name)
    , target_socket("target_socket")
    , m_cfgs(cfgs)
    , m_mem(cfgs.mem_words, 0u)
{
    reset();
    target_socket.register_b_transport(this, &Dsp32Fc::b_transport);
    SC_THREAD(computation_thread);
}

Dsp32Fc::Dsp32Fc(sc_core::sc_module_name name, const std::string& config_file)
    : Dsp32Fc(name, get_configs_from_json(config_file.c_str()))
{}


uint64_t Dsp32Fc::op_cycles(uint32_t opcode, uint32_t n, uint32_t taps, unsigned mac_units, unsigned pipeline_cycles) {
    const uint64_t m = mac_units;
    if (opcode == OP_FIR)
        return ceil_div(uint64_t(n) * taps, m) + pipeline_cycles;
    if (opcode == OP_FFT || opcode == OP_IFFT)
        return uint64_t(log2_pow2(n)) * ceil_div(2ull * n, m) + pipeline_cycles;
    return ceil_div(n, m) + pipeline_cycles;
}


void Dsp32Fc::b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay) {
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


bool Dsp32Fc::set_field(uint32_t& field, uint32_t value) {
    if (m_busy) return false;           // 计算中不允许修改描述符
    field = value;
    accept_descriptor();
    return true;
}

void Dsp32Fc::accept_descriptor() {
    m_ready = true;
    m_done = false;
    m_error = false;
    m_err_code = ERR_NONE;
}


bool Dsp32Fc::write_reg(uint64_t addr, const unsigned char* data, unsigned len) {
    const uint64_t mem_bytes = 4ull * m_cfgs.mem_words;
    if (addr >= REG_MEM) {
        const uint64_t off = addr - REG_MEM;
        if (m_busy || off % 4 != 0 || len % 4 != 0 || off + len > mem_bytes) return false;
        std::memcpy(reinterpret_cast<unsigned char*>(m_mem.data()) + off, data, len);
        accept_descriptor();
        return true;
    }
    if (len != 4) return false;
    uint32_t value;
    std::memcpy(&value, data, 4);

    switch (addr) {
    case REG_CONTROL:
        if (value & CONTROL_RESET) {
            reset();
            return true;
        }
        if (value & CONTROL_START) {
            if (m_busy) return false;           // 计算中拒绝再次启动
            if (!m_ready) return true;          // 未就绪（含 ERROR）时启动被忽略
            const uint32_t code = validate();
            if (code != ERR_NONE) {
                m_ready = false;
                m_error = true;
                m_err_code = code;
                return true;
            }
            m_cycles = op_cycles(m_opcode, m_length, m_taps, m_cfgs.mac_units, m_cfgs.pipeline_cycles);
            m_ready = false;
            m_done = false;
            m_busy = true;
            m_start_event.notify(sc_core::SC_ZERO_TIME);
        }
        return true;
    case REG_OPCODE: return set_field(m_opcode, value);
    case REG_SRC:    return set_field(m_src, value);
    case REG_COEF:   return set_field(m_coef, value);
    case REG_DST:    return set_field(m_dst, value);
    case REG_LENGTH: return set_field(m_length, value);
    case REG_TAPS:   return set_field(m_taps, value);
    case REG_SCALAR: return set_field(m_scalar, value);
    default:
        return false;
    }
}


bool Dsp32Fc::read_reg(uint64_t addr, unsigned char* data, unsigned len) {
    const uint64_t mem_bytes = 4ull * m_cfgs.mem_words;
    if (addr >= REG_MEM) {
        const uint64_t off = addr - REG_MEM;
        if (m_busy || off % 4 != 0 || len % 4 != 0 || off + len > mem_bytes) return false;
        std::memcpy(data, reinterpret_cast<const unsigned char*>(m_mem.data()) + off, len);
        return true;
    }
    if (len != 4) return false;
    uint32_t value = 0;
    switch (addr) {
    case REG_STATUS:   value = status(); break;
    case REG_OPCODE:   value = m_opcode; break;
    case REG_SRC:      value = m_src; break;
    case REG_COEF:     value = m_coef; break;
    case REG_DST:      value = m_dst; break;
    case REG_LENGTH:   value = m_length; break;
    case REG_TAPS:     value = m_taps; break;
    case REG_SCALAR:   value = m_scalar; break;
    case REG_RESULT:
        if (!m_done) return false;      // 结果未就绪
        value = m_result;
        break;
    case REG_CYCLES:   value = static_cast<uint32_t>(m_cycles); break;
    case REG_ERR_CODE: value = m_err_code; break;
    default:
        return false;
    }
    std::memcpy(data, &value, 4);
    return true;
}


uint32_t Dsp32Fc::status() const {
    if (m_error) return STATUS_ERROR;
    if (m_busy)  return STATUS_BUSY;
    if (m_done)  return STATUS_DONE;
    if (m_ready) return STATUS_READY;
    return STATUS_IDLE;
}


uint32_t Dsp32Fc::validate() const {
    const uint64_t mem = m_cfgs.mem_words;
    const uint64_t n = m_length;
    auto in_mem = [mem](uint64_t base, uint64_t words) { return base + words <= mem; };

    if (m_opcode < OP_FIR || m_opcode > OP_IFFT) return ERR_OPCODE;
    if (n == 0) return ERR_LENGTH;

    if (m_opcode == OP_FFT || m_opcode == OP_IFFT) {
        if (!is_pow2(m_length) || m_length < 2 || log2_pow2(m_length) > m_cfgs.max_fft_log2)
            return ERR_FFT_POINTS;
        return (in_mem(m_src, 2 * n) && in_mem(m_coef, n) && in_mem(m_dst, 2 * n)) ? ERR_NONE : ERR_ADDRESS;
    }

    if (n > mem) return ERR_LENGTH;
    switch (m_opcode) {
    case OP_FIR:
        if (m_taps == 0 || m_taps > m_cfgs.max_taps) return ERR_TAPS;
        return (in_mem(m_src, n) && in_mem(m_coef, m_taps) && in_mem(m_dst, n)) ? ERR_NONE : ERR_ADDRESS;
    case OP_DOT:
        return (in_mem(m_src, n) && in_mem(m_coef, n)) ? ERR_NONE : ERR_ADDRESS;
    case OP_SCALE:
        return (in_mem(m_src, n) && in_mem(m_dst, n)) ? ERR_NONE : ERR_ADDRESS;
    default:  // OP_VADD, OP_VMUL
        return (in_mem(m_src, n) && in_mem(m_coef, n) && in_mem(m_dst, n)) ? ERR_NONE : ERR_ADDRESS;
    }
}


void Dsp32Fc::execute() {
    auto get = [this](uint64_t idx) { return bits_to_float(m_mem[idx]); };
    const uint32_t n = m_length;

    switch (m_opcode) {
    case OP_FIR: {
        // 按抽头 k 递增的顺序累加到 y[i]，与参考实现的累加顺序一致
        std::vector<float> y(n, 0.0f);
        for (uint32_t k = 0; k < m_taps; ++k) {
            const float h = get(m_coef + k);
            for (uint32_t i = k; i < n; ++i)
                y[i] += h * get(m_src + i - k);
        }
        for (uint32_t i = 0; i < n; ++i)
            m_mem[m_dst + i] = float_to_bits(y[i]);
        break;
    }
    case OP_DOT: {
        float acc = 0.0f;
        for (uint32_t i = 0; i < n; ++i)
            acc += get(m_src + i) * get(m_coef + i);
        m_result = float_to_bits(acc);
        break;
    }
    case OP_VADD:
        for (uint32_t i = 0; i < n; ++i)
            m_mem[m_dst + i] = float_to_bits(get(m_src + i) + get(m_coef + i));
        break;
    case OP_VMUL:
        for (uint32_t i = 0; i < n; ++i)
            m_mem[m_dst + i] = float_to_bits(get(m_src + i) * get(m_coef + i));
        break;
    case OP_SCALE: {
        const float s = bits_to_float(m_scalar);
        for (uint32_t i = 0; i < n; ++i)
            m_mem[m_dst + i] = float_to_bits(get(m_src + i) * s);
        break;
    }
    case OP_FFT:
    case OP_IFFT: {
        const bool inverse = (m_opcode == OP_IFFT);
        std::vector<Cpx> a(n);
        for (uint32_t i = 0; i < n; ++i)
            a[i] = Cpx{get(m_src + 2 * i), get(m_src + 2 * i + 1)};

        // 位逆序重排
        for (uint32_t i = 1, j = 0; i < n; ++i) {
            uint32_t bit = n >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) std::swap(a[i], a[j]);
        }

        // 蝶形级：m = 2, 4, ..., N；旋转因子 W^(j·N/m) 取自 COEF 表
        for (uint32_t m = 2; m <= n; m <<= 1) {
            const uint32_t half = m / 2;
            const uint32_t step = n / m;
            for (uint32_t s = 0; s < n; s += m) {
                for (uint32_t j = 0; j < half; ++j) {
                    const uint64_t t = static_cast<uint64_t>(j) * step;
                    Cpx w{get(m_coef + 2 * t), get(m_coef + 2 * t + 1)};
                    if (inverse) w.im = -w.im;
                    const Cpx b = a[s + j + half];
                    const Cpx u = a[s + j];
                    const Cpx p{w.re * b.re - w.im * b.im, w.re * b.im + w.im * b.re};
                    a[s + j] = Cpx{u.re + p.re, u.im + p.im};
                    a[s + j + half] = Cpx{u.re - p.re, u.im - p.im};
                }
            }
        }

        const float scale = inverse ? 1.0f / static_cast<float>(n) : 1.0f;
        for (uint32_t i = 0; i < n; ++i) {
            m_mem[m_dst + 2 * i] = float_to_bits(a[i].re * scale);
            m_mem[m_dst + 2 * i + 1] = float_to_bits(a[i].im * scale);
        }
        break;
    }
    default:
        break;
    }
}


void Dsp32Fc::computation_thread() {
    while (true) {
        wait(m_start_event);
        const uint64_t run = m_run_id;
        // 按周期数计时；计算期间收到 RESET 则中止（m_run_id 已变化）
        const double period_ns = 1e3 / m_cfgs.clock_frequency_mhz;
        wait(sc_core::sc_time(static_cast<double>(m_cycles) * period_ns, sc_core::SC_NS), m_reset_event);
        if (run != m_run_id) continue;
        execute();
        m_busy = false;
        m_done = true;
    }
}


void Dsp32Fc::reset() {
    std::fill(m_mem.begin(), m_mem.end(), 0u);
    m_opcode = OP_NONE;
    m_src = m_coef = m_dst = 0;
    m_length = m_taps = 0;
    m_scalar = 0;
    m_result = 0;
    m_err_code = ERR_NONE;
    m_cycles = 0;
    m_ready = m_busy = m_done = m_error = false;
    ++m_run_id;
    m_reset_event.notify(sc_core::SC_ZERO_TIME);
}
