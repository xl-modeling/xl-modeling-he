#include "audio_eq_fc.h"

#include <algorithm>
#include <cstring>
#include <iostream>
#include <stdexcept>

namespace {

// 小端 int16 读写（帧缓冲以字节存储）
inline int16_t load_s16(const std::vector<uint8_t>& b, size_t i) {
    return static_cast<int16_t>(static_cast<uint16_t>(b[2 * i]) | (static_cast<uint16_t>(b[2 * i + 1]) << 8));
}

inline void store_s16(std::vector<uint8_t>& b, size_t i, int16_t v) {
    const uint16_t u = static_cast<uint16_t>(v);
    b[2 * i] = static_cast<uint8_t>(u & 0xFF);
    b[2 * i + 1] = static_cast<uint8_t>(u >> 8);
}

constexpr int32_t Q230_ONE = 1 << 30;   // Q2.30 的 1.0
constexpr int16_t VOLUME_UNITY = 32767; // Q1.15 的最接近 1.0 的值
constexpr int16_t LIMIT_MAX = 32767;

} // namespace


AudioEqFc::AudioEqFc(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name)
    , target_socket("target_socket")
    , m_cfgs(cfgs)
    , m_volume(VOLUME_UNITY)
    , m_limit(LIMIT_MAX)
    , m_frames(0)
    , m_bypass(false)
    , m_frames_set(false)
    , m_busy(false)
    , m_done(false)
    , m_frames_err(false)
    , m_limit_err(false)
{
    if (cfgs.eq_sections < 1 || cfgs.eq_sections > MAX_SECTIONS)
        throw std::invalid_argument("eq_sections out of range [1, 16]");
    if (cfgs.max_frames < 1 || cfgs.max_frames * FRAME_BYTES > WINDOW_BYTES)
        throw std::invalid_argument("max_frames out of range [1, 1024]");

    // 默认系数为直通（b0 = 1.0，其余为 0）
    m_coef.assign(CHANNELS * sections(), Biquad{Q230_ONE, 0, 0, 0, 0});
    m_state.assign(CHANNELS * sections(), SectionState{0, 0, 0, 0});
    m_in.assign(cfgs.max_frames * FRAME_BYTES, 0);
    m_out.assign(cfgs.max_frames * FRAME_BYTES, 0);

    reset();
    target_socket.register_b_transport(this, &AudioEqFc::b_transport);
    SC_THREAD(computation_thread);
}

AudioEqFc::AudioEqFc(sc_core::sc_module_name name, const std::string& config_file)
    : AudioEqFc(name, get_configs_from_json(config_file.c_str()))
{}


int16_t AudioEqFc::sat16(int64_t x) {
    if (x > 32767) return 32767;
    if (x < -32768) return -32768;
    return static_cast<int16_t>(x);
}


void AudioEqFc::b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay) {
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


bool AudioEqFc::write_reg(uint64_t addr, const unsigned char* data, unsigned len) {
    // 输入帧缓冲区：偏移与长度均为 2 字节对齐，计算中不可写
    if (addr >= REG_DATA_IN) {
        if (addr >= REG_DATA_OUT) return false;                  // 输出缓冲区只读
        const uint64_t off = addr - REG_DATA_IN;
        if (m_busy || (off & 1) || (len & 1) || off + len > m_in.size()) return false;
        std::memcpy(m_in.data() + off, data, len);
        return true;
    }
    if (len != 4) return false;
    uint32_t value;
    std::memcpy(&value, data, 4);

    // 系数寄存器
    if (addr >= REG_COEF && addr < REG_COEF + coef_bytes()) {
        if (m_busy || (addr & 3)) return false;
        const uint32_t idx = static_cast<uint32_t>((addr - REG_COEF) / 4);
        Biquad& bq = m_coef[idx / COEFS_PER_SECTION];
        switch (idx % COEFS_PER_SECTION) {
        case 0: bq.b0 = static_cast<int32_t>(value); break;
        case 1: bq.b1 = static_cast<int32_t>(value); break;
        case 2: bq.b2 = static_cast<int32_t>(value); break;
        case 3: bq.a1 = static_cast<int32_t>(value); break;
        default: bq.a2 = static_cast<int32_t>(value); break;
        }
        return true;
    }

    switch (addr) {
    case REG_CONTROL:
        if (value & CONTROL_RESET) {
            reset();
            return true;
        }
        if (m_busy) return false;               // 计算中只接受 RESET
        m_bypass = (value & CONTROL_BYPASS) != 0;
        if (value & CONTROL_START) {
            if (m_frames_set && !m_frames_err && !m_limit_err) {   // 非 READY 或 ERROR 时启动无效
                m_frames_set = false;
                m_done = false;
                m_start_event.notify(sc_core::SC_ZERO_TIME);
            }
        }
        return true;
    case REG_FRAMES:
        if (m_busy) return false;
        m_frames = value;
        m_done = false;
        m_frames_err = value > m_cfgs.max_frames;
        m_frames_set = !m_frames_err;
        return true;
    case REG_VOLUME:
        if (m_busy) return false;
        m_volume = static_cast<int16_t>(value & 0xFFFF);
        return true;
    case REG_LIMIT:
        if (m_busy) return false;
        m_limit_err = value > static_cast<uint32_t>(LIMIT_MAX);   // 越界不写入，保持原阈值
        if (!m_limit_err) m_limit = static_cast<int16_t>(value);
        return true;
    default:
        return false;
    }
}


bool AudioEqFc::read_reg(uint64_t addr, unsigned char* data, unsigned len) {
    if (addr >= REG_DATA_IN && addr < REG_DATA_OUT) return false;   // 输入缓冲区不可读
    if (addr >= REG_DATA_OUT) {
        const uint64_t off = addr - REG_DATA_OUT;
        if (!m_done) return false;                                   // 输出未就绪
        if ((off & 1) || (len & 1) || off + len > static_cast<uint64_t>(m_frames) * FRAME_BYTES) return false;
        std::memcpy(data, m_out.data() + off, len);
        return true;
    }
    if (len != 4) return false;

    uint32_t value = 0;
    if (addr >= REG_COEF && addr < REG_COEF + coef_bytes()) {
        if (addr & 3) return false;
        const uint32_t idx = static_cast<uint32_t>((addr - REG_COEF) / 4);
        const Biquad& bq = m_coef[idx / COEFS_PER_SECTION];
        switch (idx % COEFS_PER_SECTION) {
        case 0: value = static_cast<uint32_t>(bq.b0); break;
        case 1: value = static_cast<uint32_t>(bq.b1); break;
        case 2: value = static_cast<uint32_t>(bq.b2); break;
        case 3: value = static_cast<uint32_t>(bq.a1); break;
        default: value = static_cast<uint32_t>(bq.a2); break;
        }
    } else {
        switch (addr) {
        case REG_CONTROL: value = m_bypass ? CONTROL_BYPASS : 0; break;
        case REG_STATUS:  value = status(); break;
        case REG_FRAMES:  value = m_frames; break;
        case REG_VOLUME:  value = static_cast<uint32_t>(static_cast<int32_t>(m_volume)); break;
        case REG_LIMIT:   value = static_cast<uint32_t>(m_limit); break;
        default: return false;
        }
    }
    std::memcpy(data, &value, 4);
    return true;
}


uint32_t AudioEqFc::status() const {
    if (m_frames_err || m_limit_err) return STATUS_ERROR;
    if (m_busy)  return STATUS_BUSY;
    if (m_done)  return STATUS_DONE;
    if (m_frames_set) return STATUS_READY;
    return STATUS_IDLE;
}


void AudioEqFc::process_frames(const int16_t* in, uint32_t frames, int16_t* out) {
    const unsigned N = sections();
    for (uint32_t f = 0; f < frames; f++) {
        for (unsigned c = 0; c < CHANNELS; c++) {
            int16_t x = in[f * CHANNELS + c];
            if (m_bypass) {
                out[f * CHANNELS + c] = x;     // 旁路：逐位透传，状态不更新
                continue;
            }
            // 级联双二阶节（DF-I）
            for (unsigned s = 0; s < N; s++) {
                const Biquad& k = m_coef[c * N + s];
                SectionState& st = m_state[c * N + s];
                const int64_t acc = static_cast<int64_t>(k.b0) * x
                                  + static_cast<int64_t>(k.b1) * st.x1
                                  + static_cast<int64_t>(k.b2) * st.x2
                                  - static_cast<int64_t>(k.a1) * st.y1
                                  - static_cast<int64_t>(k.a2) * st.y2;
                const int16_t y = sat16((acc + (int64_t(1) << 29)) >> 30);
                st.x2 = st.x1;
                st.x1 = x;
                st.y2 = st.y1;
                st.y1 = y;
                x = y;
            }
            // 主音量（Q1.15）
            const int64_t vol = (static_cast<int64_t>(x) * m_volume + (int64_t(1) << 14)) >> 15;
            int32_t v = sat16(vol);
            // 硬限幅
            v = std::min<int32_t>(v, m_limit);
            v = std::max<int32_t>(v, -static_cast<int32_t>(m_limit));
            out[f * CHANNELS + c] = static_cast<int16_t>(v);
        }
    }
}


void AudioEqFc::computation_thread() {
    while (true) {
        wait(m_start_event);
        if (m_busy) continue;

        m_busy = true;
        const uint32_t frames = m_frames;
        std::vector<int16_t> in(frames * CHANNELS);
        for (size_t i = 0; i < in.size(); i++) in[i] = load_s16(m_in, i);

        // 按帧数计时；计算期间收到 RESET 则立即中止并丢弃结果
        wait(sc_core::sc_time(m_cfgs.latency_ns * frames, sc_core::SC_NS), m_reset_event);
        if (!m_busy) continue;

        std::vector<int16_t> out(frames * CHANNELS);
        process_frames(in.data(), frames, out.data());
        for (size_t i = 0; i < out.size(); i++) store_s16(m_out, i, out[i]);
        m_busy = false;
        m_done = true;
    }
}


void AudioEqFc::reset() {
    std::fill(m_in.begin(), m_in.end(), 0);
    std::fill(m_out.begin(), m_out.end(), 0);
    std::fill(m_state.begin(), m_state.end(), SectionState{0, 0, 0, 0});
    m_frames = 0;
    m_frames_set = false;
    m_busy = m_done = m_frames_err = m_limit_err = false;
    m_reset_event.notify(sc_core::SC_ZERO_TIME);
}
