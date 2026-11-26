#include "trng_ro_fc.h"
#include "sha256_core.h"

#include <cmath>
#include <cstring>
#include <iostream>

namespace {

constexpr double TWO_POW_M53 = 1.0 / 9007199254740992.0;
constexpr double TWO_PI = 6.283185307179586476925286766559;

} // namespace


TrngRoFc::TrngRoFc(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name)
    , target_socket("target_socket")
    , m_cfgs(cfgs)
    , m_cutoff_rct(rct_cutoff(cfgs.entropy_h, cfgs.alpha_exp))
    , m_cutoff_apt(apt_cutoff(cfgs.apt_window, cfgs.entropy_h, cfgs.alpha_exp))
    , m_ro_step(cfgs.ro_count, 0.0)
    , m_phase(cfgs.ro_count, 0.0)
    , m_rng(cfgs.default_seed)
    , m_seed(cfgs.default_seed)
    , m_fault_mode(FAULT_NONE)
    , m_run(false)
    , m_error(false)
    , m_raw_bits(0)
    , m_alarm_code(ALARM_NONE)
    , m_alarm_pos(0)
    , m_rct_run(0)
    , m_rct_last(-1)
    , m_apt_pos(0)
    , m_apt_count(0)
    , m_apt_ref(0)
{
    if (cfgs.ro_count == 0 || cfgs.ro_count > 64)
        throw std::runtime_error("ro_count must be in [1, 64]");
    if (cfgs.raw_bits_per_output == 0 || cfgs.raw_bits_per_output % 8 != 0)
        throw std::runtime_error("raw_bits_per_output must be a positive multiple of 8");
    if (cfgs.fifo_depth_words < WORDS_PER_OUTPUT || cfgs.fifo_depth_words % WORDS_PER_OUTPUT != 0)
        throw std::runtime_error("fifo_depth_words must be a positive multiple of 8");
    if (!(cfgs.entropy_h > 0.0 && cfgs.entropy_h <= 1.0))
        throw std::runtime_error("entropy_claim_h must be in (0, 1]");
    if (cfgs.apt_window < 2)
        throw std::runtime_error("apt_window must be >= 2");

    // 器件失配：各环振名义频率 f_i = f0 × (1 + ro_mismatch × (2u - 1))，每采样周期的振荡周期数 = f_i / f_s
    std::mt19937_64 device(cfgs.device_seed);
    for (unsigned i = 0; i < cfgs.ro_count; i++) {
        const double u = (device() >> 11) * TWO_POW_M53;
        const double f_ro = cfgs.ro_base_mhz * (1.0 + cfgs.ro_mismatch * (2.0 * u - 1.0));
        m_ro_step[i] = f_ro / cfgs.sample_clock_mhz;
    }

    reset();
    target_socket.register_b_transport(this, &TrngRoFc::b_transport);
    SC_THREAD(generation_thread);
}

TrngRoFc::TrngRoFc(sc_core::sc_module_name name, const std::string& config_file)
    : TrngRoFc(name, get_configs_from_json(config_file.c_str()))
{}


double TrngRoFc::conditioning_time_ns() const {
    const size_t blocks = (m_cfgs.raw_bits_per_output / 8 + 8) / 64 + 1;    // SHA-256 填充后的分组数
    return blocks * m_cfgs.conditioner_cycles_per_block * 1e3 / m_cfgs.conditioner_clock_mhz;
}

double TrngRoFc::output_period_ns() const {
    return m_cfgs.raw_bits_per_output * sample_period_ns() + conditioning_time_ns();
}

unsigned TrngRoFc::rct_cutoff(double h, unsigned alpha_exp) {
    return 1 + static_cast<unsigned>(std::ceil(alpha_exp / h));
}

unsigned TrngRoFc::apt_cutoff(unsigned window, double h, unsigned alpha_exp) {
    // 满足 P[X >= C] <= alpha 的最小 C，X ~ Binomial(window, 2^-h)，从 X = window 向下累加
    const double p = std::pow(2.0, -h);
    const double alpha = std::pow(2.0, -static_cast<double>(alpha_exp));
    const double n = window;
    double tail = 0.0;
    unsigned c = window + 1;
    for (long k = window; k >= 0; k--) {
        const double lk = static_cast<double>(k);
        const double log_pmf = std::lgamma(n + 1) - std::lgamma(lk + 1) - std::lgamma(n - lk + 1) +
                               lk * std::log(p) + (n - lk) * std::log1p(-p);
        tail += std::exp(log_pmf);
        if (tail > alpha) break;
        c = static_cast<unsigned>(k);
    }
    return c;
}

std::array<uint8_t, 32> TrngRoFc::condition(const uint8_t* packed, size_t len) {
    return sha256_core::sha256(packed, len);
}


double TrngRoFc::u01() {
    return (m_rng() >> 11) * TWO_POW_M53;
}

double TrngRoFc::gauss() {
    const double u1 = 1.0 - u01();          // (0, 1]，避免 log(0)
    const double u2 = u01();
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(TWO_PI * u2);
}

uint8_t TrngRoFc::sample_bit() {
    // 故障注入直接决定输出比特（不消耗噪声过程的相位状态）
    if (m_fault_mode == FAULT_STUCK0) return 0;
    if (m_fault_mode == FAULT_STUCK1) return 1;
    if (m_fault_mode == FAULT_HIGH_BIAS) return u01() < m_cfgs.fault_bias_p1 ? 1 : 0;

    // 正常熵源：各环振相位累加 + 抖动，占空比阈值比较后异或
    const double duty = 0.5 + m_cfgs.duty_bias;
    uint8_t bit = 0;
    for (unsigned i = 0; i < m_cfgs.ro_count; i++) {
        double p = m_phase[i] + m_ro_step[i] + m_cfgs.jitter_rms_cycles * gauss();
        p -= std::floor(p);
        m_phase[i] = p;
        bit ^= (p < duty) ? 1 : 0;
    }
    return bit;
}

uint32_t TrngRoFc::health_feed(uint8_t bit) {
    // RCT（90B 4.4.1）
    if (m_rct_last == bit) {
        m_rct_run++;
    } else {
        m_rct_run = 1;
        m_rct_last = bit;
    }
    if (m_rct_run >= m_cutoff_rct) return ALARM_RCT;

    // APT（90B 4.4.2）：窗口首个样本为参考值，统计窗口内相同值的个数
    if (m_apt_pos == 0) {
        m_apt_ref = bit;
        m_apt_count = 0;
    }
    if (bit == m_apt_ref) m_apt_count++;
    m_apt_pos++;
    const uint32_t code = (m_apt_count >= m_cutoff_apt) ? ALARM_APT : ALARM_NONE;
    if (m_apt_pos == m_cfgs.apt_window) m_apt_pos = 0;
    return code;
}

void TrngRoFc::init_entropy() {
    m_rng.seed(m_seed);
    for (unsigned i = 0; i < m_cfgs.ro_count; i++) m_phase[i] = u01();
    m_rct_run = 0;
    m_rct_last = -1;
    m_apt_pos = 0;
    m_apt_count = 0;
    m_raw_bits = 0;
    m_alarm_code = ALARM_NONE;
    m_alarm_pos = 0;
}


void TrngRoFc::b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay) {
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


bool TrngRoFc::write_reg(uint64_t addr, const unsigned char* data, unsigned len) {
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
            if (m_run) return false;            // 运行中拒绝再次启动
            if (m_error) return true;           // 报警后启动无效，保持 HEALTH_FAIL
            m_run = true;
            m_start_event.notify(sc_core::SC_ZERO_TIME);
        }
        return true;
    case REG_FAULT_MODE:
        if (m_run || value > FAULT_HIGH_BIAS) return false;
        m_fault_mode = value;
        return true;
    case REG_SEED:
        if (m_run) return false;
        m_seed = value;
        return true;
    default:
        return false;
    }
}


bool TrngRoFc::read_reg(uint64_t addr, unsigned char* data, unsigned len) {
    if (len != 4) return false;
    uint32_t value = 0;
    switch (addr) {
    case REG_RANDOM:
        if (m_error || m_fifo.empty()) return false;     // FIFO 空或报警后读取返回错误
        value = m_fifo.front();
        m_fifo.pop_front();
        m_pop_event.notify(sc_core::SC_ZERO_TIME);
        break;
    case REG_STATUS:     value = status(); break;
    case REG_FIFO_COUNT: value = static_cast<uint32_t>(m_fifo.size()); break;
    case REG_RAW_BITS:   value = static_cast<uint32_t>(m_raw_bits); break;
    case REG_FAULT_MODE: value = m_fault_mode; break;
    case REG_SEED:       value = m_seed; break;
    case REG_ALARM_CODE: value = m_alarm_code; break;
    case REG_ALARM_POS:  value = static_cast<uint32_t>(m_alarm_pos); break;
    case REG_CUTOFF_RCT: value = m_cutoff_rct; break;
    case REG_CUTOFF_APT: value = m_cutoff_apt; break;
    default: return false;
    }
    std::memcpy(data, &value, 4);
    return true;
}


uint32_t TrngRoFc::status() const {
    if (m_error) return STATUS_HEALTH_FAIL;
    uint32_t s = m_run ? STATUS_RUN : STATUS_IDLE;
    if (!m_fifo.empty()) s |= STATUS_DATA_VALID;
    if (m_fifo.size() >= m_cfgs.fifo_depth_words) s |= STATUS_FIFO_FULL;
    return s;
}


void TrngRoFc::generation_thread() {
    const unsigned n = m_cfgs.raw_bits_per_output;
    const double ts_ns = sample_period_ns();
    const double cond_ns = conditioning_time_ns();

    while (true) {
        wait(m_start_event);
        if (!m_run || m_error) continue;
        init_entropy();

        while (m_run) {
            // 一个分组：先在时间零点完成 N 个比特的采样与健康测试，再按时间推进
            std::vector<uint8_t> packed(n / 8, 0);
            uint32_t code = ALARM_NONE;
            unsigned alarm_k = 0;
            for (unsigned k = 0; k < n; k++) {
                const uint8_t bit = sample_bit();
                code = health_feed(bit);
                if (code != ALARM_NONE) {
                    alarm_k = k;
                    break;
                }
                packed[k / 8] |= static_cast<uint8_t>(bit << (7 - k % 8));
            }

            if (code != ALARM_NONE) {
                // 报警位于第 alarm_k+1 个采样周期末，先等待到该时刻
                wait(sc_core::sc_time((alarm_k + 1) * ts_ns, sc_core::SC_NS), m_reset_event);
                if (!m_run) break;
                m_raw_bits += alarm_k + 1;
                m_alarm_code = code;
                m_alarm_pos = m_raw_bits;
                m_error = true;
                m_run = false;
                m_fifo.clear();                 // 报警后不输出任何数据
                break;
            }

            wait(sc_core::sc_time(n * ts_ns, sc_core::SC_NS), m_reset_event);
            if (!m_run) break;
            m_raw_bits += n;

            wait(sc_core::sc_time(cond_ns, sc_core::SC_NS), m_reset_event);
            if (!m_run) break;
            const auto digest = condition(packed.data(), packed.size());

            // FIFO 满时暂停采样，直到主机读出足够的字
            while (m_fifo.size() + WORDS_PER_OUTPUT > m_cfgs.fifo_depth_words) {
                wait(m_pop_event | m_reset_event);
                if (!m_run) break;
            }
            if (!m_run) break;
            for (unsigned w = 0; w < WORDS_PER_OUTPUT; w++) {
                const uint8_t* p = digest.data() + 4 * w;
                m_fifo.push_back((uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]));
            }
        }
    }
}


void TrngRoFc::reset() {
    m_run = false;
    m_error = false;
    m_fifo.clear();
    m_seed = m_cfgs.default_seed;
    m_fault_mode = FAULT_NONE;
    m_raw_bits = 0;
    m_alarm_code = ALARM_NONE;
    m_alarm_pos = 0;
    m_rct_run = 0;
    m_rct_last = -1;
    m_apt_pos = 0;
    m_apt_count = 0;
    m_reset_event.notify(sc_core::SC_ZERO_TIME);
}
