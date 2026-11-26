#include "keeloq_fc.h"

#include <algorithm>
#include <cstring>

namespace {

constexpr uint32_t NLF = 0x3A5C742Eu;
constexpr unsigned ROUNDS = 528;

inline unsigned bit(uint32_t v, unsigned j) { return (v >> j) & 1u; }

// 非线性函数：索引为 x1、x9、x20、x26、x31 组成的 5 位数（x31 为最高位）
inline unsigned nlf_fwd(uint32_t x) {
    const unsigned idx = bit(x, 1) | (bit(x, 9) << 1) | (bit(x, 20) << 2) | (bit(x, 26) << 3) | (bit(x, 31) << 4);
    return (NLF >> idx) & 1u;
}

// 解密用：索引为 x0、x8、x19、x25、x30 组成的 5 位数
inline unsigned nlf_inv(uint32_t x) {
    const unsigned idx = bit(x, 0) | (bit(x, 8) << 1) | (bit(x, 19) << 2) | (bit(x, 25) << 3) | (bit(x, 30) << 4);
    return (NLF >> idx) & 1u;
}

uint32_t keeloq_encrypt(uint32_t p, uint64_t key) {
    uint32_t x = p;
    for (unsigned r = 0; r < ROUNDS; r++) {
        const uint32_t f = bit(x, 0) ^ bit(x, 16) ^ nlf_fwd(x) ^ unsigned((key >> (r & 63)) & 1u);
        x = (x >> 1) | (f << 31);
    }
    return x;
}

uint32_t keeloq_decrypt(uint32_t c, uint64_t key) {
    uint32_t x = c;
    for (unsigned j = 0; j < ROUNDS; j++) {
        const unsigned kb = unsigned((key >> ((15u - j) & 63u)) & 1u);
        const uint32_t b0 = bit(x, 31) ^ bit(x, 15) ^ nlf_inv(x) ^ kb;
        x = (x << 1) | b0;
    }
    return x;
}

uint32_t load_be32(const uint8_t* p) {
    return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]);
}

void store_be32(uint8_t* p, uint32_t v) {
    p[0] = uint8_t(v >> 24);
    p[1] = uint8_t(v >> 16);
    p[2] = uint8_t(v >> 8);
    p[3] = uint8_t(v);
}

uint64_t load_be64(const uint8_t* p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; i++) v = (v << 8) | p[i];
    return v;
}

} // namespace


KeeloqFc::KeeloqFc(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name)
    , target_socket("target_socket")
    , m_cfgs(cfgs)
    , m_buffer(cfgs.max_message_bytes, 0)
{
    reset();
    target_socket.register_b_transport(this, &KeeloqFc::b_transport);
    SC_THREAD(computation_thread);
}

KeeloqFc::KeeloqFc(sc_core::sc_module_name name, const std::string& config_file)
    : KeeloqFc(name, get_configs_from_json(config_file.c_str()))
{}


void KeeloqFc::b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay) {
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


bool KeeloqFc::config_valid(uint32_t value) const {
    return (value & ~uint32_t(CONFIG_DECRYPT)) == 0;
}

bool KeeloqFc::len_valid(uint32_t value) const {
    return value != 0 && value % BLOCK_BYTES == 0 && value <= m_cfgs.max_message_bytes;
}


bool KeeloqFc::write_reg(uint64_t addr, const unsigned char* data, unsigned len) {
    if (addr >= REG_DATA_IN && addr < REG_DATA_OUT) {
        const uint64_t off = addr - REG_DATA_IN;
        if (m_busy || off + len > m_buffer.size()) return false;
        std::memcpy(m_buffer.data() + off, data, len);
        m_done = false;
        return true;
    }
    if (addr == REG_KEY) {
        if (m_busy || len != KEY_BYTES) return false;
        std::memcpy(m_key, data, KEY_BYTES);
        m_key_set = true;
        m_done = false;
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
            if (m_busy) return false;                              // 计算中拒绝再次启动
            if (m_error || !m_key_set || !m_len_valid) return true; // 未就绪或错误时启动无效
            m_start_event.notify(sc_core::SC_ZERO_TIME);
        }
        return true;
    case REG_CONFIG:
        if (m_busy) return false;
        m_done = false;
        if (!config_valid(value)) {
            m_error = true;
            return true;
        }
        m_config = value;
        m_error = false;
        return true;
    case REG_LEN:
        if (m_busy) return false;
        m_done = false;
        m_len = value;
        m_len_valid = len_valid(value);
        m_error = !m_len_valid;
        return true;
    default:
        return false;
    }
}


bool KeeloqFc::read_reg(uint64_t addr, unsigned char* data, unsigned len) {
    if (addr >= REG_DATA_OUT) {
        const uint64_t off = addr - REG_DATA_OUT;
        if (!m_done || off + len > m_out.size()) return false;   // 未就绪或越界
        std::memcpy(data, m_out.data() + off, len);
        return true;
    }
    if (len != 4) return false;   // KEY 为只写寄存器
    uint32_t value = 0;
    switch (addr) {
    case REG_STATUS: value = status(); break;
    case REG_CONFIG: value = m_config; break;
    case REG_LEN:    value = m_len; break;
    case REG_BLOCKS: value = m_blocks; break;
    default: return false;
    }
    std::memcpy(data, &value, 4);
    return true;
}


uint32_t KeeloqFc::status() const {
    if (m_error) return STATUS_ERROR;
    if (m_busy)  return STATUS_BUSY;
    if (m_done)  return STATUS_DONE;
    if (m_key_set && m_len_valid) return STATUS_READY;
    return STATUS_IDLE;
}


// 逐分组独立处理（ECB 式），每个分组为大端 32 位整数
std::vector<uint8_t> KeeloqFc::process(const std::vector<uint8_t>& in) const {
    const bool dec = (m_config & CONFIG_DECRYPT) != 0;
    const uint64_t key = load_be64(m_key);
    std::vector<uint8_t> out(in.size());
    for (size_t off = 0; off < in.size(); off += BLOCK_BYTES) {
        const uint32_t v = load_be32(&in[off]);
        store_be32(&out[off], dec ? keeloq_decrypt(v, key) : keeloq_encrypt(v, key));
    }
    return out;
}


void KeeloqFc::computation_thread() {
    while (true) {
        wait(m_start_event);
        if (m_busy || m_error || !m_key_set || !m_len_valid) continue;

        m_busy = true;
        m_done = false;
        const std::vector<uint8_t> in(m_buffer.begin(), m_buffer.begin() + m_len);
        m_blocks = static_cast<uint32_t>(in.size() / BLOCK_BYTES);

        // 按分组数计时；计算期间收到 RESET 则立即中止并丢弃结果
        wait(sc_core::sc_time(m_cfgs.latency_ns * m_blocks, sc_core::SC_NS), m_reset_event);
        if (!m_busy) continue;
        m_out = process(in);
        m_busy = false;
        m_done = true;
    }
}


void KeeloqFc::reset() {
    std::fill(m_buffer.begin(), m_buffer.end(), 0);
    m_out.clear();
    std::memset(m_key, 0, KEY_BYTES);
    m_config = 0;
    m_len = 0;
    m_blocks = 0;
    m_key_set = m_len_valid = m_busy = m_done = m_error = false;
    m_reset_event.notify(sc_core::SC_ZERO_TIME);
}
