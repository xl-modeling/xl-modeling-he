#include "tdes_fc.h"

#include <algorithm>
#include <cstring>

namespace {

// ---- FIPS 46-3 置换与选择表（位号从 1 计，1 为最高位） ----
constexpr uint8_t IP_T[64] = {
    58, 50, 42, 34, 26, 18, 10, 2, 60, 52, 44, 36, 28, 20, 12, 4,
    62, 54, 46, 38, 30, 22, 14, 6, 64, 56, 48, 40, 32, 24, 16, 8,
    57, 49, 41, 33, 25, 17, 9, 1, 59, 51, 43, 35, 27, 19, 11, 3,
    61, 53, 45, 37, 29, 21, 13, 5, 63, 55, 47, 39, 31, 23, 15, 7};

constexpr uint8_t FP_T[64] = {
    40, 8, 48, 16, 56, 24, 64, 32, 39, 7, 47, 15, 55, 23, 63, 31,
    38, 6, 46, 14, 54, 22, 62, 30, 37, 5, 45, 13, 53, 21, 61, 29,
    36, 4, 44, 12, 52, 20, 60, 28, 35, 3, 43, 11, 51, 19, 59, 27,
    34, 2, 42, 10, 50, 18, 58, 26, 33, 1, 41, 9, 49, 17, 57, 25};

constexpr uint8_t E_T[48] = {
    32, 1, 2, 3, 4, 5, 4, 5, 6, 7, 8, 9, 8, 9, 10, 11, 12, 13, 12, 13, 14, 15, 16, 17,
    16, 17, 18, 19, 20, 21, 20, 21, 22, 23, 24, 25, 24, 25, 26, 27, 28, 29, 28, 29, 30, 31, 32, 1};

constexpr uint8_t P_T[32] = {
    16, 7, 20, 21, 29, 12, 28, 17, 1, 15, 23, 26, 5, 18, 31, 10,
    2, 8, 24, 14, 32, 27, 3, 9, 19, 13, 30, 6, 22, 11, 4, 25};

constexpr uint8_t PC1_T[56] = {
    57, 49, 41, 33, 25, 17, 9, 1, 58, 50, 42, 34, 26, 18,
    10, 2, 59, 51, 43, 35, 27, 19, 11, 3, 60, 52, 44, 36,
    63, 55, 47, 39, 31, 23, 15, 7, 62, 54, 46, 38, 30, 22,
    14, 6, 61, 53, 45, 37, 29, 21, 13, 5, 28, 20, 12, 4};

constexpr uint8_t PC2_T[48] = {
    14, 17, 11, 24, 1, 5, 3, 28, 15, 6, 21, 10,
    23, 19, 12, 4, 26, 8, 16, 7, 27, 20, 13, 2,
    41, 52, 31, 37, 47, 55, 30, 40, 51, 45, 33, 48,
    44, 49, 39, 56, 34, 53, 46, 42, 50, 36, 29, 32};

constexpr uint8_t SHIFTS[16] = {1, 1, 2, 2, 2, 2, 2, 2, 1, 2, 2, 2, 2, 2, 2, 1};

// ---- FIPS 46-3 S 盒（每盒 4 行 × 16 列） ----
constexpr uint8_t SBOX[8][64] = {
    {14, 4, 13, 1, 2, 15, 11, 8, 3, 10, 6, 12, 5, 9, 0, 7,
     0, 15, 7, 4, 14, 2, 13, 1, 10, 6, 12, 11, 9, 5, 3, 8,
     4, 1, 14, 8, 13, 6, 2, 11, 15, 12, 9, 7, 3, 10, 5, 0,
     15, 12, 8, 2, 4, 9, 1, 7, 5, 11, 3, 14, 10, 0, 6, 13},
    {15, 1, 8, 14, 6, 11, 3, 4, 9, 7, 2, 13, 12, 0, 5, 10,
     3, 13, 4, 7, 15, 2, 8, 14, 12, 0, 1, 10, 6, 9, 11, 5,
     0, 14, 7, 11, 10, 4, 13, 1, 5, 8, 12, 6, 9, 3, 2, 15,
     13, 8, 10, 1, 3, 15, 4, 2, 11, 6, 7, 12, 0, 5, 14, 9},
    {10, 0, 9, 14, 6, 3, 15, 5, 1, 13, 12, 7, 11, 4, 2, 8,
     13, 7, 0, 9, 3, 4, 6, 10, 2, 8, 5, 14, 12, 11, 15, 1,
     13, 6, 4, 9, 8, 15, 3, 0, 11, 1, 2, 12, 5, 10, 14, 7,
     1, 10, 13, 0, 6, 9, 8, 7, 4, 15, 14, 3, 11, 5, 2, 12},
    {7, 13, 14, 3, 0, 6, 9, 10, 1, 2, 8, 5, 11, 12, 4, 15,
     13, 8, 11, 5, 6, 15, 0, 3, 4, 7, 2, 12, 1, 10, 14, 9,
     10, 6, 9, 0, 12, 11, 7, 13, 15, 1, 3, 14, 5, 2, 8, 4,
     3, 15, 0, 6, 10, 1, 13, 8, 9, 4, 5, 11, 12, 7, 2, 14},
    {2, 12, 4, 1, 7, 10, 11, 6, 8, 5, 3, 15, 13, 0, 14, 9,
     14, 11, 2, 12, 4, 7, 13, 1, 5, 0, 15, 10, 3, 9, 8, 6,
     4, 2, 1, 11, 10, 13, 7, 8, 15, 9, 12, 5, 6, 3, 0, 14,
     11, 8, 12, 7, 1, 14, 2, 13, 6, 15, 0, 9, 10, 4, 5, 3},
    {12, 1, 10, 15, 9, 2, 6, 8, 0, 13, 3, 4, 14, 7, 5, 11,
     10, 15, 4, 2, 7, 12, 9, 5, 6, 1, 13, 14, 0, 11, 3, 8,
     9, 14, 15, 5, 2, 8, 12, 3, 7, 0, 4, 10, 1, 13, 11, 6,
     4, 3, 2, 12, 9, 5, 15, 10, 11, 14, 1, 7, 6, 0, 8, 13},
    {4, 11, 2, 14, 15, 0, 8, 13, 3, 12, 9, 7, 5, 10, 6, 1,
     13, 0, 11, 7, 4, 9, 1, 10, 14, 3, 5, 12, 2, 15, 8, 6,
     1, 4, 11, 13, 12, 3, 7, 14, 10, 15, 6, 8, 0, 5, 9, 2,
     6, 11, 13, 8, 1, 4, 10, 7, 9, 5, 0, 15, 14, 2, 3, 12},
    {13, 2, 8, 4, 6, 15, 11, 1, 10, 9, 3, 14, 5, 0, 12, 7,
     1, 15, 13, 8, 10, 3, 7, 4, 12, 5, 6, 11, 0, 14, 9, 2,
     7, 11, 4, 1, 9, 12, 14, 2, 0, 6, 10, 13, 15, 3, 5, 8,
     2, 1, 14, 7, 4, 10, 8, 13, 15, 12, 9, 0, 3, 5, 6, 11}};

// 按表取位：in 为 n_in 位，输出 n_out 位
uint64_t permute(uint64_t in, const uint8_t* table, unsigned n_out, unsigned n_in) {
    uint64_t out = 0;
    for (unsigned i = 0; i < n_out; i++)
        out = (out << 1) | ((in >> (n_in - table[i])) & 1u);
    return out;
}

// 密钥调度：生成 16 个 48 位子密钥
void key_schedule(const uint8_t key[8], uint64_t sk[16]) {
    uint64_t k = 0;
    for (int i = 0; i < 8; i++) k = (k << 8) | key[i];
    const uint64_t cd = permute(k, PC1_T, 56, 64);
    uint32_t c = uint32_t(cd >> 28) & 0x0FFFFFFFu;
    uint32_t d = uint32_t(cd) & 0x0FFFFFFFu;
    for (int r = 0; r < 16; r++) {
        const unsigned s = SHIFTS[r];
        c = ((c << s) | (c >> (28 - s))) & 0x0FFFFFFFu;
        d = ((d << s) | (d >> (28 - s))) & 0x0FFFFFFFu;
        sk[r] = permute((uint64_t(c) << 28) | d, PC2_T, 48, 56);
    }
}

// Feistel 函数 f(R, K)
uint32_t feistel(uint32_t r, uint64_t k) {
    const uint64_t e = permute(r, E_T, 48, 32) ^ k;
    uint32_t s = 0;
    for (int i = 0; i < 8; i++) {
        const unsigned six = unsigned((e >> (42 - 6 * i)) & 0x3Fu);
        const unsigned row = ((six >> 4) & 2u) | (six & 1u);
        const unsigned col = (six >> 1) & 0xFu;
        s = (s << 4) | SBOX[i][row * 16 + col];
    }
    return uint32_t(permute(s, P_T, 32, 32));
}

// 单分组 DES：decrypt 为 true 时按逆序使用子密钥（3TDEA 的每一级复用此函数）
void des_block(const uint8_t key[8], const uint8_t in[8], uint8_t out[8], bool decrypt) {
    uint64_t sk[16];
    key_schedule(key, sk);
    uint64_t x = 0;
    for (int i = 0; i < 8; i++) x = (x << 8) | in[i];
    x = permute(x, IP_T, 64, 64);
    uint32_t l = uint32_t(x >> 32), r = uint32_t(x);
    for (int i = 0; i < 16; i++) {
        const uint64_t k = decrypt ? sk[15 - i] : sk[i];
        const uint32_t t = l ^ feistel(r, k);
        l = r;
        r = t;
    }
    const uint64_t y = permute((uint64_t(r) << 32) | l, FP_T, 64, 64);
    for (int i = 0; i < 8; i++) out[i] = uint8_t(y >> (56 - 8 * i));
}

} // namespace


TdesFc::TdesFc(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name)
    , target_socket("target_socket")
    , m_cfgs(cfgs)
    , m_buffer(cfgs.max_message_bytes, 0)
{
    reset();
    target_socket.register_b_transport(this, &TdesFc::b_transport);
    SC_THREAD(computation_thread);
}

TdesFc::TdesFc(sc_core::sc_module_name name, const std::string& config_file)
    : TdesFc(name, get_configs_from_json(config_file.c_str()))
{}


void TdesFc::b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay) {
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


bool TdesFc::config_valid(uint32_t value) const {
    const uint32_t undefined = value & ~uint32_t(CONFIG_CBC | CONFIG_DECRYPT | CONFIG_KEYING_MASK);
    return undefined == 0 && (value & CONFIG_KEYING_MASK) != 0;   // keying option 0 无定义
}

bool TdesFc::len_valid(uint32_t value) const {
    return value != 0 && value % BLOCK_BYTES == 0 && value <= m_cfgs.max_message_bytes;
}


bool TdesFc::write_reg(uint64_t addr, const unsigned char* data, unsigned len) {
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
    if (addr == REG_IV) {
        if (m_busy || len != IV_BYTES) return false;
        std::memcpy(m_iv, data, IV_BYTES);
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


bool TdesFc::read_reg(uint64_t addr, unsigned char* data, unsigned len) {
    if (addr >= REG_DATA_OUT) {
        const uint64_t off = addr - REG_DATA_OUT;
        if (!m_done || off + len > m_out.size()) return false;   // 未就绪或越界
        std::memcpy(data, m_out.data() + off, len);
        return true;
    }
    if (addr == REG_IV && len == IV_BYTES) {
        std::memcpy(data, m_iv, IV_BYTES);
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


uint32_t TdesFc::status() const {
    if (m_error) return STATUS_ERROR;
    if (m_busy)  return STATUS_BUSY;
    if (m_done)  return STATUS_DONE;
    if (m_key_set && m_len_valid) return STATUS_READY;
    return STATUS_IDLE;
}


// 按 ECB/CBC、加/解密与 keying option 处理整条消息（in 长度为 8 的整数倍）
// 3TDEA：加密 C = E_K1(D_K2(E_K3(P)))，解密 P = D_K3(E_K2(D_K1(C)))（SP 800-67，EDE 顺序）
std::vector<uint8_t> TdesFc::process(const std::vector<uint8_t>& in) const {
    const bool cbc = (m_config & CONFIG_CBC) != 0;
    const bool dec = (m_config & CONFIG_DECRYPT) != 0;
    const uint32_t opt = m_config & CONFIG_KEYING_MASK;
    const uint8_t* k1 = m_key;
    const uint8_t* k2 = m_key + 8;
    const uint8_t* k3 = m_key + 16;
    if (opt == KEYING_OPT2) k3 = k1;                 // K3 = K1，寄存器中的 K3 字节被忽略
    if (opt == KEYING_OPT3) { k2 = k1; k3 = k1; }    // K1 = K2 = K3，寄存器中的 K2、K3 字节被忽略

    std::vector<uint8_t> out(in.size());
    uint8_t prev[BLOCK_BYTES];
    std::memcpy(prev, m_iv, BLOCK_BYTES);
    for (size_t off = 0; off < in.size(); off += BLOCK_BYTES) {
        uint8_t blk[BLOCK_BYTES], t1[BLOCK_BYTES], t2[BLOCK_BYTES];
        if (!dec) {
            for (unsigned i = 0; i < BLOCK_BYTES; i++)
                blk[i] = in[off + i] ^ (cbc ? prev[i] : 0);
            des_block(k1, blk, t1, false);
            des_block(k2, t1, t2, true);
            des_block(k3, t2, &out[off], false);
            if (cbc) std::memcpy(prev, &out[off], BLOCK_BYTES);
        } else {
            des_block(k3, &in[off], t1, true);
            des_block(k2, t1, t2, false);
            des_block(k1, t2, blk, true);
            for (unsigned i = 0; i < BLOCK_BYTES; i++)
                out[off + i] = blk[i] ^ (cbc ? prev[i] : 0);
            if (cbc) std::memcpy(prev, &in[off], BLOCK_BYTES);
        }
    }
    return out;
}


void TdesFc::computation_thread() {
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


void TdesFc::reset() {
    std::fill(m_buffer.begin(), m_buffer.end(), 0);
    m_out.clear();
    std::memset(m_key, 0, KEY_BYTES);
    std::memset(m_iv, 0, IV_BYTES);
    m_config = KEYING_OPT1;   // 复位后默认 keying option 1、ECB、加密
    m_len = 0;
    m_blocks = 0;
    m_key_set = m_len_valid = m_busy = m_done = m_error = false;
    m_reset_event.notify(sc_core::SC_ZERO_TIME);
}
