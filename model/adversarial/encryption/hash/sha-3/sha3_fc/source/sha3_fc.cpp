#include "sha3_fc.h"

#include <algorithm>
#include <cstring>
#include <iostream>

namespace {

// FIPS 202 Keccak-f[1600] 轮常数（ι 步骤）
constexpr uint64_t RC[24] = {
    0x0000000000000001ULL, 0x0000000000008082ULL, 0x800000000000808AULL, 0x8000000080008000ULL,
    0x000000000000808BULL, 0x0000000080000001ULL, 0x8000000080008081ULL, 0x8000000000008009ULL,
    0x000000000000008AULL, 0x0000000000000088ULL, 0x0000000080008009ULL, 0x000000008000000AULL,
    0x000000008000808BULL, 0x800000000000008BULL, 0x8000000000008089ULL, 0x8000000000008003ULL,
    0x8000000000008002ULL, 0x8000000000000080ULL, 0x000000000000800AULL, 0x800000008000000AULL,
    0x8000000080008081ULL, 0x8000000000008080ULL, 0x0000000080000001ULL, 0x8000000080008008ULL};

// ρ 步骤旋转偏移，索引 i = x + 5y
constexpr unsigned RHO[25] = {
     0,  1, 62, 28, 27,
    36, 44,  6, 55, 20,
     3, 10, 43, 25, 39,
    41, 45, 15, 21,  8,
    18,  2, 61, 56, 14};

inline uint64_t rotl64(uint64_t x, unsigned n) { return n == 0 ? x : (x << n) | (x >> (64 - n)); }

// 海绵吸收 / 挤压时的字节到 64 位通道（小端）
void xor_block(uint64_t state[25], const uint8_t* block, size_t rate) {
    for (size_t i = 0; i < rate / 8; i++) {
        uint64_t lane = 0;
        for (int b = 0; b < 8; b++) lane |= uint64_t(block[8 * i + b]) << (8 * b);
        state[i] ^= lane;
    }
}

} // namespace


void Sha3Fc::keccak_f1600(uint64_t A[25]) {
    for (unsigned round = 0; round < 24; round++) {
        // θ
        uint64_t C[5], D[5];
        for (unsigned x = 0; x < 5; x++)
            C[x] = A[x] ^ A[x + 5] ^ A[x + 10] ^ A[x + 15] ^ A[x + 20];
        for (unsigned x = 0; x < 5; x++)
            D[x] = C[(x + 4) % 5] ^ rotl64(C[(x + 1) % 5], 1);
        for (unsigned i = 0; i < 25; i++) A[i] ^= D[i % 5];

        // ρ 与 π：B[y, 2x+3y] = rot(A[x, y], r[x, y])
        uint64_t B[25];
        for (unsigned x = 0; x < 5; x++)
            for (unsigned y = 0; y < 5; y++)
                B[y + 5 * ((2 * x + 3 * y) % 5)] = rotl64(A[x + 5 * y], RHO[x + 5 * y]);

        // χ
        for (unsigned y = 0; y < 5; y++)
            for (unsigned x = 0; x < 5; x++)
                A[x + 5 * y] = B[x + 5 * y] ^ ((~B[(x + 1) % 5 + 5 * y]) & B[(x + 2) % 5 + 5 * y]);

        // ι
        A[0] ^= RC[round];
    }
}


size_t Sha3Fc::rate_bytes(uint32_t mode) {
    switch (mode) {
    case MODE_SHA3_224: return 144;
    case MODE_SHA3_256: return 136;
    case MODE_SHA3_384: return 104;
    case MODE_SHA3_512: return 72;
    case MODE_SHAKE128: return 168;
    case MODE_SHAKE256: return 136;
    default: return 0;
    }
}

size_t Sha3Fc::fixed_out_bytes(uint32_t mode) {
    switch (mode) {
    case MODE_SHA3_224: return 28;
    case MODE_SHA3_256: return 32;
    case MODE_SHA3_384: return 48;
    case MODE_SHA3_512: return 64;
    default: return 0;
    }
}

std::vector<uint8_t> Sha3Fc::sha3(uint32_t mode, const uint8_t* msg, size_t len, size_t out_len, unsigned* permutations) {
    const size_t rate = rate_bytes(mode);
    const uint8_t suffix = is_shake(mode) ? 0x1F : 0x06;   // 域分隔位 + 首个 pad 位
    unsigned perms = 0;

    // 填充 pad10*1：消息后接后缀，补 0，末字节最高位置 1；长度 = (floor(len/rate)+1) × rate
    const size_t absorb_blocks = len / rate + 1;
    std::vector<uint8_t> padded(absorb_blocks * rate, 0);
    if (len) std::memcpy(padded.data(), msg, len);
    padded[len] ^= suffix;
    padded[padded.size() - 1] ^= 0x80;

    uint64_t state[25] = {0};
    for (size_t off = 0; off < padded.size(); off += rate) {
        xor_block(state, padded.data() + off, rate);
        keccak_f1600(state);
        perms++;
    }

    // 挤压：每个分组输出 rate 字节，不足时继续置换
    std::vector<uint8_t> out;
    out.reserve(out_len);
    while (out.size() < out_len) {
        for (size_t i = 0; i < rate && out.size() < out_len; i++)
            out.push_back(uint8_t(state[i / 8] >> (8 * (i % 8))));
        if (out.size() < out_len) {
            keccak_f1600(state);
            perms++;
        }
    }
    if (permutations) *permutations = perms;
    return out;
}


Sha3Fc::Sha3Fc(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name)
    , target_socket("target_socket")
    , m_cfgs(cfgs)
    , m_buffer(cfgs.max_message_bytes, 0)
{
    if (m_cfgs.max_output_bytes == 0 || m_cfgs.max_output_bytes > DIGEST_WINDOW_BYTES)
        throw std::runtime_error("max_output_bytes must be in [1, 256] (DIGEST window size)");
    reset();
    target_socket.register_b_transport(this, &Sha3Fc::b_transport);
    SC_THREAD(computation_thread);
}

Sha3Fc::Sha3Fc(sc_core::sc_module_name name, const std::string& config_file)
    : Sha3Fc(name, get_configs_from_json(config_file.c_str()))
{}


void Sha3Fc::b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay) {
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


bool Sha3Fc::write_reg(uint64_t addr, const unsigned char* data, unsigned len) {
    if (addr >= REG_DATA_IN) {
        const uint64_t off = addr - REG_DATA_IN;
        if (m_busy || off + len > m_buffer.size()) return false;
        std::memcpy(m_buffer.data() + off, data, len);
        m_ready = true;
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
            if (m_busy) return false;           // 计算中拒绝再次启动
            if (error()) return true;           // 错误状态下启动无效，保持 ERROR
            m_ready = true;                     // 允许长度为 0 的消息直接启动
            m_start_event.notify(sc_core::SC_ZERO_TIME);
        }
        return true;
    case REG_MSG_LEN:
        if (m_busy) return false;
        m_msg_len = value;
        m_err_len = value > m_cfgs.max_message_bytes;
        m_ready = !error();
        m_done = false;
        return true;
    case REG_MODE:
        if (m_busy) return false;
        m_mode = value;
        m_err_mode = !valid_mode(value);
        m_done = false;
        return true;
    case REG_OUT_LEN:
        if (m_busy) return false;
        m_out_len = value;
        m_err_out = value == 0 || value > m_cfgs.max_output_bytes;
        m_done = false;
        return true;
    default:
        return false;
    }
}


bool Sha3Fc::read_reg(uint64_t addr, unsigned char* data, unsigned len) {
    if (addr >= REG_DIGEST && addr + len <= REG_DIGEST + DIGEST_WINDOW_BYTES) {
        const uint64_t off = addr - REG_DIGEST;
        if (!m_done || off + len > m_digest.size()) return false;   // 摘要未就绪或超出有效输出长度
        std::memcpy(data, m_digest.data() + off, len);
        return true;
    }
    if (len != 4) return false;
    uint32_t value = 0;
    switch (addr) {
    case REG_STATUS:  value = status(); break;
    case REG_MSG_LEN: value = m_msg_len; break;
    case REG_BLOCKS:  value = m_blocks; break;
    case REG_MODE:    value = m_mode; break;
    case REG_OUT_LEN: value = m_out_len; break;
    default: return false;
    }
    std::memcpy(data, &value, 4);
    return true;
}


uint32_t Sha3Fc::status() const {
    if (error()) return STATUS_ERROR;
    if (m_busy)  return STATUS_BUSY;
    if (m_done)  return STATUS_DONE;
    if (m_ready) return STATUS_READY;
    return STATUS_IDLE;
}


void Sha3Fc::computation_thread() {
    while (true) {
        wait(m_start_event);
        if (error() || !m_ready) continue;

        m_busy = true;
        m_ready = false;
        m_done = false;
        const std::vector<uint8_t> msg(m_buffer.begin(), m_buffer.begin() + m_msg_len);
        const size_t out_len = is_shake(m_mode) ? m_out_len : fixed_out_bytes(m_mode);

        // 置换次数在计算前确定（吸收 + 挤压），按每次置换 latency 计时
        unsigned perms = 0;
        const std::vector<uint8_t> result = sha3(m_mode, msg.data(), msg.size(), out_len, &perms);
        m_blocks = perms;

        // 计算期间收到 RESET 则立即中止并丢弃结果
        wait(sc_core::sc_time(m_cfgs.latency_ns * m_blocks, sc_core::SC_NS), m_reset_event);
        if (!m_busy) continue;
        m_digest = result;
        m_busy = false;
        m_done = true;
    }
}


void Sha3Fc::reset() {
    std::fill(m_buffer.begin(), m_buffer.end(), 0);
    m_digest.clear();
    m_msg_len = 0;
    m_mode = DEFAULT_MODE;
    m_out_len = DEFAULT_OUT_LEN;
    m_blocks = 0;
    m_err_len = m_err_mode = m_err_out = false;
    m_ready = m_busy = m_done = false;
    m_reset_event.notify(sc_core::SC_ZERO_TIME);
}
