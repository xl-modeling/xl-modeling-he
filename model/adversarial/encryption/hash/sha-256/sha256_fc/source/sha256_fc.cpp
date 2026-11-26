#include "sha256_fc.h"

#include <cstring>
#include <iostream>

namespace {

constexpr uint32_t K[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};

inline uint32_t rotr(uint32_t x, unsigned n) { return (x >> n) | (x << (32 - n)); }

void compress(uint32_t h[8], const uint8_t* block) {
    uint32_t w[64];
    for (int t = 0; t < 16; t++)
        w[t] = (uint32_t(block[4 * t]) << 24) | (uint32_t(block[4 * t + 1]) << 16) |
               (uint32_t(block[4 * t + 2]) << 8) | uint32_t(block[4 * t + 3]);
    for (int t = 16; t < 64; t++) {
        uint32_t s0 = rotr(w[t - 15], 7) ^ rotr(w[t - 15], 18) ^ (w[t - 15] >> 3);
        uint32_t s1 = rotr(w[t - 2], 17) ^ rotr(w[t - 2], 19) ^ (w[t - 2] >> 10);
        w[t] = w[t - 16] + s0 + w[t - 7] + s1;
    }
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], k = h[7];
    for (int t = 0; t < 64; t++) {
        uint32_t t1 = k + (rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25)) + ((e & f) ^ (~e & g)) + K[t] + w[t];
        uint32_t t2 = (rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
        k = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += k;
}

} // namespace


Sha256Fc::Sha256Fc(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name)
    , target_socket("target_socket")
    , m_cfgs(cfgs)
    , m_buffer(cfgs.max_message_bytes, 0)
{
    reset();
    target_socket.register_b_transport(this, &Sha256Fc::b_transport);
    SC_THREAD(computation_thread);
}

Sha256Fc::Sha256Fc(sc_core::sc_module_name name, const std::string& config_file)
    : Sha256Fc(name, get_configs_from_json(config_file.c_str()))
{}


std::array<uint8_t, Sha256Fc::DIGEST_BYTES> Sha256Fc::sha256(const uint8_t* msg, size_t len) {
    uint32_t h[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                     0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    // 填充：0x80，补 0 至 56 mod 64，末尾 64 位大端消息比特长度
    std::vector<uint8_t> padded(padded_blocks(len) * 64, 0);
    if (len) std::memcpy(padded.data(), msg, len);
    padded[len] = 0x80;
    uint64_t bits = uint64_t(len) * 8;
    for (int i = 0; i < 8; i++) padded[padded.size() - 1 - i] = uint8_t(bits >> (8 * i));
    for (size_t off = 0; off < padded.size(); off += 64) compress(h, padded.data() + off);

    std::array<uint8_t, DIGEST_BYTES> out{};
    for (int i = 0; i < 8; i++)
        for (int b = 0; b < 4; b++) out[4 * i + b] = uint8_t(h[i] >> (24 - 8 * b));
    return out;
}


void Sha256Fc::b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay) {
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


bool Sha256Fc::write_reg(uint64_t addr, const unsigned char* data, unsigned len) {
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
            if (m_error) return true;           // 错误状态下启动无效，保持 ERROR
            m_ready = true;                     // 允许长度为 0 的消息直接启动
            m_start_event.notify(sc_core::SC_ZERO_TIME);
        }
        return true;
    case REG_MSG_LEN:
        if (m_busy) return false;
        m_msg_len = value;
        m_error = value > m_cfgs.max_message_bytes;
        m_ready = !m_error;
        m_done = false;
        return true;
    default:
        return false;
    }
}


bool Sha256Fc::read_reg(uint64_t addr, unsigned char* data, unsigned len) {
    if (addr >= REG_DIGEST && addr + len <= REG_DIGEST + DIGEST_BYTES) {
        if (!m_done) return false;              // 摘要未就绪
        std::memcpy(data, m_digest.data() + (addr - REG_DIGEST), len);
        return true;
    }
    if (len != 4) return false;
    uint32_t value = 0;
    switch (addr) {
    case REG_STATUS:  value = status(); break;
    case REG_MSG_LEN: value = m_msg_len; break;
    case REG_BLOCKS:  value = m_blocks; break;
    default: return false;
    }
    std::memcpy(data, &value, 4);
    return true;
}


uint32_t Sha256Fc::status() const {
    if (m_error) return STATUS_ERROR;
    if (m_busy)  return STATUS_BUSY;
    if (m_done)  return STATUS_DONE;
    if (m_ready) return STATUS_READY;
    return STATUS_IDLE;
}


void Sha256Fc::computation_thread() {
    while (true) {
        wait(m_start_event);
        if (m_error || !m_ready) continue;

        m_busy = true;
        m_ready = false;
        m_done = false;
        const std::vector<uint8_t> msg(m_buffer.begin(), m_buffer.begin() + m_msg_len);
        m_blocks = static_cast<uint32_t>(padded_blocks(msg.size()));

        // 按分组数计时；计算期间收到 RESET 则立即中止并丢弃结果
        wait(sc_core::sc_time(m_cfgs.latency_ns * m_blocks, sc_core::SC_NS), m_reset_event);
        if (!m_busy) continue;
        m_digest = sha256(msg.data(), msg.size());
        m_busy = false;
        m_done = true;
    }
}


void Sha256Fc::reset() {
    std::fill(m_buffer.begin(), m_buffer.end(), 0);
    m_digest.fill(0);
    m_msg_len = 0;
    m_blocks = 0;
    m_ready = m_busy = m_done = m_error = false;
    m_reset_event.notify(sc_core::SC_ZERO_TIME);
}
