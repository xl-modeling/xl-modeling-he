#include "sha1_fc.h"

#include <cstring>
#include <iostream>

namespace {

inline uint32_t rotl(uint32_t x, unsigned n) { return (x << n) | (x >> (32 - n)); }

void compress(uint32_t h[5], const uint8_t* block) {
    uint32_t w[80];
    for (int t = 0; t < 16; t++)
        w[t] = (uint32_t(block[4 * t]) << 24) | (uint32_t(block[4 * t + 1]) << 16) |
               (uint32_t(block[4 * t + 2]) << 8) | uint32_t(block[4 * t + 3]);
    for (int t = 16; t < 80; t++) w[t] = rotl(w[t - 3] ^ w[t - 8] ^ w[t - 14] ^ w[t - 16], 1);

    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
    for (int t = 0; t < 80; t++) {
        uint32_t f, k;
        if (t < 20)      { f = (b & c) | (~b & d);            k = 0x5A827999; }
        else if (t < 40) { f = b ^ c ^ d;                     k = 0x6ED9EBA1; }
        else if (t < 60) { f = (b & c) | (b & d) | (c & d);   k = 0x8F1BBCDC; }
        else             { f = b ^ c ^ d;                     k = 0xCA62C1D6; }
        uint32_t temp = rotl(a, 5) + f + e + k + w[t];
        e = d; d = c; c = rotl(b, 30); b = a; a = temp;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e;
}

} // namespace


Sha1Fc::Sha1Fc(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name)
    , target_socket("target_socket")
    , m_cfgs(cfgs)
    , m_buffer(cfgs.max_message_bytes, 0)
{
    reset();
    target_socket.register_b_transport(this, &Sha1Fc::b_transport);
    SC_THREAD(computation_thread);
}

Sha1Fc::Sha1Fc(sc_core::sc_module_name name, const std::string& config_file)
    : Sha1Fc(name, get_configs_from_json(config_file.c_str()))
{}


std::array<uint8_t, Sha1Fc::DIGEST_BYTES> Sha1Fc::sha1(const uint8_t* msg, size_t len) {
    uint32_t h[5] = {0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0};
    // 填充：0x80，补 0 至 56 mod 64，末尾 64 位大端消息比特长度
    std::vector<uint8_t> padded(padded_blocks(len) * 64, 0);
    if (len) std::memcpy(padded.data(), msg, len);
    padded[len] = 0x80;
    uint64_t bits = uint64_t(len) * 8;
    for (int i = 0; i < 8; i++) padded[padded.size() - 1 - i] = uint8_t(bits >> (8 * i));
    for (size_t off = 0; off < padded.size(); off += 64) compress(h, padded.data() + off);

    std::array<uint8_t, DIGEST_BYTES> out{};
    for (int i = 0; i < 5; i++)
        for (int b = 0; b < 4; b++) out[4 * i + b] = uint8_t(h[i] >> (24 - 8 * b));
    return out;
}


void Sha1Fc::b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay) {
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


bool Sha1Fc::write_reg(uint64_t addr, const unsigned char* data, unsigned len) {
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


bool Sha1Fc::read_reg(uint64_t addr, unsigned char* data, unsigned len) {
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


uint32_t Sha1Fc::status() const {
    if (m_error) return STATUS_ERROR;
    if (m_busy)  return STATUS_BUSY;
    if (m_done)  return STATUS_DONE;
    if (m_ready) return STATUS_READY;
    return STATUS_IDLE;
}


void Sha1Fc::computation_thread() {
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
        m_digest = sha1(msg.data(), msg.size());
        m_busy = false;
        m_done = true;
    }
}


void Sha1Fc::reset() {
    std::fill(m_buffer.begin(), m_buffer.end(), 0);
    m_digest.fill(0);
    m_msg_len = 0;
    m_blocks = 0;
    m_ready = m_busy = m_done = m_error = false;
    m_reset_event.notify(sc_core::SC_ZERO_TIME);
}
