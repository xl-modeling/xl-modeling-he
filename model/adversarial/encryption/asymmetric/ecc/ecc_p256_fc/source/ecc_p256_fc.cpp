#include "ecc_p256_fc.h"

#include "p256_arith.h"

#include <cstring>

namespace {

// 操作数是否满足 0 < v < n
bool in_order_range(const p256::U256& v) {
    return !p256::is_zero(v) && p256::compare(v, p256::order_n().value()) < 0;
}

}  // namespace


EccP256Fc::EccP256Fc(sc_core::sc_module_name name, const configs& cfgs)
    : sc_module(name)
    , target_socket("target_socket")
    , m_cfgs(cfgs)
{
    m_period_ns = 1000.0 / m_cfgs.clock_frequency_mhz;
    reset();
    target_socket.register_b_transport(this, &EccP256Fc::b_transport);
    SC_THREAD(computation_thread);
}

EccP256Fc::EccP256Fc(sc_core::sc_module_name name, const std::string& config_file)
    : EccP256Fc(name, get_configs_from_json(config_file.c_str()))
{}


void EccP256Fc::b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay) {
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


bool EccP256Fc::write_reg(uint64_t addr, const unsigned char* data, unsigned len) {
    if (addr >= WIN_D && addr < WIN_D + IN_COUNT * OPERAND_BYTES) {
        if (m_busy) return false;
        const uint64_t rel = addr - WIN_D;
        const uint64_t off = rel % OPERAND_BYTES;
        if (off + len > OPERAND_BYTES) return false;
        std::memcpy(m_in[rel / OPERAND_BYTES].data() + off, data, len);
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
            if (m_busy) return false;                  // 计算中拒绝再次启动
            if (m_error || !m_ready) return true;      // 未装载操作码或错误状态下启动无效
            if (!check_operands()) {
                m_done = false;
                m_error = true;                        // 参数错误：不占用计算时间
                return true;
            }
            start_operation();
        }
        return true;
    case REG_OPCODE:
        if (m_busy) return false;
        m_opcode = value;
        m_ready = true;
        m_done = false;
        m_error = false;
        return true;
    default:
        return false;
    }
}


bool EccP256Fc::read_reg(uint64_t addr, unsigned char* data, unsigned len) {
    if (addr >= WIN_OUT_X && addr < WIN_OUT_X + OUT_COUNT * OPERAND_BYTES) {
        if (!m_done) return false;                     // 结果未就绪
        const uint64_t rel = addr - WIN_OUT_X;
        const uint64_t off = rel % OPERAND_BYTES;
        if (off + len > OPERAND_BYTES) return false;
        std::memcpy(data, m_out[rel / OPERAND_BYTES].data() + off, len);
        return true;
    }
    if (len != 4) return false;
    uint32_t value = 0;
    switch (addr) {
    case REG_STATUS: value = status(); break;
    case REG_OPCODE: value = m_opcode; break;
    case REG_RESULT: value = m_result; break;
    case REG_CYCLES: value = m_cycles; break;
    default: return false;                             // 操作数窗口只写
    }
    std::memcpy(data, &value, 4);
    return true;
}


uint32_t EccP256Fc::status() const {
    if (m_error) return STATUS_ERROR;
    if (m_busy)  return STATUS_BUSY;
    if (m_done)  return STATUS_DONE;
    if (m_ready) return STATUS_READY;
    return STATUS_IDLE;
}


unsigned EccP256Fc::cycles_of(uint32_t opcode) const {
    switch (opcode) {
    case OP_PUBKEY:      return m_cfgs.cycles_pubkey;
    case OP_ECDH:        return m_cfgs.cycles_ecdh;
    case OP_SIGN:        return m_cfgs.cycles_sign;
    case OP_VERIFY:      return m_cfgs.cycles_verify;
    case OP_POINT_CHECK: return m_cfgs.cycles_point_check;
    default:             return 0;
    }
}


bool EccP256Fc::operand_in_range(unsigned idx) const {
    return in_order_range(p256::from_be(m_in[idx].data()));
}


bool EccP256Fc::check_operands() const {
    auto point_ok = [this]() {
        return p256::is_valid_point(p256::from_be(m_in[IN_QX].data()), p256::from_be(m_in[IN_QY].data()));
    };
    switch (m_opcode) {
    case OP_PUBKEY:      return operand_in_range(IN_D);
    case OP_ECDH:        return operand_in_range(IN_D) && point_ok();
    case OP_SIGN:        return operand_in_range(IN_D) && operand_in_range(IN_K);
    case OP_VERIFY:      return point_ok();
    case OP_POINT_CHECK: return true;                  // 校验本身的结果写入 RESULT，不是参数错误
    default:             return false;                 // 非法操作码
    }
}


void EccP256Fc::start_operation() {
    for (auto& w : m_out) w.fill(0);
    m_result = 0;
    m_done = false;
    m_busy = true;
    m_cycles = cycles_of(m_opcode);
    ++m_job;
    m_start_event.notify(sc_core::SC_ZERO_TIME);
}


bool EccP256Fc::execute() {
    using namespace p256;
    const Modulus& n = order_n();
    const U256 d = from_be(m_in[IN_D].data());
    const U256 k = from_be(m_in[IN_K].data());
    const U256 e = from_be(m_in[IN_E].data());
    const U256 qx = from_be(m_in[IN_QX].data());
    const U256 qy = from_be(m_in[IN_QY].data());
    const Affine peer{qx, qy, false};

    switch (m_opcode) {
    case OP_PUBKEY: {
        const Affine q = scalar_mul_base(d);
        to_be(q.x, m_out[OUT_X].data());
        to_be(q.y, m_out[OUT_Y].data());
        return true;
    }
    case OP_ECDH:
        to_be(scalar_mul(d, peer).x, m_out[OUT_X].data());
        return true;
    case OP_SIGN: {
        // r = (k·G).x mod n，s = k^-1 (e + r·d) mod n
        const U256 r = n.reduce_small(scalar_mul_base(k).x);
        const U256 s = n.mul(n.inv(k), n.add(n.reduce_small(e), n.mul(r, d)));
        if (is_zero(r) || is_zero(s)) return false;
        to_be(r, m_out[OUT_R].data());
        to_be(s, m_out[OUT_S].data());
        return true;
    }
    case OP_VERIFY: {
        // w = s^-1，u1 = e·w，u2 = r·w，X = u1·G + u2·Q，有效当且仅当 X.x mod n == r
        const U256 r = from_be(m_in[IN_R].data());
        const U256 s = from_be(m_in[IN_S].data());
        bool ok = false;
        if (in_order_range(r) && in_order_range(s)) {
            const U256 w = n.inv(s);
            const U256 u1 = n.mul(n.reduce_small(e), w);
            const U256 u2 = n.mul(r, w);
            const Affine x = point_add(scalar_mul_base(u1), scalar_mul(u2, peer));
            ok = !x.infinity && compare(n.reduce_small(x.x), r) == 0;
        }
        m_result = ok ? 1 : 0;
        return true;
    }
    case OP_POINT_CHECK:
        m_result = is_valid_point(qx, qy) ? 1 : 0;
        return true;
    default:
        return false;
    }
}


// 计算线程：START 后等待 cycles / f，期间 RESET 会递增 m_job 并中止本次运算。
// 运算结束时若 m_job 未变化才写入结果；RESET 后又立即启动的情况由外层 while (m_busy) 重新处理。
void EccP256Fc::computation_thread() {
    while (true) {
        wait(m_start_event);
        while (m_busy) {
            const uint64_t job = m_job;
            wait(sc_core::sc_time(m_cycles * m_period_ns, sc_core::SC_NS), m_reset_event);
            if (job != m_job) continue;
            const bool ok = execute();
            m_busy = false;
            m_done = ok;
            m_error = !ok;
        }
    }
}


void EccP256Fc::reset() {
    ++m_job;
    for (auto& w : m_in) w.fill(0);
    for (auto& w : m_out) w.fill(0);
    m_opcode = 0;
    m_result = 0;
    m_cycles = 0;
    m_ready = m_busy = m_done = m_error = false;
    m_reset_event.notify(sc_core::SC_ZERO_TIME);
}
