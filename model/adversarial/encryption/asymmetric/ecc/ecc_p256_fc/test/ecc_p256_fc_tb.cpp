#include "ecc_p256_fc.h"

#include "fixtures/ecc_p256_vectors.h"
#include "utils/verification.h"

#include <tlm_utils/simple_initiator_socket.h>

#include <array>
#include <cstring>
#include <fstream>
#include <string>

// ============================================================
// ecc_p256_fc 功能测试
//   0. 模型信息接口 name / version / latency / power / area / category
//   1. 状态寄存器：IDLE -> READY -> BUSY -> DONE，RESET 复位，CYCLES 寄存器
//   2. 功能正确性：RFC 6979 A.2.5（PUBKEY / SIGN / VERIFY）、NIST CAVP KAS ECC CDH P-256（25 组）、
//                  python cryptography 随机向量（PUBKEY / ECDH / VERIFY / SIGN / POINT_CHECK）
//   3. 时序：完成时刻 = 启动时刻 + 周期数 / clock_frequency
//   4. 异常处理：参数错误置 ERROR、忙时非法访问、非法地址与宽度、计算中 RESET
// 期望值全部来自 test/fixtures（见 gen_ecc_vectors.py），不使用被测代码生成期望值。
// ============================================================

namespace {

using Ecc = EccP256Fc;
using Bytes = std::array<uint8_t, 32>;

constexpr const char* kPHex = "ffffffff00000001000000000000000000000000ffffffffffffffffffffffff";
constexpr const char* kNHex = "ffffffff00000000ffffffffffffffffbce6faada7179e84f3b9cac2fc632551";
constexpr const char* kGxHex = "6b17d1f2e12c4247f8bce6e563a440f277037d812deb33a0f4a13945d898c296";
constexpr const char* kGyHex = "4fe342e2fe1a7f9b8ee7eb4a7c0f9e162bce33576b315ececbb6406837bf51f5";
constexpr const char* kGyPlus1Hex = "4fe342e2fe1a7f9b8ee7eb4a7c0f9e162bce33576b315ececbb6406837bf51f6";
constexpr const char* kZeroHex = "0000000000000000000000000000000000000000000000000000000000000000";
constexpr const char* kOneHex = "0000000000000000000000000000000000000000000000000000000000000001";

Bytes bytes_of(const char* hex) {
    Bytes out{};
    for (size_t i = 0; i < 32; i++)
        out[i] = static_cast<uint8_t>(std::stoul(std::string(hex + 2 * i, 2), nullptr, 16));
    return out;
}

std::string hex_of(const Bytes& b) {
    static const char* d = "0123456789abcdef";
    std::string s;
    for (uint8_t c : b) { s += d[c >> 4]; s += d[c & 15]; }
    return s;
}

Bytes flip(Bytes b, size_t idx, uint8_t mask) {
    b[idx] ^= mask;
    return b;
}

}  // namespace


class Test_Initiator : public sc_core::sc_module {
public:
    tlm_utils::simple_initiator_socket<Test_Initiator> initiator_socket;
    size_t fail = 0;

    SC_HAS_PROCESS(Test_Initiator);
    Test_Initiator(sc_core::sc_module_name name, Ecc& dut)
        : sc_module(name), initiator_socket("initiator_socket"), m_dut(dut) {
        SC_THREAD(run_test);
    }

private:
    Ecc& m_dut;
    sc_core::sc_time m_t0;

    tlm::tlm_response_status access(tlm::tlm_command cmd, uint32_t addr, unsigned char* data, unsigned len) {
        tlm::tlm_generic_payload trans;
        trans.set_command(cmd);
        trans.set_address(addr);
        trans.set_data_ptr(data);
        trans.set_data_length(len);
        trans.set_streaming_width(len);
        trans.set_byte_enable_ptr(nullptr);
        trans.set_dmi_allowed(false);
        trans.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
        sc_core::sc_time delay = sc_core::SC_ZERO_TIME;
        initiator_socket->b_transport(trans, delay);
        wait(delay);
        return trans.get_response_status();
    }
    tlm::tlm_response_status write_reg(uint32_t addr, uint32_t value) {
        return access(tlm::TLM_WRITE_COMMAND, addr, reinterpret_cast<unsigned char*>(&value), 4);
    }
    uint32_t read_reg(uint32_t addr) {
        uint32_t value = 0;
        access(tlm::TLM_READ_COMMAND, addr, reinterpret_cast<unsigned char*>(&value), 4);
        return value;
    }
    tlm::tlm_response_status put(uint32_t addr, const Bytes& b) {
        Bytes tmp = b;
        return access(tlm::TLM_WRITE_COMMAND, addr, tmp.data(), 32);
    }
    Bytes get(uint32_t addr) {
        Bytes out{};
        access(tlm::TLM_READ_COMMAND, addr, out.data(), 32);
        return out;
    }

    // 装载操作码并启动；m_t0 记录启动时刻
    void start(uint32_t opcode) {
        write_reg(Ecc::REG_OPCODE, opcode);
        m_t0 = sc_core::sc_time_stamp();
        write_reg(Ecc::REG_CONTROL, Ecc::CONTROL_START);
    }
    // 轮询直到 STATUS 不再为 BUSY，返回启动到采样完成的耗时 (ns)，采样间隔约 15 ns
    double wait_done() {
        while (true) {
            const sc_core::sc_time ts = sc_core::sc_time_stamp();
            if (read_reg(Ecc::REG_STATUS) != Ecc::STATUS_BUSY) return (ts - m_t0).to_seconds() * 1e9;
            wait(10, sc_core::SC_NS);
        }
    }

    void check_text(const std::string& what, const std::string& got, const std::string& exp) {
        const bool ok = got == exp;
        fmt::println("{} {}  {} {}{}", fmt::styled(ok ? "[PASS]" : "[FAIL]", fmt::fg(ok ? fmt::color::green : fmt::color::red)),
                     sc_core::sc_time_stamp().to_string(), what, got, ok ? "" : " (expect " + exp + ")");
        if (!ok) ++fail;
    }

    void chk(const std::string& what, double got, double exp, double tol, const char* unit, size_t& fail_counter) {
        check(what.c_str(), got, exp, tol, unit, fail_counter);
    }

    // 运行 VERIFY 并返回 RESULT（操作数须已写入）
    uint32_t verify_result(const Bytes& qx, const Bytes& qy, const Bytes& e, const Bytes& r, const Bytes& s) {
        put(Ecc::WIN_QX, qx);
        put(Ecc::WIN_QY, qy);
        put(Ecc::WIN_E, e);
        put(Ecc::WIN_R, r);
        put(Ecc::WIN_S, s);
        start(Ecc::OP_VERIFY);
        wait_done();
        return read_reg(Ecc::REG_RESULT);
    }

    void run_test() {
        const auto& cfg = m_dut.get_configs();
        const double period_ns = 1000.0 / cfg.clock_frequency_mhz;
        std::ofstream rec("model_sig_records.txt");   // 模型签名导出，供 check_model_signatures.py 独立验签
        const auto& rfc = ecc_vec::kRfc6979;

        {
            info("模型信息接口");
            info((std::string("name: ") + m_dut.get_name() + ", category: " + cfg.category).c_str());
            check_text("category", cfg.category, "对抗-加解密");
            check("version", m_dut.get_version(), 0.1, 0, "", fail);
            check("latency（单次标量乘 PUBKEY）", m_dut.get_latency(), 300000.0, 0, "ns", fail);
            check("latency = cycles_pubkey / f", cfg.cycles_pubkey * 1e3 / cfg.clock_frequency_mhz, m_dut.get_latency(), 1e-6, "ns", fail);
            check("power", m_dut.get_power(), 12.0, 0, "mW", fail);
            check("area", m_dut.get_area(), 0.5, 0, "mm2", fail);
        }
        {
            info("状态寄存器：IDLE -> READY -> BUSY -> DONE");
            write_reg(Ecc::REG_CONTROL, Ecc::CONTROL_RESET);
            check("复位后 STATUS = IDLE", read_reg(Ecc::REG_STATUS), Ecc::STATUS_IDLE, 0, "", fail);
            write_reg(Ecc::REG_OPCODE, Ecc::OP_PUBKEY);
            check("装载 OPCODE 后 STATUS = READY", read_reg(Ecc::REG_STATUS), Ecc::STATUS_READY, 0, "", fail);
            put(Ecc::WIN_D, bytes_of(rfc[0].d));
            check("写入 d 后 STATUS 仍为 READY", read_reg(Ecc::REG_STATUS), Ecc::STATUS_READY, 0, "", fail);
            start(Ecc::OP_PUBKEY);
            check("启动后 STATUS = BUSY", read_reg(Ecc::REG_STATUS), Ecc::STATUS_BUSY, 0, "", fail);
            wait_done();
            check("完成后 STATUS = DONE", read_reg(Ecc::REG_STATUS), Ecc::STATUS_DONE, 0, "", fail);
            check("CYCLES = cycles_pubkey", read_reg(Ecc::REG_CYCLES), cfg.cycles_pubkey, 0, "", fail);
            write_reg(Ecc::REG_CONTROL, Ecc::CONTROL_RESET);
            check("RESET 后 STATUS = IDLE", read_reg(Ecc::REG_STATUS), Ecc::STATUS_IDLE, 0, "", fail);
        }
        {
            info("RFC 6979 A.2.5（P-256，SHA-256）：PUBKEY、SIGN、VERIFY");
            for (const auto& v : rfc) {
                const std::string tag = std::string("[") + v.name + "]";
                put(Ecc::WIN_D, bytes_of(v.d));
                start(Ecc::OP_PUBKEY);
                wait_done();
                check_text("PUBKEY Q " + tag, hex_of(get(Ecc::WIN_OUT_X)) + hex_of(get(Ecc::WIN_OUT_Y)), std::string(v.qx) + v.qy);

                put(Ecc::WIN_K, bytes_of(v.k));
                put(Ecc::WIN_E, bytes_of(v.e));
                start(Ecc::OP_SIGN);
                wait_done();
                const std::string r_hex = hex_of(get(Ecc::WIN_OUT_R));
                const std::string s_hex = hex_of(get(Ecc::WIN_OUT_S));
                check_text("SIGN r " + tag, r_hex, v.r);
                check_text("SIGN s " + tag, s_hex, v.s);
                rec << v.name << ' ' << v.qx << ' ' << v.qy << ' ' << v.e << ' ' << r_hex << ' ' << s_hex << '\n';

                const Bytes qx = bytes_of(v.qx), qy = bytes_of(v.qy), e = bytes_of(v.e);
                const Bytes r = bytes_of(v.r), s = bytes_of(v.s);
                chk("VERIFY 有效签名 RESULT = 1 " + tag, verify_result(qx, qy, e, r, s), 1, 0, "", fail);
                chk("篡改 e 后 RESULT = 0 " + tag, verify_result(qx, qy, flip(e, 31, 0x01), r, s), 0, 0, "", fail);
                chk("篡改 r 后 RESULT = 0 " + tag, verify_result(qx, qy, e, flip(r, 31, 0x01), s), 0, 0, "", fail);
                chk("篡改 s 后 RESULT = 0 " + tag, verify_result(qx, qy, e, r, flip(s, 31, 0x02)), 0, 0, "", fail);
            }
        }
        {
            info("NIST CAVP KAS ECC CDH（P-256，25 组）：PUBKEY 派生 QIUT，ECDH 求 ZIUT");
            for (const auto& v : ecc_vec::kCavpCdh) {
                const std::string tag = "COUNT " + std::to_string(v.count);
                put(Ecc::WIN_D, bytes_of(v.d));
                start(Ecc::OP_PUBKEY);
                wait_done();
                const std::string q_hex = hex_of(get(Ecc::WIN_OUT_X)) + hex_of(get(Ecc::WIN_OUT_Y));
                check_text(tag + " PUBKEY Q", q_hex, std::string(v.qiut_x) + v.qiut_y);
                put(Ecc::WIN_QX, bytes_of(v.qcavs_x));
                put(Ecc::WIN_QY, bytes_of(v.qcavs_y));
                start(Ecc::OP_ECDH);
                wait_done();
                check_text(tag + " ECDH Z.x", hex_of(get(Ecc::WIN_OUT_X)), v.z_x);
            }
        }
        {
            info("python cryptography 随机向量：PUBKEY 与 ECDH");
            for (const auto& v : ecc_vec::kPubkey) {
                put(Ecc::WIN_D, bytes_of(v.d));
                start(Ecc::OP_PUBKEY);
                wait_done();
                check_text(std::string("PUBKEY Q ") + v.name, hex_of(get(Ecc::WIN_OUT_X)) + hex_of(get(Ecc::WIN_OUT_Y)),
                           std::string(v.qx) + v.qy);
            }
            for (const auto& v : ecc_vec::kEcdh) {
                put(Ecc::WIN_D, bytes_of(v.d));
                put(Ecc::WIN_QX, bytes_of(v.peer_x));
                put(Ecc::WIN_QY, bytes_of(v.peer_y));
                start(Ecc::OP_ECDH);
                wait_done();
                check_text(std::string("ECDH Z.x ") + v.name, hex_of(get(Ecc::WIN_OUT_X)), v.z_x);
            }
        }
        {
            info("VERIFY：python cryptography 签名的有效性与篡改检测");
            for (const auto& v : ecc_vec::kVerify) {
                const Bytes qx = bytes_of(v.qx), qy = bytes_of(v.qy), e = bytes_of(v.e);
                const Bytes r = bytes_of(v.r), s = bytes_of(v.s);
                chk(std::string("VERIFY 有效 RESULT = 1 ") + v.name, verify_result(qx, qy, e, r, s), 1, 0, "", fail);
                chk(std::string("篡改 e 后 RESULT = 0 ") + v.name, verify_result(qx, qy, flip(e, 31, 0x01), r, s), 0, 0, "", fail);
                chk(std::string("篡改 s 后 RESULT = 0 ") + v.name, verify_result(qx, qy, e, r, flip(s, 31, 0x02)), 0, 0, "", fail);
            }
        }
        {
            info("SIGN：指定 k，r、s 与 python 大整数公式一致，模型签名导出供独立验签");
            for (const auto& v : ecc_vec::kSign) {
                put(Ecc::WIN_D, bytes_of(v.d));
                put(Ecc::WIN_K, bytes_of(v.k));
                put(Ecc::WIN_E, bytes_of(v.e));
                start(Ecc::OP_SIGN);
                wait_done();
                const std::string r_hex = hex_of(get(Ecc::WIN_OUT_R));
                const std::string s_hex = hex_of(get(Ecc::WIN_OUT_S));
                check_text(std::string("SIGN r ") + v.name, r_hex, v.r);
                check_text(std::string("SIGN s ") + v.name, s_hex, v.s);
                rec << v.name << ' ' << v.qx << ' ' << v.qy << ' ' << v.e << ' ' << r_hex << ' ' << s_hex << '\n';
            }
        }
        {
            info("POINT_CHECK：曲线点校验（结果写入 RESULT）");
            for (const auto& v : ecc_vec::kPoint) {
                put(Ecc::WIN_QX, bytes_of(v.x));
                put(Ecc::WIN_QY, bytes_of(v.y));
                start(Ecc::OP_POINT_CHECK);
                wait_done();
                chk(std::string("POINT_CHECK ") + v.name, read_reg(Ecc::REG_RESULT), v.on_curve ? 1 : 0, 0, "", fail);
            }
        }
        {
            info("时序：完成时刻 = 启动时刻 + 周期数 / f（采样粒度约 15 ns）");
            put(Ecc::WIN_D, bytes_of(rfc[0].d));
            start(Ecc::OP_PUBKEY);
            check("PUBKEY 耗时", wait_done(), cfg.cycles_pubkey * period_ns, 16.0, "ns", fail);
            put(Ecc::WIN_QX, bytes_of(ecc_vec::kEcdh[0].peer_x));
            put(Ecc::WIN_QY, bytes_of(ecc_vec::kEcdh[0].peer_y));
            start(Ecc::OP_ECDH);
            check("ECDH 耗时", wait_done(), cfg.cycles_ecdh * period_ns, 16.0, "ns", fail);
            put(Ecc::WIN_D, bytes_of(ecc_vec::kSign[0].d));
            put(Ecc::WIN_K, bytes_of(ecc_vec::kSign[0].k));
            put(Ecc::WIN_E, bytes_of(ecc_vec::kSign[0].e));
            start(Ecc::OP_SIGN);
            check("SIGN 耗时", wait_done(), cfg.cycles_sign * period_ns, 16.0, "ns", fail);
            const auto& vf = ecc_vec::kVerify[0];
            put(Ecc::WIN_QX, bytes_of(vf.qx));
            put(Ecc::WIN_QY, bytes_of(vf.qy));
            put(Ecc::WIN_E, bytes_of(vf.e));
            put(Ecc::WIN_R, bytes_of(vf.r));
            put(Ecc::WIN_S, bytes_of(vf.s));
            start(Ecc::OP_VERIFY);
            check("VERIFY 耗时", wait_done(), cfg.cycles_verify * period_ns, 16.0, "ns", fail);
            start(Ecc::OP_POINT_CHECK);
            check("POINT_CHECK 耗时", wait_done(), cfg.cycles_point_check * period_ns, 16.0, "ns", fail);
        }
        {
            info("异常处理：参数错误置 ERROR（启动时检查，不占用计算时间）");
            const Bytes zero = bytes_of(kZeroHex), n_bytes = bytes_of(kNHex), d_ok = bytes_of(rfc[0].d);
            const Bytes gx = bytes_of(kGxHex), gy = bytes_of(kGyHex);
            auto expect_error = [&](const std::string& what, uint32_t opcode) {
                write_reg(Ecc::REG_OPCODE, opcode);
                write_reg(Ecc::REG_CONTROL, Ecc::CONTROL_START);
                check(what.c_str(), read_reg(Ecc::REG_STATUS), Ecc::STATUS_ERROR, 0, "", fail);
            };
            put(Ecc::WIN_D, zero);
            expect_error("d = 0 -> ERROR", Ecc::OP_PUBKEY);
            put(Ecc::WIN_D, n_bytes);
            expect_error("d = n -> ERROR", Ecc::OP_PUBKEY);
            put(Ecc::WIN_D, d_ok);
            put(Ecc::WIN_QX, gx);
            put(Ecc::WIN_QY, bytes_of(kGyPlus1Hex));
            expect_error("ECDH 对端点不在曲线上 -> ERROR", Ecc::OP_ECDH);
            put(Ecc::WIN_QX, zero);
            put(Ecc::WIN_QY, zero);
            expect_error("ECDH 对端为无穷远点（0,0）-> ERROR", Ecc::OP_ECDH);
            put(Ecc::WIN_QX, bytes_of(kPHex));
            put(Ecc::WIN_QY, gy);
            expect_error("ECDH 对端 x >= p -> ERROR", Ecc::OP_ECDH);
            put(Ecc::WIN_E, bytes_of(ecc_vec::kSign[0].e));
            put(Ecc::WIN_K, zero);
            expect_error("SIGN k = 0 -> ERROR", Ecc::OP_SIGN);
            put(Ecc::WIN_K, n_bytes);
            expect_error("SIGN k = n -> ERROR", Ecc::OP_SIGN);
            put(Ecc::WIN_QX, zero);
            put(Ecc::WIN_QY, zero);
            expect_error("VERIFY 公钥为无穷远点 -> ERROR", Ecc::OP_VERIFY);
            expect_error("非法操作码 7 -> ERROR", 7);
            write_reg(Ecc::REG_CONTROL, Ecc::CONTROL_START);
            check("ERROR 下启动无效，STATUS 保持 ERROR", read_reg(Ecc::REG_STATUS), Ecc::STATUS_ERROR, 0, "", fail);
            write_reg(Ecc::REG_OPCODE, Ecc::OP_PUBKEY);
            check("写 OPCODE 清除 ERROR -> READY", read_reg(Ecc::REG_STATUS), Ecc::STATUS_READY, 0, "", fail);
            put(Ecc::WIN_QX, zero);
            put(Ecc::WIN_QY, zero);
            start(Ecc::OP_POINT_CHECK);
            wait_done();
            check("POINT_CHECK（0,0）不是参数错误，STATUS = DONE", read_reg(Ecc::REG_STATUS), Ecc::STATUS_DONE, 0, "", fail);
            check("POINT_CHECK（0,0）RESULT = 0", read_reg(Ecc::REG_RESULT), 0, 0, "", fail);
        }
        {
            info("忙时访问：启动、写操作数、写 OPCODE 均返回地址错误；窗口访问限制");
            put(Ecc::WIN_D, bytes_of(rfc[0].d));
            start(Ecc::OP_PUBKEY);
            check("忙时 STATUS = BUSY", read_reg(Ecc::REG_STATUS), Ecc::STATUS_BUSY, 0, "", fail);
            check("忙时再次启动 -> 地址错误", write_reg(Ecc::REG_CONTROL, Ecc::CONTROL_START), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("忙时写 d -> 地址错误", put(Ecc::WIN_D, bytes_of(kOneHex)), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("忙时写 OPCODE -> 地址错误", write_reg(Ecc::REG_OPCODE, Ecc::OP_SIGN), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            Bytes buf{};
            check("结果未就绪读 OUT_X -> 地址错误", access(tlm::TLM_READ_COMMAND, Ecc::WIN_OUT_X, buf.data(), 32),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("操作数窗口只写：读 d -> 地址错误", access(tlm::TLM_READ_COMMAND, Ecc::WIN_D, buf.data(), 32),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            wait(100, sc_core::SC_US);
            write_reg(Ecc::REG_CONTROL, Ecc::CONTROL_RESET);
            check("计算中途 RESET -> STATUS = IDLE", read_reg(Ecc::REG_STATUS), Ecc::STATUS_IDLE, 0, "", fail);
            wait(sc_core::sc_time(cfg.cycles_pubkey * period_ns + 1000.0, sc_core::SC_NS));
            check("原计算完成时刻之后仍为 IDLE（已中止）", read_reg(Ecc::REG_STATUS), Ecc::STATUS_IDLE, 0, "", fail);
            check("中止后 CYCLES 清零", read_reg(Ecc::REG_CYCLES), 0, 0, "", fail);
            put(Ecc::WIN_D, bytes_of(kOneHex));
            start(Ecc::OP_PUBKEY);
            wait_done();
            check_text("RESET 后重新计算 d = 1 得 G", hex_of(get(Ecc::WIN_OUT_X)) + hex_of(get(Ecc::WIN_OUT_Y)),
                       std::string(kGxHex) + kGyHex);
        }
        {
            info("非法访问：非法地址、4 字节寄存器的非 4 字节访问、跨窗口写");
            check("非法地址 0x0020 -> 地址错误", write_reg(0x0020, 1), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            unsigned char one = 0;
            check("STATUS 用 1 字节读 -> 地址错误", access(tlm::TLM_READ_COMMAND, Ecc::REG_STATUS, &one, 1),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            unsigned char buf16[16] = {};
            check("跨窗口写（off + len > 32）-> 地址错误", access(tlm::TLM_WRITE_COMMAND, Ecc::WIN_D + 24, buf16, 16),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
        }
        info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
    }
};


int sc_main(int argc, char* argv[]) {
    const std::string config_file = (argc > 1) ? argv[1] : "../../json/ecc_p256_fc.json";

    Ecc dut("ecc_p256_fc", config_file);
    Test_Initiator tb("Test_Initiator", dut);
    tb.initiator_socket.bind(dut.target_socket);

    std::cout << "--- Simulation begin ---" << std::endl;
    sc_core::sc_start();
    std::cout << "--- Simulation finished at " << sc_core::sc_time_stamp() << " ---" << std::endl;
    return tb.fail == 0 ? 0 : 1;
}
