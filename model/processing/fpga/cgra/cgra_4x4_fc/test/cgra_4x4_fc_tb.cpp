#include <filesystem>
#include "cgra_4x4_fc.h"

#include "utils/verification.h"

#include <tlm_utils/simple_initiator_socket.h>

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

// ============================================================
// cgra_4x4_fc 功能测试
//   0. 模型信息接口 name / version / latency / power / area，latency 与时钟周期一致
//   1. 状态与控制流程：IDLE -> READY -> BUSY -> DONE -> READY（改写配置）-> IDLE（RESET）
//   2. 手算小例子：MUL 与 ADD/SHR/MIN、32 位回绕、算术右移、CONST 与边界来源
//   3. 内核映射：向量加、4 抽头 FIR（numpy.convolve 闭式）、点积累加，逐字比对
//   4. 随机配置：Python 独立逐拍参考模型生成 24 组（含全 32 位随机数的回绕用例）
//   5. 时序：完成时刻 = 启动时刻 + (N + 4) × 2 ns，探测点前后 1 ps
//   6. 异常处理：非法 opcode/来源/保留位、RUN 越界、缓冲区越界、忙时重配置、RESET 中止、非法访问
// ============================================================

namespace {

using Cgra = Cgra4x4Fc;

struct Program {
    std::string name;
    uint32_t n = 0;
    std::array<uint32_t, 16> cfg{}, cst{};
    std::vector<uint32_t> in, out;
    int kref_row = -1;                       // >= 0 表示该用例附带 numpy 闭式期望
    std::vector<uint32_t> kref;
};

uint32_t parse_hex(const std::string& s) { return static_cast<uint32_t>(std::stoul(s, nullptr, 16)); }

// 读取参考向量文件（格式见 test/fixtures/gen_cgra_vectors.py）
bool load_programs(const std::string& path, std::vector<Program>& progs) {
    std::ifstream f(path);
    if (!f) return false;
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream is(line);
        std::string tag;
        is >> tag;
        if (tag == "CASE") {
            Program p;
            is >> p.name >> p.n;
            progs.push_back(p);
            continue;
        }
        if (progs.empty()) continue;
        Program& p = progs.back();
        std::string w;
        if (tag == "CFG" || tag == "CONST") {
            auto& dst = (tag == "CFG") ? p.cfg : p.cst;
            for (size_t i = 0; i < 16 && (is >> w); i++) dst[i] = parse_hex(w);
        } else if (tag == "IN" || tag == "OUT" || tag == "KREF") {
            if (tag == "KREF") {
                is >> p.kref_row;
            }
            auto& dst = (tag == "IN") ? p.in : (tag == "OUT") ? p.out : p.kref;
            while (is >> w) dst.push_back(parse_hex(w));
        }
    }
    return !progs.empty();
}

} // namespace


class Test_Initiator : public sc_core::sc_module {
public:
    tlm_utils::simple_initiator_socket<Test_Initiator> initiator_socket;
    size_t fail = 0;

    SC_HAS_PROCESS(Test_Initiator);
    Test_Initiator(sc_core::sc_module_name name, Cgra& dut, const std::vector<Program>& progs)
        : sc_module(name), initiator_socket("initiator_socket"), m_dut(dut), m_progs(progs) {
        SC_THREAD(run_test);
    }

private:
    Cgra& m_dut;
    std::vector<Program> m_progs;

    static constexpr uint32_t ST_IDLE  = Cgra::STATUS_IDLE;
    static constexpr uint32_t ST_READY = Cgra::STATUS_READY;
    static constexpr uint32_t ST_BUSY  = Cgra::STATUS_BUSY;
    static constexpr uint32_t ST_DONE  = Cgra::STATUS_DONE;
    static constexpr uint32_t ST_ERROR = Cgra::STATUS_ERROR;
    static constexpr auto OK   = tlm::TLM_OK_RESPONSE;
    static constexpr auto ERR  = tlm::TLM_ADDRESS_ERROR_RESPONSE;
    static constexpr auto GERR = tlm::TLM_GENERIC_ERROR_RESPONSE;

    tlm::tlm_response_status access(tlm::tlm_command cmd, uint64_t addr, unsigned char* data, unsigned len,
                                    unsigned char* byte_enable = nullptr) {
        tlm::tlm_generic_payload trans;
        trans.set_command(cmd);
        trans.set_address(addr);
        trans.set_data_ptr(data);
        trans.set_data_length(len);
        trans.set_streaming_width(len);
        trans.set_byte_enable_ptr(byte_enable);
        trans.set_dmi_allowed(false);
        trans.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
        sc_core::sc_time delay = sc_core::SC_ZERO_TIME;
        initiator_socket->b_transport(trans, delay);
        wait(delay);
        return trans.get_response_status();
    }
    tlm::tlm_response_status wr(uint64_t addr, uint32_t value) {
        return access(tlm::TLM_WRITE_COMMAND, addr, reinterpret_cast<unsigned char*>(&value), 4);
    }
    uint32_t rd(uint64_t addr) {
        uint32_t value = 0;
        access(tlm::TLM_READ_COMMAND, addr, reinterpret_cast<unsigned char*>(&value), 4);
        return value;
    }
    tlm::tlm_response_status wr_buf(uint64_t addr, const std::vector<uint8_t>& buf) {
        return access(tlm::TLM_WRITE_COMMAND, addr, const_cast<unsigned char*>(buf.data()),
                      static_cast<unsigned>(buf.size()));
    }
    tlm::tlm_response_status rd_buf(uint64_t addr, std::vector<uint8_t>& buf) {
        return access(tlm::TLM_READ_COMMAND, addr, buf.data(), static_cast<unsigned>(buf.size()));
    }
    static std::vector<uint8_t> words_to_bytes(const std::vector<uint32_t>& w) {
        std::vector<uint8_t> out(w.size() * 4);
        for (size_t i = 0; i < w.size(); i++)
            for (int b = 0; b < 4; b++) out[4 * i + b] = static_cast<uint8_t>(w[i] >> (8 * b));
        return out;
    }
    static std::vector<uint32_t> bytes_to_words(const std::vector<uint8_t>& b) {
        std::vector<uint32_t> out(b.size() / 4);
        for (size_t i = 0; i < out.size(); i++)
            for (int k = 0; k < 4; k++) out[i] |= static_cast<uint32_t>(b[4 * i + k]) << (8 * k);
        return out;
    }
    void wait_done() {
        while (rd(Cgra::REG_STATUS) == ST_BUSY) wait(1, sc_core::SC_NS);
    }
    void wait_until(sc_core::sc_time t) {
        if (t > sc_core::sc_time_stamp()) wait(t - sc_core::sc_time_stamp());
    }
    // 探测读：不推进仿真时间，用于验证精确的完成时刻
    uint32_t probe_status() {
        uint32_t value = 0;
        tlm::tlm_generic_payload trans;
        trans.set_command(tlm::TLM_READ_COMMAND);
        trans.set_address(Cgra::REG_STATUS);
        trans.set_data_ptr(reinterpret_cast<unsigned char*>(&value));
        trans.set_data_length(4);
        trans.set_streaming_width(4);
        trans.set_byte_enable_ptr(nullptr);
        trans.set_dmi_allowed(false);
        trans.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
        sc_core::sc_time delay = sc_core::SC_ZERO_TIME;
        initiator_socket->b_transport(trans, delay);
        return value;
    }

    // 写入完整程序（16 个配置字、16 个常数、N、输入流），启动并等待，读回 4N 个输出字
    std::vector<uint32_t> run_program(uint32_t n, const std::array<uint32_t, 16>& cfg,
                                      const std::array<uint32_t, 16>& cst, const std::vector<uint32_t>& in) {
        for (uint32_t pe = 0; pe < 16; pe++) wr(Cgra::REG_CFG + 4 * pe, cfg[pe]);
        for (uint32_t pe = 0; pe < 16; pe++) wr(Cgra::REG_CONST + 4 * pe, cst[pe]);
        wr(Cgra::REG_RUN_CYCLES, n);
        wr_buf(Cgra::BUF_IN, words_to_bytes(in));
        wr(Cgra::REG_CONTROL, Cgra::CONTROL_START);
        wait_done();
        std::vector<uint8_t> ob(16 * static_cast<size_t>(n));
        rd_buf(Cgra::BUF_OUT, ob);
        return bytes_to_words(ob);
    }
    static std::array<uint32_t, 16> nops() {
        std::array<uint32_t, 16> a{};
        a.fill(Cgra::encode(Cgra::OP_NOP, Cgra::SRC_N, Cgra::SRC_N));
        return a;
    }
    static std::string hex32(uint32_t v) {
        char buf[16];
        std::snprintf(buf, sizeof buf, "0x%08x", v);
        return buf;
    }
    void check_word(const char* what, uint32_t got, uint32_t exp) {
        check(what, static_cast<double>(got), static_cast<double>(exp), 0, hex32(exp).c_str(), fail, 40);
    }

    void run_test() {
        const auto& cfg = m_dut.get_configs();
        {
            info("模型信息接口");
            info((std::string("name: ") + m_dut.get_name() + ", category: " + cfg.category).c_str());
            check("version", m_dut.get_version(), 0.1, 0, "", fail);
            check("latency（每拍）", m_dut.get_latency(), 2.0, 0, "ns", fail);
            check("latency = 1 / f", 1.0e3 / cfg.clock_frequency_mhz, m_dut.get_latency(), 1e-9, "ns", fail);
            check("power", m_dut.get_power(), 60.0, 0, "mW", fail);
            check("area", m_dut.get_area(), 1.5, 0, "mm2", fail);
        }
        {
            info("状态与控制流程");
            check("复位后 STATUS = IDLE", rd(Cgra::REG_STATUS), ST_IDLE, 0, "", fail);
            check("未配置时 START -> 地址错误", wr(Cgra::REG_CONTROL, Cgra::CONTROL_START), ERR, 0, "", fail);
            wr(Cgra::REG_CFG + 0, Cgra::encode(Cgra::OP_ADD, Cgra::SRC_W, Cgra::SRC_CONST));
            check("写配置字后 STATUS = READY", rd(Cgra::REG_STATUS), ST_READY, 0, "", fail);
            check("N 未设置时 START -> 地址错误", wr(Cgra::REG_CONTROL, Cgra::CONTROL_START), ERR, 0, "", fail);
            wr(Cgra::REG_RUN_CYCLES, 4);
            wr(Cgra::REG_CONTROL, Cgra::CONTROL_START);
            check("启动后 STATUS = BUSY", rd(Cgra::REG_STATUS), ST_BUSY, 0, "", fail);
            wait_done();
            check("运行结束 STATUS = DONE", rd(Cgra::REG_STATUS), ST_DONE, 0, "", fail);
            wr(Cgra::REG_CFG + 4, Cgra::encode(Cgra::OP_PASS, Cgra::SRC_W, Cgra::SRC_N));
            check("DONE 后改写配置 -> READY", rd(Cgra::REG_STATUS), ST_READY, 0, "", fail);
            wr(Cgra::REG_CONTROL, Cgra::CONTROL_RESET);
            check("RESET 后 STATUS = IDLE", rd(Cgra::REG_STATUS), ST_IDLE, 0, "", fail);
            check("RESET 后配置字回到 NOP", rd(Cgra::REG_CFG + 0), 0, 0, "", fail);
            check("RESET 后 RUN_CYCLES = 0", rd(Cgra::REG_RUN_CYCLES), 0, 0, "", fail);
            check("RESET 后 CYCLES = 0", rd(Cgra::REG_CYCLES), 0, 0, "", fail);
        }
        {
            info("手算小例子：PE(0,0) 运算经 PASS 链到东侧第 0 行第 3 拍（N = 4，第 0 拍西侧第 0 行输入为待测值）");
            struct Hand { const char* name; uint32_t op; uint32_t konst; uint32_t in0; uint32_t expect; };
            const std::vector<Hand> hands = {
                {"MUL 1*3 -> 3", Cgra::OP_MUL, 3, 1, 3},
                {"MUL -2*3 -> -6", Cgra::OP_MUL, 3, 0xFFFFFFFEu, 0xFFFFFFFAu},
                {"ADD 0x7FFFFFFF+1 回绕 -> 0x80000000", Cgra::OP_ADD, 1, 0x7FFFFFFFu, 0x80000000u},
                {"SUB 0-1 -> 0xFFFFFFFF", Cgra::OP_SUB, 1, 0, 0xFFFFFFFFu},
                {"SHR -8 算术右移 1 -> -4", Cgra::OP_SHR, 1, 0xFFFFFFF8u, 0xFFFFFFFCu},
                {"SHL 1<<33 取移位 1 -> 2", Cgra::OP_SHL, 33, 1, 2},
                {"MUL 2^30*4 回绕 -> 0", Cgra::OP_MUL, 4, 0x40000000u, 0},
                {"MIN(-5, 3) -> -5", Cgra::OP_MIN, 3, 0xFFFFFFFBu, 0xFFFFFFFBu},
                {"MAX(-5, 3) -> 3", Cgra::OP_MAX, 3, 0xFFFFFFFBu, 3},
                {"XOR 0xF0 ^ 0x3C -> 0xCC", Cgra::OP_XOR, 0x3C, 0xF0, 0xCC},
            };
            for (const auto& h : hands) {
                auto c = nops();
                c[0] = Cgra::encode(h.op, Cgra::SRC_W, Cgra::SRC_CONST);
                c[1] = c[2] = c[3] = Cgra::encode(Cgra::OP_PASS, Cgra::SRC_W, Cgra::SRC_N);   // 东向传递 3 拍
                auto k = std::array<uint32_t, 16>{};
                k[0] = h.konst;
                std::vector<uint32_t> in(8 * 4, 0);
                in[0] = h.in0;                          // 第 0 拍西侧第 0 行
                const auto out = run_program(4, c, k, in);
                check_word(h.name, out[3 * 4 + 0], h.expect);
            }
        }
        {
            info("内核映射：向量加、4 抽头 FIR（numpy.convolve）、点积累加，与 numpy 闭式逐字比对");
            for (const auto& p : m_progs) {
                if (p.name.rfind("kernel_", 0) != 0) continue;
                const auto out = run_program(p.n, p.cfg, p.cst, p.in);
                size_t mis = 0;
                for (size_t i = 0; i < out.size(); i++)
                    if (out[i] != p.out[i]) mis++;
                check((p.name + " 全部输出字不一致数").c_str(), static_cast<double>(mis), 0, 0, "", fail, 28);
                if (p.kref_row >= 0) {
                    size_t kmis = 0;
                    for (uint32_t t = 0; t < p.n; t++)
                        if (out[t * 4 + p.kref_row] != p.kref[t]) kmis++;
                    check((p.name + " 对 numpy 闭式不一致数").c_str(), static_cast<double>(kmis), 0, 0, "", fail, 28);
                }
            }
        }
        {
            info("随机配置：Python 逐拍参考模型，24 组（含全 32 位随机数）");
            size_t n_pass = 0, n_rand = 0;
            for (const auto& p : m_progs) {
                if (p.name.rfind("rand_", 0) != 0) continue;
                n_rand++;
                const auto out = run_program(p.n, p.cfg, p.cst, p.in);
                size_t mis = 0;
                for (size_t i = 0; i < out.size(); i++)
                    if (out[i] != p.out[i]) mis++;
                if (mis == 0) n_pass++;
                check((p.name + " 不一致字数").c_str(), static_cast<double>(mis), 0, 0, "", fail, 28);
            }
            check("逐拍模型一致的随机用例数", static_cast<double>(n_pass), static_cast<double>(n_rand), 0, "", fail);
        }
        {
            info("时序：完成时刻 = 启动时刻 + (N + 4) × 2 ns，探测点前后 1 ps");
            const double period_ps = 1.0e6 / cfg.clock_frequency_mhz;
            const auto ps_time = [](double ps) { return sc_core::sc_time(ps, sc_core::SC_PS); };
            for (uint32_t n : {16u, 64u}) {
                auto c = nops();
                auto k = std::array<uint32_t, 16>{};
                std::vector<uint32_t> in(8 * n, 0);
                for (uint32_t pe = 0; pe < 16; pe++) wr(Cgra::REG_CFG + 4 * pe, c[pe]);
                for (uint32_t pe = 0; pe < 16; pe++) wr(Cgra::REG_CONST + 4 * pe, k[pe]);
                wr(Cgra::REG_RUN_CYCLES, n);
                wr_buf(Cgra::BUF_IN, words_to_bytes(in));
                const uint64_t total = Cgra::run_cycles(n, cfg.config_overhead_cycles);
                const std::string tag = "N=" + std::to_string(n) + " ";
                const sc_core::sc_time t0 = sc_core::sc_time_stamp();
                wr(Cgra::REG_CONTROL, Cgra::CONTROL_START);
                check((tag + "CYCLES 寄存器 = N + 4").c_str(), rd(Cgra::REG_CYCLES), static_cast<double>(total), 0, "拍", fail);
                const double done_ps = total * period_ps;
                wait_until(t0 + ps_time(done_ps - 1.0));
                check((tag + "完成前 1 ps 探测为 BUSY").c_str(), probe_status(), ST_BUSY, 0, "", fail);
                wait_until(t0 + ps_time(done_ps + 1.0));
                check((tag + "完成后 1 ps 探测为 DONE").c_str(), probe_status(), ST_DONE, 0, "", fail);
                check((tag + "完成时刻").c_str(), done_ps / 1000.0, 2.0 * total, 0, "ns", fail);
            }
        }
        {
            info("异常处理：非法配置字与参数（置 ERROR，直到 RESET）");
            wr(Cgra::REG_RUN_CYCLES, 4);
            check("非法 opcode 13 -> 地址错误", wr(Cgra::REG_CFG + 4, 13), ERR, 0, "", fail);
            check("非法 opcode 后 STATUS = ERROR", rd(Cgra::REG_STATUS), ST_ERROR, 0, "", fail);
            check("ERROR 下 START 被拒绝", wr(Cgra::REG_CONTROL, Cgra::CONTROL_START), ERR, 0, "", fail);
            wr(Cgra::REG_CONTROL, Cgra::CONTROL_RESET);
            check("RESET 清除 ERROR", rd(Cgra::REG_STATUS), ST_IDLE, 0, "", fail);
            check("非法来源 6 -> 地址错误", wr(Cgra::REG_CFG + 8, Cgra::OP_ADD | (6u << 4)), ERR, 0, "", fail);
            check("非法来源 6 -> ERROR", rd(Cgra::REG_STATUS), ST_ERROR, 0, "", fail);
            wr(Cgra::REG_CONTROL, Cgra::CONTROL_RESET);
            check("保留位非零 -> 地址错误", wr(Cgra::REG_CFG + 12, 0x400), ERR, 0, "", fail);
            check("保留位非零 -> ERROR", rd(Cgra::REG_STATUS), ST_ERROR, 0, "", fail);
            wr(Cgra::REG_CONTROL, Cgra::CONTROL_RESET);
            check("RUN_CYCLES = 0 -> 地址错误", wr(Cgra::REG_RUN_CYCLES, 0), ERR, 0, "", fail);
            check("RUN_CYCLES = 0 -> ERROR", rd(Cgra::REG_STATUS), ST_ERROR, 0, "", fail);
            wr(Cgra::REG_CONTROL, Cgra::CONTROL_RESET);
            check("RUN_CYCLES = 65 超限 -> 地址错误", wr(Cgra::REG_RUN_CYCLES, 65), ERR, 0, "", fail);
            check("RUN_CYCLES = 65 超限 -> ERROR", rd(Cgra::REG_STATUS), ST_ERROR, 0, "", fail);
            wr(Cgra::REG_CONTROL, Cgra::CONTROL_RESET);
            wr(Cgra::REG_RUN_CYCLES, 64);
            check("RUN_CYCLES = 64 合法 -> READY", rd(Cgra::REG_STATUS), ST_READY, 0, "", fail);

            info("异常处理：缓冲区越界、只读区与访问宽度");
            check("IN 写 2049 字节 -> 地址错误", wr_buf(Cgra::BUF_IN, std::vector<uint8_t>(2049, 0)), ERR, 0, "", fail);
            check("IN 偏移 2044 写 8 字节 -> 地址错误",
                  wr_buf(Cgra::BUF_IN + 2044, std::vector<uint8_t>(8, 0)), ERR, 0, "", fail);
            check("IN 写满 2048 字节 -> OK", wr_buf(Cgra::BUF_IN, std::vector<uint8_t>(2048, 0)), OK, 0, "", fail);
            check("写 OUT 窗口 -> 地址错误", wr_buf(Cgra::BUF_OUT, std::vector<uint8_t>(4, 0)), ERR, 0, "", fail);
            check("写 STATUS -> 地址错误", wr(Cgra::REG_STATUS, 1), ERR, 0, "", fail);
            check("写 CYCLES -> 地址错误", wr(Cgra::REG_CYCLES, 1), ERR, 0, "", fail);
            uint8_t b2[2] = {0, 0};
            check("寄存器 2 字节写 -> 地址错误", access(tlm::TLM_WRITE_COMMAND, Cgra::REG_CFG, b2, 2), ERR, 0, "", fail);
            check("未映射地址 0x0020 读 -> 地址错误", access(tlm::TLM_READ_COMMAND, 0x0020, b2, 2), ERR, 0, "", fail);
            check("未映射地址 0x0200 读 -> 地址错误", access(tlm::TLM_READ_COMMAND, 0x0200, b2, 2), ERR, 0, "", fail);
            uint32_t tmp = 0;
            unsigned char be[4] = {0xff, 0xff, 0xff, 0xff};
            check("字节使能非空 -> 通用错误", access(tlm::TLM_READ_COMMAND, Cgra::REG_STATUS,
                  reinterpret_cast<unsigned char*>(&tmp), 4, be), GERR, 0, "", fail);
            check("零长度访问 -> 通用错误", access(tlm::TLM_READ_COMMAND, Cgra::REG_STATUS,
                  reinterpret_cast<unsigned char*>(&tmp), 0), GERR, 0, "", fail);

            info("异常处理：忙时重配置、忙时访问、非 DONE 读输出与 RESET 中止");
            wr(Cgra::REG_CONTROL, Cgra::CONTROL_RESET);
            auto c = nops();
            c[0] = Cgra::encode(Cgra::OP_PASS, Cgra::SRC_W, Cgra::SRC_N);
            for (uint32_t pe = 0; pe < 16; pe++) wr(Cgra::REG_CFG + 4 * pe, c[pe]);
            wr(Cgra::REG_RUN_CYCLES, 64);
            std::vector<uint8_t> ob(16);
            check("READY 时读 OUT -> 地址错误", rd_buf(Cgra::BUF_OUT, ob), ERR, 0, "", fail);
            wr(Cgra::REG_CONTROL, Cgra::CONTROL_START);
            check("忙时 STATUS = BUSY", rd(Cgra::REG_STATUS), ST_BUSY, 0, "", fail);
            check("忙时再次 START -> 地址错误", wr(Cgra::REG_CONTROL, Cgra::CONTROL_START), ERR, 0, "", fail);
            check("忙时写 CFG -> 地址错误", wr(Cgra::REG_CFG + 0, 0), ERR, 0, "", fail);
            check("忙时写 CONST -> 地址错误", wr(Cgra::REG_CONST + 0, 1), ERR, 0, "", fail);
            check("忙时写 RUN_CYCLES -> 地址错误", wr(Cgra::REG_RUN_CYCLES, 8), ERR, 0, "", fail);
            check("忙时写 IN -> 地址错误", wr_buf(Cgra::BUF_IN, std::vector<uint8_t>(16, 0)), ERR, 0, "", fail);
            check("忙时读 IN -> 地址错误", rd_buf(Cgra::BUF_IN, ob), ERR, 0, "", fail);
            check("忙时读 OUT -> 地址错误", rd_buf(Cgra::BUF_OUT, ob), ERR, 0, "", fail);
            wait(20, sc_core::SC_NS);
            check("运行中途 STATUS 仍 = BUSY", rd(Cgra::REG_STATUS), ST_BUSY, 0, "", fail);
            wr(Cgra::REG_CONTROL, Cgra::CONTROL_RESET);
            check("运行中 RESET 后 STATUS = IDLE", rd(Cgra::REG_STATUS), ST_IDLE, 0, "", fail);
            wait(400, sc_core::SC_NS);
            check("中止运行不产生 DONE（再等 400 ns 仍 IDLE）", rd(Cgra::REG_STATUS), ST_IDLE, 0, "", fail);

            // 复位后重新运行手算例子，确认恢复正常
            auto c2 = nops();
            c2[0] = Cgra::encode(Cgra::OP_MUL, Cgra::SRC_W, Cgra::SRC_CONST);
            c2[1] = c2[2] = c2[3] = Cgra::encode(Cgra::OP_PASS, Cgra::SRC_W, Cgra::SRC_N);
            auto k2 = std::array<uint32_t, 16>{};
            k2[0] = 3;
            std::vector<uint32_t> in2(32, 0);
            in2[0] = 1;
            const auto out2 = run_program(4, c2, k2, in2);
            check_word("RESET 后重新运行 MUL 例子", out2[3 * 4 + 0], 3);
        }
        info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
    }
};


int sc_main(int argc, char* argv[]) {
    const auto test_dir = std::filesystem::path(__FILE__).parent_path();
    const std::string config_file = (argc > 1) ? argv[1]
        : (test_dir / "../json/cgra_4x4_fc.json").string();
    const std::string fixture = (argc > 2) ? argv[2]
        : (test_dir / "fixtures/cgra_4x4_fc_vectors.txt").string();

    std::vector<Program> progs;
    if (!load_programs(fixture, progs)) {
        std::cerr << "无法读取参考向量: " << fixture << std::endl;
        return 1;
    }

    Cgra dut("cgra_4x4_fc", config_file);
    Test_Initiator tb("Test_Initiator", dut, progs);
    tb.initiator_socket.bind(dut.target_socket);

    std::cout << "--- Simulation begin ---" << std::endl;
    sc_core::sc_start();
    std::cout << "--- Simulation finished at " << sc_core::sc_time_stamp() << " ---" << std::endl;
    return tb.fail == 0 ? 0 : 1;
}
