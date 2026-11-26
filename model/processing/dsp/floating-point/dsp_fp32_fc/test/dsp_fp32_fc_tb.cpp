#include <filesystem>
#include "dsp_fp32_fc.h"

#include "utils/verification.h"

#include <tlm_utils/simple_initiator_socket.h>

#include <cmath>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

// ============================================================
// dsp_fp32_fc 功能测试
//   0. 模型信息接口 name / version / latency / power / area
//   1. 状态寄存器：IDLE -> READY -> BUSY -> DONE，点积 [1,2,3]·[4,5,6] = 32
//   2. 手算小例子：单位冲激 FIR 等于系数；FFT 冲激与 FFT->IFFT 往返逐位相等
//   3. numpy float32 参考向量：FIR / DOT / VADD / VMUL / SCALE / FFT / IFFT，以及 FFT->IFFT 往返
//      （逐点误差与容差之比 <= 1，容差依据见 gen_dsp_vectors.py 文件头）
//   4. 时序：CYCLES 等于周期公式，完成时刻 = 启动时刻 + cycles × latency
//   5. 异常处理：非法 opcode、长度、地址、taps、FFT 点数，错误访问与 ERROR 下启动无效
//   6. 忙时访问与复位：计算中拒绝写描述符/数据、读数据、再次启动；RESET 中止计算并清空存储器
// ============================================================

namespace {

uint32_t F(float f) { uint32_t v; std::memcpy(&v, &f, 4); return v; }
float to_f(uint32_t v) { float f; std::memcpy(&f, &v, 4); return f; }

struct Case {
    std::string name;
    uint32_t op = 0, src = 0, coef = 0, dst = 0, n = 0, taps = 0, scalar = 0;
    std::vector<uint32_t> in, co, out;
    std::vector<double> bnd, rtb;
};

// 读取 gen_dsp_vectors.py 生成的记号流文件
std::vector<Case> load_cases(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("Cannot open fixture: " + path);
    std::vector<Case> cs;
    std::string tok;
    auto words = [&f](size_t count) {
        std::vector<uint32_t> v(count);
        std::string t;
        for (auto& w : v) { f >> t; w = static_cast<uint32_t>(std::stoul(t, nullptr, 16)); }
        return v;
    };
    auto reals = [&f](size_t count) {
        std::vector<double> v(count);
        for (auto& d : v) f >> d;
        return v;
    };
    while (f >> tok) {
        if (tok == "case") {
            Case c;
            std::string scalar_hex;
            f >> c.name >> c.op >> c.src >> c.coef >> c.dst >> c.n >> c.taps >> scalar_hex;
            c.scalar = static_cast<uint32_t>(std::stoul(scalar_hex, nullptr, 16));
            cs.push_back(c);
        } else if (cs.empty()) {
            throw std::runtime_error("fixture: token before first case: " + tok);
        } else if (tok == "in") { size_t c; f >> c; cs.back().in = words(c); }
        else if (tok == "co")  { size_t c; f >> c; cs.back().co = words(c); }
        else if (tok == "out") { size_t c; f >> c; cs.back().out = words(c); }
        else if (tok == "bnd") { size_t c; f >> c; cs.back().bnd = reals(c); }
        else if (tok == "rtb") { size_t c; f >> c; cs.back().rtb = reals(c); }
        else throw std::runtime_error("fixture: unknown token: " + tok);
    }
    return cs;
}

} // namespace


class Test_Initiator : public sc_core::sc_module {
public:
    tlm_utils::simple_initiator_socket<Test_Initiator> initiator_socket;
    size_t fail = 0;

    SC_HAS_PROCESS(Test_Initiator);
    Test_Initiator(sc_core::sc_module_name name, Dsp32Fc& dut, const std::vector<Case>& cases)
        : sc_module(name), initiator_socket("initiator_socket"), m_dut(dut), m_cases(cases) {
        SC_THREAD(run_test);
    }

private:
    Dsp32Fc& m_dut;
    const std::vector<Case>& m_cases;
    // 访问延迟与轮询：完成时刻的误差窗口为 [-access, poll + access]，容差取 2·access + 2 ns
    static constexpr double POLL_NS = 1.0;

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
    tlm::tlm_response_status write_words(uint32_t word_addr, const std::vector<uint32_t>& w) {
        std::vector<uint32_t> buf = w;
        return access(tlm::TLM_WRITE_COMMAND, Dsp32Fc::REG_MEM + 4 * word_addr,
                      reinterpret_cast<unsigned char*>(buf.data()), static_cast<unsigned>(4 * buf.size()));
    }
    std::vector<uint32_t> read_words(uint32_t word_addr, size_t count) {
        std::vector<uint32_t> buf(count, 0u);
        access(tlm::TLM_READ_COMMAND, Dsp32Fc::REG_MEM + 4 * word_addr,
               reinterpret_cast<unsigned char*>(buf.data()), static_cast<unsigned>(4 * count));
        return buf;
    }
    // 写入描述符（写入即进入 READY）
    void program(uint32_t op, uint32_t src, uint32_t coef, uint32_t dst, uint32_t n, uint32_t taps = 0, uint32_t scalar = 0) {
        write_reg(Dsp32Fc::REG_OPCODE, op);
        write_reg(Dsp32Fc::REG_SRC, src);
        write_reg(Dsp32Fc::REG_COEF, coef);
        write_reg(Dsp32Fc::REG_DST, dst);
        write_reg(Dsp32Fc::REG_LENGTH, n);
        write_reg(Dsp32Fc::REG_TAPS, taps);
        write_reg(Dsp32Fc::REG_SCALAR, scalar);
    }
    // 启动并轮询至完成，返回从 START 返回到检测到 DONE 的耗时（ns）
    double start_and_wait() {
        write_reg(Dsp32Fc::REG_CONTROL, Dsp32Fc::CONTROL_START);
        const sc_core::sc_time t0 = sc_core::sc_time_stamp();
        while (read_reg(Dsp32Fc::REG_STATUS) == Dsp32Fc::STATUS_BUSY) wait(POLL_NS, sc_core::SC_NS);
        return (sc_core::sc_time_stamp() - t0).to_seconds() * 1e9;
    }
    void reset_dut() { write_reg(Dsp32Fc::REG_CONTROL, Dsp32Fc::CONTROL_RESET); }

    // 执行一个用例：写源数据与系数，编程描述符，启动，读回输出
    std::vector<uint32_t> run_case(const Case& c, double& elapsed) {
        if (!c.in.empty()) write_words(c.src, c.in);
        if (!c.co.empty()) write_words(c.coef, c.co);
        program(c.op, c.src, c.coef, c.dst, c.n, c.taps, c.scalar);
        elapsed = start_and_wait();
        if (c.op == Dsp32Fc::OP_DOT) return {read_reg(Dsp32Fc::REG_RESULT)};
        return read_words(c.dst, c.out.size());
    }
    const Case& find(const char* name) const {
        for (const auto& c : m_cases) if (c.name == name) return c;
        throw std::runtime_error(std::string("fixture case not found: ") + name);
    }

    // 期望值为 FP32 位型：用于 check 的 double 值
    static double fv(uint32_t w) { return static_cast<double>(to_f(w)); }

    void run_test() {
        const auto& cfg = m_dut.get_configs();
        {
            info("模型信息接口");
            info((std::string("name: ") + m_dut.get_name() + ", category: " + cfg.category).c_str());
            check("version", m_dut.get_version(), 0.1, 0, "", fail);
            check("latency（每个时钟周期）", m_dut.get_latency(), 2.0, 0, "ns", fail);
            check("latency = 1 / clock", 1e3 / cfg.clock_frequency_mhz, m_dut.get_latency(), 1e-9, "ns", fail);
            check("power", m_dut.get_power(), 65.0, 0, "mW", fail);
            check("area", m_dut.get_area(), 1.2, 0, "mm2", fail);
        }
        {
            info("状态寄存器：IDLE -> READY -> BUSY -> DONE（点积 [1,2,3]·[4,5,6]）");
            check("复位后 STATUS = IDLE", read_reg(Dsp32Fc::REG_STATUS), Dsp32Fc::STATUS_IDLE, 0, "", fail);
            check("写数据返回 OK", write_words(0, {F(1), F(2), F(3)}), tlm::TLM_OK_RESPONSE, 0, "", fail);
            write_words(8, {F(4), F(5), F(6)});
            program(Dsp32Fc::OP_DOT, 0, 8, 0, 3);
            check("写描述符后 STATUS = READY", read_reg(Dsp32Fc::REG_STATUS), Dsp32Fc::STATUS_READY, 0, "", fail);
            write_reg(Dsp32Fc::REG_CONTROL, Dsp32Fc::CONTROL_START);
            check("启动后 STATUS = BUSY", read_reg(Dsp32Fc::REG_STATUS), Dsp32Fc::STATUS_BUSY, 0, "", fail);
            while (read_reg(Dsp32Fc::REG_STATUS) == Dsp32Fc::STATUS_BUSY) wait(POLL_NS, sc_core::SC_NS);
            check("完成后 STATUS = DONE", read_reg(Dsp32Fc::REG_STATUS), Dsp32Fc::STATUS_DONE, 0, "", fail);
            check("点积结果 RESULT", fv(read_reg(Dsp32Fc::REG_RESULT)), 32.0, 0, "", fail);
            check("CYCLES = ceil(3/8) + 12", read_reg(Dsp32Fc::REG_CYCLES), 13, 0, "", fail);
        }
        {
            info("手算小例子：单位冲激 FIR 等于系数（N = 8，taps = 4）");
            reset_dut();
            const std::vector<uint32_t> h = {F(0.5f), F(-0.25f), F(0.125f), F(0.0625f)};
            write_words(0, {F(1), 0, 0, 0, 0, 0, 0, 0});
            write_words(16, h);
            program(Dsp32Fc::OP_FIR, 0, 16, 32, 8, 4);
            start_and_wait();
            const auto y = read_words(32, 8);
            size_t bad = 0;
            for (size_t i = 0; i < 8; i++) {
                const uint32_t exp = i < 4 ? h[i] : 0u;
                if (y[i] != exp) ++bad;
            }
            check("冲激 FIR 输出等于系数（逐位，8 点）", bad, 0, 0, "个", fail);
        }
        {
            info("手算小例子：FFT 冲激 [0,1,0,0] = [1,-i,-1,i]，IFFT 往返还原冲激");
            reset_dut();
            // 旋转因子表（N = 4）：W^0 = 1，W^1 = -i
            write_words(16, {F(1), F(0), F(0), F(-1)});
            write_words(0, {F(0), F(0), F(1), F(0), F(0), F(0), F(0), F(0)});
            program(Dsp32Fc::OP_FFT, 0, 16, 32, 4);
            start_and_wait();
            const std::vector<uint32_t> spec_exp = {F(1), F(0), F(0), F(-1), F(-1), F(0), F(0), F(1)};
            const auto spec = read_words(32, 8);
            size_t bad = 0;
            for (size_t i = 0; i < 8; i++) if (spec[i] != spec_exp[i]) ++bad;
            check("FFT 冲激的频谱（逐位，N = 4）", bad, 0, 0, "个", fail);

            program(Dsp32Fc::OP_IFFT, 32, 16, 48, 4);
            start_and_wait();
            const auto back = read_words(48, 8);
            bad = 0;
            const std::vector<uint32_t> imp = {F(0), F(0), F(1), F(0), F(0), F(0), F(0), F(0)};
            for (size_t i = 0; i < 8; i++) if (back[i] != imp[i]) ++bad;
            check("IFFT 还原冲激（逐位，N = 4）", bad, 0, 0, "个", fail);
        }
        {
            info("numpy float32 参考向量（归一化误差 = |误差| / 容差，须 <= 1）");
            for (const auto& c : m_cases) {
                if (c.name == "fft" || c.name == "ifft") continue;
                reset_dut();
                double elapsed = 0;
                const auto got = run_case(c, elapsed);
                size_t bad = 0;
                double worst = 0.0;
                for (size_t i = 0; i < got.size(); i++) {
                    const double r = std::fabs(fv(got[i]) - fv(c.out[i])) / c.bnd[i];
                    if (!(r <= 1.0)) ++bad;
                    if (r > worst || std::isnan(r)) worst = r;
                }
                const std::string what = fmt::format("{} N={} 超差点数（最大归一化误差 {:.4f}）", c.name, c.n, worst);
                check(what.c_str(), bad, 0, 0, "个", fail);
            }
            // FFT 与 IFFT 的参考向量（使用与 FIR 相同的 reset 流程）
            for (const char* nm : {"fft", "ifft"}) {
                const Case& c = find(nm);
                reset_dut();
                double elapsed = 0;
                const auto got = run_case(c, elapsed);
                size_t bad = 0;
                double worst = 0.0;
                for (size_t i = 0; i < got.size(); i++) {
                    const double r = std::fabs(fv(got[i]) - fv(c.out[i])) / c.bnd[i];
                    if (!(r <= 1.0)) ++bad;
                    if (r > worst || std::isnan(r)) worst = r;
                }
                const std::string what = fmt::format("{} N={} 超差点数（最大归一化误差 {:.4f}）", c.name, c.n, worst);
                check(what.c_str(), bad, 0, 0, "个", fail);
            }
            // FFT -> IFFT 往返：IFFT 的输出与 FFT 的原始输入比较
            const Case& f = find("fft");
            reset_dut();
            double elapsed = 0;
            run_case(f, elapsed);
            program(Dsp32Fc::OP_IFFT, f.dst, f.coef, 14336, f.n);
            start_and_wait();
            const auto back = read_words(14336, f.in.size());
            size_t bad = 0;
            double worst = 0.0;
            for (size_t i = 0; i < back.size(); i++) {
                const double r = std::fabs(fv(back[i]) - fv(f.in[i])) / f.rtb[i];
                if (!(r <= 1.0)) ++bad;
                if (r > worst || std::isnan(r)) worst = r;
            }
            const std::string what = fmt::format("FFT->IFFT 往返 N={} 超差点数（最大归一化误差 {:.4f}）", f.n, worst);
            check(what.c_str(), bad, 0, 0, "个", fail);
        }
        {
            info("时序：CYCLES = 周期公式，完成时刻 = 启动 + cycles × latency");
            const double tol = 2.0 * cfg.access_latency_ns + 2.0 * POLL_NS;
            struct Timing { const char* name; uint32_t op, n, taps; uint64_t cycles; };
            const Timing cases[] = {
                {"VADD N=300 (ceil(300/8)+12)", Dsp32Fc::OP_VADD, 300, 0, 50},
                {"FIR N=256 taps=64 (ceil(16384/8)+12)", Dsp32Fc::OP_FIR, 256, 64, 2060},
                {"FFT N=1024 (10·ceil(2048/8)+12)", Dsp32Fc::OP_FFT, 1024, 0, 2572},
            };
            for (const auto& t : cases) {
                reset_dut();
                const Case& src = find(t.op == Dsp32Fc::OP_VADD ? "vadd" : t.op == Dsp32Fc::OP_FIR ? "fir" : "fft");
                if (!src.in.empty()) write_words(src.src, src.in);
                if (!src.co.empty()) write_words(src.coef, src.co);
                program(t.op, src.src, src.coef, src.dst, t.n, t.taps);
                const double elapsed = start_and_wait();
                check((std::string("CYCLES ") + t.name).c_str(), read_reg(Dsp32Fc::REG_CYCLES), static_cast<double>(t.cycles), 0, "", fail);
                check((std::string("耗时 ") + t.name).c_str(), elapsed, static_cast<double>(t.cycles) * cfg.latency_ns, tol, "ns", fail);
            }
        }
        {
            info("异常处理：非法描述符进入 ERROR 并给出错误码");
            auto expect_err = [this](const char* what, uint32_t op, uint32_t src, uint32_t coef, uint32_t dst,
                                     uint32_t n, uint32_t taps, uint32_t code) {
                reset_dut();
                program(op, src, coef, dst, n, taps);
                write_reg(Dsp32Fc::REG_CONTROL, Dsp32Fc::CONTROL_START);
                const bool err = read_reg(Dsp32Fc::REG_STATUS) == Dsp32Fc::STATUS_ERROR;
                const uint32_t ec = read_reg(Dsp32Fc::REG_ERR_CODE);
                check(what, err ? ec : 0xFF, code, 0, "", fail);
            };
            expect_err("非法 opcode 0 -> ERR_CODE 1", 0, 0, 8, 32, 4, 0, 1);
            expect_err("非法 opcode 9 -> ERR_CODE 1", 9, 0, 8, 32, 4, 0, 1);
            expect_err("DOT 长度 0 -> ERR_CODE 2", Dsp32Fc::OP_DOT, 0, 8, 0, 0, 0, 2);
            expect_err("VADD 长度超过存储器 -> ERR_CODE 2", Dsp32Fc::OP_VADD, 0, 0, 0, 16385, 0, 2);
            expect_err("VADD 源区域越界 -> ERR_CODE 3", Dsp32Fc::OP_VADD, 16380, 0, 64, 8, 0, 3);
            expect_err("FIR taps = 0 -> ERR_CODE 4", Dsp32Fc::OP_FIR, 0, 512, 1024, 16, 0, 4);
            expect_err("FIR taps = 65 -> ERR_CODE 4", Dsp32Fc::OP_FIR, 0, 512, 1024, 16, 65, 4);
            expect_err("FFT 点数 12（非 2 的幂）-> ERR_CODE 5", Dsp32Fc::OP_FFT, 0, 4096, 8192, 12, 0, 5);
            expect_err("FFT 点数 2048（超过 2^10）-> ERR_CODE 5", Dsp32Fc::OP_IFFT, 0, 4096, 8192, 2048, 0, 5);

            // 上一个用例后处于 ERROR（ERR_CODE 5）：直接启动应被忽略，错误码保持不变
            write_reg(Dsp32Fc::REG_CONTROL, Dsp32Fc::CONTROL_START);
            check("ERROR 下启动无效，STATUS 保持 ERROR", read_reg(Dsp32Fc::REG_STATUS), Dsp32Fc::STATUS_ERROR, 0, "", fail);
            check("ERROR 下启动无效，ERR_CODE 保持 5", read_reg(Dsp32Fc::REG_ERR_CODE), 5, 0, "", fail);
            // 写描述符清除 ERROR
            write_reg(Dsp32Fc::REG_OPCODE, Dsp32Fc::OP_DOT);
            check("写描述符清除 ERROR，STATUS = READY", read_reg(Dsp32Fc::REG_STATUS), Dsp32Fc::STATUS_READY, 0, "", fail);

            info("异常处理：访问错误");
            reset_dut();
            std::vector<uint32_t> big(1, F(1));
            check("数据窗口越界写 -> 地址错误", write_words(16384u, big), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            unsigned char buf[4] = {0, 0, 0, 0};
            check("数据窗口非字对齐写 -> 地址错误",
                  access(tlm::TLM_WRITE_COMMAND, Dsp32Fc::REG_MEM + 2, buf, 4), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("寄存器 2 字节访问 -> 地址错误",
                  access(tlm::TLM_READ_COMMAND, Dsp32Fc::REG_STATUS, buf, 2), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("未定义地址写 -> 地址错误", write_reg(0x0030, 1), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("未完成读 RESULT -> 地址错误",
                  access(tlm::TLM_READ_COMMAND, Dsp32Fc::REG_RESULT, buf, 4), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("零长度访问 -> 通用错误",
                  access(tlm::TLM_WRITE_COMMAND, Dsp32Fc::REG_CONTROL, buf, 0), tlm::TLM_GENERIC_ERROR_RESPONSE, 0, "", fail);
        }
        {
            info("忙时访问与复位：计算中拒绝修改与读数据，RESET 中止计算并清空存储器");
            reset_dut();
            const Case& f = find("fir");
            write_words(f.src, f.in);
            write_words(f.coef, f.co);
            program(Dsp32Fc::OP_FIR, f.src, f.coef, f.dst, f.n, f.taps);
            write_reg(Dsp32Fc::REG_CONTROL, Dsp32Fc::CONTROL_START);
            check("启动后 STATUS = BUSY", read_reg(Dsp32Fc::REG_STATUS), Dsp32Fc::STATUS_BUSY, 0, "", fail);
            check("忙时写描述符 -> 地址错误", write_reg(Dsp32Fc::REG_OPCODE, Dsp32Fc::OP_DOT), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("忙时写数据 -> 地址错误", write_words(0, {F(9)}), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            unsigned char buf[4] = {0, 0, 0, 0};
            check("忙时读数据 -> 地址错误",
                  access(tlm::TLM_READ_COMMAND, Dsp32Fc::REG_MEM, buf, 4), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("忙时再次启动 -> 地址错误", write_reg(Dsp32Fc::REG_CONTROL, Dsp32Fc::CONTROL_START), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("忙时读 CYCLES 可用", read_reg(Dsp32Fc::REG_CYCLES), 2060, 0, "", fail);
            wait(100, sc_core::SC_NS);
            reset_dut();
            check("RESET 中止后 STATUS = IDLE", read_reg(Dsp32Fc::REG_STATUS), Dsp32Fc::STATUS_IDLE, 0, "", fail);
            wait(5000, sc_core::SC_NS);
            check("原完成时刻之后仍为 IDLE（计算已中止）", read_reg(Dsp32Fc::REG_STATUS), Dsp32Fc::STATUS_IDLE, 0, "", fail);
            check("RESET 清空存储器（dst 首字为 0）", read_words(f.dst, 1)[0], 0, 0, "", fail);
            reset_dut();
            write_words(0, {F(1), F(2), F(3)});
            write_words(8, {F(4), F(5), F(6)});
            program(Dsp32Fc::OP_DOT, 0, 8, 0, 3);
            start_and_wait();
            check("RESET 后重新计算点积 = 32", fv(read_reg(Dsp32Fc::REG_RESULT)), 32.0, 0, "", fail);
        }
        info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
    }

};


int sc_main(int argc, char* argv[]) {
    const auto test_dir = std::filesystem::path(__FILE__).parent_path();
    const std::string config_file = (argc > 1) ? argv[1]
        : (test_dir / "../json/dsp_fp32_fc.json").string();
    const std::string fixture_file = (argc > 2) ? argv[2]
        : (test_dir / "fixtures/dsp_fp32_vectors.txt").string();

    const std::vector<Case> cases = load_cases(fixture_file);
    Dsp32Fc dut("dsp_fp32_fc", config_file);
    Test_Initiator tb("Test_Initiator", dut, cases);
    tb.initiator_socket.bind(dut.target_socket);

    std::cout << "--- Simulation begin ---" << std::endl;
    sc_core::sc_start();
    std::cout << "--- Simulation finished at " << sc_core::sc_time_stamp() << " ---" << std::endl;
    return tb.fail == 0 ? 0 : 1;
}
