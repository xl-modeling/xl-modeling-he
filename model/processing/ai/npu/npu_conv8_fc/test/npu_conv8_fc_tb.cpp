#include <filesystem>
#include "npu_conv8_fc.h"

#include "utils/verification.h"

#include <tlm_utils/simple_initiator_socket.h>

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

// ============================================================
// npu_conv8_fc 功能测试
//   0. 模型信息接口 name / version / latency / power / area，latency 与时序公式一致
//   1. 状态与控制流程：IDLE -> ERROR(部分配置) -> READY -> BUSY -> DONE -> READY -> IDLE
//   2. 手算小例子：3×3 卷积舍入（含负数半值）、ReLU、饱和、步长 2、2×2 池化、零点偏移
//   3. 参考向量：numpy 独立实现生成的 31 组层向量（stride、padding、ReLU、池化、饱和边界）
//   4. 时序：完成时刻 = 启动时刻 + 周期数 × 时钟周期，精确到 ps 级的前后检查
//   5. 异常处理：层描述越界、缓冲区越界、非法地址与访问宽度、忙时访问、RESET 中止计算
// ============================================================

namespace {

using Regs = NpuConv8Fc;

// 一个测试用例：层描述 + 输入数据 + 期望输出（均为 HWC / 布局字节）
struct Case {
    std::string name;
    uint32_t h = 0, w = 0, cin = 0, cout = 0, k = 1, s = 1, p = 0, flags = 0;
    int32_t mult = 1;
    uint32_t shift = 0;
    int32_t zp_out = 0;
    uint32_t oh = 0, ow = 0;
    uint64_t cycles = 0;
    std::vector<uint8_t> ifm, wgt, bias, ofm;
};

std::vector<uint8_t> from_hex(const std::string& s) {
    std::vector<uint8_t> out;
    for (size_t i = 0; i + 1 < s.size(); i += 2)
        out.push_back(static_cast<uint8_t>(std::stoi(s.substr(i, 2), nullptr, 16)));
    return out;
}

std::vector<uint8_t> pack_i32(const std::vector<int32_t>& v) {
    std::vector<uint8_t> out;
    for (int32_t x : v)
        for (int i = 0; i < 4; i++) out.push_back(static_cast<uint8_t>(static_cast<uint32_t>(x) >> (8 * i)));
    return out;
}

std::vector<uint8_t> i8_bytes(std::initializer_list<int> v) {
    std::vector<uint8_t> out;
    for (int x : v) out.push_back(static_cast<uint8_t>(static_cast<int8_t>(x)));
    return out;
}

std::vector<int> as_int8(const std::vector<uint8_t>& v) {
    std::vector<int> out;
    for (uint8_t x : v) out.push_back(static_cast<int8_t>(x));
    return out;
}

// 读取参考向量文件（格式见 test/fixtures/gen_npu_vectors.py）
bool load_cases(const std::string& path, std::vector<Case>& cases) {
    std::ifstream f(path);
    if (!f) return false;
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream is(line);
        std::string tag;
        is >> tag;
        if (tag == "CASE") {
            Case c;
            is >> c.name >> c.h >> c.w >> c.cin >> c.cout >> c.k >> c.s >> c.p >> c.flags
               >> c.mult >> c.shift >> c.zp_out >> c.oh >> c.ow >> c.cycles;
            cases.push_back(c);
        } else if (!cases.empty()) {
            std::string hex;
            if (tag == "IFM")      { is >> hex; cases.back().ifm = from_hex(hex); }
            else if (tag == "WGT") { is >> hex; cases.back().wgt = from_hex(hex); }
            else if (tag == "OFM") { is >> hex; cases.back().ofm = from_hex(hex); }
            else if (tag == "BIAS") {
                std::vector<int32_t> b;
                int32_t v;
                while (is >> v) b.push_back(v);
                cases.back().bias = pack_i32(b);
            }
        }
    }
    return !cases.empty();
}

// 手算用例：字段直接给出，期望输出为手算结果
Case hand_case(const char* name, uint32_t h, uint32_t w, uint32_t k, uint32_t s, uint32_t p, uint32_t flags,
               int32_t mult, uint32_t shift, int32_t zp, uint32_t oh, uint32_t ow,
               std::vector<uint8_t> ifm, std::vector<uint8_t> wgt, std::vector<int32_t> bias,
               std::vector<uint8_t> ofm) {
    Case c;
    c.name = name;
    c.h = h; c.w = w; c.cin = 1; c.cout = 1; c.k = k; c.s = s; c.p = p; c.flags = flags;
    c.mult = mult; c.shift = shift; c.zp_out = zp; c.oh = oh; c.ow = ow;
    c.ifm = std::move(ifm); c.wgt = std::move(wgt); c.bias = pack_i32(bias); c.ofm = std::move(ofm);
    return c;
}

} // namespace


class Test_Initiator : public sc_core::sc_module {
public:
    tlm_utils::simple_initiator_socket<Test_Initiator> initiator_socket;
    size_t fail = 0;

    SC_HAS_PROCESS(Test_Initiator);
    Test_Initiator(sc_core::sc_module_name name, Regs& dut, const std::vector<Case>& vectors)
        : sc_module(name), initiator_socket("initiator_socket"), m_dut(dut), m_vectors(vectors) {
        SC_THREAD(run_test);
    }

private:
    Regs& m_dut;
    std::vector<Case> m_vectors;

    static constexpr uint32_t ST_IDLE  = Regs::STATUS_IDLE;
    static constexpr uint32_t ST_READY = Regs::STATUS_READY;
    static constexpr uint32_t ST_BUSY  = Regs::STATUS_BUSY;
    static constexpr uint32_t ST_DONE  = Regs::STATUS_DONE;
    static constexpr uint32_t ST_ERROR = Regs::STATUS_ERROR;
    static constexpr auto OK  = tlm::TLM_OK_RESPONSE;
    static constexpr auto ERR = tlm::TLM_ADDRESS_ERROR_RESPONSE;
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
    tlm::tlm_response_status wr_buf(uint64_t addr, std::vector<uint8_t> buf) {
        return access(tlm::TLM_WRITE_COMMAND, addr, buf.data(), static_cast<unsigned>(buf.size()));
    }
    void wait_done() {
        while (rd(Regs::REG_STATUS) == ST_BUSY) wait(1, sc_core::SC_NS);
    }
    void wait_until(sc_core::sc_time t) {
        if (t > sc_core::sc_time_stamp()) wait(t - sc_core::sc_time_stamp());
    }
    // 探测读：采样发生在当前仿真时刻且不推进时间，用于验证精确的完成时刻
    uint32_t probe_status() {
        uint32_t value = 0;
        tlm::tlm_generic_payload trans;
        trans.set_command(tlm::TLM_READ_COMMAND);
        trans.set_address(Regs::REG_STATUS);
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

    void configure(const Case& c) {
        wr(Regs::REG_IN_H, c.h);
        wr(Regs::REG_IN_W, c.w);
        wr(Regs::REG_IN_C, c.cin);
        wr(Regs::REG_OUT_C, c.cout);
        wr(Regs::REG_KSIZE, c.k);
        wr(Regs::REG_STRIDE, c.s);
        wr(Regs::REG_PAD, c.p);
        wr(Regs::REG_FLAGS, c.flags);
        wr(Regs::REG_REQ_MULT, static_cast<uint32_t>(c.mult));
        wr(Regs::REG_REQ_SHIFT, c.shift);
        wr(Regs::REG_OUT_ZP, static_cast<uint32_t>(c.zp_out));
    }
    void load_buffers(const Case& c) {
        wr_buf(Regs::BUF_IFM, c.ifm);
        wr_buf(Regs::BUF_WGT, c.wgt);
        wr_buf(Regs::BUF_BIAS, c.bias);
    }
    // 配置 + 写入缓冲区 + 启动 + 等待完成 + 读取 OFM，返回与期望不一致的字节数
    std::vector<int> run_case(const Case& c) {
        configure(c);
        load_buffers(c);
        wr(Regs::REG_CONTROL, Regs::CONTROL_START);
        wait_done();
        std::vector<uint8_t> ofm(static_cast<size_t>(c.oh) * c.ow * c.cout, 0);
        access(tlm::TLM_READ_COMMAND, Regs::BUF_OFM, ofm.data(), static_cast<unsigned>(ofm.size()));
        return as_int8(ofm);
    }
    size_t mismatches(const Case& c, const std::vector<int>& got) {
        size_t n = 0;
        const auto exp = as_int8(c.ofm);
        for (size_t i = 0; i < exp.size(); i++)
            if (i >= got.size() || got[i] != exp[i]) n++;
        return n;
    }

    // 用于时序和异常测试的全零数据层
    Case zero_layer(const char* name, uint32_t h, uint32_t w, uint32_t cin, uint32_t cout,
                    uint32_t k, uint32_t s, uint32_t p, uint32_t flags) {
        Case c;
        c.name = name;
        c.h = h; c.w = w; c.cin = cin; c.cout = cout; c.k = k; c.s = s; c.p = p; c.flags = flags;
        c.ifm.assign(static_cast<size_t>(h) * w * cin, 0);
        c.wgt.assign(static_cast<size_t>(cout) * k * k * cin, 0);
        c.bias.assign(static_cast<size_t>(cout) * 4, 0);
        Regs::Layer L;
        L.h = h; L.w = w; L.cin = cin; L.cout = cout; L.k = k; L.s = s; L.p = p; L.flags = flags;
        const auto& cfg = m_dut.get_configs();
        c.cycles = Regs::layer_cycles(L, cfg.pe_macs_per_cycle, cfg.fixed_overhead_cycles);
        return c;
    }

    void run_test() {
        const auto& cfg = m_dut.get_configs();
        {
            info("模型信息接口");
            info((std::string("name: ") + m_dut.get_name() + ", category: " + cfg.category).c_str());
            check("version", m_dut.get_version(), 0.1, 0, "", fail);
            check("latency（典型层）", m_dut.get_latency(), 23200.0, 0, "ns", fail);
            Regs::Layer ref;
            ref.h = 32; ref.w = 32; ref.cin = 16; ref.cout = 16; ref.k = 3; ref.s = 1; ref.p = 1;
            const double formula = Regs::layer_cycles(ref, cfg.pe_macs_per_cycle, cfg.fixed_overhead_cycles)
                                   * 1.0e3 / cfg.clock_frequency_mhz;
            check("latency = 周期数 / f（9280 拍）", formula, m_dut.get_latency(), 1e-6, "ns", fail);
            check("power", m_dut.get_power(), 45.0, 0, "mW", fail);
            check("area", m_dut.get_area(), 2.5, 0, "mm2", fail);
        }
        {
            info("状态与控制流程");
            check("复位后 STATUS = IDLE", rd(Regs::REG_STATUS), ST_IDLE, 0, "", fail);
            // 仅写缓冲区不改变层描述状态
            const Case a = hand_case("handA", 3, 3, 3, 1, 0, 0, 1, 1, 0, 1, 1,
                                     i8_bytes({1, 2, 3, 4, 5, 6, 7, 8, 9}), i8_bytes({1, 1, 1, 1, 1, 1, 1, 1, 1}),
                                     {-4}, i8_bytes({21}));
            load_buffers(a);
            check("仅写缓冲区 STATUS = IDLE", rd(Regs::REG_STATUS), ST_IDLE, 0, "", fail);
            wr(Regs::REG_IN_H, a.h);
            check("层描述不完整 STATUS = ERROR", rd(Regs::REG_STATUS), ST_ERROR, 0, "", fail);
            configure(a);
            check("完整层描述 STATUS = READY", rd(Regs::REG_STATUS), ST_READY, 0, "", fail);
            wr(Regs::REG_CONTROL, Regs::CONTROL_START);
            check("启动后 STATUS = BUSY", rd(Regs::REG_STATUS), ST_BUSY, 0, "", fail);
            wait_done();
            check("计算完成 STATUS = DONE", rd(Regs::REG_STATUS), ST_DONE, 0, "", fail);
            wr(Regs::REG_OUT_C, a.cout);
            check("改写层描述后 DONE 失效 -> READY", rd(Regs::REG_STATUS), ST_READY, 0, "", fail);
            wr(Regs::REG_CONTROL, Regs::CONTROL_START);
            wait_done();
            check("重新启动后 DONE", rd(Regs::REG_STATUS), ST_DONE, 0, "", fail);
            wr(Regs::REG_CONTROL, Regs::CONTROL_RESET);
            check("RESET 后 STATUS = IDLE", rd(Regs::REG_STATUS), ST_IDLE, 0, "", fail);
        }
        {
            info("手算小例子：舍入、ReLU、饱和、步长、池化、零点");
            std::vector<Case> hand;
            // A：acc = 45 − 4 = 41，(41 + 1) >> 1 = 21（半值向 +∞ 舍入）
            hand.push_back(hand_case("A 3x3 舍入", 3, 3, 3, 1, 0, 0, 1, 1, 0, 1, 1,
                                     i8_bytes({1, 2, 3, 4, 5, 6, 7, 8, 9}), i8_bytes({1, 1, 1, 1, 1, 1, 1, 1, 1}),
                                     {-4}, i8_bytes({21})));
            // B：acc = 45 − 86 = −41，(−41 + 1) >> 1 = −20（负数半值同样向 +∞）
            hand.push_back(hand_case("B 负半值舍入", 3, 3, 3, 1, 0, 0, 1, 1, 0, 1, 1,
                                     i8_bytes({1, 2, 3, 4, 5, 6, 7, 8, 9}), i8_bytes({1, 1, 1, 1, 1, 1, 1, 1, 1}),
                                     {-86}, i8_bytes({-20})));
            // C：同 B 加 ReLU，−20 截为 0
            hand.push_back(hand_case("C 同 B 加 ReLU", 3, 3, 3, 1, 0, Regs::FLAG_RELU, 1, 1, 0, 1, 1,
                                     i8_bytes({1, 2, 3, 4, 5, 6, 7, 8, 9}), i8_bytes({1, 1, 1, 1, 1, 1, 1, 1, 1}),
                                     {-86}, i8_bytes({0})));
            // D：同 A 加输出零点 −3，21 − 3 = 18
            hand.push_back(hand_case("D 输出零点 -3", 3, 3, 3, 1, 0, 0, 1, 1, -3, 1, 1,
                                     i8_bytes({1, 2, 3, 4, 5, 6, 7, 8, 9}), i8_bytes({1, 1, 1, 1, 1, 1, 1, 1, 1}),
                                     {-4}, i8_bytes({18})));
            // E：K=1，S=2，P=0：取 (0,0)(0,2)(2,0)(2,2) 即 1,3,7,9
            hand.push_back(hand_case("E 步长 2 采样", 3, 3, 1, 2, 0, 0, 1, 0, 0, 2, 2,
                                     i8_bytes({1, 2, 3, 4, 5, 6, 7, 8, 9}), i8_bytes({1}),
                                     {0}, i8_bytes({1, 3, 7, 9})));
            // F：2×2 池化，窗口最大值 5
            hand.push_back(hand_case("F 2x2 最大池化", 2, 2, 1, 1, 0, Regs::FLAG_POOL, 1, 0, 0, 1, 1,
                                     i8_bytes({1, 5, 3, 2}), i8_bytes({1}), {0}, i8_bytes({5})));
            // G：正向饱和，45 × 100 = 4500 -> 127
            hand.push_back(hand_case("G 正向饱和", 3, 3, 3, 1, 0, 0, 100, 0, 0, 1, 1,
                                     i8_bytes({1, 2, 3, 4, 5, 6, 7, 8, 9}), i8_bytes({1, 1, 1, 1, 1, 1, 1, 1, 1}),
                                     {0}, i8_bytes({127})));
            // H：负向饱和，−45 × 100 = −4500 -> −128
            hand.push_back(hand_case("H 负向饱和", 3, 3, 3, 1, 0, 0, 100, 0, 0, 1, 1,
                                     i8_bytes({1, 2, 3, 4, 5, 6, 7, 8, 9}), i8_bytes({1, 1, 1, 1, 1, 1, 1, 1, 1}),
                                     {-90}, i8_bytes({-128})));
            for (const auto& c : hand) {
                const auto got = run_case(c);
                std::vector<int> exp = as_int8(c.ofm);
                check_vec(c.name.c_str(), got.data(), exp.data(), exp.size(), 0, "", fail, 16);
            }
        }
        {
            info("参考向量：numpy 独立实现，31 组（定向边界 + 随机）");
            size_t n_pass = 0, n_cyc_bad = 0;
            for (const auto& c : m_vectors) {
                const auto got = run_case(c);
                const size_t mis = mismatches(c, got);
                const bool cyc_ok = rd(Regs::REG_CYCLES) == c.cycles;
                if (mis == 0 && cyc_ok) n_pass++;
                if (!cyc_ok) n_cyc_bad++;
                check((c.name + " OFM 不一致字节数").c_str(), static_cast<double>(mis), 0, 0, "", fail, 28);
            }
            check("OFM 与 CYCLES 全部一致的用例数", static_cast<double>(n_pass), static_cast<double>(m_vectors.size()), 0,
                  "", fail);
            check("CYCLES 不一致的用例数", static_cast<double>(n_cyc_bad), 0, 0, "", fail);
        }
        {
            info("时序：完成时刻 = 启动时刻 + 周期数 × 时钟周期（400 MHz，2.5 ns）");
            const double period_ps = 1.0e6 / cfg.clock_frequency_mhz;
            const auto ps_time = [](double ps) { return sc_core::sc_time(ps, sc_core::SC_PS); };
            // 典型层：9280 拍 -> 23200 ns；采样点取完成时刻前后 1 ps，不计访问延迟
            Case big = zero_layer("ref_32x32x16_k3s1p1", 32, 32, 16, 16, 3, 1, 1, 0);
            configure(big);
            load_buffers(big);
            check("典型层周期数寄存器 = 9280", rd(Regs::REG_CYCLES), 9280, 0, "拍", fail);
            const sc_core::sc_time t0 = sc_core::sc_time_stamp();
            wr(Regs::REG_CONTROL, Regs::CONTROL_START);
            const double done_ps = big.cycles * period_ps;
            wait_until(t0 + ps_time(done_ps - 1.0));
            check("完成前 1 ps 探测为 BUSY", probe_status(), ST_BUSY, 0, "", fail);
            wait_until(t0 + ps_time(done_ps + 1.0));
            check("完成后 1 ps 探测为 DONE", probe_status(), ST_DONE, 0, "", fail);
            check("完成时刻 = 23200 ns", done_ps / 1000.0, 23200.0, 0, "ns", fail);

            // 小层：8×8×16，K=1，S=2，P=0 -> 4×4 卷积输出，MAC = 4×4×16×16 = 4096，16 + 64 = 80 拍 = 200 ns
            Case small = zero_layer("small_8x8x16_k1s2p0_pool", 8, 8, 16, 16, 1, 2, 0, Regs::FLAG_POOL);
            configure(small);
            load_buffers(small);
            check("小层周期数 = 80（16 + 64）", static_cast<double>(small.cycles), 80, 0, "拍", fail);
            const sc_core::sc_time t1 = sc_core::sc_time_stamp();
            wr(Regs::REG_CONTROL, Regs::CONTROL_START);
            const double d2 = small.cycles * period_ps;
            wait_until(t1 + ps_time(d2 - 1.0));
            check("小层完成前 1 ps 探测为 BUSY", probe_status(), ST_BUSY, 0, "", fail);
            wait_until(t1 + ps_time(d2 + 1.0));
            check("小层完成后 1 ps 探测为 DONE", probe_status(), ST_DONE, 0, "", fail);
            check("小层完成时刻 = 200 ns", d2 / 1000.0, 200.0, 0, "ns", fail);
        }
        {
            info("异常处理：层描述越界与非法组合（每项先置 ERROR，再恢复为 READY）");
            const Case base = hand_case("base", 3, 3, 3, 1, 0, 0, 1, 1, 0, 1, 1,
                                        i8_bytes({1, 2, 3, 4, 5, 6, 7, 8, 9}), i8_bytes({1, 1, 1, 1, 1, 1, 1, 1, 1}),
                                        {-4}, i8_bytes({21}));
            struct Mut { const char* name; uint64_t reg; uint32_t bad; uint32_t good; };
            const std::vector<Mut> muts = {
                {"Cin = 17 超限", Regs::REG_IN_C, 17, 1},
                {"Cout = 17 超限", Regs::REG_OUT_C, 17, 1},
                {"H = 0", Regs::REG_IN_H, 0, 3},
                {"H = 33 超限", Regs::REG_IN_H, 33, 3},
                {"K = 2 非奇数", Regs::REG_KSIZE, 2, 3},
                {"K = 5 超限", Regs::REG_KSIZE, 5, 3},
                {"S = 3 超限", Regs::REG_STRIDE, 3, 1},
                {"P = 2 超限", Regs::REG_PAD, 2, 0},
                {"FLAGS 保留位非零", Regs::REG_FLAGS, 0x4, 0},
                {"REQ_MULT = 0", Regs::REG_REQ_MULT, 0, 1},
                {"REQ_SHIFT = 32", Regs::REG_REQ_SHIFT, 32, 1},
                {"OUT_ZP = 128 超限", Regs::REG_OUT_ZP, 128, 0},
                {"OUT_ZP = -129 超限", Regs::REG_OUT_ZP, static_cast<uint32_t>(-129), 0},
            };
            size_t rejected = 0;
            for (const auto& m : muts) {
                configure(base);
                wr(m.reg, m.bad);
                const uint32_t st = rd(Regs::REG_STATUS);
                check((std::string(m.name) + " -> ERROR").c_str(), st, ST_ERROR, 0, "", fail, 28);
                if (wr(Regs::REG_CONTROL, Regs::CONTROL_START) == ERR) rejected++;
                wr(m.reg, m.good);
                check((std::string("  恢复 ") + m.name + " 后 READY").c_str(), rd(Regs::REG_STATUS), ST_READY, 0, "", fail, 28);
            }
            check("非法层描述下 START 被拒绝的次数", static_cast<double>(rejected), static_cast<double>(muts.size()), 0,
                  "", fail);

            // POOL 时卷积输出为 1×1 不足以池化：H=3, K=3, S=2 -> 卷积输出 1×1
            configure(base);
            wr(Regs::REG_STRIDE, 2);
            wr(Regs::REG_FLAGS, Regs::FLAG_POOL);
            check("POOL 且输出 1×1 -> ERROR", rd(Regs::REG_STATUS), ST_ERROR, 0, "", fail);
            wr(Regs::REG_FLAGS, 0);
            wr(Regs::REG_STRIDE, 1);
            check("去掉 POOL 后 READY", rd(Regs::REG_STATUS), ST_READY, 0, "", fail);

            info("异常处理：缓冲区越界、非法地址、访问宽度与只读寄存器");
            check("IFM 写 16385 字节 -> 地址错误", wr_buf(Regs::BUF_IFM, std::vector<uint8_t>(16385, 0)), ERR, 0, "", fail);
            check("IFM 偏移 16380 写 8 字节 -> 地址错误", wr_buf(Regs::BUF_IFM + 16380, std::vector<uint8_t>(8, 0)), ERR, 0, "", fail);
            check("WGT 写 4097 字节 -> 地址错误", wr_buf(Regs::BUF_WGT, std::vector<uint8_t>(4097, 0)), ERR, 0, "", fail);
            check("BIAS 写 257 字节 -> 地址错误", wr_buf(Regs::BUF_BIAS, std::vector<uint8_t>(257, 0)), ERR, 0, "", fail);
            check("IFM 写满 16384 字节 -> OK", wr_buf(Regs::BUF_IFM, std::vector<uint8_t>(16384, 0)), OK, 0, "", fail);
            uint8_t b2[2] = {0, 0};
            check("寄存器 2 字节写 -> 地址错误", access(tlm::TLM_WRITE_COMMAND, Regs::REG_IN_H, b2, 2), ERR, 0, "", fail);
            check("未映射地址 0x0100 读 -> 地址错误", access(tlm::TLM_READ_COMMAND, 0x0100, b2, 2), ERR, 0, "", fail);
            check("写只读 STATUS -> 地址错误", wr(Regs::REG_STATUS, 1), ERR, 0, "", fail);
            check("写只读 CYCLES -> 地址错误", wr(Regs::REG_CYCLES, 1), ERR, 0, "", fail);
            check("写 OFM 窗口 -> 地址错误", wr_buf(Regs::BUF_OFM, std::vector<uint8_t>(4, 0)), ERR, 0, "", fail);
            unsigned char be[4] = {0xff, 0xff, 0xff, 0xff};
            uint32_t tmp = 0;
            check("字节使能非空 -> 通用错误", access(tlm::TLM_READ_COMMAND, Regs::REG_STATUS,
                  reinterpret_cast<unsigned char*>(&tmp), 4, be), GERR, 0, "", fail);
            check("零长度访问 -> 通用错误", access(tlm::TLM_READ_COMMAND, Regs::REG_STATUS,
                  reinterpret_cast<unsigned char*>(&tmp), 0), GERR, 0, "", fail);

            info("异常处理：未就绪读 OFM、未配置启动、忙时访问与 RESET 中止");
            wr(Regs::REG_CONTROL, Regs::CONTROL_RESET);
            check("RESET 后 STATUS = IDLE", rd(Regs::REG_STATUS), ST_IDLE, 0, "", fail);
            check("未配置时 START -> 地址错误", wr(Regs::REG_CONTROL, Regs::CONTROL_START), ERR, 0, "", fail);
            check("复位后 IN_H = 0", rd(Regs::REG_IN_H), 0, 0, "", fail);
            check("复位后 REQ_MULT = 1", rd(Regs::REG_REQ_MULT), 1, 0, "", fail);
            check("复位后 CYCLES = 0", rd(Regs::REG_CYCLES), 0, 0, "", fail);
            configure(base);
            load_buffers(base);
            uint8_t ob[4];
            check("READY 时读 OFM -> 地址错误", access(tlm::TLM_READ_COMMAND, Regs::BUF_OFM, ob, 4), ERR, 0, "", fail);

            Case busy = zero_layer("busy_ref", 32, 32, 16, 16, 3, 1, 1, 0);
            configure(busy);
            load_buffers(busy);
            wr(Regs::REG_CONTROL, Regs::CONTROL_START);
            check("忙时 STATUS = BUSY", rd(Regs::REG_STATUS), ST_BUSY, 0, "", fail);
            check("忙时再次 START -> 地址错误", wr(Regs::REG_CONTROL, Regs::CONTROL_START), ERR, 0, "", fail);
            check("忙时写 IN_H -> 地址错误", wr(Regs::REG_IN_H, 4), ERR, 0, "", fail);
            check("忙时写 IFM -> 地址错误", wr_buf(Regs::BUF_IFM, std::vector<uint8_t>(16, 0)), ERR, 0, "", fail);
            check("忙时读 OFM -> 地址错误", access(tlm::TLM_READ_COMMAND, Regs::BUF_OFM, ob, 4), ERR, 0, "", fail);
            check("忙时读 IFM -> 地址错误", access(tlm::TLM_READ_COMMAND, Regs::BUF_IFM, ob, 4), ERR, 0, "", fail);
            wait(5, sc_core::SC_US);
            check("计算中途 STATUS 仍 = BUSY", rd(Regs::REG_STATUS), ST_BUSY, 0, "", fail);
            wr(Regs::REG_CONTROL, Regs::CONTROL_RESET);
            check("计算中 RESET 后 STATUS = IDLE", rd(Regs::REG_STATUS), ST_IDLE, 0, "", fail);
            wait(30, sc_core::SC_US);
            check("中止计算不产生 DONE（再等 30 us 仍 IDLE）", rd(Regs::REG_STATUS), ST_IDLE, 0, "", fail);
            check("中止后读 OFM -> 地址错误", access(tlm::TLM_READ_COMMAND, Regs::BUF_OFM, ob, 4), ERR, 0, "", fail);

            // 复位后重新配置，结果应与手算一致
            const Case again = hand_case("handA after RESET", 3, 3, 3, 1, 0, 0, 1, 1, 0, 1, 1,
                                         i8_bytes({1, 2, 3, 4, 5, 6, 7, 8, 9}), i8_bytes({1, 1, 1, 1, 1, 1, 1, 1, 1}),
                                         {-4}, i8_bytes({21}));
            const auto got = run_case(again);
            std::vector<int> exp = as_int8(again.ofm);
            check_vec("RESET 后重新计算 A", got.data(), exp.data(), exp.size(), 0, "", fail, 28);
        }
        info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
    }
};


int sc_main(int argc, char* argv[]) {
    const auto test_dir = std::filesystem::path(__FILE__).parent_path();
    const std::string config_file = (argc > 1) ? argv[1]
        : (test_dir / "../json/npu_conv8_fc.json").string();
    const std::string fixture = (argc > 2) ? argv[2]
        : (test_dir / "fixtures/npu_conv8_fc_vectors.txt").string();

    std::vector<Case> vectors;
    if (!load_cases(fixture, vectors)) {
        std::cerr << "无法读取参考向量: " << fixture << std::endl;
        return 1;
    }

    Regs dut("npu_conv8_fc", config_file);
    Test_Initiator tb("Test_Initiator", dut, vectors);
    tb.initiator_socket.bind(dut.target_socket);

    std::cout << "--- Simulation begin ---" << std::endl;
    sc_core::sc_start();
    std::cout << "--- Simulation finished at " << sc_core::sc_time_stamp() << " ---" << std::endl;
    return tb.fail == 0 ? 0 : 1;
}
