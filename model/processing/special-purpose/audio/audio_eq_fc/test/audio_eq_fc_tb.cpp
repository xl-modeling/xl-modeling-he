#include <filesystem>
#include "audio_eq_fc.h"

#include "utils/verification.h"

#include <tlm_utils/simple_initiator_socket.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

// ============================================================
// audio_eq_fc 功能测试
//   0. 模型信息接口 name / version / latency / power / area / eq_sections
//   1. 寄存器与状态机：复位、READY、BUSY、DONE，单位增益直通
//   2. 手算小例（一阶 IIR、round-half-up、音量舍入），与逐位比对共用同一流程
//   3. 功能向量：test/fixtures/audio_eq_vectors.txt（Python 整数参考实现生成）
//      冲激、随机多段 EQ（跨 START 保持状态）、饱和、音量极值、限幅、bypass、
//      正弦幅频响应（numpy 理论值）、满缓冲、声道独立
//   4. 时序：F 帧耗时 = F × latency
//   5. 异常处理：越界、非法地址/长度、字节使能、空指针、零长度
//   6. 忙时访问与计算中复位，复位后重新运行向量逐位一致
// ============================================================

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kFs = 48000.0;
constexpr uint32_t kSections = 5;

using Ae = AudioEqFc;
using Coefs = std::vector<std::array<int32_t, 5>>;   // [ch * 5 + sec] = {b0, b1, b2, a1, a2}

std::array<int32_t, 5> identity() { return {1 << 30, 0, 0, 0, 0}; }

Coefs identity_coefs() { return Coefs(2 * kSections, identity()); }

struct Amp { int ch; double freq; double exp; };

struct Block {
    uint32_t frames = 0;
    std::vector<int16_t> in;     // 交织 L,R，长度 2F
    std::vector<int16_t> out;    // 交织 L,R，参考输出
    std::vector<Amp> amps;       // 幅频检查（最后 480 帧的单频幅度）
};

struct Case {
    std::string name;
    Coefs coef = identity_coefs();
    int vol = 32767;
    int limit = 32767;
    bool bypass = false;
    std::vector<Block> blocks;
};

const char* resp_name(tlm::tlm_response_status s) {
    switch (s) {
    case tlm::TLM_OK_RESPONSE:             return "OK";
    case tlm::TLM_ADDRESS_ERROR_RESPONSE:  return "ADDR_ERR";
    case tlm::TLM_GENERIC_ERROR_RESPONSE:  return "GENERIC_ERR";
    case tlm::TLM_COMMAND_ERROR_RESPONSE:  return "CMD_ERR";
    default:                               return "OTHER";
    }
}

// 读取 fixtures：每个 CASE 含系数、音量、限幅、bypass 与若干 BLOCK
bool load_cases(const std::string& path, std::vector<Case>& cases) {
    std::ifstream f(path);
    if (!f.is_open()) return false;
    std::string line;
    while (std::getline(f, line)) {
        std::istringstream is(line);
        std::string kw;
        is >> kw;
        if (kw.empty() || kw == "SAMPLE_RATE" || kw == "ENDCASE") continue;
        if (kw == "CASE") {
            cases.emplace_back();
            is >> cases.back().name;
        } else if (kw == "COEF") {
            int ch = 0, sec = 0;
            is >> ch >> sec;
            std::array<int32_t, 5> k{};
            for (auto& v : k) {
                long long t = 0;
                is >> t;
                v = static_cast<int32_t>(t);
            }
            if (ch < 0 || ch > 1 || sec < 0 || sec >= static_cast<int>(kSections)) return false;
            cases.back().coef[ch * kSections + sec] = k;
        } else if (kw == "VOL") {
            is >> cases.back().vol;
        } else if (kw == "LIMIT") {
            is >> cases.back().limit;
        } else if (kw == "BYPASS") {
            int b = 0;
            is >> b;
            cases.back().bypass = (b != 0);
        } else if (kw == "BLOCK") {
            Block b;
            is >> b.frames;
            cases.back().blocks.push_back(b);
        } else if (kw == "IN" || kw == "OUT") {
            Block& b = cases.back().blocks.back();
            std::vector<int16_t>& dst = (kw == "IN") ? b.in : b.out;
            dst.resize(2 * b.frames);
            for (auto& v : dst) {
                int t = 0;
                is >> t;
                v = static_cast<int16_t>(t);
            }
        } else if (kw == "AMP") {
            Amp a{};
            is >> a.ch >> a.freq >> a.exp;
            cases.back().blocks.back().amps.push_back(a);
        } else {
            return false;
        }
        if (is.fail()) return false;
    }
    return !cases.empty();
}

// 最后 480 帧（2 个 200 Hz 周期，80 个 8 kHz 周期）的单频幅度，与 numpy 理论值比对
double tone_amp(const std::vector<int16_t>& out, uint32_t frames, int ch, double freq) {
    const uint32_t W = 480;
    if (frames < W) return -1.0;
    double re = 0.0, im = 0.0;
    for (uint32_t n = 0; n < W; ++n) {
        const double x = out[(frames - W + n) * 2 + ch];
        const double ph = 2.0 * kPi * freq * n / kFs;
        re += x * std::cos(ph);
        im -= x * std::sin(ph);
    }
    return 2.0 * std::hypot(re, im) / W;
}

class Test_Initiator : public sc_core::sc_module {
public:
    tlm_utils::simple_initiator_socket<Test_Initiator> initiator_socket;
    size_t fail = 0;

    SC_HAS_PROCESS(Test_Initiator);
    Test_Initiator(sc_core::sc_module_name name, Ae& dut, std::vector<Case> cases)
        : sc_module(name), initiator_socket("initiator_socket"), m_dut(dut), m_cases(std::move(cases)) {
        SC_THREAD(run_test);
    }

private:
    Ae& m_dut;
    std::vector<Case> m_cases;
    tlm::tlm_response_status m_resp = tlm::TLM_INCOMPLETE_RESPONSE;
    bool m_bypass = false;     // 当前 BYPASS 位（START 写入须携带）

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
        m_resp = trans.get_response_status();
        return m_resp;
    }

    tlm::tlm_response_status wr(uint32_t addr, uint32_t value) {
        return access(tlm::TLM_WRITE_COMMAND, addr, reinterpret_cast<unsigned char*>(&value), 4);
    }

    uint32_t rd(uint32_t addr) {
        uint32_t value = 0;
        access(tlm::TLM_READ_COMMAND, addr, reinterpret_cast<unsigned char*>(&value), 4);
        return value;
    }

    tlm::tlm_response_status wr_samples(uint32_t addr, const std::vector<int16_t>& s) {
        std::vector<unsigned char> b(2 * s.size());
        for (size_t i = 0; i < s.size(); ++i) {
            const uint16_t u = static_cast<uint16_t>(s[i]);
            b[2 * i] = static_cast<unsigned char>(u & 0xFF);
            b[2 * i + 1] = static_cast<unsigned char>(u >> 8);
        }
        return access(tlm::TLM_WRITE_COMMAND, addr, b.data(), static_cast<unsigned>(b.size()));
    }

    std::vector<int16_t> rd_samples(uint32_t addr, size_t n) {
        std::vector<unsigned char> b(2 * n, 0);
        access(tlm::TLM_READ_COMMAND, addr, b.data(), static_cast<unsigned>(b.size()));
        std::vector<int16_t> s(n);
        for (size_t i = 0; i < n; ++i)
            s[i] = static_cast<int16_t>(static_cast<uint16_t>(b[2 * i]) | (static_cast<uint16_t>(b[2 * i + 1]) << 8));
        return s;
    }

    void check_text(const char* what, const std::string& got, const std::string& exp) {
        bool ok = got == exp;
        fmt::println("{} {}  {:<28} {}{}", fmt::styled(ok ? "[PASS]" : "[FAIL]", fmt::fg(ok ? fmt::color::green : fmt::color::red)),
                     sc_core::sc_time_stamp().to_string(), what, got, ok ? "" : " (expect " + exp + ")");
        if (!ok) ++fail;
    }

    void check_resp(const char* what, tlm::tlm_response_status got, tlm::tlm_response_status exp) {
        check_text(what, resp_name(got), resp_name(exp));
    }

    void write_coefs(const Coefs& c) {
        for (unsigned ch = 0; ch < Ae::CHANNELS; ++ch)
            for (unsigned sec = 0; sec < kSections; ++sec)
                for (unsigned k = 0; k < Ae::COEFS_PER_SECTION; ++k) {
                    const uint32_t idx = (ch * kSections + sec) * Ae::COEFS_PER_SECTION + k;
                    wr(Ae::REG_COEF + idx * 4, static_cast<uint32_t>(c[ch * kSections + sec][k]));
                }
    }

    size_t coef_mismatch(const Coefs& c) {
        size_t mism = 0;
        for (unsigned ch = 0; ch < Ae::CHANNELS; ++ch)
            for (unsigned sec = 0; sec < kSections; ++sec)
                for (unsigned k = 0; k < Ae::COEFS_PER_SECTION; ++k) {
                    const uint32_t idx = (ch * kSections + sec) * Ae::COEFS_PER_SECTION + k;
                    if (rd(Ae::REG_COEF + idx * 4) != static_cast<uint32_t>(c[ch * kSections + sec][k])) ++mism;
                }
        return mism;
    }

    size_t mismatch(const std::vector<int16_t>& a, const std::vector<int16_t>& b) {
        size_t m = 0;
        for (size_t i = 0; i < a.size() && i < b.size(); ++i)
            if (a[i] != b[i]) ++m;
        return m + (a.size() > b.size() ? a.size() - b.size() : b.size() - a.size());
    }

    // 复位后写入系数、音量、限幅、bypass
    void configure(const Case& c) {
        wr(Ae::REG_CONTROL, Ae::CONTROL_RESET);
        write_coefs(c.coef);
        wr(Ae::REG_VOLUME, static_cast<uint32_t>(static_cast<int32_t>(c.vol)));
        wr(Ae::REG_LIMIT, static_cast<uint32_t>(c.limit));
        m_bypass = c.bypass;
        wr(Ae::REG_CONTROL, m_bypass ? Ae::CONTROL_BYPASS : 0);
    }

    // 写 DATA_IN、FRAMES，启动并等待完成，检查耗时，返回输出帧
    std::vector<int16_t> process(const std::vector<int16_t>& in, const std::string& tag, bool verbose) {
        const uint32_t F = static_cast<uint32_t>(in.size() / 2);
        const auto& cfg = m_dut.get_configs();
        check_resp((tag + " 写 DATA_IN").c_str(), wr_samples(Ae::REG_DATA_IN, in), tlm::TLM_OK_RESPONSE);
        wr(Ae::REG_FRAMES, F);
        if (verbose) check("写 FRAMES 后 STATUS = READY", rd(Ae::REG_STATUS), Ae::STATUS_READY, 0, "", fail);
        wr(Ae::REG_CONTROL, Ae::CONTROL_START | (m_bypass ? Ae::CONTROL_BYPASS : 0));
        const sc_core::sc_time t0 = sc_core::sc_time_stamp();
        if (verbose) check("启动后 STATUS = BUSY", rd(Ae::REG_STATUS), Ae::STATUS_BUSY, 0, "", fail);
        while (rd(Ae::REG_STATUS) == Ae::STATUS_BUSY) wait(1, sc_core::SC_NS);
        const double elapsed = (sc_core::sc_time_stamp() - t0).to_seconds() * 1e9;
        check((tag + " 完成后 STATUS = DONE").c_str(), rd(Ae::REG_STATUS), Ae::STATUS_DONE, 0, "", fail);
        // 轮询步长 1 ns，每次读状态另有 access_latency，允许 1 ns + 3 次访问延迟的误差
        check((tag + " 耗时 = F × latency").c_str(), elapsed, F * cfg.latency_ns, 1.0 + 3 * cfg.access_latency_ns, "ns", fail);
        return rd_samples(Ae::REG_DATA_OUT, 2 * static_cast<size_t>(F));
    }

    void run_case(const Case& c) {
        info(("功能向量: " + c.name).c_str());
        configure(c);
        check("系数寄存器回读不一致数", coef_mismatch(c.coef), 0, 0, "个", fail);
        size_t i = 0;
        for (const Block& b : c.blocks) {
            const std::string tag = c.name + " 块" + std::to_string(i++);
            const auto out = process(b.in, tag, false);
            check((tag + " 逐位比对采样数").c_str(), mismatch(out, b.out), 0, 0, "个", fail);
            for (const Amp& a : b.amps) {
                const double got = tone_amp(out, b.frames, a.ch, a.freq);
                const std::string what = std::string(a.ch == 0 ? "L" : "R") + " " + std::to_string(static_cast<int>(a.freq)) + "Hz 幅度（理论值）";
                check(what.c_str(), got, a.exp, 0.005 * a.exp + 1.0, "LSB", fail, 40, 2);
            }
            if (c.bypass) {
                check((tag + " 旁路输出与输入相同").c_str(), mismatch(out, b.in), 0, 0, "个", fail);
            }
            if (c.name == "limit") {
                int peak = 0;
                for (int16_t v : out) peak = std::max(peak, std::abs(static_cast<int>(v)));
                check("限幅：最大 |输出| <= LIMIT", peak, c.limit, 0, "", fail);
            }
            if (c.name == "channel_isolation") {
                size_t nz = 0;
                for (size_t k = 1; k < out.size(); k += 2)
                    if (out[k] != 0) ++nz;
                check("声道独立：R 输出全零", nz, 0, 0, "个", fail);
            }
        }
    }

    // 手算小例（与参考实现无关，结果在 run_test 中给出）
    std::vector<Case> hand_cases() {
        std::vector<Case> v;
        {   // round-half-up：b0 = 0.5，输入 1,-1,3,-3 -> 0.5,-0.5,1.5,-1.5 -> 1,0,2,-1
            Case c;
            c.name = "hand_round_half_up";
            c.coef[0] = {1 << 29, 0, 0, 0, 0};
            c.blocks.push_back(Block{4, {1, 0, -1, 0, 3, 0, -3, 0}, {1, 0, 0, 0, 2, 0, -1, 0}, {}});
            v.push_back(c);
        }
        {   // 一阶 IIR：y[n] = x[n] + 0.5 y[n-1]（a1 = -0.5），冲激 1024 -> 1024,512,256,128
            Case c;
            c.name = "hand_iir_1pole";
            c.coef[0] = {1 << 30, 0, 0, -(1 << 29), 0};
            c.blocks.push_back(Block{4, {1024, 0, 0, 0, 0, 0, 0, 0}, {1024, 0, 512, 0, 256, 0, 128, 0}, {}});
            v.push_back(c);
        }
        {   // 音量 0.5（Q1.15 = 16384）：1000,-1000,3,-3 -> 500,-500,2,-1（半值向 +∞ 舍入）
            Case c;
            c.name = "hand_volume_half";
            c.vol = 16384;
            c.blocks.push_back(Block{4, {1000, 0, -1000, 0, 3, 0, -3, 0}, {500, 0, -500, 0, 2, 0, -1, 0}, {}});
            v.push_back(c);
        }
        return v;
    }

    void run_test() {
        const auto& cfg = m_dut.get_configs();

        {
            info("模型信息接口");
            info((std::string("name: ") + m_dut.get_name() + ", category: " + cfg.category).c_str());
            check("version", m_dut.get_version(), 0.1, 0, "", fail);
            check("latency（每帧）", m_dut.get_latency(), 100.0, 0, "ns", fail);
            check("latency = cycles / f", cfg.cycles_per_frame * 1e3 / cfg.clock_frequency_mhz, m_dut.get_latency(), 1e-9, "ns", fail);
            check("power", m_dut.get_power(), 4.5, 0, "mW", fail);
            check("area", m_dut.get_area(), 1.0, 0, "mm2", fail);
            check("eq_sections（与向量一致）", cfg.eq_sections, kSections, 0, "段", fail);
            check("sample_rate", cfg.sample_rate_hz, 48000, 0, "Hz", fail);
        }
        {
            info("寄存器与状态机：复位 -> 写帧数 READY -> 启动 BUSY -> 完成 DONE");
            wr(Ae::REG_CONTROL, Ae::CONTROL_RESET);
            check("复位后 STATUS = IDLE", rd(Ae::REG_STATUS), Ae::STATUS_IDLE, 0, "", fail);
            wr(Ae::REG_VOLUME, 32767);
            wr(Ae::REG_LIMIT, 32767);
            check("VOLUME 回读", rd(Ae::REG_VOLUME), 32767, 0, "", fail);
            check("LIMIT 回读", rd(Ae::REG_LIMIT), 32767, 0, "", fail);
            write_coefs(identity_coefs());
            wr(Ae::REG_CONTROL, 0);
            const std::vector<int16_t> in = {100, -100, 200, -200, 300, -300};
            const auto out = process(in, "直通 3 帧", true);
            check("单位增益直通逐位比对", mismatch(out, in), 0, 0, "个", fail);
            check("完成后 BYPASS 回读为 0", rd(Ae::REG_CONTROL), 0, 0, "", fail);
        }
        {
            info("手算小例：round-half-up、一阶 IIR、音量舍入");
            for (const Case& c : hand_cases()) run_case(c);
        }
        {
            info("功能向量：Python 参考实现逐位比对（test/fixtures）");
            for (const Case& c : m_cases) run_case(c);
        }
        {
            info("异常处理：越界、非法地址与长度、字节使能、空指针、零长度");
            wr(Ae::REG_CONTROL, Ae::CONTROL_RESET);
            wr(Ae::REG_LIMIT, 20000);
            check_resp("FRAMES = max+1 写入成功", wr(Ae::REG_FRAMES, cfg.max_frames + 1), tlm::TLM_OK_RESPONSE);
            check("FRAMES 越界 STATUS = ERROR", rd(Ae::REG_STATUS), Ae::STATUS_ERROR, 0, "", fail);
            wr(Ae::REG_CONTROL, Ae::CONTROL_START);
            check("ERROR 下启动无效，STATUS 仍为 ERROR", rd(Ae::REG_STATUS), Ae::STATUS_ERROR, 0, "", fail);
            wr(Ae::REG_CONTROL, Ae::CONTROL_RESET);
            check("RESET 清除 ERROR", rd(Ae::REG_STATUS), Ae::STATUS_IDLE, 0, "", fail);
            wr(Ae::REG_LIMIT, 32768);
            check("LIMIT 越界 STATUS = ERROR", rd(Ae::REG_STATUS), Ae::STATUS_ERROR, 0, "", fail);
            check("LIMIT 越界不写入（仍为 20000）", rd(Ae::REG_LIMIT), 20000, 0, "", fail);
            wr(Ae::REG_LIMIT, 20000);
            check("合法 LIMIT 写入清除 ERROR", rd(Ae::REG_STATUS), Ae::STATUS_IDLE, 0, "", fail);
            check_resp("DATA_IN 越界（偏移 4096 起）",
                       wr_samples(Ae::REG_DATA_IN + cfg.max_frames * Ae::FRAME_BYTES, {1, 2}), tlm::TLM_ADDRESS_ERROR_RESPONSE);
            check_resp("DATA_IN 总长超过缓冲区",
                       wr_samples(Ae::REG_DATA_IN, std::vector<int16_t>(cfg.max_frames * 2 + 1, 0)), tlm::TLM_ADDRESS_ERROR_RESPONSE);
            unsigned char odd_off[2] = {1, 2};
            check_resp("DATA_IN 奇数偏移", access(tlm::TLM_WRITE_COMMAND, Ae::REG_DATA_IN + 1, odd_off, 2), tlm::TLM_ADDRESS_ERROR_RESPONSE);
            unsigned char odd_len[3] = {1, 2, 3};
            check_resp("DATA_IN 奇数长度", access(tlm::TLM_WRITE_COMMAND, Ae::REG_DATA_IN, odd_len, 3), tlm::TLM_ADDRESS_ERROR_RESPONSE);
            rd_samples(Ae::REG_DATA_OUT, 2);
            check_resp("未 DONE 读 DATA_OUT", m_resp, tlm::TLM_ADDRESS_ERROR_RESPONSE);
            uint32_t v = 0;
            access(tlm::TLM_READ_COMMAND, 0x0020, reinterpret_cast<unsigned char*>(&v), 4);
            check_resp("非法地址读", m_resp, tlm::TLM_ADDRESS_ERROR_RESPONSE);
            check_resp("非法地址写", wr(0x0020, 1), tlm::TLM_ADDRESS_ERROR_RESPONSE);
            unsigned char b2[2] = {0, 0};
            check_resp("寄存器长度非 4", access(tlm::TLM_WRITE_COMMAND, Ae::REG_VOLUME, b2, 2), tlm::TLM_ADDRESS_ERROR_RESPONSE);
            check_resp("系数区越界（末地址之后）", wr(Ae::REG_COEF + 2 * kSections * Ae::COEFS_PER_SECTION * 4, 0), tlm::TLM_ADDRESS_ERROR_RESPONSE);
            check_resp("系数区末字可写", wr(Ae::REG_COEF + 2 * kSections * Ae::COEFS_PER_SECTION * 4 - 4, 0), tlm::TLM_OK_RESPONSE);
            uint32_t one = 1;
            unsigned char be[4] = {0xFF, 0xFF, 0xFF, 0xFF};
            check_resp("字节使能 -> 通用错误", access(tlm::TLM_WRITE_COMMAND, Ae::REG_VOLUME, reinterpret_cast<unsigned char*>(&one), 4, be),
                       tlm::TLM_GENERIC_ERROR_RESPONSE);
            check_resp("空指针 -> 通用错误", access(tlm::TLM_WRITE_COMMAND, Ae::REG_VOLUME, nullptr, 4), tlm::TLM_GENERIC_ERROR_RESPONSE);
            check_resp("零长度 -> 通用错误", access(tlm::TLM_WRITE_COMMAND, Ae::REG_VOLUME, reinterpret_cast<unsigned char*>(&one), 0),
                       tlm::TLM_GENERIC_ERROR_RESPONSE);
        }
        {
            info("忙时访问：计算中仅接受 RESET，结果不受拒绝访问影响");
            wr(Ae::REG_CONTROL, Ae::CONTROL_RESET);
            write_coefs(identity_coefs());
            wr(Ae::REG_VOLUME, 32767);
            wr(Ae::REG_LIMIT, 32767);
            wr(Ae::REG_CONTROL, 0);
            std::vector<int16_t> in(2 * cfg.max_frames);
            for (size_t i = 0; i < in.size(); ++i) in[i] = static_cast<int16_t>((i * 37) % 20001) - 10000;
            wr_samples(Ae::REG_DATA_IN, in);
            wr(Ae::REG_FRAMES, cfg.max_frames);
            wr(Ae::REG_CONTROL, Ae::CONTROL_START);
            check("BUSY 中 STATUS = BUSY", rd(Ae::REG_STATUS), Ae::STATUS_BUSY, 0, "", fail);
            check_resp("BUSY 写 VOLUME", wr(Ae::REG_VOLUME, 1), tlm::TLM_ADDRESS_ERROR_RESPONSE);
            check_resp("BUSY 写 LIMIT", wr(Ae::REG_LIMIT, 1), tlm::TLM_ADDRESS_ERROR_RESPONSE);
            check_resp("BUSY 写 FRAMES", wr(Ae::REG_FRAMES, 10), tlm::TLM_ADDRESS_ERROR_RESPONSE);
            check_resp("BUSY 写 START", wr(Ae::REG_CONTROL, Ae::CONTROL_START), tlm::TLM_ADDRESS_ERROR_RESPONSE);
            check_resp("BUSY 写 BYPASS", wr(Ae::REG_CONTROL, Ae::CONTROL_BYPASS), tlm::TLM_ADDRESS_ERROR_RESPONSE);
            check_resp("BUSY 写 COEF", wr(Ae::REG_COEF, 0), tlm::TLM_ADDRESS_ERROR_RESPONSE);
            check_resp("BUSY 写 DATA_IN", wr_samples(Ae::REG_DATA_IN, {1, 2}), tlm::TLM_ADDRESS_ERROR_RESPONSE);
            rd_samples(Ae::REG_DATA_OUT, 2);
            check_resp("BUSY 读 DATA_OUT", m_resp, tlm::TLM_ADDRESS_ERROR_RESPONSE);
            check("BUSY 读 VOLUME 不受限制（仍为 32767）", rd(Ae::REG_VOLUME), 32767, 0, "", fail);
            check("拒绝访问后 STATUS 仍为 BUSY", rd(Ae::REG_STATUS), Ae::STATUS_BUSY, 0, "", fail);
            while (rd(Ae::REG_STATUS) == Ae::STATUS_BUSY) wait(1, sc_core::SC_NS);
            check("完成后 STATUS = DONE", rd(Ae::REG_STATUS), Ae::STATUS_DONE, 0, "", fail);
            check("输出与输入逐位一致（忙时拒绝访问未影响结果）", mismatch(rd_samples(Ae::REG_DATA_OUT, in.size()), in), 0, 0, "个", fail);
        }
        {
            info("计算中复位：中止计算、保持 IDLE，之后重新运行向量逐位一致");
            wr(Ae::REG_FRAMES, cfg.max_frames);
            wr(Ae::REG_CONTROL, Ae::CONTROL_START);
            wait(500, sc_core::SC_NS);
            check("计算中 STATUS = BUSY", rd(Ae::REG_STATUS), Ae::STATUS_BUSY, 0, "", fail);
            check_resp("计算中 RESET 写入", wr(Ae::REG_CONTROL, Ae::CONTROL_RESET), tlm::TLM_OK_RESPONSE);
            check("RESET 后 STATUS = IDLE", rd(Ae::REG_STATUS), Ae::STATUS_IDLE, 0, "", fail);
            wait(cfg.max_frames * cfg.latency_ns + 100, sc_core::SC_NS);
            check("原计算时刻过后仍为 IDLE", rd(Ae::REG_STATUS), Ae::STATUS_IDLE, 0, "", fail);
            rd_samples(Ae::REG_DATA_OUT, 2);
            check_resp("RESET 后读 DATA_OUT", m_resp, tlm::TLM_ADDRESS_ERROR_RESPONSE);
            for (const Case& c : m_cases)
                if (c.name == "random_eq_stream") run_case(c);
        }
        info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
    }
};

} // namespace


int sc_main(int argc, char* argv[]) {
    const auto test_dir = std::filesystem::path(__FILE__).parent_path();
    const std::string config_file = (argc > 1) ? argv[1]
        : (test_dir / "../json/audio_eq_fc.json").string();
    const std::string fixture = (argc > 2) ? argv[2]
        : (test_dir / "fixtures/audio_eq_vectors.txt").string();

    std::vector<Case> cases;
    if (!load_cases(fixture, cases)) {
        std::cerr << "Cannot load test vectors: " << fixture << std::endl;
        return 1;
    }

    Ae dut("audio_eq_fc", config_file);
    Test_Initiator tb("Test_Initiator", dut, std::move(cases));
    tb.initiator_socket.bind(dut.target_socket);

    std::cout << "--- Simulation begin ---" << std::endl;
    sc_core::sc_start();
    std::cout << "--- Simulation finished at " << sc_core::sc_time_stamp() << " ---" << std::endl;
    return tb.fail == 0 ? 0 : 1;
}
