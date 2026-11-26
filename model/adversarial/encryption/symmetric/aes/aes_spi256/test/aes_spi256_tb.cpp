#include "aes_spi256.h"

#include "utils/verification.h"

#include <tlm_utils/simple_initiator_socket.h>

#include <cstdint>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

// ============================================================
// aes_spi256 功能测试（对抗-加解密-分组密码-AES）
//   0. 模型信息接口：name / version / latency / power / area 与 json 一致，功耗与面积与数据手册一致
//   1. 复位默认值与身份寄存器：配置生效
//   2. 寄存器访问：只写回读、只读与未定义地址、CONTROL 镜像
//   3. 协议异常：非对齐、越界、字节使能、数据长度、未初始化 NEXT、INIT 与 NEXT 同时置位
//   4. 密钥复用与方向切换：AES-128 / AES-256，AES-128 时 KEY4～KEY7 不参与，密钥长度不匹配被拒绝
//   5. 运算中：忙时拒绝写入与再次启动，复位中止运算并保持 READY；复位后重新 INIT 的完成时刻不受旧运算影响
//   6. 时序：INIT 与 NEXT 的完成时刻等于 json 事件延迟
//   7. FIPS 197 / SP 800-38A 标准向量 20 项
//   8. OpenSSL 交叉向量 44 项（固定种子 0x0A35C0DE）
//   9. 配置校验：合法 json 通过，重复键、未知字段、缺项、越界值等非法输入被拒绝
// 用法：aes_spi256_tb <json> <fixtures 目录> [inject]
//   inject 为负对照：将第一项标准向量的期望值改坏一位，此时测试台必须返回 1
// 寄存器按 TLM 字节地址访问（字地址 × 4），数据按主机小端字节序编码（与模型一致）。
// ============================================================

namespace {

enum : unsigned {
    NAME0 = 0,
    NAME1 = 1,
    VERSION = 2,
    CTRL = 8,
    STATUS = 9,
    CONFIG = 10,
    KEY0 = 16,
    BLOCK0 = 32,
    RESULT0 = 48
};
constexpr uint32_t ST_READY = 0x1;
constexpr uint32_t ST_VALID = 0x2;
constexpr uint32_t CTRL_INIT = 0x1;
constexpr uint32_t CTRL_NEXT = 0x2;
const sc_core::sc_time TPOLL(1, sc_core::SC_NS);

struct Vec {
    std::string id;
    unsigned bits = 0;
    unsigned enc = 0;
    std::string key;
    std::string input;
    std::string expected;
};

std::vector<Vec> read_vectors(const std::string& path, size_t expect_count) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot open " + path);
    std::vector<Vec> v;
    for (Vec c; f >> c.id >> c.bits >> c.enc >> c.key >> c.input >> c.expected;) {
        c.key.resize(64, '0');   // AES-128 只使用前 32 位，其余补 0
        v.push_back(c);
    }
    if (v.size() != expect_count) throw std::runtime_error(path + ": unexpected vector count");
    return v;
}

std::string read_file(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot open " + path);
    return std::string(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
}

uint32_t word_of(const std::string& hex, unsigned i) {
    return static_cast<uint32_t>(std::stoul(hex.substr(i * 8, 8), nullptr, 16));
}

std::string hex32(uint32_t v) {
    std::ostringstream s;
    s << "0x" << std::uppercase << std::hex << std::setw(8) << std::setfill('0') << v;
    return s.str();
}

std::string hex_word(uint32_t v) {
    std::ostringstream s;
    s << std::hex << std::setw(8) << std::setfill('0') << v;
    return s.str();
}

unsigned char* bytes_of(uint32_t& v) { return reinterpret_cast<unsigned char*>(&v); }

const char* status_name(tlm::tlm_response_status s) {
    switch (s) {
    case tlm::TLM_OK_RESPONSE: return "TLM_OK_RESPONSE";
    case tlm::TLM_INCOMPLETE_RESPONSE: return "TLM_INCOMPLETE_RESPONSE";
    case tlm::TLM_GENERIC_ERROR_RESPONSE: return "TLM_GENERIC_ERROR_RESPONSE";
    case tlm::TLM_ADDRESS_ERROR_RESPONSE: return "TLM_ADDRESS_ERROR_RESPONSE";
    case tlm::TLM_COMMAND_ERROR_RESPONSE: return "TLM_COMMAND_ERROR_RESPONSE";
    case tlm::TLM_BURST_ERROR_RESPONSE: return "TLM_BURST_ERROR_RESPONSE";
    case tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE: return "TLM_BYTE_ENABLE_ERROR_RESPONSE";
    }
    return "UNKNOWN";
}

const std::string kZeroBlock(32, '0');

}  // namespace


class Test_Initiator : public sc_core::sc_module {
public:
    enum class Mode { Full, Alternate };

    tlm_utils::simple_initiator_socket<Test_Initiator> initiator_socket;
    size_t pass = 0;
    size_t fail = 0;
    sc_core::sc_event done;   // 测试结束时通知

    SC_HAS_PROCESS(Test_Initiator);
    // after 非空时，本测试台在 after 事件之后才开始，使两个测试台的日志不交错
    Test_Initiator(sc_core::sc_module_name name, AesSpi256& dut, Mode mode, const std::string& fixtures,
                   const std::string& json_text, bool inject_fault, sc_core::sc_event* after = nullptr)
        : sc_module(name), initiator_socket("initiator_socket"), m_dut(dut), m_mode(mode), m_json(json_text),
          m_inject(inject_fault) {
        m_after = after;
        m_standard = read_vectors(fixtures + "/aes_standard.txt", 20);
        m_extended = read_vectors(fixtures + "/aes_extended.txt", 44);
        SC_THREAD(run_test);
    }

private:
    AesSpi256& m_dut;
    Mode m_mode;
    std::string m_json;
    bool m_inject;
    std::vector<Vec> m_standard;
    std::vector<Vec> m_extended;
    sc_core::sc_event* m_after = nullptr;

    // ---------------- TLM 访问 ----------------
    tlm::tlm_response_status access(tlm::tlm_command cmd, uint32_t addr, unsigned char* data, unsigned len,
                                    unsigned char* byte_enable = nullptr) {
        tlm::tlm_generic_payload t;
        t.set_command(cmd);
        t.set_address(addr);
        t.set_data_ptr(data);
        t.set_data_length(len);
        t.set_streaming_width(len);
        t.set_byte_enable_ptr(byte_enable);
        t.set_byte_enable_length(byte_enable ? len : 0);
        t.set_dmi_allowed(false);
        t.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
        sc_core::sc_time delay = sc_core::SC_ZERO_TIME;
        initiator_socket->b_transport(t, delay);
        wait(delay);
        return t.get_response_status();
    }
    uint32_t get(unsigned word) {
        uint32_t v = 0;
        if (access(tlm::TLM_READ_COMMAND, word * 4, bytes_of(v), 4) != tlm::TLM_OK_RESPONSE)
            throw std::runtime_error("read word " + hex32(word) + " failed");
        return v;
    }
    tlm::tlm_response_status put_status(unsigned word, uint32_t value) {
        uint32_t v = value;
        return access(tlm::TLM_WRITE_COMMAND, word * 4, bytes_of(v), 4);
    }
    void put(unsigned word, uint32_t value) {
        if (put_status(word, value) != tlm::TLM_OK_RESPONSE)
            throw std::runtime_error("write word " + hex32(word) + " failed");
    }

    // ---------------- 协议辅助 ----------------
    void idle() {
        for (unsigned i = 0; i < 1000; i++) {
            if (get(STATUS) & ST_READY) return;
            wait(25, sc_core::SC_NS);
        }
        throw std::runtime_error("timeout waiting READY");
    }
    std::string output() {
        std::ostringstream s;
        for (unsigned i = 0; i < 4; i++) s << hex_word(get(RESULT0 + i));
        return s.str();
    }
    void load_key(const Vec& c) {
        for (unsigned i = 0; i < 8; i++) put(KEY0 + i, word_of(c.key, i));
    }
    void load_block(const std::string& input) {
        for (unsigned i = 0; i < 4; i++) put(BLOCK0 + i, word_of(input, i));
    }
    void init_key(const Vec& c) {
        idle();
        load_key(c);
        put(CONFIG, c.bits == 256 ? 2u : 0u);
        put(CTRL, CTRL_INIT);
        idle();
    }
    std::string next_block(unsigned bits, unsigned enc, const std::string& input) {
        idle();
        put(CONFIG, (bits == 256 ? 2u : 0u) | enc);
        load_block(input);
        put(CTRL, CTRL_NEXT);
        idle();
        return output();
    }
    static double ns_since(const sc_core::sc_time& t0) {
        // 以 ps 整数计算再换算为 ns，避免浮点换算误差
        return static_cast<double>((sc_core::sc_time_stamp() - t0).value()) / 1000.0;
    }
    // 从写 CONTROL 到 READY 置位的仿真时间（INIT），CONFIG 由调用方事先写好
    double timed_init(const Vec& c) {
        idle();
        load_key(c);
        put(CONFIG, c.bits == 256 ? 2u : 0u);
        const sc_core::sc_time t0 = sc_core::sc_time_stamp();
        put(CTRL, CTRL_INIT);
        while ((get(STATUS) & ST_READY) == 0) wait(TPOLL);
        const double ns = ns_since(t0);
        idle();
        return ns;
    }
    // 从写 CONTROL 到 VALID 置位的仿真时间（NEXT）
    double timed_next(unsigned bits, unsigned enc, const std::string& input) {
        idle();
        put(CONFIG, (bits == 256 ? 2u : 0u) | enc);
        load_block(input);
        const sc_core::sc_time t0 = sc_core::sc_time_stamp();
        put(CTRL, CTRL_NEXT);
        while ((get(STATUS) & ST_VALID) == 0) wait(TPOLL);
        return ns_since(t0);
    }

    // ---------------- 检查输出（verification.h 风格） ----------------
    void mark(const char* what, bool ok, const std::string& detail) {
        fmt::println("{} {}  {:<40} {}", fmt::styled(ok ? "[PASS]" : "[FAIL]", fmt::fg(ok ? fmt::color::green : fmt::color::red)),
                     sc_core::sc_time_stamp().to_string(), what, detail);
        if (ok) ++pass;
        else ++fail;
    }
    void num(const char* what, double got, double exp, double tol, const char* unit) {
        const size_t before = fail;
        check(what, got, exp, tol, unit, fail);
        if (fail == before) ++pass;
    }
    void txt(const char* what, const std::string& got, const std::string& exp) {
        const bool ok = got == exp;
        mark(what, ok, ok ? got : got + " (expect " + exp + ")");
    }
    void val(const char* what, uint32_t got, uint32_t exp) { txt(what, hex32(got), hex32(exp)); }
    void resp(const char* what, tlm::tlm_response_status got, tlm::tlm_response_status exp) {
        const bool ok = got == exp;
        mark(what, ok, ok ? status_name(got) : std::string(status_name(got)) + " (expect " + status_name(exp) + ")");
    }

    void config_case(const char* what, const std::string& text, bool accept) {
        bool ok = false;
        std::string detail;
        try {
            AesSpi256::from_json_text(text);
            ok = accept;
            detail = accept ? "accepted" : "accepted (expect CONFIG_ERROR)";
        } catch (const std::runtime_error& e) {
            const std::string msg = e.what();
            ok = !accept && msg.find("CONFIG_ERROR") != std::string::npos;
            detail = msg;
        }
        mark(what, ok, detail);
    }

    // ---------------- 测试流程 ----------------
    void run_test() {
        if (m_after) wait(*m_after);
        try {
            if (m_mode == Mode::Full) run_full();
            else run_alternate();
        } catch (const std::exception& e) {
            fmt::println("[FAIL] 未预期的异常：{}", e.what());
            ++fail;
        }
        const std::string summary = "检查项合计 " + std::to_string(pass + fail) + " 项，PASS " + std::to_string(pass) +
                                    "，FAIL " + std::to_string(fail);
        info(summary.c_str());
        done.notify(sc_core::SC_ZERO_TIME);
    }

    void run_full() {
        const auto& cfg = m_dut.get_configs();
        const Vec& s1 = m_standard[0];   // STD-01，AES-128 加密
        const Vec& s3 = m_standard[2];   // STD-03，AES-256 加密

        info("模型信息接口与功耗、面积");
        txt("name", m_dut.get_name(), "aes_spi256");
        txt("category", cfg.category, "对抗-加解密");
        num("version", m_dut.get_version(), 1.1, 0, "");
        num("latency（NEXT，每分组）", m_dut.get_latency(), 200.0, 0, "ns");
        num("init latency（INIT）", m_dut.get_init_latency(), 100.0, 0, "ns");
        num("power（典型工况）", m_dut.get_power(), 0.976906, 1e-9, "mW");
        num("power 与数据手册 0.98 mW 相差不超过 10%", m_dut.get_power(), 0.98, 0.098, "mW");
        txt("power 工艺角", cfg.power_process_corner, "TT");
        num("power 温度", cfg.power_temperature_c, 25.0, 0, "C");
        num("power 核心供电 VDD", cfg.power_core_vdd_v, 0.9, 0, "V");
        num("power IO 供电 VDDD", cfg.power_io_vddd_v, 3.3, 0, "V");
        num("power 核心时钟", cfg.power_core_clock_mhz, 40.0, 0, "MHz");
        num("power SPI 时钟", cfg.power_spi_clock_mhz, 4.0, 0, "MHz");
        num("power MISO 负载", cfg.power_miso_load_pf, 10.0, 0, "pF");
        num("area（裸片 0.56 mm × 0.56 mm）", m_dut.get_area(), 0.3136, 1e-9, "mm2");

        info("复位默认值与身份寄存器（配置生效）");
        m_dut.reset();
        val("NAME0", get(NAME0), 0x61657320);
        val("NAME1", get(NAME1), 0x20202020);
        val("VERSION", get(VERSION), 0x302e3630);
        val("STATUS 复位后 READY", get(STATUS), ST_READY);
        val("CTRL 复位默认值（方向与密钥长度）", get(CTRL),
            (cfg.default_key_bits == 256 ? 8u : 0u) | (cfg.default_encrypt ? 4u : 0u));
        txt("RESULT0～3 复位后为 0", output(), kZeroBlock);

        info("寄存器访问：只写回读、只读与未定义地址、CONTROL 镜像");
        put(CONFIG, 3);
        put(KEY0, 0xA5A55A5A);
        put(BLOCK0, 0x12345678);
        val("只写 CONFIG 回读为 0", get(CONFIG), 0);
        val("只写 KEY0 回读为 0", get(KEY0), 0);
        val("只写 BLOCK0 回读为 0", get(BLOCK0), 0);
        val("CTRL 镜像 AES-256 / 加密", get(CTRL), 0x0C);
        put(NAME0, 0);
        put(STATUS, 0);
        val("只读 NAME0 写入不改变", get(NAME0), 0x61657320);
        val("只读 STATUS 写入不改变", get(STATUS), ST_READY);
        put(3, 0xFFFFFFFF);
        put(0xFF, 0xFFFFFFFF);
        val("未定义地址 0x03 读为 0", get(3), 0);
        val("未定义地址 0xFF 读为 0", get(0xFF), 0);

        info("协议异常：非对齐、越界、字节使能、数据长度、非法操作");
        m_dut.reset();
        unsigned char buf[4] = {0, 0, 0, 0};
        unsigned char be[4] = {0xFF, 0xFF, 0xFF, 0xFF};
        resp("非对齐读 0x01 -> 地址错误", access(tlm::TLM_READ_COMMAND, 0x01, buf, 4), tlm::TLM_ADDRESS_ERROR_RESPONSE);
        resp("非对齐写 0x22 -> 地址错误", access(tlm::TLM_WRITE_COMMAND, 0x22, buf, 4), tlm::TLM_ADDRESS_ERROR_RESPONSE);
        resp("越界读 0x400 -> 地址错误", access(tlm::TLM_READ_COMMAND, 0x400, buf, 4), tlm::TLM_ADDRESS_ERROR_RESPONSE);
        resp("字节使能非空 -> 通用错误", access(tlm::TLM_WRITE_COMMAND, 0, buf, 4, be), tlm::TLM_GENERIC_ERROR_RESPONSE);
        resp("数据长度 2 -> 通用错误", access(tlm::TLM_READ_COMMAND, 0, buf, 2), tlm::TLM_GENERIC_ERROR_RESPONSE);
        resp("未初始化 NEXT -> 地址错误", put_status(CTRL, CTRL_NEXT), tlm::TLM_ADDRESS_ERROR_RESPONSE);
        val("NEXT 被拒绝后 STATUS 仍为 READY", get(STATUS), ST_READY);
        txt("NEXT 被拒绝后 RESULT 为 0", output(), kZeroBlock);
        resp("INIT 与 NEXT 同时置位 -> 地址错误", put_status(CTRL, 3), tlm::TLM_ADDRESS_ERROR_RESPONSE);

        info("密钥复用与方向切换（不重新 INIT），AES-128 与 AES-256");
        m_dut.reset();
        init_key(s1);
        val("INIT 完成后 STATUS = READY", get(STATUS), ST_READY);
        txt("AES-128 加密（STD-01）", next_block(128, 1, s1.input), s1.expected);
        txt("同一密钥切换为解密，不重新 INIT（STD-01）", next_block(128, 0, s1.expected), s1.input);
        val("NEXT 完成后 STATUS = READY | VALID", get(STATUS), 3);
        init_key(s3);
        txt("AES-256 加密（STD-03）", next_block(256, 1, s3.input), s3.expected);
        txt("同一密钥切换为解密，不重新 INIT（STD-03）", next_block(256, 0, s3.expected), s3.input);
        Vec s1x = s1;
        s1x.key.replace(32, 32, std::string(32, 'f'));
        init_key(s1x);
        txt("AES-128 时 KEY4～KEY7 不参与运算", next_block(128, 1, s1.input), s1.expected);
        put(CONFIG, 2);
        resp("密钥长度与展开密钥不符 -> NEXT 地址错误", put_status(CTRL, CTRL_NEXT), tlm::TLM_ADDRESS_ERROR_RESPONSE);

        info("运算中：忙时拒绝写入与再次启动，复位中止运算");
        m_dut.reset();
        init_key(s1);
        put(CONFIG, 0);
        load_block(s1.input);
        put(CTRL, CTRL_NEXT);
        wait(25, sc_core::SC_NS);
        val("运算中 READY 位为 0（BUSY）", get(STATUS) & ST_READY, 0);
        resp("运算中写 KEY0 -> 地址错误", put_status(KEY0, 0), tlm::TLM_ADDRESS_ERROR_RESPONSE);
        resp("运算中再次启动 -> 地址错误", put_status(CTRL, CTRL_NEXT), tlm::TLM_ADDRESS_ERROR_RESPONSE);
        m_dut.reset();
        val("复位后 STATUS = READY", get(STATUS), ST_READY);
        txt("复位后 RESULT 为 0", output(), kZeroBlock);
        wait(1, sc_core::SC_US);
        val("1 μs 后 STATUS 仍为 READY", get(STATUS), ST_READY);
        txt("1 μs 后 RESULT 仍为 0", output(), kZeroBlock);

        info("复位取消的 INIT 不影响重新 INIT 的完成时刻");
        m_dut.reset();
        idle();
        load_key(s1);
        put(CONFIG, 0);
        put(CTRL, CTRL_INIT);
        wait(50, sc_core::SC_NS);
        m_dut.reset();
        wait(10, sc_core::SC_NS);
        num("重新 INIT 完成时刻 = init latency", timed_init(s1), m_dut.get_init_latency(), 1.0, "ns");
        txt("重新 INIT 后 AES-128 加密结果", next_block(128, 1, s1.input), s1.expected);

        info("时序：INIT 与 NEXT 的完成时刻等于 json 事件延迟");
        m_dut.reset();
        num("INIT 完成时刻 = init_latency", timed_init(s1), m_dut.get_init_latency(), 1.0, "ns");
        num("NEXT 完成时刻 = latency", timed_next(128, 1, s1.input), m_dut.get_latency(), 1.0, "ns");
        txt("时序测试后 AES-128 加密结果", output(), s1.expected);

        info("FIPS 197 / SP 800-38A 标准向量（20 项）");
        for (const auto& v : m_standard) {
            init_key(v);
            std::string exp = v.expected;
            if (m_inject && v.id == "STD-01") exp.back() = exp.back() == '0' ? '1' : '0';   // 负对照：改坏一位
            const std::string label = v.id + " AES-" + std::to_string(v.bits) + (v.enc ? " 加密" : " 解密");
            txt(label.c_str(), next_block(v.bits, v.enc, v.input), exp);
        }

        info("OpenSSL 交叉向量（44 项，固定种子 0x0A35C0DE）");
        for (const auto& v : m_extended) {
            init_key(v);
            const std::string label = v.id + " AES-" + std::to_string(v.bits) + (v.enc ? " 加密" : " 解密");
            txt(label.c_str(), next_block(v.bits, v.enc, v.input), v.expected);
        }

        info("配置校验：合法 json 通过，非法 json 与非法字段被拒绝");
        config_case("解析 json 配置", m_json, true);
        const std::string anchor = "\"version\": {";
        std::string dup = m_json;
        dup.replace(dup.find(anchor), anchor.size(),
                    "\"version\": {\"type\": \"float\", \"value\": 9.9, \"editable\": false}, \"version\": {");
        config_case("重复键 version 被拒绝", dup, false);
        std::string nan_text = m_json;
        nan_text.replace(nan_text.find("\"value\": 200.0,"), 15, "\"value\": NaN,");
        config_case("非有限数 NaN 被拒绝", nan_text, false);

        const nlohmann::json base = nlohmann::json::parse(m_json);
        auto mutated = [&base](const std::function<void(nlohmann::json&)>& fn) {
            nlohmann::json j = base;
            fn(j);
            return j.dump();
        };
        config_case("未知字段 area_um2 被拒绝", mutated([](nlohmann::json& j) { j["area_um2"] = nullptr; }), false);
        config_case("缺项 latency 被拒绝", mutated([](nlohmann::json& j) { j.erase("latency"); }), false);
        config_case("寄存器映射改动 ctrl_word=12 被拒绝",
                    mutated([](nlohmann::json& j) { j["ctrl_word"]["value"] = 12; }), false);
        config_case("密钥长度 192 被拒绝", mutated([](nlohmann::json& j) { j["default_key_bits"]["value"] = 192; }), false);
        config_case("布尔值方向被拒绝", mutated([](nlohmann::json& j) { j["default_encrypt"]["value"] = true; }), false);
        config_case("事件延迟越界 5000 ns 被拒绝", mutated([](nlohmann::json& j) { j["init_latency"]["value"] = 5000.0; }), false);
        config_case("功耗来源为空被拒绝", mutated([](nlohmann::json& j) { j["power"]["source"] = ""; }), false);
        config_case("功耗非正被拒绝", mutated([](nlohmann::json& j) { j["power"]["value"] = 0.0; }), false);
        config_case("面积为 null 被拒绝", mutated([](nlohmann::json& j) { j["area"]["value"] = nullptr; }), false);
        config_case("功耗条件缺项 power_core_vdd 被拒绝", mutated([](nlohmann::json& j) { j.erase("power_core_vdd"); }), false);
        config_case("空文件被拒绝", "", false);
        config_case("模型版本不符被拒绝",
                    mutated([](nlohmann::json& j) { j["model_revision"]["value"] = "AES-SPI256-TLM-v1.0"; }), false);
        config_case("非校准时序范围改动被拒绝",
                    mutated([](nlohmann::json& j) { j["timing_scope"]["value"] = "calibrated"; }), false);
    }

    void run_alternate() {
        info("配置生效：备用 json 改为 AES-256、加密默认、INIT 125 ns、NEXT 250 ns");
        const Vec& s3 = m_standard[2];
        m_dut.reset();
        val("复位后 CTRL 反映 AES-256 / 加密默认", get(CTRL), 0x0C);
        num("INIT 延迟取自 json", m_dut.get_init_latency(), 125.0, 0, "ns");
        num("NEXT 延迟取自 json", m_dut.get_latency(), 250.0, 0, "ns");
        // 不写 CONFIG：复位默认值直接决定密钥长度与方向
        idle();
        load_key(s3);
        const sc_core::sc_time t0 = sc_core::sc_time_stamp();
        put(CTRL, CTRL_INIT);
        while ((get(STATUS) & ST_READY) == 0) wait(TPOLL);
        num("INIT 完成时刻 = 125 ns", ns_since(t0), 125.0, 1.0, "ns");
        load_block(s3.input);
        const sc_core::sc_time t1 = sc_core::sc_time_stamp();
        put(CTRL, CTRL_NEXT);
        while ((get(STATUS) & ST_VALID) == 0) wait(TPOLL);
        num("NEXT 完成时刻 = 250 ns", ns_since(t1), 250.0, 1.0, "ns");
        txt("默认 AES-256 加密结果（不写 CONFIG，STD-03）", output(), s3.expected);
    }
};


int sc_main(int argc, char* argv[]) {
    const std::string json_path = (argc > 1) ? argv[1] : "../../json/aes_spi256.json";
    const std::string fixtures = (argc > 2) ? argv[2] : "../../test/fixtures";
    const bool inject = argc > 3 && std::string(argv[3]) == "inject";
    try {
        const std::string json_text = read_file(json_path);
        AesSpi256 dut("aes_spi256", json_path);

        // 备用配置经同一 json 解析路径构造：改动复位默认值与事件延迟
        nlohmann::json alt = nlohmann::json::parse(json_text);
        alt["default_key_bits"]["value"] = 256;
        alt["default_encrypt"]["value"] = 1;
        alt["init_latency"]["value"] = 125.0;
        alt["latency"]["value"] = 250.0;
        AesSpi256 dut_alt("aes_alt", AesSpi256::from_json_text(alt.dump()));

        Test_Initiator tb("Test_Initiator", dut, Test_Initiator::Mode::Full, fixtures, json_text, inject);
        Test_Initiator tb_alt("Test_Initiator_alt", dut_alt, Test_Initiator::Mode::Alternate, fixtures, "", false,
                              &tb.done);
        tb.initiator_socket.bind(dut.target_socket);
        tb_alt.initiator_socket.bind(dut_alt.target_socket);

        std::cout << "--- Simulation begin ---" << std::endl;
        sc_core::sc_start();
        std::cout << "--- Simulation finished at " << sc_core::sc_time_stamp() << " ---" << std::endl;
        return (tb.fail == 0 && tb_alt.fail == 0) ? 0 : 1;
    } catch (const std::exception& e) {
        std::cerr << "CONFIG_OR_INPUT_ERROR " << e.what() << std::endl;
        return 2;
    }
}
