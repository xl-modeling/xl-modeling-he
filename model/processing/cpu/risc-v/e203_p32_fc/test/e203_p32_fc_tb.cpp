#include "e203_p32_fc.h"

#include "utils/verification.h"

#include <tlm_utils/simple_initiator_socket.h>

#include <array>
#include <fstream>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

using namespace sc_core;

// ============================================================
// e203_p32_fc 功能测试
//   0. 模型信息接口 name / version / latency / power / area / isa
//   1. TLM 事务边界：未对齐、越界、突发长度、字节使能、空数据、非法命令、只读写入等 11 类拒绝
//   2. 62 个共同程序（RV32I/M/A/C、点积、CRC32、存储、CSR 应用）逐个复位、装载、启动，
//      检查完成码 = 1、完成邮箱、状态寄存器和指令/存储计数
//   3. 忙状态拒绝：运行中写程序空间和重复启动返回错误
//   4. 负对照：将 rv32ui-simple 的完成码改为 3，模型必须报告失败
// ============================================================

namespace {
using State = E203P32Fc::State;
constexpr std::uint32_t memory = E203P32Fc::memory_base;

// 布尔检查，输出风格与 utils/verification.h 的 check() 一致
void check_bool(const char* what, bool ok, size_t& fail_counter) {
    fmt::println("{} {}  {:<44} {}",
                 fmt::styled(ok ? "[PASS]" : "[FAIL]", fmt::fg(ok ? fmt::color::green : fmt::color::red)),
                 sc_core::sc_time_stamp().to_string(), what, ok ? "符合预期" : "不符合预期");
    if (!ok) ++fail_counter;
}

const char* status_name(tlm::tlm_response_status status) {
    switch (status) {
        case tlm::TLM_OK_RESPONSE: return "TLM_OK_RESPONSE";
        case tlm::TLM_ADDRESS_ERROR_RESPONSE: return "TLM_ADDRESS_ERROR_RESPONSE";
        case tlm::TLM_COMMAND_ERROR_RESPONSE: return "TLM_COMMAND_ERROR_RESPONSE";
        case tlm::TLM_BURST_ERROR_RESPONSE: return "TLM_BURST_ERROR_RESPONSE";
        case tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE: return "TLM_BYTE_ENABLE_ERROR_RESPONSE";
        case tlm::TLM_GENERIC_ERROR_RESPONSE: return "TLM_GENERIC_ERROR_RESPONSE";
        default: return "TLM_INCOMPLETE_RESPONSE";
    }
}

void check_status(const char* what, tlm::tlm_response_status got, tlm::tlm_response_status expected, size_t& fail_counter) {
    const bool ok = got == expected;
    fmt::println("{} {}  {:<44} {}{}",
                 fmt::styled(ok ? "[PASS]" : "[FAIL]", fmt::fg(ok ? fmt::color::green : fmt::color::red)),
                 sc_core::sc_time_stamp().to_string(), what, status_name(got),
                 ok ? "" : std::string(" (expect ") + status_name(expected) + ")");
    if (!ok) ++fail_counter;
}

// 与测试台同目录的 fixtures，由配置文件路径推导：<model>/json/x.json -> <model>/test/fixtures/
std::string fixture_dir(const std::string& config) {
    const auto slash = config.find_last_of('/');
    const std::string json_dir = slash == std::string::npos ? "." : config.substr(0, slash);
    return json_dir + "/../test/fixtures/";
}

std::vector<std::uint32_t> read_image(const std::string& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot open image " + path);
    std::vector<std::uint32_t> words;
    std::uint32_t word = 0;
    while (input >> std::hex >> word) words.push_back(word);
    if (!input.eof() || words.empty() || words.size() > E203P32Fc::memory_bytes / 4)
        throw std::runtime_error("invalid firmware image " + path);
    return words;
}

class Bench : public sc_core::sc_module {
public:
    tlm_utils::simple_initiator_socket<Bench> host{"host"};
    std::string fixtures;
    unsigned step_ns = 1;
    unsigned budget = 200000;
    size_t fail = 0;

    SC_HAS_PROCESS(Bench);
    Bench(sc_core::sc_module_name name, const E203P32Fc::configs& cfgs, const std::string& fixture_path)
        : sc_module(name), fixtures(fixture_path), step_ns(cfgs.instruction_step_ns), budget(cfgs.instruction_budget) {
        SC_THREAD(run);
    }

private:
    tlm::tlm_response_status transfer(tlm::tlm_command command, std::uint64_t address,
                                      std::uint32_t& word, unsigned length = 4,
                                      unsigned width = 4, bool enable = false, bool null_data = false) {
        std::array<unsigned char, 4> data{}, byte_enable{{255, 255, 255, 255}};
        for (unsigned i = 0; i < data.size(); ++i) data[i] = static_cast<unsigned char>(word >> (8 * i));
        tlm::tlm_generic_payload payload;
        payload.set_address(address);
        payload.set_command(command);
        payload.set_data_ptr(null_data ? nullptr : data.data());
        payload.set_data_length(length);
        payload.set_streaming_width(width);
        if (enable) payload.set_byte_enable_ptr(byte_enable.data());
        sc_core::sc_time delay = sc_core::SC_ZERO_TIME;
        host->b_transport(payload, delay);
        if (delay != sc_core::SC_ZERO_TIME) wait(delay);
        word = 0;
        for (unsigned i = 0; i < data.size(); ++i) word |= std::uint32_t(data[i]) << (8 * i);
        return payload.get_response_status();
    }

    void write(std::uint32_t address, std::uint32_t value) {
        std::uint32_t v = value;
        if (transfer(tlm::TLM_WRITE_COMMAND, address, v) != tlm::TLM_OK_RESPONSE)
            throw std::runtime_error("valid E203 write rejected");
    }

    std::uint32_t read(std::uint32_t address) {
        std::uint32_t value = 0;
        if (transfer(tlm::TLM_READ_COMMAND, address, value) != tlm::TLM_OK_RESPONSE)
            throw std::runtime_error("valid E203 read rejected");
        return value;
    }

    State state() { return static_cast<State>(read(0x08)); }

    void reject_invalid_payloads() {
        info("TLM 事务边界拒绝");
        std::uint32_t word = 0;
        check_status("未对齐地址读", transfer(tlm::TLM_READ_COMMAND, 0x01, word), tlm::TLM_ADDRESS_ERROR_RESPONSE, fail);
        check_status("未知地址读 0x20", transfer(tlm::TLM_READ_COMMAND, 0x20, word), tlm::TLM_ADDRESS_ERROR_RESPONSE, fail);
        check_status("长度 2 的读事务", transfer(tlm::TLM_READ_COMMAND, 0, word, 2), tlm::TLM_BURST_ERROR_RESPONSE, fail);
        check_status("回绕突发（流宽 2）", transfer(tlm::TLM_READ_COMMAND, 0, word, 4, 2), tlm::TLM_BURST_ERROR_RESPONSE, fail);
        check_status("带字节使能的读", transfer(tlm::TLM_READ_COMMAND, 0, word, 4, 4, true), tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE, fail);
        check_status("空数据指针", transfer(tlm::TLM_READ_COMMAND, 0, word, 4, 4, false, true), tlm::TLM_GENERIC_ERROR_RESPONSE, fail);
        check_status("非法命令 IGNORE", transfer(tlm::TLM_IGNORE_COMMAND, 0, word), tlm::TLM_COMMAND_ERROR_RESPONSE, fail);
        check_status("写标识寄存器", transfer(tlm::TLM_WRITE_COMMAND, 0, word), tlm::TLM_COMMAND_ERROR_RESPONSE, fail);
        check_status("读控制寄存器", transfer(tlm::TLM_READ_COMMAND, 4, word), tlm::TLM_COMMAND_ERROR_RESPONSE, fail);
        check_status("非法控制值 0", transfer(tlm::TLM_WRITE_COMMAND, 4, word), tlm::TLM_GENERIC_ERROR_RESPONSE, fail);
        check_bool("拒绝事务后状态仍为空闲且标识正确", state() == State::idle && read(0) == E203P32Fc::identity, fail);
    }

    void execute(const std::vector<std::uint32_t>& words, std::uint32_t expected_code, bool check_busy,
                 const std::string& name) {
        write(0x04, 1);
        check_bool("复位后状态、计数与存储清零",
                   state() == State::idle && read(0x0c) == 0 && read(0x10) == 0 && read(memory) == 0, fail);
        for (std::size_t i = 0; i < words.size(); ++i) write(memory + std::uint32_t(i * 4), words[i]);
        check_bool("程序装载回读", read(memory) == words.front(), fail);
        write(0x04, 2);
        if (check_busy) {
            std::uint32_t value = 0;
            check_status("运行中写程序空间", transfer(tlm::TLM_WRITE_COMMAND, memory, value),
                         tlm::TLM_GENERIC_ERROR_RESPONSE, fail);
            value = 2;
            check_status("运行中重复启动", transfer(tlm::TLM_WRITE_COMMAND, 0x04, value),
                         tlm::TLM_GENERIC_ERROR_RESPONSE, fail);
        }
        const sc_core::sc_time step(step_ns, sc_core::SC_NS);
        for (std::uint64_t i = 0; state() == State::running && i <= budget; ++i) wait(step);
        const bool terminal = state() == (expected_code == 1 ? State::passed : State::failed);
        const bool mailbox = read(0x0c) == expected_code && read(0x8000fff0) == expected_code;
        const bool counted = read(0x10) != 0 && read(0x1c) != 0;
        check_bool((name + " 完成码 = " + std::to_string(expected_code) + "，邮箱一致，计数非零").c_str(),
                   terminal && mailbox && counted, fail);
    }

public:
    void run() {
        try {
            info("模型信息接口与 TLM 边界");
            reject_invalid_payloads();

            info("62 个共同程序执行");
            std::ifstream listing(fixtures + "programs.txt");
            if (!listing) throw std::runtime_error("cannot open program list");
            std::set<std::string> names;
            for (std::string name; listing >> name;) {
                if (!names.insert(name).second) throw std::runtime_error("duplicate program " + name);
                execute(read_image(fixtures + name + ".hex"), 1, names.size() == 1, name);
            }
            check_bool("共同程序数量为 62", names.size() == 62, fail);

            info("负对照：完成码 3 必须被检出");
            auto negative = read_image(fixtures + "rv32ui-simple.hex");
            unsigned patched = 0;
            for (auto& word : negative) {
                if (word == 0x00100313) {
                    word = 0x00300313;
                    ++patched;
                }
            }
            check_bool("负对照镜像仅改写 1 处", patched == 1, fail);
            execute(negative, 3, false, "负对照 rv32ui-simple");
        } catch (const std::exception& error) {
            check_bool((std::string("测试过程异常: ") + error.what()).c_str(), false, fail);
        }
        info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
        sc_core::sc_stop();
    }
};
}  // namespace

int sc_main(int argc, char** argv) {
    if (argc > 2) {
        std::cerr << "usage: e203_p32_fc_tb [CONFIG.json]\n";
        return 2;
    }
    try {
        const std::string config = argc > 1 ? argv[1] : "../../json/e203_p32_fc.json";
        E203P32Fc model("e203", config);
        Bench bench("bench", model.get_configs(), fixture_dir(config));
        bench.host.bind(model.target_socket);

        info("模型元数据");
        check_bool("name = e203_p32_fc", model.get_name() == "e203_p32_fc", bench.fail);
        check("version", model.get_version(), 0.1, 0, "", bench.fail);
        check("latency（一个时钟周期）", model.get_latency(), 25.0, 0, "ns", bench.fail);
        check("power", model.get_power(), 4.0, 0, "mW", bench.fail);
        check("area", model.get_area(), 3.17, 1e-9, "mm2", bench.fail);
        check_bool("isa = RV32IMAC", model.get_configs().isa == "RV32IMAC", bench.fail);

        sc_core::sc_start();
        return bench.fail == 0 ? 0 : 1;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
