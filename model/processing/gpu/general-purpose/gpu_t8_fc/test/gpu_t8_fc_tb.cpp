#include "gpu_t8_fc.h"

#include "utils/verification.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <tlm_utils/simple_initiator_socket.h>

// ============================================================
// gpu_t8_fc 功能测试
//   0. 模型信息接口 name / version / latency / power / area / category
//   1. TLM 事务边界：未对齐、越界、非 4 字节寄存器访问、字节使能、非法线程数、非法命令等拒绝
//   2. 56 个归档内核（整数算术、分支、共享存储访问、写事件；4/8/12/16 线程；两种等待配置）：
//      每个内核装载程序与数据，START 后检查 DONE、全部 256 字节输出及写事件序列（共 560 笔）
//   3. 时序：START 事务消耗 2 ns 时间注释，完成后 SystemC 时间推进
//   4. 错误执行回滚：执行中非法操作后内存与写事件恢复为启动前状态
//   期望值来自归档独立参考（test/fixtures/reference.py 生成的 cases.json 与 kernels.txt）
// 返回值：全部检查通过返回 0，否则返回 1；参数错误返回 2
// ============================================================

namespace {

using Bytes = std::vector<unsigned char>;
using Write = std::pair<unsigned, unsigned>;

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

// 由配置文件路径推导 fixtures：<model>/json/x.json -> <model>/test/fixtures/
std::string fixture_dir(const std::string& config) {
    const auto slash = config.find_last_of('/');
    const std::string json_dir = slash == std::string::npos ? "." : config.substr(0, slash);
    return json_dir + "/../test/fixtures/";
}

struct Bench : sc_core::sc_module {
    tlm_utils::simple_initiator_socket<Bench, 32> socket{"socket"};
    xl::GpuT8Fc model;
    std::string fixtures;
    size_t fail = 0;

    SC_HAS_PROCESS(Bench);
    Bench(sc_core::sc_module_name name, const std::string& path)
        : sc_module(name), model("model", path), fixtures(fixture_dir(path)) {
        socket.bind(model.target_socket);
        SC_THREAD(run);
    }

    // 发起一次事务，返回响应；delay 为发起端给出的到达时间注释
    tlm::tlm_response_status transfer(tlm::tlm_command command, std::uint64_t address, Bytes& data,
                                      sc_core::sc_time delay = sc_core::SC_ZERO_TIME, bool byte_enable = false,
                                      bool dmi_request = false) {
        tlm::tlm_generic_payload transaction;
        transaction.set_command(command);
        transaction.set_address(address);
        transaction.set_data_ptr(data.data());
        transaction.set_data_length(static_cast<unsigned>(data.size()));
        transaction.set_streaming_width(static_cast<unsigned>(data.size()));
        unsigned char enable[4] = {255, 255, 255, 255};
        if (byte_enable) transaction.set_byte_enable_ptr(enable);
        transaction.set_dmi_allowed(dmi_request);
        socket->b_transport(transaction, delay);
        if (transaction.is_dmi_allowed()) throw std::runtime_error("DMI must not be granted");
        if (delay != sc_core::SC_ZERO_TIME) throw std::runtime_error("GPU must consume the annotated input delay");
        return transaction.get_response_status();
    }

    // 写入并检查响应
    void write_expect(const char* what, std::uint64_t address, Bytes data, tlm::tlm_response_status expected,
                      sc_core::sc_time delay = sc_core::SC_ZERO_TIME) {
        const auto status = transfer(tlm::TLM_WRITE_COMMAND, address, data, delay);
        check_status(what, status, expected, fail);
    }

    unsigned read_word(std::uint64_t address) {
        Bytes data(4);
        if (transfer(tlm::TLM_READ_COMMAND, address, data) != tlm::TLM_OK_RESPONSE)
            throw std::runtime_error("valid GPU register read failed");
        unsigned result = 0;
        for (unsigned i = 0; i < 4; ++i) result |= unsigned(data[i]) << (8 * i);
        return result;
    }

    Bytes read_bytes(std::uint64_t address, std::size_t length) {
        Bytes data(length);
        if (transfer(tlm::TLM_READ_COMMAND, address, data) != tlm::TLM_OK_RESPONSE)
            throw std::runtime_error("valid GPU memory read failed");
        return data;
    }

    static Bytes word_bytes(unsigned value) {
        return Bytes{static_cast<unsigned char>(value), static_cast<unsigned char>(value >> 8),
                     static_cast<unsigned char>(value >> 16), static_cast<unsigned char>(value >> 24)};
    }

    static Bytes read_hex(std::istream& input, unsigned words, unsigned bytes_per_word) {
        Bytes values;
        values.reserve(words * bytes_per_word);
        for (unsigned i = 0; i < words; ++i) {
            unsigned word;
            if (!(input >> std::hex >> word) || word >= (1u << (8 * bytes_per_word)))
                throw std::runtime_error("invalid hexadecimal fixture word");
            for (unsigned j = 0; j < bytes_per_word; ++j)
                values.push_back(static_cast<unsigned char>(word >> (8 * j)));
        }
        return values;
    }

    void check_metadata() {
        info("模型信息接口");
        check_bool("name = gpu_t8_fc", model.get_name() == "gpu_t8_fc", fail);
        check_bool("category = 处理-图形处理器GPU", model.get_configs().category == "处理-图形处理器GPU", fail);
        check("version", model.get_version(), 0.1, 0, "", fail);
        check("latency（时延参考值）", model.get_latency(), 25.0, 0, "ns", fail);
        check("power", model.get_power(), 12.0, 0, "mW", fail);
        check("area", model.get_area(), 3.17, 1e-9, "mm2", fail);
    }

    void check_protocol() {
        info("TLM 事务边界与寄存器访问拒绝");
        Bytes two(2), four(4), six = word_bytes(6);
        check_status("程序空间末尾越界读（2 字节）", transfer(tlm::TLM_READ_COMMAND, 0x01ff, two),
                     tlm::TLM_ADDRESS_ERROR_RESPONSE, fail);
        write_expect("线程数 6（非 4 倍数）", 0x2000, six, tlm::TLM_GENERIC_ERROR_RESPONSE);
        write_expect("读 START 寄存器", 0x2004, four, tlm::TLM_COMMAND_ERROR_RESPONSE);
        write_expect("写 START = 0", 0x2004, word_bytes(0), tlm::TLM_COMMAND_ERROR_RESPONSE);
        Bytes enable_data = word_bytes(1);
        check_status("带字节使能的写", transfer(tlm::TLM_WRITE_COMMAND, 0x2000, enable_data, sc_core::SC_ZERO_TIME, true),
                     tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE, fail);
        Bytes ignored = word_bytes(0);
        check_status("非法命令 IGNORE", transfer(tlm::TLM_IGNORE_COMMAND, 0, ignored),
                     tlm::TLM_COMMAND_ERROR_RESPONSE, fail);
        Bytes empty;
        check_status("空数据长度", transfer(tlm::TLM_READ_COMMAND, 0x2008, empty),
                     tlm::TLM_BURST_ERROR_RESPONSE, fail);
        check_status("未映射地址 0x0800", transfer(tlm::TLM_READ_COMMAND, 0x0800, four),
                     tlm::TLM_ADDRESS_ERROR_RESPONSE, fail);
        check_status("未对齐事件地址 0x3002", transfer(tlm::TLM_READ_COMMAND, 0x3002, four),
                     tlm::TLM_ADDRESS_ERROR_RESPONSE, fail);
        check_bool("线程数寄存器默认 4 且未被非法写入改变",
                   read_word(0x2000) == 4, fail);
        check_bool("拒绝事务后状态寄存器为空闲", read_word(0x2008) == 0, fail);
    }

    void check_cases() {
        info("56 个归档内核：DONE、输出内存与写事件");
        std::ifstream programs(fixtures + "kernels.txt");
        std::ifstream expected_events(fixtures + "cases.json");
        if (!programs || !expected_events) throw std::runtime_error("cannot open the archived GPU fixtures");
        const auto cases = nlohmann::json::parse(expected_events);
        unsigned case_count = 0;
        if (!(programs >> case_count) || case_count != 56 || cases.size() != case_count)
            throw std::runtime_error("unexpected fixture count");

        unsigned total_writes = 0;
        size_t cases_ok = 0;
        for (unsigned index = 0; index < case_count; ++index) {
            unsigned id, threads, profile;
            if (!(programs >> std::dec >> id >> threads >> profile)) throw std::runtime_error("missing case header");
            const auto& expected = cases.at(index);
            const bool header = expected.at("id") == id && expected.at("threads") == threads &&
                                expected.at("profile") == profile;
            if (!header) throw std::runtime_error("case header mismatch");
            const auto program = read_hex(programs, 256, 2);
            const auto input = read_hex(programs, 256, 1);
            const auto output = read_hex(programs, 256, 1);

            Bytes p = program, in = input, thread_bytes = word_bytes(threads);
            const bool loaded = transfer(tlm::TLM_WRITE_COMMAND, 0x0000, p) == tlm::TLM_OK_RESPONSE &&
                                transfer(tlm::TLM_WRITE_COMMAND, 0x1000, in) == tlm::TLM_OK_RESPONSE &&
                                transfer(tlm::TLM_WRITE_COMMAND, 0x2000, thread_bytes) == tlm::TLM_OK_RESPONSE;

            const auto start = sc_core::sc_time_stamp();
            const sc_core::sc_time annotation(2, sc_core::SC_NS);
            Bytes go = word_bytes(1);
            const auto status = transfer(tlm::TLM_WRITE_COMMAND, 0x2004, go, annotation);
            const bool timed = sc_core::sc_time_stamp() > start + annotation;

            auto writes = expected.at("writes").get<std::vector<Write>>();
            const bool done = read_word(0x2008) == 2;
            const bool memory_ok = read_bytes(0x1000, 256) == output;
            const auto count = read_word(0x200c);
            std::vector<Write> actual;
            for (unsigned j = 0; j < count; ++j) {
                const auto event = read_word(0x3000 + j * 4);
                actual.emplace_back(event & 0xff, event >> 8);
            }
            std::sort(actual.begin(), actual.end());
            std::sort(writes.begin(), writes.end());
            const bool events_ok = count == writes.size() && actual == writes;
            total_writes += count;

            const bool ok = loaded && status == tlm::TLM_OK_RESPONSE && timed && done && memory_ok && events_ok;
            if (ok) ++cases_ok;
            const std::string what = "case " + std::to_string(id) + " " + expected.at("name").get<std::string>();
            fmt::println("{} {}  {:<44} writes={} {}",
                         fmt::styled(ok ? "[PASS]" : "[FAIL]", fmt::fg(ok ? fmt::color::green : fmt::color::red)),
                         sc_core::sc_time_stamp().to_string(), what, count,
                         ok ? "符合预期" : "不符合预期");
            if (!ok) ++fail;
        }
        std::string trailing;
        check_bool("fixture 末尾无多余数据", !(programs >> trailing), fail);
        check("写事件总数 = 560", total_writes, 560, 0, "", fail);
        check("通过的内核数 = 56", static_cast<double>(cases_ok), 56, 0, "", fail);
        cases_done = cases_ok;
        total_writes_done = total_writes;
    }

    void check_timing_and_rollback() {
        info("错误执行回滚：非法指令后内存与写事件恢复");
        const auto memory = read_bytes(0x1000, 256);
        const auto count = read_word(0x200c);
        // 写 0x80 地址后执行未知操作码 0xa091，运行失败
        Bytes bad = {0x80, 0x90, 0xab, 0x91, 0x01, 0x80, 0x00, 0xa0};
        transfer(tlm::TLM_WRITE_COMMAND, 0x0000, bad);
        Bytes go = word_bytes(1);
        check_status("非法指令运行返回 GENERIC_ERROR", transfer(tlm::TLM_WRITE_COMMAND, 0x2004, go),
                     tlm::TLM_GENERIC_ERROR_RESPONSE, fail);
        check_bool("失败后状态为运行错误（bit2）", read_word(0x2008) == 4, fail);
        check_bool("失败后写事件数量恢复", read_word(0x200c) == count, fail);
        check_bool("失败后数据内存恢复为启动前状态", read_bytes(0x1000, 256) == memory, fail);
    }

    void run() {
        try {
            check_metadata();
            check_protocol();
            check_cases();
            check_timing_and_rollback();
        } catch (const std::exception& error) {
            check_bool((std::string("测试过程异常: ") + error.what()).c_str(), false, fail);
        }
        info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
        if (fail == 0) {
            std::cout << "SYSTEMC_PASS cases=" << cases_done << " writes=" << total_writes_done << '\n';
            std::cout << "TLM_TRANSACTION_VALIDATION_PASS\n";
        }
        sc_core::sc_stop();
    }

    size_t cases_done = 0;
    unsigned total_writes_done = 0;
};

}  // namespace

int sc_main(int argc, char* argv[]) {
    if (argc > 2) {
        std::cerr << "usage: gpu_t8_fc_tb [model.json]\n";
        return 2;
    }
    try {
        Bench bench("bench", argc > 1 ? argv[1] : "../../json/gpu_t8_fc.json");
        sc_core::sc_start();
        return bench.fail == 0 ? 0 : 1;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 2;
    }
}
