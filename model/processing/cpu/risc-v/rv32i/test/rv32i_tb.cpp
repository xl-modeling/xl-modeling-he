#include "rv32i.h"

#include "utils/verification.h"
#include "verilated.h"

#include <tlm_utils/simple_initiator_socket.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <sys/wait.h>

using namespace sc_core;
using namespace sc_dt;

// ============================================================
// rv32i 功能测试台
//   模式 A  rv32i_tb CONFIG                 依次运行全部默认用例：协议测试、11 个定向程序、畸形镜像拒绝
//   模式 B  rv32i_tb CONFIG protocol        仅 TLM 协议与元数据测试（ctest: rv32i_protocol）
//   模式 C  rv32i_tb CONFIG IMAGE NAME TRAP RESULT_HEX PAUSE REPEATS
//                                           运行单个定向程序（ctest: rv32i_<NAME>）
//   协议测试：元数据、时钟周期、哨兵读写、8 类非法事务拒绝、复位读回、到达时延
//   定向程序：RTL 周期模型逐拍装载程序，检查停机、异常标志、结果、暂停保持和 TLM 读回
// 返回值：全部检查通过返回 0，否则返回 1；参数或镜像错误返回 2
// ============================================================

namespace {

struct DirectedCase {
    const char* name;
    int trap;
    const char* result;
    int pause;
    int repeats;
};

constexpr DirectedCase directed_cases[] = {
    {"integer_control", 0, "0", 1, 2},
    {"memory_width_capacity", 0, "0", 1, 2},
    {"imem_last_word", 0, "0", 0, 1},
    {"trap_dmem_below", 1, "ffffffff", 0, 1},
    {"trap_dmem_above", 1, "ffffffff", 0, 1},
    {"trap_load_unaligned", 1, "ffffffff", 0, 1},
    {"trap_store_unaligned", 1, "ffffffff", 0, 1},
    {"trap_imem_above", 1, "ffffffff", 0, 1},
    {"trap_jalr_unaligned", 1, "ffffffff", 0, 1},
    {"trap_unsupported_m", 1, "ffffffff", 0, 1},
    {"trap_rom_write", 1, "ffffffff", 0, 1},
};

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

// 定向程序用 TLM 发起端：绑定到 Rv32i::control
struct Bench : Rv32i {
    tlm_utils::simple_initiator_socket<Bench> initiator{"initiator"};
    std::vector<uint32_t> words;
    std::string test_name;
    uint64_t max_cycles = 1000000000ULL;
    uint32_t expected_result = 0;
    bool expected_trap = false, pause_check = false;
    unsigned repeats = 1;
    size_t fail = 0;

    SC_HAS_PROCESS(Bench);
    Bench(sc_module_name name, const std::string& config, const std::string& image, const std::string& test,
          bool exp_trap, uint32_t exp_result, bool pause, unsigned repeat)
        : Rv32i(name, config), test_name(test), expected_result(exp_result), expected_trap(exp_trap),
          pause_check(pause), repeats(repeat) {
        initiator.bind(control);
        std::ifstream in(image);
        uint64_t w;
        while (in >> std::hex >> w) {
            if (w > 0xffffffffULL) throw std::runtime_error("image word overflow");
            words.push_back(w);
        }
        if (!in.eof() || words.size() != Rv32i::imem_words)
            throw std::runtime_error("image must contain 16384 valid words");
        SC_THREAD(execute);
    }

    tlm::tlm_response_status transport(uint64_t address, uint32_t& value, tlm::tlm_command command,
                                       unsigned length = 4, bool byte_enable = false) {
        unsigned char bytes[4], enable[4] = {255, 255, 255, 255};
        for (unsigned i = 0; i < 4; ++i) bytes[i] = static_cast<unsigned char>(value >> (8 * i));
        tlm::tlm_generic_payload tx;
        tx.set_address(address);
        tx.set_command(command);
        tx.set_data_ptr(bytes);
        tx.set_data_length(length);
        tx.set_streaming_width(length);
        if (byte_enable) tx.set_byte_enable_ptr(enable);
        sc_time delay = SC_ZERO_TIME;
        initiator->b_transport(tx, delay);
        if (delay != SC_ZERO_TIME) wait(delay);
        value = 0;
        for (unsigned i = 0; i < 4; ++i) value |= uint32_t(bytes[i]) << (8 * i);
        return tx.get_response_status();
    }

    void write32(uint64_t address, uint32_t value) {
        if (transport(address, value, tlm::TLM_WRITE_COMMAND) != tlm::TLM_OK_RESPONSE)
            throw std::runtime_error("valid TLM write failed");
    }

    uint32_t read32(uint64_t address) {
        uint32_t value = 0;
        if (transport(address, value, tlm::TLM_READ_COMMAND) != tlm::TLM_OK_RESPONSE)
            throw std::runtime_error("valid TLM read failed");
        return value;
    }

    void check_bad_transactions() {
        struct Bad {
            const char* what;
            uint64_t a;
            uint32_t v;
            tlm::tlm_command command;
            unsigned length;
            bool be;
            tlm::tlm_response_status expected;
        };
        const Bad cases[] = {
            {"未对齐地址读", 1, 0, tlm::TLM_READ_COMMAND, 4, false, tlm::TLM_ADDRESS_ERROR_RESPONSE},
            {"越界地址读", 0x20, 0, tlm::TLM_READ_COMMAND, 4, false, tlm::TLM_ADDRESS_ERROR_RESPONSE},
            {"长度 3 的读事务", 0, 0, tlm::TLM_READ_COMMAND, 3, false, tlm::TLM_BURST_ERROR_RESPONSE},
            {"带字节使能的写", 0, 0, tlm::TLM_WRITE_COMMAND, 4, true, tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE},
            {"只读地址写", 0x18, 0, tlm::TLM_WRITE_COMMAND, 4, false, tlm::TLM_COMMAND_ERROR_RESPONSE},
            {"LOAD 值超范围", 8, 16, tlm::TLM_WRITE_COMMAND, 4, false, tlm::TLM_GENERIC_ERROR_RESPONSE},
            {"控制值超范围", 4, 2, tlm::TLM_WRITE_COMMAND, 4, false, tlm::TLM_GENERIC_ERROR_RESPONSE},
            {"非法命令", 0, 0, tlm::TLM_IGNORE_COMMAND, 4, false, tlm::TLM_COMMAND_ERROR_RESPONSE}};
        uint32_t before[4];
        for (unsigned i = 0; i < 4; ++i) before[i] = read32(i * 4);
        for (const auto& c : cases) {
            uint32_t v = c.v;
            check_status(c.what, transport(c.a, v, c.command, c.length, c.be), c.expected, fail);
        }
        wait(SC_ZERO_TIME);
        bool unchanged = true;
        for (unsigned i = 0; i < 4; ++i) unchanged = unchanged && read32(i * 4) == before[i];
        check_bool("非法事务后控制寄存器保持不变", unchanged, fail);
    }

    void tick() { wait(clk.negedge_event()); }

    void execute() {
        try {
            info("TLM 非法事务拒绝");
            check_bad_transactions();
            for (unsigned trial = 0; trial < repeats; trial++) {
                info(("用例 " + test_name + " 第 " + std::to_string(trial) + " 次运行").c_str());
                write32(4, 0);
                write32(12, 0);
                write32(0, 0);
                write32(8, 0);
                for (unsigned i = 0; i < 4; i++) tick();
                check_bool("复位后 halted/trap/gpio 为 0，result 为全 1",
                           !halted.read() && !trap.read() && gpio.read() == 0 &&
                               result.read() == 0xffffffffU, fail);
                write32(0, 1);
                for (uint32_t w : words)
                    for (unsigned n = 0; n < 8; n++) {
                        tick();
                        write32(12, 1);
                        write32(8, (w >> (n * 4)) & 15U);
                    }
                tick();
                write32(12, 0);
                write32(4, 1);

                uint64_t cycles = 0;
                bool pause_ok = true;
                while (!halted.read() && cycles < max_cycles) {
                    tick();
                    cycles++;
                    if (console_valid.read()) std::cout << char(console_data.read().to_uint());
                    if (pause_check && cycles == 10 && !halted.read()) {
                        write32(4, 0);
                        const auto old_gpio = gpio.read();
                        const auto old_result = result.read();
                        for (unsigned j = 0; j < 7; j++) tick();
                        pause_ok = pause_ok && !halted.read() && !trap.read() && gpio.read() == old_gpio &&
                                   result.read() == old_result;
                        write32(4, 1);
                    }
                }
                if (pause_check) check_bool("暂停期间 halted/trap/gpio/result 保持", pause_ok, fail);
                check_bool("程序在限定周期内停机", halted.read() && cycles < max_cycles, fail);
                check_bool("trap 标志与期望一致", trap.read() == expected_trap, fail);
                const auto actual = result.read().to_uint();
                check_bool(("结果寄存器 = " + fmt::format("0x{:08x}", expected_result)).c_str(),
                           actual == expected_result, fail);
                const bool readback = read32(16) == (unsigned(halted.read()) | (unsigned(trap.read()) << 1)) &&
                                      read32(20) == gpio.read().to_uint() && read32(24) == actual;
                check_bool("TLM 读回 STATUS/GPIO/RESULT 与信号一致", readback, fail);
                fmt::println("[INFO] {}  执行周期数 {}  trap={} result=0x{:08x}",
                             sc_core::sc_time_stamp().to_string(), cycles, trap.read() ? 1 : 0, actual);
            }
        } catch (const std::exception& error) {
            check_bool((std::string("测试过程异常: ") + error.what()).c_str(), false, fail);
        }
        info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
        sc_stop();
    }
};

// 协议测试：不依赖程序，只检查 TLM 控制接口与元数据
struct ProtocolTest : sc_core::sc_module {
    Rv32i cpu;
    tlm_utils::simple_initiator_socket<ProtocolTest> socket{"socket"};
    size_t fail = 0;

    SC_HAS_PROCESS(ProtocolTest);
    ProtocolTest(sc_core::sc_module_name n, const std::string& config) : sc_module(n), cpu("cpu", config) {
        socket.bind(cpu.control);
        SC_THREAD(test);
    }

    tlm::tlm_response_status transact(uint64_t a, uint32_t& v, tlm::tlm_command cmd, unsigned length = 4,
                                      bool be = false, double arrival_ns = 0) {
        unsigned char data[4], enable[4] = {255, 255, 255, 255};
        for (unsigned i = 0; i < 4; ++i) data[i] = static_cast<unsigned char>(v >> (8 * i));
        tlm::tlm_generic_payload tx;
        tx.set_address(a);
        tx.set_command(cmd);
        tx.set_data_ptr(data);
        tx.set_data_length(length);
        tx.set_streaming_width(length);
        if (be) tx.set_byte_enable_ptr(enable);
        sc_core::sc_time delay(arrival_ns, sc_core::SC_NS);
        socket->b_transport(tx, delay);
        if (delay != sc_core::SC_ZERO_TIME) wait(delay);
        v = 0;
        for (unsigned i = 0; i < 4; ++i) v |= uint32_t(data[i]) << (8 * i);
        return tx.get_response_status();
    }

    void write_checked(const char* what, uint64_t a, uint32_t v) {
        uint32_t value = v;
        check_status(what, transact(a, value, tlm::TLM_WRITE_COMMAND), tlm::TLM_OK_RESPONSE, fail);
    }

    uint32_t read_value(uint64_t a) {
        uint32_t v = 0;
        transact(a, v, tlm::TLM_READ_COMMAND);
        return v;
    }

    void test() {
        info("模型元数据与时钟");
        check_bool("name = RV32I", cpu.get_name() == "RV32I", fail);
        check("version", cpu.get_version(), 0.1, 0, "", fail);
        check("latency（单周期）", cpu.get_latency(), 100.0, 0, "ns", fail);
        check("power", cpu.get_power(), 2.0, 0, "mW", fail);
        check("area", cpu.get_area(), 0.5, 0, "mm2", fail);
        check("clock period = 1 / 10 MHz", cpu.clk.period().to_seconds() * 1e9, 100.0, 1e-9, "ns", fail);

        info("控制寄存器写读回与哨兵");
        write_checked("写 RESET = 0", 0, 0);
        write_checked("写 RUN = 0", 4, 0);
        write_checked("写 WE = 0", 12, 0);
        wait(cpu.clk.negedge_event());
        write_checked("写 RESET = 1", 0, 1);
        write_checked("写 RUN = 1", 4, 1);
        write_checked("写 LOAD = 9", 8, 9);
        write_checked("写 WE = 1", 12, 1);
        wait(sc_core::SC_ZERO_TIME);
        const uint32_t expected[] = {1, 1, 9, 1};
        check("读回 RESET", read_value(0), expected[0], 0, "", fail);
        check("读回 RUN", read_value(4), expected[1], 0, "", fail);
        check("读回 LOAD", read_value(8), expected[2], 0, "", fail);
        check("读回 WE", read_value(12), expected[3], 0, "", fail);

        info("非法事务拒绝并保持哨兵");
        struct Bad {
            const char* what;
            uint64_t a;
            uint32_t v;
            tlm::tlm_command cmd;
            unsigned length;
            bool be;
            tlm::tlm_response_status status;
        };
        const Bad cases[] = {
            {"未对齐地址写", 1, 0, tlm::TLM_WRITE_COMMAND, 4, false, tlm::TLM_ADDRESS_ERROR_RESPONSE},
            {"越界地址读", 32, 0xa5c33c5a, tlm::TLM_READ_COMMAND, 4, false, tlm::TLM_ADDRESS_ERROR_RESPONSE},
            {"长度 3 的写事务", 0, 0, tlm::TLM_WRITE_COMMAND, 3, false, tlm::TLM_BURST_ERROR_RESPONSE},
            {"带字节使能的写", 0, 0, tlm::TLM_WRITE_COMMAND, 4, true, tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE},
            {"只读地址写", 24, 0, tlm::TLM_WRITE_COMMAND, 4, false, tlm::TLM_COMMAND_ERROR_RESPONSE},
            {"LOAD 值超范围", 8, 16, tlm::TLM_WRITE_COMMAND, 4, false, tlm::TLM_GENERIC_ERROR_RESPONSE},
            {"控制值超范围", 4, 2, tlm::TLM_WRITE_COMMAND, 4, false, tlm::TLM_GENERIC_ERROR_RESPONSE},
            {"非法命令", 0, 0, tlm::TLM_IGNORE_COMMAND, 4, false, tlm::TLM_COMMAND_ERROR_RESPONSE}};
        for (const auto& c : cases) {
            uint32_t payload = c.v;
            const auto status = transact(c.a, payload, c.cmd, c.length, c.be);
            check_status(c.what, status, c.status, fail);
            check_bool("  失败事务不修改数据缓冲", payload == c.v, fail);
            wait(sc_core::SC_ZERO_TIME);
            bool kept = true;
            for (unsigned i = 0; i < 4; ++i) kept = kept && read_value(i * 4) == expected[i];
            check_bool("  控制寄存器哨兵保持", kept, fail);
        }

        info("复位读回与到达时延");
        write_checked("写 RESET = 0", 0, 0);
        write_checked("写 RUN = 0", 4, 0);
        write_checked("写 WE = 0", 12, 0);
        wait(cpu.clk.negedge_event());
        check("复位后 STATUS = 0", read_value(16), 0, 0, "", fail);
        check("复位后 GPIO = 0", read_value(20), 0, 0, "", fail);
        check("复位后 RESULT = 全 1", read_value(24), 0xffffffffU, 0, "", fail);
        const auto start = sc_core::sc_time_stamp();
        uint32_t delayed = 5;
        const auto status = transact(8, delayed, tlm::TLM_WRITE_COMMAND, 4, false, 5);
        check_status("带 5 ns 到达时间的写", status, tlm::TLM_OK_RESPONSE, fail);
        check("到达时间消耗 (ns)", (sc_core::sc_time_stamp() - start).to_seconds() * 1e9, 5.0, 1e-9, "ns", fail);
        wait(sc_core::SC_ZERO_TIME);
        check("延迟写入后 LOAD = 5", read_value(8), 5, 0, "", fail);

        info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
        sc_core::sc_stop();
    }
};

bool run_protocol(const std::string& config) {
    ProtocolTest test("test", config);
    sc_core::sc_start();
    test.cpu.finalize();
    return test.fail == 0;
}

// 在独立进程中运行一个定向程序，避免在同一仿真内重复实例化 RTL 周期模型
int run_child(const std::string& self, const std::string& command_tail) {
    std::fflush(nullptr);
    const std::string command = "'" + self + "' " + command_tail;
    const int status = std::system(command.c_str());
    if (status == -1 || !WIFEXITED(status)) return -1;
    return WEXITSTATUS(status);
}

int run_suite(const std::string& self, const std::string& config) {
    size_t fail = 0;
    info("协议测试（TLM 与元数据）");
    const bool protocol_ok = run_protocol(config);
    check_bool("协议测试全部通过", protocol_ok, fail);

    const std::string fixtures = fixture_dir(config);
    for (const auto& c : directed_cases) {
        info((std::string("定向程序 ") + c.name).c_str());
        const std::string tail = "'" + config + "' '" + fixtures + c.name + ".hex' " + c.name + " " +
                                 std::to_string(c.trap) + " " + c.result + " " + std::to_string(c.pause) +
                                 " " + std::to_string(c.repeats);
        const int rc = run_child(self, tail);
        check_bool((std::string("定向程序 ") + c.name + " 返回 0").c_str(), rc == 0, fail);
    }

    info("畸形镜像拒绝");
    const std::string malformed = "'" + config + "' '" + fixtures + "malformed.hex' malformed_image 0 0 0 1";
    const int rc = run_child(self, malformed);
    check_bool("畸形镜像以返回码 2 拒绝", rc == 2, fail);

    info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
    return fail == 0 ? 0 : 1;
}

}  // namespace

int sc_main(int argc, char* argv[]) {
    try {
        if (argc != 1 && argc != 2 && argc != 3 && argc != 8) {
            std::cerr << "usage: rv32i_tb [CONFIG [protocol | IMAGE NAME TRAP RESULT_HEX PAUSE REPEATS]]\n";
            return 2;
        }
        Verilated::commandArgs(argc, argv);
        sc_set_time_resolution(1, SC_PS);
        const std::string config = argc > 1 ? argv[1] : "../../json/rv32i.json";

        if (argc <= 2) {
            // 默认模式：协议测试、全部定向程序、畸形镜像拒绝；每个定向程序在子进程中运行
            return run_suite(argv[0], config);
        }
        if (argc == 3) {
            if (std::string(argv[2]) != "protocol") {
                std::cerr << "unknown mode: " << argv[2] << '\n';
                return 2;
            }
            return run_protocol(config) ? 0 : 1;
        }

        Bench bench("bench", config, argv[2], argv[3], std::stoi(argv[4]) != 0,
                    std::stoul(argv[5], nullptr, 16), std::stoi(argv[6]) != 0, std::stoul(argv[7]));
        sc_core::sc_start();
        bench.finalize();
        return bench.fail == 0 ? 0 : 1;
    } catch (const std::exception& error) {
        std::cerr << "SYSTEMC_ERROR " << error.what() << "\n";
        return 2;
    }
}
