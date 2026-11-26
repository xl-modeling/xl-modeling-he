// rng90 架构功能测试台：Random 命令的 TLM 寄存器契约、调度时序与外部数据源接口
//   0. 配置接口：get_name / version / latency / power / area 与数据手册档位一致
//   1. 寄存器访问：空闲、忙、就绪、错误各状态下的地址、方向、长度与字节使能检查
//   2. 命令解析：长度、操作码、参数错误返回 0x03，且不消耗外部数据源
//   3. 时序：首次 57.0 ms / 后续 20.2 ms（典型档）或 72.0 ms / 25.3 ms（最大档）
//   4. 外部数据源：固定数据块 A/B、全零块、数据源耗尽返回 0x0F 及恢复
//   5. 重启：忙时取消、就绪时清空、重启后首次执行时间恢复
// 期望时序取自 DS40002499A 表 5-6（第21页），与被测模型的配置值独立。
// 用法：rng90_tb [config.json] [--profile typical|maximum] [--negative-control]
#include "rng90.h"
#include "utils/verification.h"

#include <tlm_utils/simple_initiator_socket.h>

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using rng90::RandomBlock;

// Deliberately fixed, distinct external input data. Do not derive these from
// implementation parameters, command Data bytes, or the model's output.
constexpr RandomBlock kBlockA{{
    0x7b, 0x12, 0xe9, 0x40, 0x63, 0xad, 0x05, 0xd8,
    0x31, 0xf6, 0x8c, 0x22, 0xb4, 0x59, 0x0e, 0xc7,
    0x95, 0x3a, 0x6f, 0x01, 0xdc, 0x87, 0x44, 0xbe,
    0x18, 0xa2, 0x76, 0xcb, 0x50, 0x0d, 0xf3, 0x69
}};
constexpr RandomBlock kBlockB{{
    0x26, 0xc1, 0x54, 0x9a, 0x08, 0xf7, 0x3d, 0x62,
    0xb0, 0x45, 0xee, 0x17, 0x83, 0x6c, 0xd2, 0x39,
    0xfa, 0x04, 0x91, 0x5e, 0xa8, 0x73, 0x20, 0xcd,
    0x67, 0xb9, 0x0b, 0xe5, 0x42, 0x8f, 0x1c, 0xd6
}};

// Datasheet Table 5-6 (DS40002499A p.21), Random command, Param1 = 0x00.
struct Profile {
    std::uint64_t first_us;
    std::uint64_t subsequent_us;
};

Profile datasheet_profile(const std::string& name) {
    if (name == "typical") return {57000, 20200};
    if (name == "maximum") return {72000, 25300};
    throw std::runtime_error("unknown profile: " + name);
}

struct Options {
    std::string config_file = "../../json/rng90.json";
    std::string profile = "typical";
    bool negative_control = false;
};

Options parse_options(int argc, char** argv) {
    Options options;
    bool have_config = false, have_profile = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--negative-control") {
            if (options.negative_control) throw std::runtime_error("duplicate --negative-control");
            options.negative_control = true;
        } else if (arg == "--profile") {
            if (have_profile) throw std::runtime_error("duplicate --profile");
            if (++i == argc) throw std::runtime_error("missing profile name");
            options.profile = argv[i];
            have_profile = true;
        } else if (!arg.empty() && arg[0] == '-') {
            throw std::runtime_error("unknown argument: " + arg);
        } else {
            if (have_config) throw std::runtime_error("duplicate config file");
            options.config_file = arg;
            have_config = true;
        }
    }
    datasheet_profile(options.profile);  // validates the name
    return options;
}

struct Transaction {
    tlm::tlm_response_status response;
    sc_core::sc_time remaining;
    sc_core::sc_time elapsed;
};

class Test : public sc_core::sc_module {
public:
    tlm_utils::simple_initiator_socket<Test> initiator{"initiator"};
    bool passed = false;
    unsigned checks = 0;
    SC_HAS_PROCESS(Test);

    Test(sc_core::sc_module_name name, const Options& options)
        : sc_module(name), options_(options), profile_(datasheet_profile(options.profile)),
          first_(static_cast<double>(profile_.first_us), sc_core::SC_US),
          subsequent_(static_cast<double>(profile_.subsequent_us), sc_core::SC_US) {
        const std::function<std::optional<RandomBlock>()> source = [this]() {
            ++source_calls_;
            if (input_.empty()) return std::optional<RandomBlock>{};
            const auto value = input_.front();
            input_.pop_front();
            return std::optional<RandomBlock>{value};
        };
        // Timing comes from the JSON configuration; expectations come from the datasheet profile.
        dut_ = std::make_unique<rng90::Rng90>("dut", options.config_file, source);
        initiator.bind(dut_->socket);
        SC_THREAD(run);
    }

private:
    const Options options_;
    const Profile profile_;
    const sc_core::sc_time first_, subsequent_;
    const sc_core::sc_time tick_{1, sc_core::SC_NS};
    std::deque<RandomBlock> input_;
    std::uint64_t source_calls_ = 0;
    std::unique_ptr<rng90::Rng90> dut_;

    static void require(bool condition, const std::string& name) {
        if (!condition) throw std::runtime_error(name);
    }
    // verification.h 风格：[PASS]/[FAIL] 时间 名称；第一条失败即停止（后续检查依赖前序状态）
    void pass(const std::string& name, bool condition = true) {
        fmt::println("{} {}  {}", fmt::styled(condition ? "[PASS]" : "[FAIL]", fmt::fg(condition ? fmt::color::green : fmt::color::red)),
                     sc_core::sc_time_stamp().to_string(), name);
        require(condition, name);
        ++checks;
    }
    void settle() {
        wait(sc_core::SC_ZERO_TIME);
        wait(sc_core::SC_ZERO_TIME);
    }
    Transaction transact(std::uint64_t address, tlm::tlm_command command,
                         unsigned char* data, unsigned length, unsigned streaming,
                         unsigned char* byte_enable = nullptr,
                         sc_core::sc_time delay = sc_core::SC_ZERO_TIME) {
        tlm::tlm_generic_payload payload;
        payload.set_address(address);
        payload.set_command(command);
        payload.set_data_ptr(data);
        payload.set_data_length(length);
        payload.set_streaming_width(streaming);
        payload.set_byte_enable_ptr(byte_enable);
        payload.set_byte_enable_length(byte_enable ? 1 : 0);
        payload.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
        const auto start = sc_core::sc_time_stamp();
        initiator->b_transport(payload, delay);
        return {payload.get_response_status(), delay, sc_core::sc_time_stamp() - start};
    }
    std::uint8_t status() {
        unsigned char value = 0xa5;
        const auto result = transact(0x04, tlm::TLM_READ_COMMAND, &value, 1, 1);
        require(result.response == tlm::TLM_OK_RESPONSE, "status_transaction");
        return value;
    }
    void restart() {
        unsigned char value = 1;
        const auto before = source_calls_;
        const auto result = transact(0x0c, tlm::TLM_WRITE_COMMAND, &value, 1, 1);
        require(result.response == tlm::TLM_OK_RESPONSE, "restart_transaction");
        settle();
        require(status() == 0 && source_calls_ == before, "restart_state_and_source");
    }
    static std::array<unsigned char, 24> command(unsigned char data_byte = 0) {
        std::array<unsigned char, 24> bytes{};
        bytes.fill(data_byte);
        bytes[0] = 0x16;
        bytes[1] = bytes[2] = bytes[3] = 0;
        return bytes;
    }
    sc_core::sc_time submit(unsigned char data_byte = 0,
                           sc_core::sc_time delay = sc_core::SC_ZERO_TIME) {
        auto bytes = command(data_byte);
        const auto before = source_calls_;
        const auto result = transact(0x00, tlm::TLM_WRITE_COMMAND, bytes.data(),
                                     static_cast<unsigned>(bytes.size()),
                                     static_cast<unsigned>(bytes.size()), nullptr, delay);
        require(result.response == tlm::TLM_OK_RESPONSE, "submit_transaction");
        require(result.remaining == sc_core::SC_ZERO_TIME && result.elapsed == delay,
                "submit_consumes_annotated_arrival_delay");
        require(status() == 1 && source_calls_ == before, "submit_busy_without_sample");
        settle();
        return sc_core::sc_time_stamp();
    }
    RandomBlock block() {
        RandomBlock data{};
        const auto result = transact(0x08, tlm::TLM_READ_COMMAND, data.data(), 32, 32);
        require(result.response == tlm::TLM_OK_RESPONSE, "read_result_block");
        return data;
    }
    std::uint8_t error() {
        unsigned char value = 0xa5;
        const auto result = transact(0x08, tlm::TLM_READ_COMMAND, &value, 1, 1);
        require(result.response == tlm::TLM_OK_RESPONSE, "read_error_byte");
        return value;
    }
    void reject(const std::string& name, std::uint64_t address, tlm::tlm_command cmd,
                unsigned length, unsigned streaming, tlm::tlm_response_status expected,
                bool null_data = false, bool byte_enable = false) {
        std::array<unsigned char, 64> bytes{};
        bytes.fill(0xa5);
        const auto original = bytes;
        unsigned char enabled = 0xff;
        const auto before_calls = source_calls_;
        const auto before_status = status();
        const auto result = transact(address, cmd, null_data ? nullptr : bytes.data(),
                                     length, streaming, byte_enable ? &enabled : nullptr);
        pass(name, result.response == expected && bytes == original &&
                   source_calls_ == before_calls && status() == before_status);
    }
    void transport_guards(const std::string& prefix) {
        reject(prefix + "_unknown_address", 0x10, tlm::TLM_READ_COMMAND, 1, 1,
               tlm::TLM_ADDRESS_ERROR_RESPONSE);
        reject(prefix + "_unaligned_address", 0x01, tlm::TLM_WRITE_COMMAND, 24, 24,
               tlm::TLM_ADDRESS_ERROR_RESPONSE);
        reject(prefix + "_command_register_read", 0x00, tlm::TLM_READ_COMMAND, 24, 24,
               tlm::TLM_COMMAND_ERROR_RESPONSE);
        reject(prefix + "_status_register_write", 0x04, tlm::TLM_WRITE_COMMAND, 1, 1,
               tlm::TLM_COMMAND_ERROR_RESPONSE);
        reject(prefix + "_result_register_write", 0x08, tlm::TLM_WRITE_COMMAND, 32, 32,
               tlm::TLM_COMMAND_ERROR_RESPONSE);
        reject(prefix + "_restart_register_read", 0x0c, tlm::TLM_READ_COMMAND, 1, 1,
               tlm::TLM_COMMAND_ERROR_RESPONSE);
        reject(prefix + "_unsupported_bus_command", 0x04, tlm::TLM_IGNORE_COMMAND, 1, 1,
               tlm::TLM_COMMAND_ERROR_RESPONSE);
        reject(prefix + "_byte_enable", 0x00, tlm::TLM_WRITE_COMMAND, 24, 24,
               tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE, false, true);
        reject(prefix + "_short_streaming_width", 0x00, tlm::TLM_WRITE_COMMAND, 24, 23,
               tlm::TLM_BURST_ERROR_RESPONSE);
        reject(prefix + "_zero_streaming_width", 0x04, tlm::TLM_READ_COMMAND, 1, 0,
               tlm::TLM_BURST_ERROR_RESPONSE);
        reject(prefix + "_zero_length_command", 0x00, tlm::TLM_WRITE_COMMAND, 0, 24,
               tlm::TLM_BURST_ERROR_RESPONSE);
        reject(prefix + "_null_command_pointer", 0x00, tlm::TLM_WRITE_COMMAND, 24, 24,
               tlm::TLM_GENERIC_ERROR_RESPONSE, true);
        reject(prefix + "_null_status_pointer", 0x04, tlm::TLM_READ_COMMAND, 1, 1,
               tlm::TLM_GENERIC_ERROR_RESPONSE, true);
        reject(prefix + "_status_length", 0x04, tlm::TLM_READ_COMMAND, 2, 2,
               tlm::TLM_BURST_ERROR_RESPONSE);
    }
    void finish_after(const std::string& name, const sc_core::sc_time& start,
                      const sc_core::sc_time& duration, std::uint8_t expected_status,
                      std::uint64_t expected_calls) {
        const auto deadline = start + duration;
        require(sc_core::sc_time_stamp() <= deadline - tick_, name + "_test_precondition");
        wait(deadline - tick_ - sc_core::sc_time_stamp());
        pass(name + "_before_deadline", status() == 1 && source_calls_ + 1 == expected_calls);
        wait(tick_);
        pass(name + "_at_deadline", sc_core::sc_time_stamp() == deadline &&
             status() == expected_status && source_calls_ == expected_calls);
    }
    void parse_error_case(const std::string& name, std::vector<unsigned char> bytes) {
        restart();
        const auto before = source_calls_;
        const auto at = sc_core::sc_time_stamp();
        const auto result = transact(0x00, tlm::TLM_WRITE_COMMAND, bytes.data(),
                                     static_cast<unsigned>(bytes.size()),
                                     static_cast<unsigned>(bytes.size()));
        pass(name + "_accepted_with_parse_error", result.response == tlm::TLM_OK_RESPONSE &&
             status() == 3 && sc_core::sc_time_stamp() == at && source_calls_ == before);
        reject(name + "_error_length_preserved", 0x08, tlm::TLM_READ_COMMAND, 2, 2,
               tlm::TLM_BURST_ERROR_RESPONSE);
        pass(name + "_error_byte_repeatable", error() == 0x03 && error() == 0x03 &&
             source_calls_ == before);
    }
    void run() {
        try {
            std::cout << "RNG90_TEST_CONFIG profile=" << options_.profile
                      << " first_us=" << profile_.first_us
                      << " subsequent_us=" << profile_.subsequent_us
                      << " config=" << options_.config_file << '\n';
            info("配置接口：get_name / get_version / latency / power / area / get_configs");
            const auto& cfg = dut_->get_configs();
            pass("name_version", dut_->get_name() == "rng90" && dut_->get_version() == 0.1);
            pass("category_reference", cfg.category == "对抗-真随机数发生器TRNG" &&
                 cfg.reference_device == "Microchip RNG90");
            pass("profile_label_matches_request", cfg.timing_profile == options_.profile);
            pass("first_latency_matches_table_5_6", dut_->get_first_latency() == static_cast<double>(profile_.first_us) * 1e3);
            pass("subsequent_latency_matches_table_5_6", dut_->get_latency() == static_cast<double>(profile_.subsequent_us) * 1e3);
            pass("power_is_0_75mA_x_5_5V", dut_->get_power() == 4.125);
            pass("area_is_2x3mm_udfn", dut_->get_area() == 6.0);

            info("初始状态：空闲时不消耗外部数据源");
            pass("initial_idle_without_source_consumption", status() == 0 && source_calls_ == 0);
            reject("idle_result_not_ready", 0x08, tlm::TLM_READ_COMMAND, 32, 32,
                   tlm::TLM_GENERIC_ERROR_RESPONSE);
            transport_guards("idle");

            info("命令解析：长度与字段错误返回 0x03，不消耗外部数据源");
            auto valid = command();
            for (const unsigned length : {4u, 23u, 25u}) {
                std::vector<unsigned char> malformed(valid.begin(), valid.end());
                malformed.resize(length, 0);
                parse_error_case("parse_length_" + std::to_string(length), malformed);
            }
            for (unsigned field = 0; field < 4; ++field) {
                auto malformed = valid;
                malformed[field] ^= 1;
                parse_error_case("parse_field_" + std::to_string(field),
                                 {malformed.begin(), malformed.end()});
            }
            pass("parse_errors_do_not_consume_source", source_calls_ == 0);
            restart();
            input_ = {kBlockA, kBlockA, kBlockB};

            info("首次执行：忙状态、拒绝并发命令、就绪结果与结果读取");
            auto start = submit();
            reject("busy_result_not_ready", 0x08, tlm::TLM_READ_COMMAND, 32, 32,
                   tlm::TLM_GENERIC_ERROR_RESPONSE);
            auto another = command(0x6c);
            const auto busy_result = transact(0x00, tlm::TLM_WRITE_COMMAND,
                                              another.data(), 24, 24);
            pass("busy_command_rejected_without_sample", busy_result.response == tlm::TLM_GENERIC_ERROR_RESPONSE &&
                 status() == 1 && source_calls_ == 0);
            finish_after("first_execution", start, first_, 2, 1);
            auto expected = kBlockA;
            if (options_.negative_control) expected[0] ^= 1;
            pass("fixed_external_fixture_A", block() == expected);
            pass("result_reads_are_repeatable", block() == kBlockA && block() == kBlockA &&
                 status() == 2 && source_calls_ == 1);
            reject("ready_short_result_preserves_buffer", 0x08, tlm::TLM_READ_COMMAND, 31, 31,
                   tlm::TLM_BURST_ERROR_RESPONSE);
            reject("ready_long_result_preserves_buffer", 0x08, tlm::TLM_READ_COMMAND, 33, 33,
                   tlm::TLM_BURST_ERROR_RESPONSE);
            transport_guards("ready");
            pass("ready_guards_preserve_complete_block", block() == kBlockA && source_calls_ == 1);

            info("就绪状态下的解析错误：替换旧结果并返回 0x03");
            auto invalid_ready_command = command();
            invalid_ready_command[0] = 0x17;
            const auto ready_parse = transact(0x00, tlm::TLM_WRITE_COMMAND,
                                               invalid_ready_command.data(), 24, 24);
            pass("ready_parse_error_replaces_previous_result", ready_parse.response == tlm::TLM_OK_RESPONSE &&
                 status() == 3 && error() == 0x03 && source_calls_ == 1);
            reject("parse_error_replaces_old_block_width", 0x08, tlm::TLM_READ_COMMAND, 32, 32,
                   tlm::TLM_BURST_ERROR_RESPONSE);

            info("后续执行：数据字节不改变固定数据源结果");
            start = submit(0xff);
            finish_after("subsequent_execution", start, subsequent_, 2, 2);
            pass("twenty_command_data_bytes_do_not_change_fixed_source", block() == kBlockA);

            info("注解到达延时：命令在延时后开始执行");
            const auto before_arrival = sc_core::sc_time_stamp();
            const sc_core::sc_time arrival(5, sc_core::SC_US);
            start = submit(0x5a, arrival);
            pass("annotated_delay_consumed_before_command_start", start == before_arrival + arrival);
            finish_after("delayed_arrival_execution", start, subsequent_, 2, 3);
            pass("distinct_external_fixture_B", block() == kBlockB);

            info("外部数据源耗尽：返回 0x0F，随后可恢复");
            start = submit();
            finish_after("exhausted_source_execution", start, subsequent_, 3, 4);
            reject("execution_error_result_length", 0x08, tlm::TLM_READ_COMMAND, 32, 32,
                   tlm::TLM_BURST_ERROR_RESPONSE);
            pass("exhausted_source_error_0f_repeatable", error() == 0x0f && error() == 0x0f &&
                 source_calls_ == 4);
            input_.push_back(kBlockA);
            start = submit(0x33);
            finish_after("execution_error_recovery", start, subsequent_, 2, 5);
            pass("execution_error_recovery_fixture", block() == kBlockA);

            info("重启：取消进行中的命令，旧完成事件不影响新命令");
            // Restarting an in-flight command must not consume an input sample
            // or let its old completion event finish the replacement command.
            restart();
            reject("restart_clears_ready_buffer", 0x08, tlm::TLM_READ_COMMAND, 32, 32,
                   tlm::TLM_GENERIC_ERROR_RESPONSE);
            input_.push_back(kBlockB);
            const auto old_start = submit();
            wait(first_ / 2.0);
            pass("before_abort_busy_without_sample", status() == 1 && source_calls_ == 5);
            restart();
            pass("busy_restart_aborts_without_sample", status() == 0 && source_calls_ == 5);
            const auto replacement_start = submit(0x7e);
            const auto old_deadline = old_start + first_;
            wait(old_deadline - sc_core::sc_time_stamp());
            settle();
            pass("cancelled_completion_does_not_finish_replacement", status() == 1 && source_calls_ == 5);
            finish_after("replacement_first_execution", replacement_start, first_, 2, 6);
            pass("cancelled_command_does_not_consume_fixture", block() == kBlockB && input_.empty());

            restart();
            pass("ready_restart_clears_output_without_source", status() == 0 && source_calls_ == 6);
            input_.push_back(kBlockA);
            start = submit();
            finish_after("restart_restores_first_execution_delay", start, first_, 2, 7);
            pass("restart_first_result_fixture", block() == kBlockA);
            restart();
            pass("final_reset_does_not_consume_source", status() == 0 && source_calls_ == 7);

            info("全零数据块为有效结果");
            input_.push_back(RandomBlock{});
            start = submit();
            finish_after("all_zero_source_execution", start, first_, 2, 8);
            pass("all_zero_source_block_is_successful", block() == RandomBlock{});

            passed = true;
            fmt::println("RNG90_TEST_PASS checks={} FAIL=0", checks);
        } catch (const std::exception& error) {
            fmt::println("{} {}  {}", fmt::styled("[FAIL]", fmt::fg(fmt::color::red)),
                         sc_core::sc_time_stamp().to_string(), error.what());
            fmt::println("[INFO] {}  FAIL 数量: 1", sc_core::sc_time_stamp().to_string());
        }
        sc_core::sc_stop();
    }
};
}  // namespace

int sc_main(int argc, char** argv) {
    try {
        const auto options = parse_options(argc, argv);
        sc_core::sc_set_time_resolution(1, sc_core::SC_NS);
        Test test("test", options);
        sc_core::sc_start();
        return test.passed ? 0 : 1;
    } catch (const std::exception& error) {
        std::cerr << "FAIL " << error.what() << '\n';
        return 1;
    }
}
