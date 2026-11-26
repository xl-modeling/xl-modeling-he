#include "img_sobel8_fc.h"

#include "utils/verification.h"

#include <tlm_utils/simple_initiator_socket.h>

#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <iostream>
#include <string>

namespace {

// 返回第一个存在的候选路径；候选依次为相对当前目录、相对 test/build、相对测试台源文件（CMake 传入绝对路径）
std::string locate(std::initializer_list<std::string> candidates) {
    for (const std::string& path : candidates) {
        std::ifstream probe(path);
        if (probe) return path;
    }
    return *candidates.begin();
}

std::string here() { return std::filesystem::path(__FILE__).parent_path().string(); }

// 测试台 sc_main 的默认 json 路径与向量路径，单独运行 ./img_sobel8_fc_tb 也能找到
std::string default_json() {
    return locate({"../json/img_sobel8_fc.json", "../../json/img_sobel8_fc.json", here() + "/../json/img_sobel8_fc.json"});
}
std::string fixture(const std::string& name) {
    return locate({"fixtures/" + name, "../fixtures/" + name, here() + "/fixtures/" + name});
}

struct Bench : sc_core::sc_module {
    ImgSobel8Fc model;
    tlm_utils::simple_initiator_socket<Bench, 32> initiator{"initiator"};
    size_t fail = 0;

    SC_HAS_PROCESS(Bench);
    Bench(sc_core::sc_module_name name, const std::string& config_file)
        : sc_module(name), model("model", config_file) {
        initiator.bind(model.target_socket);
        SC_THREAD(run);
    }

    struct Result {
        tlm::tlm_response_status status;
        sc_core::sc_time delay;
        bool dmi;
    };

    Result call(tlm::tlm_command command, std::uint64_t address, unsigned char* data, unsigned length) {
        tlm::tlm_generic_payload payload;
        payload.set_command(command);
        payload.set_address(address);
        payload.set_data_ptr(data);
        payload.set_data_length(length);
        payload.set_streaming_width(length);
        sc_core::sc_time delay = sc_core::SC_ZERO_TIME;
        initiator->b_transport(payload, delay);
        return {payload.get_response_status(), delay, payload.is_dmi_allowed()};
    }

    void flag(const char* what, bool ok) {
        check(what, ok ? 1.0 : 0.0, 1.0, 0.0, "", fail, 40, 0);
    }

    void interface_test() {
        const auto& cfg = model.get_configs();
        info("模型信息接口");
        info((std::string("name: ") + model.get_name() + ", category: " + cfg.category).c_str());
        check("version", model.get_version(), 0.1, 0, "", fail);
        flag("category = 处理-专用处理器", cfg.category == "处理-专用处理器");
        check("时钟周期 cycle_period", cfg.cycle_period_ns, 25.0, 0, "ns", fail);
        check("latency（单窗口 1 拍）", model.get_latency(), 25.0, 0, "ns", fail);
        check("latency = pipeline_cycles × 周期", model.get_latency(), cfg.pipeline_cycles * cfg.cycle_period_ns, 1e-9, "ns", fail);
        check("power", model.get_power(), 3.0, 0, "mW", fail);
        check("area", model.get_area(), 3.1684, 1e-9, "mm2", fail);
    }

    void protocol_test() {
        info("TLM 协议：非法地址、命令、长度、字段与采样前读取");
        std::array<unsigned char, 12> response{};
        std::array<unsigned char, 24> request{};
        auto expect = [&](const char* what, Result r, tlm::tlm_response_status want) {
            flag(what, r.status == want && r.delay == sc_core::SC_ZERO_TIME && !r.dmi);
        };
        expect("采样前读取 0x20 -> 通用错误", call(tlm::TLM_READ_COMMAND, 0x20, response.data(), 12), tlm::TLM_GENERIC_ERROR_RESPONSE);
        expect("读取未知地址 0x30 -> 地址错误", call(tlm::TLM_READ_COMMAND, 0x30, response.data(), 12), tlm::TLM_ADDRESS_ERROR_RESPONSE);
        expect("写 0x20 -> 命令错误", call(tlm::TLM_WRITE_COMMAND, 0x20, response.data(), 12), tlm::TLM_COMMAND_ERROR_RESPONSE);
        expect("写 0x00 长度 12 -> 长度错误", call(tlm::TLM_WRITE_COMMAND, 0x00, response.data(), 12), tlm::TLM_BURST_ERROR_RESPONSE);
        request[0] = 2;
        expect("reset_n 取值 2 -> 通用错误", call(tlm::TLM_WRITE_COMMAND, 0x00, request.data(), 24), tlm::TLM_GENERIC_ERROR_RESPONSE);
        expect("拒绝后采样仍无效 -> 通用错误", call(tlm::TLM_READ_COMMAND, 0x20, response.data(), 12), tlm::TLM_GENERIC_ERROR_RESPONSE);
    }

    void vector_test() {
        const auto& cfg = model.get_configs();
        const sc_core::sc_time period(cfg.cycle_period_ns, sc_core::SC_NS);
        info("逐周期比对：归档向量 2200 拍（复位、常量窗口、阶跃与棋盘边缘、随机窗口）");
        std::ifstream input(fixture("vectors.txt"));
        if (!input) {
            flag("打开归档向量 vectors.txt", false);
            return;
        }
        unsigned long cycle = 0, accepted = 0, completed = 0, mismatches = 0, protocol_errors = 0;
        unsigned rn, valid, ready, op, a, b, ref_ready, ref_valid;
        std::array<unsigned, 9> pixels{};
        std::uint64_t expected = 0;
        std::array<unsigned char, 12> response{};
        while (input >> rn >> valid >> ready >> op >> a >> b) {
            for (auto& p : pixels) { input >> p; if (p > 255) ++mismatches; }
            if (!(input >> ref_ready >> ref_valid >> expected)) { ++mismatches; break; }
            if (rn > 1 || valid > 1 || ready > 1 || op > 3 || a > 65535 || b > 65535) { ++mismatches; break; }

            std::array<unsigned char, 24> request{};
            request[0] = static_cast<unsigned char>(rn);
            request[1] = static_cast<unsigned char>(valid);
            request[2] = static_cast<unsigned char>(ready);
            request[3] = static_cast<unsigned char>(op);
            request[4] = static_cast<unsigned char>(a);
            request[5] = static_cast<unsigned char>(a >> 8);
            request[6] = static_cast<unsigned char>(b);
            request[7] = static_cast<unsigned char>(b >> 8);
            for (unsigned i = 0; i < pixels.size(); ++i) request[8 + i] = static_cast<unsigned char>(pixels[i]);

            const auto snapshot = request;
            const Result w = call(tlm::TLM_WRITE_COMMAND, 0, request.data(), 24);
            if (w.status != tlm::TLM_OK_RESPONSE || w.delay != period || w.dmi || request != snapshot) ++protocol_errors;
            wait(w.delay);
            if (cycle == 127) {
                request[23] = 1;   // 保留字段非零必须拒绝
                if (call(tlm::TLM_WRITE_COMMAND, 0, request.data(), 24).status != tlm::TLM_GENERIC_ERROR_RESPONSE) ++protocol_errors;
            }
            const Result s = call(tlm::TLM_READ_COMMAND, 0x20, response.data(), 12);
            if (s.status != tlm::TLM_OK_RESPONSE || s.delay != sc_core::SC_ZERO_TIME) ++protocol_errors;

            std::uint64_t value = 0;
            for (unsigned i = 0; i < 8; ++i) value |= std::uint64_t(response[4 + i]) << (8 * i);
            const bool match = response[0] == ref_ready && response[1] == ref_valid && response[2] == 0 &&
                               response[3] == 0 && (!ref_valid || value == expected);
            if (!match) {
                ++mismatches;
                if (mismatches <= 3)
                    info(("失配 cycle " + std::to_string(cycle)).c_str());
            }
            accepted += rn && valid && response[0];
            completed += rn && response[1] && ready;
            ++cycle;
        }
        flag("归档文件读尽", input.eof());
        check("逐周期 ready/valid/结果失配数", double(mismatches), 0, 0, "", fail, 40, 0);
        check("TLM 响应与时序错误数", double(protocol_errors), 0, 0, "", fail, 40, 0);
        check("周期数", double(cycle), 2200, 0, "", fail, 40, 0);
        check("接收命令数 accepted", double(accepted), 1356, 0, "", fail, 40, 0);
        check("完成输出数 completed", double(completed), 1353, 0, "", fail, 40, 0);
        check("仿真时间 = 周期数 × 周期", sc_core::sc_time_stamp().to_seconds() * 1e9,
              double(cycle) * cfg.cycle_period_ns, 1e-6, "ns", fail);
    }

    void run() {
        interface_test();
        protocol_test();
        vector_test();
        info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
        sc_core::sc_stop();
    }
};

} // namespace

int sc_main(int argc, char* argv[]) {
    const std::string config_file = (argc > 1) ? argv[1] : default_json();
    Bench bench("bench", config_file);
    std::cout << "--- Simulation begin ---" << std::endl;
    sc_core::sc_start();
    std::cout << "--- Simulation finished at " << sc_core::sc_time_stamp() << " ---" << std::endl;
    return bench.fail == 0 ? 0 : 1;
}
