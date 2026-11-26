#include "gemmini_spi16_fc.h"

#include "utils/verification.h"

#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

// ============================================================
// gemmini_spi16_fc 功能测试（SystemC 2.3.4 + TLM-2.0）
//   1. 寄存器协议：拒绝非法地址、字节使能、长度、空指针、命令与复位写入
//   2. 单元用例 SC-U01..SC-U12：复位、只写读零、未定义地址、满邮箱、命令快照、
//      零填充存储、复位中断、内存有效性、非法命令、暂存区末行、复位保留内存、未建模接口
//   3. 44 组固定向量（独立 Python 参考生成，见 fixtures/generate_cases.py）：逐元素比对 SystemC 输出
//   4. 负对照：故意改坏 matmul_0 的一个期望元素，比对必须被检出
// 通过返回 0，任一检查失败返回 1。
// ============================================================

namespace {

// 默认路径依次尝试：当前目录、test/build、测试台源文件所在目录
std::string here() { return std::filesystem::path(__FILE__).parent_path().string(); }

std::string locate(std::initializer_list<std::string> candidates) {
    for (const std::string& path : candidates) {
        std::ifstream probe(path);
        if (probe) return path;
    }
    return *candidates.begin();
}

std::string default_json() {
    return locate({"../json/gemmini_spi16_fc.json", "../../json/gemmini_spi16_fc.json", here() + "/../json/gemmini_spi16_fc.json"});
}
std::string default_fixture() {
    return locate({"fixtures/cases.txt", "../fixtures/cases.txt", here() + "/fixtures/cases.txt"});
}

struct Case {
    std::string id;
    int kind, rows, cols, stride, state, bias, ta, tb, small, relu;
    std::vector<int> a, b, d, y;
};

std::vector<Case> read_cases(const std::string& path) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("cannot read cases: " + path);
    std::vector<Case> cases;
    std::string token;
    while (file >> token) {
        if (token != "CASE") throw std::runtime_error("invalid fixture header");
        Case c;
        file >> c.id >> c.kind >> c.rows >> c.cols >> c.stride >> c.state >> c.bias >> c.ta >> c.tb >> c.small >> c.relu;
        for (auto pair : {std::make_pair("A", &c.a), std::make_pair("B", &c.b), std::make_pair("D", &c.d), std::make_pair("Y", &c.y)}) {
            size_t length;
            file >> token >> length;
            if (token != pair.first || length > 4096) throw std::runtime_error("invalid fixture vector");
            pair.second->resize(length);
            for (int& value : *pair.second) file >> value;
        }
        if (!file) throw std::runtime_error("truncated fixture");
        cases.push_back(c);
    }
    return cases;
}

class HostMemory : public sc_core::sc_module {
public:
    tlm_utils::simple_target_socket<HostMemory> socket{"socket"};
    std::array<uint8_t, 65536> data{};
    explicit HostMemory(sc_core::sc_module_name name) : sc_module(name) {
        socket.register_b_transport(this, &HostMemory::transport);
        data.fill(0xcc);
    }
    void transport(tlm::tlm_generic_payload& p, sc_core::sc_time& delay) {
        if (p.get_address() > data.size() || p.get_data_length() > data.size() - p.get_address()) {
            p.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
            return;
        }
        auto ptr = data.data() + p.get_address();
        if (p.is_write()) std::memcpy(ptr, p.get_data_ptr(), p.get_data_length());
        else std::memcpy(p.get_data_ptr(), ptr, p.get_data_length());
        delay += sc_core::sc_time(100, sc_core::SC_NS);
        p.set_response_status(tlm::TLM_OK_RESPONSE);
    }
};

class Runner : public sc_core::sc_module {
public:
    tlm_utils::simple_initiator_socket<Runner> registers{"registers"};
    GemminiSpi16Fc& model;
    HostMemory& mem;
    const std::vector<Case>& cases;
    size_t fail = 0;

    SC_HAS_PROCESS(Runner);
    Runner(sc_core::sc_module_name name, GemminiSpi16Fc& chip, HostMemory& memory, const std::vector<Case>& fixtures)
        : sc_module(name), model(chip), mem(memory), cases(fixtures) { SC_THREAD(run); }

    // 把一个检查项记录为 PASS/FAIL；失败时附带详细信息
    void flag(const std::string& what, bool ok, const std::string& detail = "") {
        check(what.c_str(), ok ? 1.0 : 0.0, 1.0, 0.0, "", fail, 40, 0);
        if (!ok && !detail.empty()) info(("    " + detail).c_str());
    }
    void expect(const std::string& what, tlm::tlm_response_status got, tlm::tlm_response_status want) {
        flag(what, got == want);
    }
    // 单个用例：内部用 require 抛出异常表示失败，这里转换成一个检查项，不中断其余用例
    void unit(const std::string& id, const std::function<void()>& body) {
        try {
            body();
            flag(id, true);
        } catch (const std::exception& error) {
            flag(id, false, error.what());
        }
    }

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
        registers->b_transport(payload, delay);
        if (delay != sc_core::SC_ZERO_TIME) wait(delay);
        word = 0;
        for (unsigned i = 0; i < data.size(); ++i) word |= std::uint32_t(data[i]) << (8 * i);
        return payload.get_response_status();
    }

    void wr(unsigned word_address, std::uint32_t value) {
        require(transfer(tlm::TLM_WRITE_COMMAND, word_address * 4, value) == tlm::TLM_OK_RESPONSE, "register write rejected");
    }
    std::uint32_t rd(unsigned word_address) {
        std::uint32_t value = 0;
        require(transfer(tlm::TLM_READ_COMMAND, word_address * 4, value) == tlm::TLM_OK_RESPONSE, "register read rejected");
        return value;
    }
    void require(bool condition, const std::string& msg) { if (!condition) throw std::runtime_error(msg); }

    void idle() {
        for (unsigned i = 0; i < 100000; i++) {
            if (!model.diagnostics().failure.empty()) throw std::runtime_error(model.diagnostics().failure);
            if ((rd(1) & 0x11) == 0) return;
            wait(1, sc_core::SC_NS);
        }
        throw std::runtime_error("model timeout");
    }
    void stage(int funct, uint64_t rs1, uint64_t rs2) {
        wr(0x10, funct); wr(0x11, uint32_t(rs1)); wr(0x12, uint32_t(rs1 >> 32));
        wr(0x13, uint32_t(rs2)); wr(0x14, uint32_t(rs2 >> 32)); wr(0x15, 0xc0);
    }
    void cmd(int funct, uint64_t rs1, uint64_t rs2) { idle(); stage(funct, rs1, rs2); wr(2, 1); idle(); }
    static uint64_t arg(uint32_t address, int r, int c) { return (uint64_t(r) << 48) | (uint64_t(c) << 32) | address; }
    void loadcfg(int stride, int state = 0) { cmd(0, 0x3f80000000100101ULL | (uint64_t(state) << 3), stride); }
    void storecfg(int stride, bool relu = false) { cmd(0, 2 | (uint64_t(relu) << 2), 0x3f80000000000000ULL | uint32_t(stride)); }
    void put32(unsigned addr, int value) {
        uint32_t bits = uint32_t(value);
        for (int k = 0; k < 4; k++) mem.data[addr + k] = uint8_t(bits >> (k * 8));
    }
    int get32(unsigned addr) {
        uint32_t bits = uint32_t(mem.data[addr]) | (uint32_t(mem.data[addr + 1]) << 8) |
                        (uint32_t(mem.data[addr + 2]) << 16) | (uint32_t(mem.data[addr + 3]) << 24);
        int32_t value;
        std::memcpy(&value, &bits, 4);
        return value;
    }

    // 执行一组向量并返回 SystemC 输出；不一致时抛出异常
    std::vector<int> one(const Case& c) {
        std::vector<int> observed;
        wr(0x100, 1); wait(1, sc_core::SC_NS);
        require(rd(0) == 0x474d3136, "identity");
        if (c.kind == 0) {
            for (int k = 0; k < 1024; k++) { mem.data[0x1000 + k] = 0x5a; mem.data[0x2000 + k] = 0xa5; }
            for (int i = 0; i < c.rows; i++)
                for (int j = 0; j < c.cols; j++) mem.data[0x1000 + i * c.stride + j] = uint8_t(c.a[i * c.cols + j]);
            loadcfg(c.stride, c.state); storecfg(c.stride);
            cmd(c.state == 0 ? 2 : c.state == 1 ? 1 : 14, 0x1000, arg(0, c.rows, c.cols));
            cmd(3, 0x2000, arg(0, c.rows, c.cols));
            for (int i = 0; i < c.rows; i++)
                for (int j = 0; j < c.stride; j++) observed.push_back(mem.data[0x2000 + i * c.stride + j]);
        } else {
            int n = c.rows;
            int input_stride = n + 3, bias_stride = n * 4 + 4;
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++) {
                    mem.data[0x3000 + i * input_stride + j] = uint8_t(c.a[i * n + j]);
                    mem.data[0x4000 + i * input_stride + j] = uint8_t(c.b[i * n + j]);
                    put32(0x5000 + i * bias_stride + j * 4, c.d[i * n + j]);
                }
            for (int k = 0; k < 2048; k++) mem.data[0x6000 + k] = 0xa5;
            cmd(0, 0x3f80000000010004ULL | (uint64_t(c.ta) << 8) | (uint64_t(c.tb) << 9), 0x0001000000000000ULL);
            loadcfg(input_stride, 0); loadcfg(input_stride, 1); loadcfg(bias_stride, 2); storecfg(c.stride, c.relu);
            cmd(2, 0x3000, arg(0, n, n)); cmd(1, 0x4000, arg(64, n, n));
            if (c.bias) cmd(14, 0x5000, arg(0x80000000, n, n));
            cmd(6, arg(64, n, n), arg(c.bias ? 0xc0000000 : 0x80000000, n, n));
            cmd(4, arg(0, n, n), arg(0xffffffff, n, n));
            cmd(3, 0x6000, arg(c.small ? 0x80000000 : 0xa0000000, n, n));
            for (int i = 0; i < n; i++) {
                for (int j = 0; j < n; j++) {
                    unsigned a = 0x6000 + i * c.stride + j * (c.small ? 1 : 4);
                    int value = c.small ? (mem.data[a] < 128 ? int(mem.data[a]) : int(mem.data[a]) - 256) : get32(a);
                    observed.push_back(value);
                }
                for (int j = n * (c.small ? 1 : 4); j < c.stride; j++)
                    require(mem.data[0x6000 + i * c.stride + j] == 0xa5, "row guard overwritten");
            }
        }
        require(observed.size() == c.y.size(), "output size mismatch");
        for (size_t i = 0; i < observed.size(); i++) {
            int expected = c.y[i];
            require(observed[i] == expected, c.id + " index=" + std::to_string(i) + " actual=" +
                    std::to_string(observed[i]) + " expected=" + std::to_string(expected));
        }
        return observed;
    }

    void interface_test() {
        const auto& cfg = model.get_configs();
        info("模型信息接口");
        info((std::string("name: ") + model.get_name() + ", category: " + cfg.category).c_str());
        check("version", model.get_version(), 0.1, 0, "", fail);
        flag("category = 处理-AI专用处理器", cfg.category == "处理-AI专用处理器");
        flag("阵列 16×16、INT8、INT32 累加", cfg.array_rows == 16 && cfg.array_columns == 16 && cfg.input_bits == 8 && cfg.accumulator_bits == 32);
        check("latency（单个调度步）", model.get_latency(), 25.0, 0, "ns", fail);
        check("power", model.get_power(), 35.0, 0, "mW", fail);
        check("area", model.get_area(), 2.4649, 1e-9, "mm2", fail);
    }

    void protocol_test() {
        info("寄存器协议：非法地址、长度、字节使能、空指针、命令与复位写入");
        std::uint32_t word = 0;
        expect("未对齐地址 0x001 -> 地址错误", transfer(tlm::TLM_READ_COMMAND, 1, word), tlm::TLM_ADDRESS_ERROR_RESPONSE);
        expect("未定义地址 0x404 -> 地址错误", transfer(tlm::TLM_READ_COMMAND, 0x404, word), tlm::TLM_ADDRESS_ERROR_RESPONSE);
        expect("长度 2 -> 突发错误", transfer(tlm::TLM_READ_COMMAND, 0, word, 2), tlm::TLM_BURST_ERROR_RESPONSE);
        expect("回绕突发 -> 突发错误", transfer(tlm::TLM_READ_COMMAND, 0, word, 4, 2), tlm::TLM_BURST_ERROR_RESPONSE);
        expect("带字节使能 -> 字节使能错误", transfer(tlm::TLM_READ_COMMAND, 0, word, 4, 4, true), tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE);
        expect("空数据指针 -> 通用错误", transfer(tlm::TLM_READ_COMMAND, 0, word, 4, 4, false, true), tlm::TLM_GENERIC_ERROR_RESPONSE);
        expect("无效命令 -> 命令错误", transfer(tlm::TLM_IGNORE_COMMAND, 0, word), tlm::TLM_COMMAND_ERROR_RESPONSE);
        expect("读 RESET 寄存器 -> 命令错误", transfer(tlm::TLM_READ_COMMAND, 0x400, word), tlm::TLM_COMMAND_ERROR_RESPONSE);
        expect("RESET 写非 1 -> 通用错误", transfer(tlm::TLM_WRITE_COMMAND, 0x400, word), tlm::TLM_GENERIC_ERROR_RESPONSE);
        expect("未建模 DMA 读 0x80 -> 命令错误", transfer(tlm::TLM_READ_COMMAND, 0x80, word), tlm::TLM_COMMAND_ERROR_RESPONSE);
        expect("未建模 DMA 写 0xa0 -> 命令错误", transfer(tlm::TLM_WRITE_COMMAND, 0xa0, word), tlm::TLM_COMMAND_ERROR_RESPONSE);
        unit("非法事务未改变状态（ID 与 STATUS）", [&] {
            require(rd(0) == 0x474d3136 && rd(1) == 0, "invalid payload changed state");
        });
    }

    void units() {
        info("单元用例 SC-U01..SC-U12：复位、只写、边界、异常与保留语义");
        unit("SC-U01 复位后 ID 与 STATUS", [&] {
            wr(0x100, 1); wait(1, sc_core::SC_NS);
            require(rd(0) == 0x474d3136 && rd(1) == 0, "reset/status");
        });
        unit("SC-U02 只写寄存器读回零", [&] {
            for (uint8_t a : {uint8_t(0x10), uint8_t(0x11), uint8_t(0x15), uint8_t(0x12)}) {
                wr(a, 0x12345678);
                require(rd(a) == 0, "WO must read zero");
            }
        });
        unit("SC-U03 未定义地址写入被忽略", [&] {
            wr(0xff, 0xdeadbeef);
            require(rd(0xff) == 0 && rd(1) == 0, "undefined register");
        });
        unit("SC-U04 满邮箱置错误，复位清除", [&] {
            wr(0x100, 1);
            stage(0, 2, 0x3f80000000000010ULL); wr(2, 1); wr(2, 1);
            require(rd(1) & 128, "full mailbox error");
            wr(0x100, 1); wait(100, sc_core::SC_NS);
            require(rd(1) == 0, "error reset clear");
        });
        unit("SC-U05 提交后修改命令寄存器不影响快照", [&] {
            wr(0x100, 1);
            stage(0, 2, 0x3f80000000000010ULL); wr(2, 1); wr(0x10, 127);
            idle();
            require(model.diagnostics().failure.empty(), "command snapshot");
        });
        unit("SC-U06 零填充存储（rs1=0）写 0", [&] {
            wr(0x100, 1); wait(1, sc_core::SC_NS);
            loadcfg(16); storecfg(16);
            cmd(2, 0, arg(0, 16, 16)); cmd(3, 0x7000, arg(0, 16, 16));
            for (int i = 0; i < 256; i++) require(mem.data[0x7000 + i] == 0, "zero fill");
        });
        unit("SC-U07 传输中复位中止，状态清空", [&] {
            wr(0x100, 1); wait(1, sc_core::SC_NS);
            loadcfg(16);
            stage(2, 0x3000, arg(128, 16, 16)); wr(2, 1);
            wait(30, sc_core::SC_NS);
            wr(0x100, 1); wait(2000, sc_core::SC_NS);
            require(rd(1) == 0 && model.diagnostics().failure.empty(), "reset cancellation");
        });
        unit("SC-U08 未初始化存储读取被拒绝", [&] {
            storecfg(16);
            bool rejected = false;
            try { cmd(3, 0x7000, arg(128, 1, 1)); }
            catch (const std::exception&) { rejected = model.diagnostics().failure.find("uninitialised") != std::string::npos; }
            require(rejected, "uninitialised memory must reject");
        });
        unit("SC-U09 不支持的命令被拒绝", [&] {
            wr(0x100, 1); wait(1, sc_core::SC_NS);
            bool rejected = false;
            try { cmd(127, 0, 0); }
            catch (const std::exception&) { rejected = model.diagnostics().failure.find("unsupported") != std::string::npos; }
            require(rejected, "unsupported command must reject");
        });
        unit("SC-U10 暂存区最后一行读写", [&] {
            wr(0x100, 1); wait(1, sc_core::SC_NS);
            loadcfg(16); cmd(2, 0, arg(240, 16, 16)); storecfg(16); cmd(3, 0x7000, arg(240, 16, 16));
        });
        unit("SC-U11 复位保留已写入的外部内存", [&] {
            wr(0x100, 1); wait(1, sc_core::SC_NS);
            storecfg(16); cmd(3, 0x7400, arg(0, 16, 16));
            for (int i = 0; i < 256; i++) require(mem.data[0x7400 + i] == 0, "reset must retain previously written memory");
        });
        unit("SC-U12 未建模 DMA 接口访问被拒绝", [&] {
            bool read_rejected = false, write_rejected = false;
            try { rd(0x20); } catch (const std::exception&) { read_rejected = true; }
            try { wr(0x28, 0); } catch (const std::exception&) { write_rejected = true; }
            require(read_rejected && write_rejected, "unmodeled DMA interface must reject");
        });
        wr(0x100, 1); wait(1, sc_core::SC_NS);
    }

    void run() {
        try {
            interface_test();
            protocol_test();
            units();
            info("标准功能向量：44 组，SystemC 输出与独立 Python 参考逐元素比对");
            flag("向量组数 = 44", cases.size() == 44, "expected 44 Gemmini fixtures");
            const Case* injection = nullptr;
            for (const Case& c : cases) {
                unit("CASE " + c.id, [&] { one(c); });
                if (c.id == "matmul_0") injection = &c;
            }
            info("负对照：故意改坏 matmul_0 第 0 个期望元素，比对必须检出");
            bool detected = false;
            if (injection) {
                Case wrong = *injection;
                ++wrong.y.at(0);
                try { one(wrong); }
                catch (const std::runtime_error& error) { detected = std::string(error.what()).find("matmul_0 index=0 ") == 0; }
            }
            flag("改坏的期望矩阵被检出", detected);
        } catch (const std::exception& error) {
            flag("未预期异常", false, error.what());
        }
        info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
        sc_core::sc_stop();
    }
};

} // namespace

int sc_main(int argc, char** argv) {
    const std::string config_file = (argc > 1) ? argv[1] : default_json();
    const std::string fixture_file = (argc > 2) ? argv[2] : default_fixture();
    std::cout << "--- Simulation begin ---" << std::endl;
    try {
        const auto cases = read_cases(fixture_file);
        HostMemory memory("host_memory");
        GemminiSpi16Fc model("gemmini", config_file);
        Runner runner("runner", model, memory, cases);
        model.memory_socket.bind(memory.socket);
        runner.registers.bind(model.target_socket);
        sc_core::sc_start();
        std::cout << "--- Simulation finished at " << sc_core::sc_time_stamp() << " ---" << std::endl;
        return runner.fail == 0 ? 0 : 1;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
