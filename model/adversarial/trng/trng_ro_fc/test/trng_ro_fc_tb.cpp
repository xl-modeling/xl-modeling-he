#include "trng_ro_fc.h"

#include "utils/verification.h"

#include <tlm_utils/simple_initiator_socket.h>

#include <cmath>
#include <cstring>
#include <string>
#include <vector>

// ============================================================
// trng_ro_fc 功能测试
//   0. 模型信息接口与理论参数（SP 800-90B 截止值、输出周期）
//   1. 状态与 FIFO：RESET 默认值、FIFO 满时暂停采样、空读报错
//   2. 时序：每个 256 位输出的间隔 = N × T_s + 调理时间
//   3. 正常模式：长时间运行无报警，输出频率检验（SP 800-22 2.1，n = 2^20 bit）
//   4. 故障注入：固定 0 / 固定 1 由 RCT 检出（须恰为 C 个比特），高偏置由 APT 检出（须在理论范围内），
//      报警后输出停止，RESET 后恢复
//   5. 可复现性：同一种子输出相同，不同种子输出不同
//   6. 异常处理：运行中改配置、非法模式、长度/地址/字节使能错误
//   7. 调理器 SHA-256 已知答案（与 test/fixtures/trng_vectors.txt 一致）
// ============================================================
class Test_Initiator : public sc_core::sc_module {
public:
    tlm_utils::simple_initiator_socket<Test_Initiator> initiator_socket;
    size_t fail = 0;

    SC_HAS_PROCESS(Test_Initiator);
    Test_Initiator(sc_core::sc_module_name name, TrngRoFc& dut)
        : sc_module(name), initiator_socket("initiator_socket"), m_dut(dut) {
        SC_THREAD(run_test);
    }

private:
    TrngRoFc& m_dut;

    tlm::tlm_response_status access(tlm::tlm_command cmd, uint32_t addr, unsigned char* data, unsigned len,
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
    tlm::tlm_response_status write_reg(uint32_t addr, uint32_t value) {
        return access(tlm::TLM_WRITE_COMMAND, addr, reinterpret_cast<unsigned char*>(&value), 4);
    }
    uint32_t read_reg(uint32_t addr) {
        uint32_t value = 0;
        access(tlm::TLM_READ_COMMAND, addr, reinterpret_cast<unsigned char*>(&value), 4);
        return value;
    }
    void check_bool(const char* what, bool ok, const std::string& detail) {
        fmt::println("{} {}  {:<34} {}", fmt::styled(ok ? "[PASS]" : "[FAIL]", fmt::fg(ok ? fmt::color::green : fmt::color::red)),
                     sc_core::sc_time_stamp().to_string(), what, detail);
        if (!ok) ++fail;
    }

    // 轮询状态直到出现 mask 中的位；超时返回 false
    bool wait_status(uint32_t mask, double timeout_ns) {
        const sc_core::sc_time t0 = sc_core::sc_time_stamp();
        while (!(read_reg(TrngRoFc::REG_STATUS) & mask)) {
            if ((sc_core::sc_time_stamp() - t0).to_seconds() * 1e9 > timeout_ns) return false;
            wait(10, sc_core::SC_NS);
        }
        return true;
    }
    // 读取 n 个 32 位字（FIFO 空时每 10 ns 轮询一次）；相邻两字之间超过 1 ms 或读错误返回 false
    bool drain(size_t n, std::vector<uint32_t>& out) {
        out.clear();
        sc_core::sc_time last = sc_core::sc_time_stamp();
        while (out.size() < n) {
            if (sc_core::sc_time_stamp() - last > sc_core::sc_time(1, sc_core::SC_MS)) return false;
            if (read_reg(TrngRoFc::REG_FIFO_COUNT) == 0) {
                wait(10, sc_core::SC_NS);
                continue;
            }
            uint32_t w = 0;
            if (access(tlm::TLM_READ_COMMAND, TrngRoFc::REG_RANDOM, reinterpret_cast<unsigned char*>(&w), 4) != tlm::TLM_OK_RESPONSE)
                return false;
            out.push_back(w);
            last = sc_core::sc_time_stamp();
        }
        return true;
    }

    // 轮询 FIFO 字数直到不少于 n（不读取）；超时返回 false
    bool wait_fifo(uint32_t n, double timeout_ns) {
        const sc_core::sc_time t0 = sc_core::sc_time_stamp();
        while (read_reg(TrngRoFc::REG_FIFO_COUNT) < n) {
            if ((sc_core::sc_time_stamp() - t0).to_seconds() * 1e9 > timeout_ns) return false;
            wait(10, sc_core::SC_NS);
        }
        return true;
    }

    // 第 pos 个原始比特采样完成的时刻（相对启动）：每个已完成分组之后有一段调理时间暂停采样
    double alarm_time_ns(uint32_t pos, double ts, double cond_ns) const {
        const uint32_t n = m_dut.get_configs().raw_bits_per_output;
        return pos * ts + ((pos - 1) / n) * cond_ns;
    }

    void start_run() {
        write_reg(TrngRoFc::REG_CONTROL, TrngRoFc::CONTROL_START);
    }
    void reset_dut() {
        write_reg(TrngRoFc::REG_CONTROL, TrngRoFc::CONTROL_RESET);
    }

    // 故障注入一次运行：返回报警码、报警位置与检出耗时（ns）
    struct AlarmResult { uint32_t code; uint32_t pos; double elapsed_ns; bool found; };
    AlarmResult run_until_alarm(uint32_t fault_mode) {
        reset_dut();
        write_reg(TrngRoFc::REG_FAULT_MODE, fault_mode);
        start_run();
        const sc_core::sc_time t0 = sc_core::sc_time_stamp();
        AlarmResult r{};
        r.found = wait_status(TrngRoFc::STATUS_HEALTH_FAIL, 1e6);
        r.elapsed_ns = (sc_core::sc_time_stamp() - t0).to_seconds() * 1e9;
        r.code = read_reg(TrngRoFc::REG_ALARM_CODE);
        r.pos = read_reg(TrngRoFc::REG_ALARM_POS);
        return r;
    }

    // SP 800-22 2.1 频率（单比特）检验
    static double monobit_p(const std::vector<uint32_t>& words, double& s_obs, double& ones_ratio) {
        long long s = 0;
        long long ones = 0;
        for (uint32_t w : words)
            for (int b = 31; b >= 0; b--) {
                const bool one = (w >> b) & 1;
                s += one ? 1 : -1;
                ones += one ? 1 : 0;
            }
        const double n = 32.0 * words.size();
        ones_ratio = static_cast<double>(ones) / n;
        s_obs = std::fabs(static_cast<double>(s)) / std::sqrt(n);
        return std::erfc(s_obs / std::sqrt(2.0));
    }

    void run_test() {
        const auto& cfg = m_dut.get_configs();
        const double ts = m_dut.sample_period_ns();
        const double period = cfg.latency_ns;
        {
            info("模型信息接口与理论参数");
            info((std::string("name: ") + m_dut.get_name() + ", category: " + cfg.category).c_str());
            check("version", m_dut.get_version(), 0.1, 0, "", fail);
            check("latency（每 256 位输出）", m_dut.get_latency(), 11215.0, 0, "ns", fail);
            check("latency = N×T_s + 调理时间", m_dut.get_latency(), m_dut.output_period_ns(), 1e-6, "ns", fail);
            check("power", m_dut.get_power(), 4.2, 0, "mW", fail);
            check("area", m_dut.get_area(), 0.8, 0, "mm2", fail);
            check("RCT 截止值 C = 1 + ceil(20/0.8)", TrngRoFc::rct_cutoff(0.8, 20), 26, 0, "", fail);
            check("APT 截止值（W=1024, H=0.8, α=2^-20）", TrngRoFc::apt_cutoff(1024, 0.8, 20), 664, 0, "", fail);
            check("APT 截止值对照（H=1.0）", TrngRoFc::apt_cutoff(1024, 1.0, 20), 589, 0, "", fail);
            check("名义输出速率 f_s×256/N", cfg.sample_clock_mhz * 256.0 / cfg.raw_bits_per_output, 25.0, 1e-9, "Mb/s", fail);
        }
        {
            info("状态与 FIFO：RESET 默认值、FIFO 满时暂停采样、空读报错");
            reset_dut();
            check("复位后 STATUS = IDLE", read_reg(TrngRoFc::REG_STATUS), TrngRoFc::STATUS_IDLE, 0, "", fail);
            check("复位后 SEED = default_seed", read_reg(TrngRoFc::REG_SEED), cfg.default_seed, 0, "", fail);
            check("复位后 FIFO_COUNT = 0", read_reg(TrngRoFc::REG_FIFO_COUNT), 0, 0, "", fail);
            uint32_t w = 0;
            check("FIFO 空读 -> 地址错误", access(tlm::TLM_READ_COMMAND, TrngRoFc::REG_RANDOM, reinterpret_cast<unsigned char*>(&w), 4),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            start_run();
            check("启动后 STATUS = RUN", read_reg(TrngRoFc::REG_STATUS) & TrngRoFc::STATUS_RUN, TrngRoFc::STATUS_RUN, 0, "", fail);
            const sc_core::sc_time t0 = sc_core::sc_time_stamp();
            const bool full = wait_status(TrngRoFc::STATUS_FIFO_FULL, 1e6);
            const double elapsed = (sc_core::sc_time_stamp() - t0).to_seconds() * 1e9;
            check_bool("FIFO 满（16 字）", full && read_reg(TrngRoFc::REG_FIFO_COUNT) == cfg.fifo_depth_words, "STATUS 含 FIFO_FULL");
            check("两个输出的时间（FIFO 满）", elapsed, 2 * period, 10 + 4 * cfg.access_latency_ns, "ns", fail);
            wait(50, sc_core::SC_US);
            const uint32_t raw1 = read_reg(TrngRoFc::REG_RAW_BITS);
            wait(20, sc_core::SC_US);
            const uint32_t raw2 = read_reg(TrngRoFc::REG_RAW_BITS);
            check("FIFO 满时采样暂停（RAW_BITS 不变）", raw2, raw1, 0, "bit", fail);
            check("已采样 3 个分组 = 3N 比特", raw1, 3 * cfg.raw_bits_per_output, 0, "bit", fail);
            std::vector<uint32_t> words;
            check_bool("读出 16 字", drain(16, words), "FIFO 读空后采样恢复");
            check("STATUS 不再含 FIFO_FULL", (read_reg(TrngRoFc::REG_STATUS) & TrngRoFc::STATUS_FIFO_FULL) ? 0 : 1, 1, 0, "", fail);
            reset_dut();
            check("RESET 后 STATUS = IDLE", read_reg(TrngRoFc::REG_STATUS), TrngRoFc::STATUS_IDLE, 0, "", fail);
            check("RESET 后 RAW_BITS = 0", read_reg(TrngRoFc::REG_RAW_BITS), 0, 0, "bit", fail);
        }
        {
            info("时序：4 个 256 位输出的间隔 = 4 × (N×T_s + 调理时间)");
            start_run();
            const sc_core::sc_time t0 = sc_core::sc_time_stamp();
            std::vector<sc_core::sc_time> arrival;
            std::vector<uint32_t> words;
            bool all_ok = true;
            for (int k = 0; k < 4; k++) {
                all_ok = all_ok && wait_fifo(cfg.fifo_depth_words / 2, 1e6);   // 一个 256 位输出 = 8 字
                arrival.push_back(sc_core::sc_time_stamp());
                all_ok = all_ok && drain(8, words);                             // 取走本输出，腾出 FIFO
            }
            check_bool("4 个输出全部到达", all_ok, "主机每次取走 8 字");
            // 取数不改变到达时刻；轮询步长 10 ns，寄存器访问 5 ns，容差 25 ns
            check("首个输出到达时刻", (arrival[0] - t0).to_seconds() * 1e9, period, 25.0, "ns", fail);
            for (size_t k = 1; k < arrival.size(); k++)
                check("相邻输出间隔", (arrival[k] - arrival[k - 1]).to_seconds() * 1e9, period, 25.0, "ns", fail);
            check("RAW_BITS = 4N", read_reg(TrngRoFc::REG_RAW_BITS), 4 * cfg.raw_bits_per_output, 0, "bit", fail);
            check("单次采样周期 T_s", ts, 10.0, 0, "ns", fail);
            reset_dut();
        }
        {
            info("正常模式：4096 个分组（2^20 比特输出）无报警，SP 800-22 频率检验");
            start_run();
            std::vector<uint32_t> words;
            const size_t n_words = (1u << 20) / 32;
            check_bool("读出 2^20 比特", drain(n_words, words), "32768 字");
            check("正常模式 ALARM_CODE = 0", read_reg(TrngRoFc::REG_ALARM_CODE), 0, 0, "", fail);
            check("正常模式 STATUS 无 HEALTH_FAIL", read_reg(TrngRoFc::REG_STATUS) & TrngRoFc::STATUS_HEALTH_FAIL ? 0 : 1, 1, 0, "", fail);
            check("RAW_BITS = 4096 × N", read_reg(TrngRoFc::REG_RAW_BITS), 4096.0 * cfg.raw_bits_per_output, 0, "bit", fail);
            double s_obs = 0, ones_ratio = 0;
            const double p = monobit_p(words, s_obs, ones_ratio);
            fmt::println("[INFO] {}  样本 n = {} bit，S_n/sqrt(n) = {:.4f}，p = {:.4f}，1 的比例 = {:.5f}",
                         sc_core::sc_time_stamp().to_string(), words.size() * 32, s_obs, p, ones_ratio);
            check_bool("频率检验 p > 0.01", p > 0.01, fmt::format("p = {:.4f}", p));
            reset_dut();
        }
        {
            info("故障注入：固定 0 / 固定 1 由 RCT 检出，检出比特数恰为 C");
            const uint32_t cr = TrngRoFc::rct_cutoff(cfg.entropy_h, cfg.alpha_exp);
            for (uint32_t mode : {static_cast<uint32_t>(TrngRoFc::FAULT_STUCK0), static_cast<uint32_t>(TrngRoFc::FAULT_STUCK1)}) {
                const AlarmResult r = run_until_alarm(mode);
                const std::string tag = mode == TrngRoFc::FAULT_STUCK0 ? "固定 0" : "固定 1";
                check_bool((tag + " 检出").c_str(), r.found && r.code == TrngRoFc::ALARM_RCT,
                           fmt::format("code = {}（RCT）", r.code));
                check((tag + " 检出所需比特数 = C").c_str(), r.pos, cr, 0, "bit", fail);
                check((tag + " 检出耗时 = C×T_s").c_str(), r.elapsed_ns, alarm_time_ns(r.pos, ts, m_dut.conditioning_time_ns()), 25.0, "ns", fail);
                check((tag + " 报警后 FIFO 为空").c_str(), read_reg(TrngRoFc::REG_FIFO_COUNT), 0, 0, "", fail);
                uint32_t w = 0;
                check((tag + " 报警后读取 -> 地址错误").c_str(),
                      access(tlm::TLM_READ_COMMAND, TrngRoFc::REG_RANDOM, reinterpret_cast<unsigned char*>(&w), 4),
                      tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
                start_run();
                wait(5, sc_core::SC_US);
                check((tag + " 报警后启动无效（HEALTH_FAIL）").c_str(), read_reg(TrngRoFc::REG_STATUS), TrngRoFc::STATUS_HEALTH_FAIL, 0, "", fail);
                check((tag + " 报警后 RAW_BITS 不再增加").c_str(), read_reg(TrngRoFc::REG_RAW_BITS), r.pos, 0, "bit", fail);
                reset_dut();
            }

            info("故障注入：高偏置（P(1) = 0.7）由 APT 检出，检出位置在理论范围内");
            const AlarmResult r = run_until_alarm(TrngRoFc::FAULT_HIGH_BIAS);
            const uint32_t ca = TrngRoFc::apt_cutoff(cfg.apt_window, cfg.entropy_h, cfg.alpha_exp);
            check_bool("高偏置检出", r.found && r.code == TrngRoFc::ALARM_APT, fmt::format("code = {}（APT）", r.code));
            // 理论范围：至少需要 C_apt 个相同样本；首个窗口参考值为 0 时不报警，最多经过两个窗口
            check_bool("检出位置 ∈ [C_apt, 2W]",
                       r.pos >= ca && r.pos <= 2 * cfg.apt_window,
                       fmt::format("pos = {}，理论范围 [{}, {}]", r.pos, ca, 2 * cfg.apt_window));
            check("检出耗时 = pos×T_s + 已完成分组的调理时间", r.elapsed_ns, alarm_time_ns(r.pos, ts, m_dut.conditioning_time_ns()), 25.0, "ns", fail);
            reset_dut();

            info("故障注入后复位恢复：RESET 清除报警，关闭故障后输出正常");
            check("RESET 后 ALARM_CODE = 0", read_reg(TrngRoFc::REG_ALARM_CODE), 0, 0, "", fail);
            check("RESET 后 FAULT_MODE = NONE", read_reg(TrngRoFc::REG_FAULT_MODE), TrngRoFc::FAULT_NONE, 0, "", fail);
            start_run();
            std::vector<uint32_t> words;
            check_bool("恢复后读出 8 字", drain(8, words), "一个输出");
            check("恢复后无报警", read_reg(TrngRoFc::REG_ALARM_CODE), 0, 0, "", fail);
            reset_dut();
        }
        {
            info("可复现性：同一种子输出相同，不同种子输出不同（各 16 字）");
            std::vector<uint32_t> a, b, c;
            reset_dut();
            write_reg(TrngRoFc::REG_SEED, 0x1234);
            start_run();
            drain(16, a);
            reset_dut();
            write_reg(TrngRoFc::REG_SEED, 0x1234);
            start_run();
            drain(16, b);
            reset_dut();
            write_reg(TrngRoFc::REG_SEED, 0x1235);
            start_run();
            drain(16, c);
            reset_dut();
            check_bool("同一种子两次输出相同", a == b, "16 字逐一相同");
            size_t diff = 0;
            for (size_t i = 0; i < a.size() && i < c.size(); i++) diff += (a[i] != c[i]) ? 1 : 0;
            check_bool("不同种子输出不同", diff >= 15, fmt::format("{} / 16 字不同", diff));
        }
        {
            info("异常处理：运行中改配置、非法模式与访问错误");
            reset_dut();
            start_run();
            check("运行中再次启动 -> 地址错误", write_reg(TrngRoFc::REG_CONTROL, TrngRoFc::CONTROL_START),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("运行中写 SEED -> 地址错误", write_reg(TrngRoFc::REG_SEED, 1), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("运行中写 FAULT_MODE -> 地址错误", write_reg(TrngRoFc::REG_FAULT_MODE, 1), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            reset_dut();
            check("非法 FAULT_MODE = 4 -> 地址错误", write_reg(TrngRoFc::REG_FAULT_MODE, 4), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("只读 STATUS 写入 -> 地址错误", write_reg(TrngRoFc::REG_STATUS, 1), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("写 RANDOM -> 地址错误", write_reg(TrngRoFc::REG_RANDOM, 1), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            uint16_t half = 0;
            check("读 2 字节 -> 地址错误", access(tlm::TLM_READ_COMMAND, TrngRoFc::REG_STATUS, reinterpret_cast<unsigned char*>(&half), 2),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            uint32_t w = 0;
            check("非法地址 0x0030 -> 地址错误", access(tlm::TLM_READ_COMMAND, 0x0030, reinterpret_cast<unsigned char*>(&w), 4),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            unsigned char be = 0xFF;
            check("字节使能非空 -> 通用错误", access(tlm::TLM_WRITE_COMMAND, TrngRoFc::REG_SEED, reinterpret_cast<unsigned char*>(&w), 4, &be),
                  tlm::TLM_GENERIC_ERROR_RESPONSE, 0, "", fail);
            check("复位后 STATUS = IDLE", read_reg(TrngRoFc::REG_STATUS), TrngRoFc::STATUS_IDLE, 0, "", fail);
        }
        {
            info("调理器 SHA-256 已知答案（128 字节模式消息，hashlib 参考值）");
            uint8_t packed[128];
            for (size_t i = 0; i < 128; i++) packed[i] = static_cast<uint8_t>((131 * i + 7) & 0xFF);
            const auto d = TrngRoFc::condition(packed, 128);
            static const char* hx = "0123456789abcdef";
            std::string s;
            for (uint8_t b : d) { s += hx[b >> 4]; s += hx[b & 15]; }
            check_bool("SHA-256(pattern 128 B)", s == "485a94e53eba9717a5d8b7b4489cad92a752f1c5722e7dfd29dd164b7c438d11", s);
        }
        info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
    }
};


int sc_main(int argc, char* argv[]) {
    const std::string config_file = (argc > 1) ? argv[1] : "../../json/trng_ro_fc.json";

    TrngRoFc dut("trng_ro_fc", config_file);
    Test_Initiator tb("Test_Initiator", dut);
    tb.initiator_socket.bind(dut.target_socket);

    std::cout << "--- Simulation begin ---" << std::endl;
    sc_core::sc_start();
    std::cout << "--- Simulation finished at " << sc_core::sc_time_stamp() << " ---" << std::endl;
    return tb.fail == 0 ? 0 : 1;
}
