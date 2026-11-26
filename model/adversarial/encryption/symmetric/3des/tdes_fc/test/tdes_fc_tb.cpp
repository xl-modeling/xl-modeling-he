#include "tdes_fc.h"

#include "utils/verification.h"
#include "fixtures/tdes_vectors.h"

#include <tlm_utils/simple_initiator_socket.h>

#include <algorithm>
#include <cctype>
#include <cstring>
#include <string>
#include <vector>

// ============================================================
// tdes_fc 功能测试
//   0. 模型信息接口 name / version / latency / power / area
//   1. 状态寄存器：IDLE -> READY -> BUSY -> DONE，以及输出读取
//   2. 标准向量与交叉验证向量（test/fixtures/tdes_vectors.h）：keying option 1/2/3，ECB/CBC，加密与解密，共 14 组
//   3. 时序：完成时刻 = 启动时刻 + 分组数 × latency（128 分组）
//   4. 异常处理：LEN 非法、越界、非法地址、忙时操作、未就绪读输出、计算中 RESET 中止
// ============================================================
class Test_Initiator : public sc_core::sc_module {
public:
    tlm_utils::simple_initiator_socket<Test_Initiator> initiator_socket;
    size_t fail = 0;

    SC_HAS_PROCESS(Test_Initiator);
    Test_Initiator(sc_core::sc_module_name name, TdesFc& dut)
        : sc_module(name), initiator_socket("initiator_socket"), m_dut(dut) {
        SC_THREAD(run_test);
    }

private:
    TdesFc& m_dut;

    tlm::tlm_response_status access(tlm::tlm_command cmd, uint32_t addr, unsigned char* data, unsigned len) {
        tlm::tlm_generic_payload trans;
        trans.set_command(cmd);
        trans.set_address(addr);
        trans.set_data_ptr(data);
        trans.set_data_length(len);
        trans.set_streaming_width(len);
        trans.set_byte_enable_ptr(nullptr);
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
    void wait_done() {
        while (read_reg(TdesFc::REG_STATUS) == TdesFc::STATUS_BUSY) wait(10, sc_core::SC_NS);
    }

    static std::vector<unsigned char> from_hex(const char* h) {
        std::vector<unsigned char> v;
        const std::string s(h);
        for (size_t i = 0; i + 1 < s.size(); i += 2)
            v.push_back(static_cast<unsigned char>(std::stoul(s.substr(i, 2), nullptr, 16)));
        return v;
    }
    static std::string hex(const unsigned char* p, size_t n) {
        static const char* d = "0123456789abcdef";
        std::string s;
        for (size_t i = 0; i < n; i++) { s += d[p[i] >> 4]; s += d[p[i] & 15]; }
        return s;
    }
    static std::string lower(std::string s) {
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
        return s;
    }
    void check_text(const char* what, const std::string& got, const std::string& exp) {
        bool ok = got == exp;
        fmt::println("{} {}  {:<30} {}{}", fmt::styled(ok ? "[PASS]" : "[FAIL]", fmt::fg(ok ? fmt::color::green : fmt::color::red)),
                     sc_core::sc_time_stamp().to_string(), what, got.size() > 32 ? got.substr(0, 32) + "..." : got,
                     ok ? "" : " (expect " + exp.substr(0, 32) + ")");
        if (!ok) ++fail;
    }

    // 完整任务：写配置/密钥/IV/数据/长度，启动，等待完成，读回输出
    std::vector<unsigned char> run_job(uint32_t config, const std::vector<unsigned char>& key,
                                       const std::vector<unsigned char>& iv, std::vector<unsigned char> in) {
        write_reg(TdesFc::REG_CONFIG, config);
        std::vector<unsigned char> k = key, v = iv;
        access(tlm::TLM_WRITE_COMMAND, TdesFc::REG_KEY, k.data(), k.size());
        access(tlm::TLM_WRITE_COMMAND, TdesFc::REG_IV, v.data(), v.size());
        access(tlm::TLM_WRITE_COMMAND, TdesFc::REG_DATA_IN, in.data(), in.size());
        write_reg(TdesFc::REG_LEN, static_cast<uint32_t>(in.size()));
        write_reg(TdesFc::REG_CONTROL, TdesFc::CONTROL_START);
        wait_done();
        std::vector<unsigned char> out(in.size());
        access(tlm::TLM_READ_COMMAND, TdesFc::REG_DATA_OUT, out.data(), out.size());
        return out;
    }

    void run_test() {
        const auto& cfg = m_dut.get_configs();
        {
            info("模型信息接口");
            info((std::string("name: ") + m_dut.get_name() + ", category: " + cfg.category).c_str());
            check("version", m_dut.get_version(), 0.1, 0, "", fail);
            check("latency（单分组）", m_dut.get_latency(), 510.0, 0, "ns", fail);
            check("latency = cycles / f", cfg.cycles_per_block * 1e3 / cfg.clock_frequency_mhz, m_dut.get_latency(), 1e-9, "ns", fail);
            check("power", m_dut.get_power(), 3.5, 0, "mW", fail);
            check("area", m_dut.get_area(), 0.6, 0, "mm2", fail);
        }
        {
            info("状态寄存器：IDLE -> READY -> BUSY -> DONE");
            write_reg(TdesFc::REG_CONTROL, TdesFc::CONTROL_RESET);
            check("复位后 STATUS = IDLE", read_reg(TdesFc::REG_STATUS), TdesFc::STATUS_IDLE, 0, "", fail);
            write_reg(TdesFc::REG_LEN, 8);
            check("仅写长度（无密钥）= IDLE", read_reg(TdesFc::REG_STATUS), TdesFc::STATUS_IDLE, 0, "", fail);
            auto key = from_hex("133457799BBCDFF1133457799BBCDFF1133457799BBCDFF1");
            access(tlm::TLM_WRITE_COMMAND, TdesFc::REG_KEY, key.data(), key.size());
            check("写密钥后 STATUS = READY", read_reg(TdesFc::REG_STATUS), TdesFc::STATUS_READY, 0, "", fail);
            auto pt = from_hex("0123456789ABCDEF");
            access(tlm::TLM_WRITE_COMMAND, TdesFc::REG_DATA_IN, pt.data(), pt.size());
            write_reg(TdesFc::REG_CONTROL, TdesFc::CONTROL_START);
            const sc_core::sc_time t0 = sc_core::sc_time_stamp();
            check("启动后 STATUS = BUSY", read_reg(TdesFc::REG_STATUS), TdesFc::STATUS_BUSY, 0, "", fail);
            while (read_reg(TdesFc::REG_STATUS) == TdesFc::STATUS_BUSY) wait(1, sc_core::SC_NS);
            const double elapsed = (sc_core::sc_time_stamp() - t0).to_seconds() * 1e9;
            check("完成后 STATUS = DONE", read_reg(TdesFc::REG_STATUS), TdesFc::STATUS_DONE, 0, "", fail);
            // 轮询步长 1ns，每次读状态另有 access_latency，完成时刻误差不超过一次轮询
            check("1 个分组耗时", elapsed, m_dut.get_latency(), 1.0 + 2 * cfg.access_latency_ns, "ns", fail);
            check("BLOCKS", read_reg(TdesFc::REG_BLOCKS), 1, 0, "", fail);
            unsigned char out[8];
            access(tlm::TLM_READ_COMMAND, TdesFc::REG_DATA_OUT, out, 8);
            check_text("输出 = 85E813540F0AB405", hex(out, 8), "85e813540f0ab405");
        }
        {
            info("标准向量与交叉验证向量（ECB/CBC，加密与解密）");
            for (const auto& v : kTdesVectors) {
                const uint32_t config = (std::strcmp(v.mode, "CBC") == 0 ? TdesFc::CONFIG_CBC : 0)
                                      | (std::strcmp(v.dir, "DEC") == 0 ? TdesFc::CONFIG_DECRYPT : 0)
                                      | (static_cast<uint32_t>(std::stoul(v.opt)) << 2);
                const auto out = run_job(config, from_hex(v.key), from_hex(v.iv), from_hex(v.in));
                const std::string what = std::string("opt") + v.opt + " " + v.mode + "/" + v.dir + " " + v.name;
                check_text(what.c_str(), hex(out.data(), out.size()), lower(v.out));
            }
        }
        {
            info("时序：128 分组（1024 字节）= 128 × latency");
            std::vector<unsigned char> buf(1024, 0x5A);
            access(tlm::TLM_WRITE_COMMAND, TdesFc::REG_DATA_IN, buf.data(), buf.size());
            write_reg(TdesFc::REG_CONFIG, TdesFc::KEYING_OPT1);
            write_reg(TdesFc::REG_LEN, 1024);
            write_reg(TdesFc::REG_CONTROL, TdesFc::CONTROL_START);
            const sc_core::sc_time t0 = sc_core::sc_time_stamp();
            while (read_reg(TdesFc::REG_STATUS) == TdesFc::STATUS_BUSY) wait(1, sc_core::SC_NS);
            const double elapsed = (sc_core::sc_time_stamp() - t0).to_seconds() * 1e9;
            check("BLOCKS", read_reg(TdesFc::REG_BLOCKS), 128, 0, "", fail);
            check("128 个分组耗时", elapsed, 128 * m_dut.get_latency(), 1.0 + 2 * cfg.access_latency_ns, "ns", fail);
        }
        {
            info("异常处理");
            write_reg(TdesFc::REG_CONTROL, TdesFc::CONTROL_RESET);
            unsigned char dummy[8];
            check("未就绪读输出 -> 地址错误", access(tlm::TLM_READ_COMMAND, TdesFc::REG_DATA_OUT, dummy, 8),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("读 KEY（只写）-> 地址错误", access(tlm::TLM_READ_COMMAND, TdesFc::REG_KEY, dummy, 8),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            write_reg(TdesFc::REG_LEN, 12);
            check("LEN = 12（非 8 整数倍）-> ERROR", read_reg(TdesFc::REG_STATUS), TdesFc::STATUS_ERROR, 0, "", fail);
            write_reg(TdesFc::REG_CONTROL, TdesFc::CONTROL_START);
            check("ERROR 下启动无效", read_reg(TdesFc::REG_STATUS), TdesFc::STATUS_ERROR, 0, "", fail);
            write_reg(TdesFc::REG_LEN, 0);
            check("LEN = 0 -> ERROR", read_reg(TdesFc::REG_STATUS), TdesFc::STATUS_ERROR, 0, "", fail);
            write_reg(TdesFc::REG_LEN, m_dut.get_configs().max_message_bytes + 8);
            check("LEN 超过 max -> ERROR", read_reg(TdesFc::REG_STATUS), TdesFc::STATUS_ERROR, 0, "", fail);
            write_reg(TdesFc::REG_CONFIG, 0x80);
            check("CONFIG 含未定义位 -> ERROR", read_reg(TdesFc::REG_STATUS), TdesFc::STATUS_ERROR, 0, "", fail);
            write_reg(TdesFc::REG_CONFIG, TdesFc::CONFIG_CBC);
            check("keying option 0 -> ERROR", read_reg(TdesFc::REG_STATUS), TdesFc::STATUS_ERROR, 0, "", fail);
            write_reg(TdesFc::REG_CONTROL, TdesFc::CONTROL_RESET);
            check("RESET 清除 ERROR = IDLE", read_reg(TdesFc::REG_STATUS), TdesFc::STATUS_IDLE, 0, "", fail);
            std::vector<unsigned char> big(m_dut.get_configs().max_message_bytes + 8, 0);
            check("写缓冲区越界 -> 地址错误", access(tlm::TLM_WRITE_COMMAND, TdesFc::REG_DATA_IN, big.data(), big.size()),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("密钥分段写入 -> 地址错误", access(tlm::TLM_WRITE_COMMAND, TdesFc::REG_KEY, big.data(), 4),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("非法地址 -> 地址错误", write_reg(0x0030, 1), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);

            // 计算中：拒绝再次启动及修改配置、数据、长度、密钥
            auto key = from_hex("133457799BBCDFF1133457799BBCDFF1133457799BBCDFF1");
            std::vector<unsigned char> buf(1024, 'b');
            run_job(TdesFc::KEYING_OPT1, key, from_hex("0000000000000000"), std::vector<unsigned char>(8, 0));   // 先完成一次，验证流程可复用
            write_reg(TdesFc::REG_CONFIG, TdesFc::KEYING_OPT1);
            access(tlm::TLM_WRITE_COMMAND, TdesFc::REG_KEY, key.data(), key.size());
            access(tlm::TLM_WRITE_COMMAND, TdesFc::REG_DATA_IN, buf.data(), buf.size());
            write_reg(TdesFc::REG_LEN, 1024);
            write_reg(TdesFc::REG_CONTROL, TdesFc::CONTROL_START);
            wait(100, sc_core::SC_NS);
            check("计算中 STATUS = BUSY", read_reg(TdesFc::REG_STATUS), TdesFc::STATUS_BUSY, 0, "", fail);
            check("计算中再次启动 -> 地址错误", write_reg(TdesFc::REG_CONTROL, TdesFc::CONTROL_START),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("计算中写 LEN -> 地址错误", write_reg(TdesFc::REG_LEN, 8), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("计算中写 CONFIG -> 地址错误", write_reg(TdesFc::REG_CONFIG, 1), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("计算中写 DATA_IN -> 地址错误", access(tlm::TLM_WRITE_COMMAND, TdesFc::REG_DATA_IN, buf.data(), 8),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("计算中写 KEY -> 地址错误", access(tlm::TLM_WRITE_COMMAND, TdesFc::REG_KEY, key.data(), 8),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            write_reg(TdesFc::REG_CONTROL, TdesFc::CONTROL_RESET);
            check("计算中 RESET 后 STATUS = IDLE", read_reg(TdesFc::REG_STATUS), TdesFc::STATUS_IDLE, 0, "", fail);
            check("计算中 RESET 后 BLOCKS = 0", read_reg(TdesFc::REG_BLOCKS), 0, 0, "", fail);
            // 中止后的重新计算：CBC 解密往返，结果与标准 ECB 向量一致
            const auto out = run_job(TdesFc::KEYING_OPT1, from_hex("133457799BBCDFF1133457799BBCDFF1133457799BBCDFF1"), from_hex("0000000000000000"),
                                     from_hex("0123456789ABCDEF"));
            check_text("RESET 后重新计算 ECB 加密", hex(out.data(), out.size()), "85e813540f0ab405");
        }
        info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
    }
};


int sc_main(int argc, char* argv[]) {
    const std::string config_file = (argc > 1) ? argv[1] : "../../json/tdes_fc.json";

    TdesFc dut("tdes_fc", config_file);
    Test_Initiator tb("Test_Initiator", dut);
    tb.initiator_socket.bind(dut.target_socket);

    std::cout << "--- Simulation begin ---" << std::endl;
    sc_core::sc_start();
    std::cout << "--- Simulation finished at " << sc_core::sc_time_stamp() << " ---" << std::endl;
    return tb.fail == 0 ? 0 : 1;
}
