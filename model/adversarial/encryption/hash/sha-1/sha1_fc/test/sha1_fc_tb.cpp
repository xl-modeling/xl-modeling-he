#include "sha1_fc.h"

#include "utils/verification.h"

#include <tlm_utils/simple_initiator_socket.h>

#include <cstring>
#include <string>
#include <vector>

// ============================================================
// sha1_fc 功能测试
//   0. 模型信息接口 name / version / latency / power / area
//   1. 状态寄存器：IDLE -> READY -> BUSY -> DONE，单分组耗时
//   2. FIPS 180-4 标准向量与 hashlib 交叉验证向量（test/fixtures/sha1_vectors.txt）
//   3. 时序：完成时刻 = 启动时刻 + 分组数 × latency（4000 字节 = 63 个分组）
//   4. 异常处理：长度越界、非法地址、摘要窗口越界、未就绪读摘要、计算中重复启动与 RESET
// ============================================================
class Test_Initiator : public sc_core::sc_module {
public:
    tlm_utils::simple_initiator_socket<Test_Initiator> initiator_socket;
    size_t fail = 0;

    SC_HAS_PROCESS(Test_Initiator);
    Test_Initiator(sc_core::sc_module_name name, Sha1Fc& dut)
        : sc_module(name), initiator_socket("initiator_socket"), m_dut(dut) {
        SC_THREAD(run_test);
    }

private:
    Sha1Fc& m_dut;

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
        while (read_reg(Sha1Fc::REG_STATUS) == Sha1Fc::STATUS_BUSY) wait(10, sc_core::SC_NS);
    }

    static std::string hex(const uint8_t* p, size_t n) {
        static const char* d = "0123456789abcdef";
        std::string s;
        for (size_t i = 0; i < n; i++) { s += d[p[i] >> 4]; s += d[p[i] & 15]; }
        return s;
    }
    void check_text(const char* what, const std::string& got, const std::string& exp) {
        bool ok = got == exp;
        fmt::println("{} {}  {:<28} {}{}", fmt::styled(ok ? "[PASS]" : "[FAIL]", fmt::fg(ok ? fmt::color::green : fmt::color::red)),
                     sc_core::sc_time_stamp().to_string(), what, got, ok ? "" : " (expect " + exp + ")");
        if (!ok) ++fail;
    }

    std::string hash_via_tlm(const std::vector<unsigned char>& msg) {
        if (!msg.empty()) access(tlm::TLM_WRITE_COMMAND, Sha1Fc::REG_DATA_IN, const_cast<unsigned char*>(msg.data()), msg.size());
        write_reg(Sha1Fc::REG_MSG_LEN, msg.size());
        write_reg(Sha1Fc::REG_CONTROL, Sha1Fc::CONTROL_START);
        wait_done();
        uint8_t digest[20] = {};
        access(tlm::TLM_READ_COMMAND, Sha1Fc::REG_DIGEST, digest, 20);
        return hex(digest, 20);
    }
    std::string hash_via_tlm(const std::string& msg) {
        return hash_via_tlm(std::vector<unsigned char>(msg.begin(), msg.end()));
    }

    // 与 fixtures/gen_sha1_vectors.py 相同的确定性长消息
    static std::vector<unsigned char> pattern(size_t n) {
        std::vector<unsigned char> v(n);
        for (size_t i = 0; i < n; i++) v[i] = static_cast<unsigned char>((131 * i + 7) & 0xFF);
        return v;
    }

    void run_test() {
        const auto& cfg = m_dut.get_configs();
        {
            info("模型信息接口");
            info((std::string("name: ") + m_dut.get_name() + ", category: " + cfg.category).c_str());
            check("version", m_dut.get_version(), 0.1, 0, "", fail);
            check("latency（单分组）", m_dut.get_latency(), 405.0, 0, "ns", fail);
            check("latency = cycles / f", cfg.cycles_per_block * 1e3 / cfg.clock_frequency_mhz, m_dut.get_latency(), 1e-9, "ns", fail);
            check("power", m_dut.get_power(), 3.0, 0, "mW", fail);
            check("area", m_dut.get_area(), 1.0, 0, "mm2", fail);
        }
        {
            info("状态寄存器：IDLE -> READY -> BUSY -> DONE");
            check("复位后 STATUS = IDLE", read_reg(Sha1Fc::REG_STATUS), Sha1Fc::STATUS_IDLE, 0, "", fail);
            unsigned char abc[3] = {'a', 'b', 'c'};
            access(tlm::TLM_WRITE_COMMAND, Sha1Fc::REG_DATA_IN, abc, 3);
            write_reg(Sha1Fc::REG_MSG_LEN, 3);
            check("写消息后 STATUS = READY", read_reg(Sha1Fc::REG_STATUS), Sha1Fc::STATUS_READY, 0, "", fail);
            write_reg(Sha1Fc::REG_CONTROL, Sha1Fc::CONTROL_START);
            const sc_core::sc_time t0 = sc_core::sc_time_stamp();
            check("启动后 STATUS = BUSY", read_reg(Sha1Fc::REG_STATUS), Sha1Fc::STATUS_BUSY, 0, "", fail);
            while (read_reg(Sha1Fc::REG_STATUS) == Sha1Fc::STATUS_BUSY) wait(1, sc_core::SC_NS);
            const double elapsed = (sc_core::sc_time_stamp() - t0).to_seconds() * 1e9;
            check("完成后 STATUS = DONE", read_reg(Sha1Fc::REG_STATUS), Sha1Fc::STATUS_DONE, 0, "", fail);
            // 轮询步长 1ns，每次读状态另有 access_latency，完成时刻误差不超过一次轮询
            check("1 个分组耗时", elapsed, m_dut.get_latency(), 1.0 + 2 * cfg.access_latency_ns, "ns", fail);
            check("BLOCKS", read_reg(Sha1Fc::REG_BLOCKS), 1, 0, "", fail);
        }
        {
            info("FIPS 180-4 标准向量与 hashlib 交叉验证向量");
            check_text("SHA1(\"\")", hash_via_tlm(""), "da39a3ee5e6b4b0d3255bfef95601890afd80709");
            check_text("SHA1(\"abc\")", hash_via_tlm("abc"), "a9993e364706816aba3e25717850c26c9cd0d89d");
            check_text("SHA1(448 bit)", hash_via_tlm("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
                       "84983e441c3bd26ebaae4aa1f95129e5e54670f1");
            check_text("SHA1(896 bit)", hash_via_tlm("abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu"),
                       "a49b2446a02c645bf419f995b67091253a04a259");
            check_text("SHA1('a' x 1000)", hash_via_tlm(std::string(1000, 'a')), "291e9a6c66994949b57ba5e650361e98fc36b1ba");
            check_text("SHA1(pattern x 1000)", hash_via_tlm(pattern(1000)), "425b5f2d2d344f4f6467cda9065cdc840619dc2d");
            check_text("SHA1(pattern x 4000)", hash_via_tlm(pattern(4000)), "42e82821140976cabe967dfcb386df6b1135a4e3");
            // 百万字节 'a' 为 FIPS 180-4 附例 3，直接调用纯算法函数（不经 TLM 缓冲区）
            std::vector<uint8_t> million(1000000, 'a');
            check_text("SHA1(1e6 x 'a') 纯算法", hex(Sha1Fc::sha1(million.data(), million.size()).data(), 20),
                       "34aa973cd4c4daa4f61eeb2bdbad27316534016f");
        }
        {
            info("时序：4000 字节消息 = 63 个分组");
            const auto msg = pattern(4000);
            access(tlm::TLM_WRITE_COMMAND, Sha1Fc::REG_DATA_IN, const_cast<unsigned char*>(msg.data()), msg.size());
            write_reg(Sha1Fc::REG_MSG_LEN, 4000);
            write_reg(Sha1Fc::REG_CONTROL, Sha1Fc::CONTROL_START);
            const sc_core::sc_time t0 = sc_core::sc_time_stamp();
            while (read_reg(Sha1Fc::REG_STATUS) == Sha1Fc::STATUS_BUSY) wait(1, sc_core::SC_NS);
            const double elapsed = (sc_core::sc_time_stamp() - t0).to_seconds() * 1e9;
            check("BLOCKS", read_reg(Sha1Fc::REG_BLOCKS), 63, 0, "", fail);
            check("63 个分组耗时", elapsed, 63 * m_dut.get_latency(), 1.0 + 2 * cfg.access_latency_ns, "ns", fail);
        }
        {
            info("异常处理");
            write_reg(Sha1Fc::REG_CONTROL, Sha1Fc::CONTROL_RESET);
            check("RESET 后 STATUS = IDLE", read_reg(Sha1Fc::REG_STATUS), Sha1Fc::STATUS_IDLE, 0, "", fail);
            uint8_t digest[20];
            check("未就绪读摘要 -> 地址错误", access(tlm::TLM_READ_COMMAND, Sha1Fc::REG_DIGEST, digest, 20),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            write_reg(Sha1Fc::REG_MSG_LEN, cfg.max_message_bytes + 1);
            check("长度越界 STATUS = ERROR", read_reg(Sha1Fc::REG_STATUS), Sha1Fc::STATUS_ERROR, 0, "", fail);
            write_reg(Sha1Fc::REG_CONTROL, Sha1Fc::CONTROL_START);
            check("ERROR 下启动无效", read_reg(Sha1Fc::REG_STATUS), Sha1Fc::STATUS_ERROR, 0, "", fail);
            std::vector<unsigned char> big(cfg.max_message_bytes + 1, 0);
            check("写缓冲区越界 -> 地址错误", access(tlm::TLM_WRITE_COMMAND, Sha1Fc::REG_DATA_IN, big.data(), big.size()),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("非法地址 -> 地址错误", write_reg(0x0020, 1), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);

            write_reg(Sha1Fc::REG_CONTROL, Sha1Fc::CONTROL_RESET);
            std::vector<unsigned char> buf(1000, 'b');
            access(tlm::TLM_WRITE_COMMAND, Sha1Fc::REG_DATA_IN, buf.data(), buf.size());
            write_reg(Sha1Fc::REG_MSG_LEN, 1000);
            write_reg(Sha1Fc::REG_CONTROL, Sha1Fc::CONTROL_START);
            wait(100, sc_core::SC_NS);
            check("计算中再次启动 -> 地址错误", write_reg(Sha1Fc::REG_CONTROL, Sha1Fc::CONTROL_START),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            write_reg(Sha1Fc::REG_CONTROL, Sha1Fc::CONTROL_RESET);
            wait(16 * m_dut.get_latency(), sc_core::SC_NS);
            check("计算中 RESET 后保持 IDLE", read_reg(Sha1Fc::REG_STATUS), Sha1Fc::STATUS_IDLE, 0, "", fail);
            check_text("RESET 后重新计算 \"abc\"", hash_via_tlm("abc"), "a9993e364706816aba3e25717850c26c9cd0d89d");
            uint8_t wide[32];
            check("摘要窗口越界（32 字节）-> 地址错误", access(tlm::TLM_READ_COMMAND, Sha1Fc::REG_DIGEST, wide, 32),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
        }
        info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
    }
};


int sc_main(int argc, char* argv[]) {
    const std::string config_file = (argc > 1) ? argv[1] : "../../json/sha1_fc.json";

    Sha1Fc dut("sha1_fc", config_file);
    Test_Initiator tb("Test_Initiator", dut);
    tb.initiator_socket.bind(dut.target_socket);

    std::cout << "--- Simulation begin ---" << std::endl;
    sc_core::sc_start();
    std::cout << "--- Simulation finished at " << sc_core::sc_time_stamp() << " ---" << std::endl;
    return tb.fail == 0 ? 0 : 1;
}
