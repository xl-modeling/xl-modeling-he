#include "sha256_fc.h"

#include "utils/verification.h"

#include <tlm_utils/simple_initiator_socket.h>

#include <cstring>
#include <string>
#include <vector>

// ============================================================
// sha256_fc 功能测试
//   0. 模型信息接口 name / version / latency / power / area
//   1. 状态寄存器：IDLE -> READY -> BUSY -> DONE
//   2. FIPS 180-4 / NIST CAVP 标准向量：空消息、"abc"、448 位、896 位、1000 字节 'a'
//   3. 时序：完成时刻 = 启动时刻 + 分组数 × latency
//   4. 异常处理：长度越界置 ERROR、非法地址与未就绪读摘要返回地址错误、计算中 RESET 中止
// ============================================================
class Test_Initiator : public sc_core::sc_module {
public:
    tlm_utils::simple_initiator_socket<Test_Initiator> initiator_socket;
    size_t fail = 0;

    SC_HAS_PROCESS(Test_Initiator);
    Test_Initiator(sc_core::sc_module_name name, Sha256Fc& dut)
        : sc_module(name), initiator_socket("initiator_socket"), m_dut(dut) {
        SC_THREAD(run_test);
    }

private:
    Sha256Fc& m_dut;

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
        while (read_reg(Sha256Fc::REG_STATUS) == Sha256Fc::STATUS_BUSY) wait(10, sc_core::SC_NS);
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

    std::string hash_via_tlm(const std::string& msg) {
        std::vector<unsigned char> buf(msg.begin(), msg.end());
        if (!buf.empty()) access(tlm::TLM_WRITE_COMMAND, Sha256Fc::REG_DATA_IN, buf.data(), buf.size());
        write_reg(Sha256Fc::REG_MSG_LEN, msg.size());
        write_reg(Sha256Fc::REG_CONTROL, Sha256Fc::CONTROL_START);
        wait_done();
        uint8_t digest[32] = {};
        access(tlm::TLM_READ_COMMAND, Sha256Fc::REG_DIGEST, digest, 32);
        return hex(digest, 32);
    }

    void run_test() {
        const auto& cfg = m_dut.get_configs();
        {
            info("模型信息接口");
            info((std::string("name: ") + m_dut.get_name() + ", category: " + cfg.category).c_str());
            check("version", m_dut.get_version(), 0.1, 0, "", fail);
            check("latency（单分组）", m_dut.get_latency(), 325.0, 0, "ns", fail);
            check("latency = cycles / f", cfg.cycles_per_block * 1e3 / cfg.clock_frequency_mhz, m_dut.get_latency(), 1e-9, "ns", fail);
            check("power", m_dut.get_power(), 3.2, 0, "mW", fail);
            check("area", m_dut.get_area(), 1.0, 0, "mm2", fail);
        }
        {
            info("状态寄存器：IDLE -> READY -> BUSY -> DONE");
            check("复位后 STATUS = IDLE", read_reg(Sha256Fc::REG_STATUS), Sha256Fc::STATUS_IDLE, 0, "", fail);
            unsigned char abc[3] = {'a', 'b', 'c'};
            access(tlm::TLM_WRITE_COMMAND, Sha256Fc::REG_DATA_IN, abc, 3);
            write_reg(Sha256Fc::REG_MSG_LEN, 3);
            check("写消息后 STATUS = READY", read_reg(Sha256Fc::REG_STATUS), Sha256Fc::STATUS_READY, 0, "", fail);
            write_reg(Sha256Fc::REG_CONTROL, Sha256Fc::CONTROL_START);
            const sc_core::sc_time t0 = sc_core::sc_time_stamp();
            check("启动后 STATUS = BUSY", read_reg(Sha256Fc::REG_STATUS), Sha256Fc::STATUS_BUSY, 0, "", fail);
            while (read_reg(Sha256Fc::REG_STATUS) == Sha256Fc::STATUS_BUSY) wait(1, sc_core::SC_NS);
            const double elapsed = (sc_core::sc_time_stamp() - t0).to_seconds() * 1e9;
            check("完成后 STATUS = DONE", read_reg(Sha256Fc::REG_STATUS), Sha256Fc::STATUS_DONE, 0, "", fail);
            // 轮询步长 1ns，每次读状态另有 access_latency，完成时刻误差不超过一次轮询
            check("1 个分组耗时", elapsed, m_dut.get_latency(), 1.0 + 2 * cfg.access_latency_ns, "ns", fail);
            check("BLOCKS", read_reg(Sha256Fc::REG_BLOCKS), 1, 0, "", fail);
        }
        {
            info("FIPS 180-4 / NIST CAVP 标准向量");
            check_text("SHA256(\"\")", hash_via_tlm(""), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
            check_text("SHA256(\"abc\")", hash_via_tlm("abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
            check_text("SHA256(448 bit)", hash_via_tlm("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
                       "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
            check_text("SHA256(896 bit)", hash_via_tlm("abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu"),
                       "cf5b16a778af8380036ce59e7b0492370b249b11e8f07a51afac45037afee9d1");
            check_text("SHA256('a' x 1000)", hash_via_tlm(std::string(1000, 'a')), "41edece42d63e8d9bf515a9ba6932e1c20cbc9f5a5d134645adb5db1b9737ea3");
        }
        {
            info("时序：1000 字节消息 = 16 个分组");
            std::vector<unsigned char> buf(1000, 'a');
            access(tlm::TLM_WRITE_COMMAND, Sha256Fc::REG_DATA_IN, buf.data(), buf.size());
            write_reg(Sha256Fc::REG_MSG_LEN, 1000);
            write_reg(Sha256Fc::REG_CONTROL, Sha256Fc::CONTROL_START);
            const sc_core::sc_time t0 = sc_core::sc_time_stamp();
            while (read_reg(Sha256Fc::REG_STATUS) == Sha256Fc::STATUS_BUSY) wait(1, sc_core::SC_NS);
            const double elapsed = (sc_core::sc_time_stamp() - t0).to_seconds() * 1e9;
            check("BLOCKS", read_reg(Sha256Fc::REG_BLOCKS), 16, 0, "", fail);
            check("16 个分组耗时", elapsed, 16 * m_dut.get_latency(), 1.0 + 2 * cfg.access_latency_ns, "ns", fail);
        }
        {
            info("异常处理");
            write_reg(Sha256Fc::REG_CONTROL, Sha256Fc::CONTROL_RESET);
            check("RESET 后 STATUS = IDLE", read_reg(Sha256Fc::REG_STATUS), Sha256Fc::STATUS_IDLE, 0, "", fail);
            uint8_t digest[32];
            check("未就绪读摘要 -> 地址错误", access(tlm::TLM_READ_COMMAND, Sha256Fc::REG_DIGEST, digest, 32),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            write_reg(Sha256Fc::REG_MSG_LEN, cfg.max_message_bytes + 1);
            check("长度越界 STATUS = ERROR", read_reg(Sha256Fc::REG_STATUS), Sha256Fc::STATUS_ERROR, 0, "", fail);
            write_reg(Sha256Fc::REG_CONTROL, Sha256Fc::CONTROL_START);
            check("ERROR 下启动无效", read_reg(Sha256Fc::REG_STATUS), Sha256Fc::STATUS_ERROR, 0, "", fail);
            std::vector<unsigned char> big(cfg.max_message_bytes + 1, 0);
            check("写缓冲区越界 -> 地址错误", access(tlm::TLM_WRITE_COMMAND, Sha256Fc::REG_DATA_IN, big.data(), big.size()),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("非法地址 -> 地址错误", write_reg(0x0020, 1), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);

            write_reg(Sha256Fc::REG_CONTROL, Sha256Fc::CONTROL_RESET);
            std::vector<unsigned char> buf(1000, 'b');
            access(tlm::TLM_WRITE_COMMAND, Sha256Fc::REG_DATA_IN, buf.data(), buf.size());
            write_reg(Sha256Fc::REG_MSG_LEN, 1000);
            write_reg(Sha256Fc::REG_CONTROL, Sha256Fc::CONTROL_START);
            wait(100, sc_core::SC_NS);
            check("计算中再次启动 -> 地址错误", write_reg(Sha256Fc::REG_CONTROL, Sha256Fc::CONTROL_START),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            write_reg(Sha256Fc::REG_CONTROL, Sha256Fc::CONTROL_RESET);
            wait(16 * m_dut.get_latency(), sc_core::SC_NS);
            check("计算中 RESET 后保持 IDLE", read_reg(Sha256Fc::REG_STATUS), Sha256Fc::STATUS_IDLE, 0, "", fail);
            check_text("RESET 后重新计算 \"abc\"", hash_via_tlm("abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
        }
        info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
    }
};


int sc_main(int argc, char* argv[]) {
    const std::string config_file = (argc > 1) ? argv[1] : "../../json/sha256_fc.json";

    Sha256Fc dut("sha256_fc", config_file);
    Test_Initiator tb("Test_Initiator", dut);
    tb.initiator_socket.bind(dut.target_socket);

    std::cout << "--- Simulation begin ---" << std::endl;
    sc_core::sc_start();
    std::cout << "--- Simulation finished at " << sc_core::sc_time_stamp() << " ---" << std::endl;
    return tb.fail == 0 ? 0 : 1;
}
