#include "sha3_fc.h"

#include "utils/verification.h"

#include <tlm_utils/simple_initiator_socket.h>

#include <cstring>
#include <string>
#include <vector>

// ============================================================
// sha3_fc 功能测试
//   0. 模型信息接口 name / version / latency / power / area
//   1. 状态寄存器：RESET 后默认模式、IDLE -> READY -> BUSY -> DONE
//   2. FIPS 202 向量：SHA3-224/256/384/512 与 SHAKE128/256（可变输出长度），
//      消息为空、"abc"、200 字节 0xA3、1000 字节模式消息；期望值来自 hashlib（test/fixtures/gen_sha3_vectors.py）
//   3. 时序：完成时刻 = 启动时刻 + 置换次数 × latency，置换次数 = floor(len/rate)+1 + ceil(out/rate)-1
//   4. 异常处理：非法模式/输出长度、摘要窗口越界、未就绪读摘要、计算中重复启动/改模式/RESET、字节使能
// ============================================================
class Test_Initiator : public sc_core::sc_module {
public:
    tlm_utils::simple_initiator_socket<Test_Initiator> initiator_socket;
    size_t fail = 0;

    SC_HAS_PROCESS(Test_Initiator);
    Test_Initiator(sc_core::sc_module_name name, Sha3Fc& dut)
        : sc_module(name), initiator_socket("initiator_socket"), m_dut(dut) {
        SC_THREAD(run_test);
    }

private:
    Sha3Fc& m_dut;

    struct Vector {
        uint32_t mode;
        const char* msg;     // empty / abc / A3x200 / pat1000
        size_t out_len;
        const char* hex;
    };
    // hashlib 生成的参考向量（与 test/fixtures/sha3_vectors.txt 一致）
    static constexpr Vector kVectors[] = {
        {0, "empty", 28, "6b4e03423667dbb73b6e15454f0eb1abd4597f9a1b078e3f5b5a6bc7"},
        {1, "empty", 32, "a7ffc6f8bf1ed76651c14756a061d662f580ff4de43b49fa82d80a4b80f8434a"},
        {2, "empty", 48, "0c63a75b845e4f7d01107d852e4c2485c51a50aaaa94fc61995e71bbee983a2ac3713831264adb47fb6bd1e058d5f004"},
        {3, "empty", 64, "a69f73cca23a9ac5c8b567dc185a756e97c982164fe25859e0d1dcc1475c80a615b2123af1f5f94c11e3e9402c3ac558f500199d95b6d3e301758586281dcd26"},
        {0, "abc", 28, "e642824c3f8cf24ad09234ee7d3c766fc9a3a5168d0c94ad73b46fdf"},
        {1, "abc", 32, "3a985da74fe225b2045c172d6bd390bd855f086e3e9d525b46bfe24511431532"},
        {2, "abc", 48, "ec01498288516fc926459f58e2c6ad8df9b473cb0fc08c2596da7cf0e49be4b298d88cea927ac7f539f1edf228376d25"},
        {3, "abc", 64, "b751850b1a57168a5693cd924b6b096e08f621827444f70d884f5d0240d2712e10e116e9192af3c91a7ec57647e3934057340b4cf408d5a56592f8274eec53f0"},
        {0, "A3x200", 28, "9376816aba503f72f96ce7eb65ac095deee3be4bf9bbc2a1cb7e11e0"},
        {1, "A3x200", 32, "79f38adec5c20307a98ef76e8324afbfd46cfd81b22e3973c65fa1bd9de31787"},
        {2, "A3x200", 48, "1881de2ca7e41ef95dc4732b8f5f002b189cc1e42b74168ed1732649ce1dbcdd76197a31fd55ee989f2d7050dd473e8f"},
        {3, "A3x200", 64, "e76dfad22084a8b1467fcf2ffa58361bec7628edf5f3fdc0e4805dc48caeeca81b7c13c30adf52a3659584739a2df46be589c51ca1a4a8416df6545a1ce8ba00"},
        {0, "pat1000", 28, "6a164dadd3598d592f72fc1f0d6c11a82cac30519f9179d6af9431be"},
        {1, "pat1000", 32, "1f19041e8a66f1d749359a829c16367fd45629eaff0f5568f9566df5bcbd1f3b"},
        {2, "pat1000", 48, "d61e024937b451a5f044405c05df584437938e3da62b4e7931e0eeb6956dc84e310670dac0a230e5aebd44daddd22294"},
        {3, "pat1000", 64, "e70a50172a6f9cc2e68385b002ee99dd37b33cd1e3b312c81add553a3dbd70861f4e4c1f52d277197859e48c962f80503a916b40daf73cc7e84c2e3d53f4ecfc"},
        {4, "empty", 32, "7f9c2ba4e88f827d616045507605853ed73b8093f6efbc88eb1a6eacfa66ef26"},
        {4, "empty", 256, "7f9c2ba4e88f827d616045507605853ed73b8093f6efbc88eb1a6eacfa66ef263cb1eea988004b93103cfb0aeefd2a686e01fa4a58e8a3639ca8a1e3f9ae57e235b8cc873c23dc62b8d260169afa2f75ab916a58d974918835d25e6a435085b2badfd6dfaac359a5efbb7bcc4b59d538df9a04302e10c8bc1cbf1a0b3a5120ea17cda7cfad765f5623474d368ccca8af0007cd9f5e4c849f167a580b14aabdefaee7eef47cb0fca9767be1fda69419dfb927e9df07348b196691abaeb580b32def58538b8d23f87732ea63b02b4fa0f4873360e2841928cd60dd4cee8cc0d4c922a96188d032675c8ac850933c7aff1533b94c834adbb69c6115bad4692d8619"},
        {5, "empty", 64, "46b9dd2b0ba88d13233b3feb743eeb243fcd52ea62b81b82b50c27646ed5762fd75dc4ddd8c0f200cb05019d67b592f6fc821c49479ab48640292eacb3b7c4be"},
        {5, "empty", 256, "46b9dd2b0ba88d13233b3feb743eeb243fcd52ea62b81b82b50c27646ed5762fd75dc4ddd8c0f200cb05019d67b592f6fc821c49479ab48640292eacb3b7c4be141e96616fb13957692cc7edd0b45ae3dc07223c8e92937bef84bc0eab862853349ec75546f58fb7c2775c38462c5010d846c185c15111e595522a6bcd16cf86f3d122109e3b1fdd943b6aec468a2d621a7c06c6a957c62b54dafc3be87567d677231395f6147293b68ceab7a9e0c58d864e8efde4e1b9a46cbe854713672f5caaae314ed9083dab4b099f8e300f01b8650f1f4b1d8fcf3f3cb53fb8e9eb2ea203bdc970f50ae55428a91f7f53ac266b28419c3778a15fd248d339ede785fb7f"},
        {4, "abc", 32, "5881092dd818bf5cf8a3ddb793fbcba74097d5c526a6d35f97b83351940f2cc8"},
        {4, "abc", 256, "5881092dd818bf5cf8a3ddb793fbcba74097d5c526a6d35f97b83351940f2cc844c50af32acd3f2cdd066568706f509bc1bdde58295dae3f891a9a0fca5783789a41f8611214ce612394df286a62d1a2252aa94db9c538956c717dc2bed4f232a0294c857c730aa16067ac1062f1201fb0d377cfb9cde4c63599b27f3462bba4a0ed296c801f9ff7f57302bb3076ee145f97a32ae68e76ab66c48d51675bd49acc29082f5647584e6aa01b3f5af057805f973ff8ecb8b226ac32ada6f01c1fcd4818cb006aa5b4cdb3611eb1e533c8964cacfdf31012cd3fb744d02225b988b475375faad996eb1b9176ecb0f8b2871723d6dbb804e23357e50732f5cfc904b1"},
        {5, "abc", 64, "483366601360a8771c6863080cc4114d8db44530f8f1e1ee4f94ea37e78b5739d5a15bef186a5386c75744c0527e1faa9f8726e462a12a4feb06bd8801e751e4"},
        {5, "abc", 256, "483366601360a8771c6863080cc4114d8db44530f8f1e1ee4f94ea37e78b5739d5a15bef186a5386c75744c0527e1faa9f8726e462a12a4feb06bd8801e751e41385141204f329979fd3047a13c5657724ada64d2470157b3cdc288620944d78dbcddbd912993f0913f164fb2ce95131a2d09a3e6d51cbfc622720d7a75c6334e8a2d7ec71a7cc29cf0ea610eeff1a588290a53000faa79932becec0bd3cd0b33a7e5d397fed1ada9442b99903f4dcfd8559ed3950faf40fe6f3b5d710ed3b677513771af6bfe11934817e8762d9896ba579d88d84ba7aa3cdc7055f6796f195bd9ae788f2f5bb96100d6bbaff7fbc6eea24d4449a2477d172a5507dcc931412"},
        {4, "A3x200", 32, "131ab8d2b594946b9c81333f9bb6e0ce75c3b93104fa3469d3917457385da037"},
        {4, "A3x200", 256, "131ab8d2b594946b9c81333f9bb6e0ce75c3b93104fa3469d3917457385da037cf232ef7164a6d1eb448c8908186ad852d3f85a5cf28da1ab6fe3438171978467f1c05d58c7ef38c284c41f6c2221a76f12ab1c04082660250802294fb87180213fdef5b0ecb7df50ca1f8555be14d32e10f6edcde892c09424b29f597afc270c904556bfcb47a7d40778d390923642b3cbd0579e60908d5a000c1d08b98ef933f806445bf87f8b009ba9e94f7266122ed7ac24e5e266c42a82fa1bbefb7b8db0066e16a85e0493f07df4809aec084a593748ac3dde5a6d7aae1e8b6e5352b2d71efbb47d4caeed5e6d633805d2d323e6fd81b4684b93a2677d45e7421c2c6ae"},
        {5, "A3x200", 64, "cd8a920ed141aa0407a22d59288652e9d9f1a7ee0c1e7c1ca699424da84a904d2d700caae7396ece96604440577da4f3aa22aeb8857f961c4cd8e06f0ae6610b"},
        {5, "A3x200", 256, "cd8a920ed141aa0407a22d59288652e9d9f1a7ee0c1e7c1ca699424da84a904d2d700caae7396ece96604440577da4f3aa22aeb8857f961c4cd8e06f0ae6610b1048a7f64e1074cd629e85ad7566048efc4fb500b486a3309a8f26724c0ed628001a1099422468de726f1061d99eb9e93604d5aa7467d4b1bd6484582a384317d7f47d750b8f5499512bb85a226c4243556e696f6bd072c5aa2d9b69730244b56853d16970ad817e213e470618178001c9fb56c54fefa5fee67d2da524bb3b0b61ef0e9114a92cdbb6cccb98615cfe76e3510dd88d1cc28ff99287512f24bfafa1a76877b6f37198e3a641c68a7c42d45fa7acc10dae5f3cefb7b735f12d4e58"},
        {4, "pat1000", 32, "d873afccc13a62ae7292ffcbb16fcfa974cd60807e0ee201e2d50d66d8302337"},
        {4, "pat1000", 256, "d873afccc13a62ae7292ffcbb16fcfa974cd60807e0ee201e2d50d66d83023372e1333756a12796ad1f1dc4d7c32e8c063b643e49a4cfc11f20d768eabb9b8c7b7a4e5f092c9d068a5c2f985ed14e4e099b54af634b9b2341a7f27f20d134c710aff566048bbf5036ef51d7ed814596fd9eb3473441ae03c1f63434e35c6414c9488a6fef87f022fb6be6fc7acdfc312ca2b8e9aff7eaf0c3c2b3984089400be5122ff9e89893fb7dbd2f0875a79d650b9373eb4b197e11022d614275211256855e6502fb7809545e523fe4fabc42369eb5defc82ebf838190bca88f32cb3040ac946293a6adc519df2b4df1912fe3bc77174ad36e9247965020a844b24d27a3"},
        {5, "pat1000", 64, "49407615d04b349829aa9de00f6c9e611d6cd968a32fac3813a72deaf541ba33aa84d8e6d1d0097a063d3c7cee820bb1e1bd5b4fa2f5650a196fbcbdcf70a0a7"},
        {5, "pat1000", 256, "49407615d04b349829aa9de00f6c9e611d6cd968a32fac3813a72deaf541ba33aa84d8e6d1d0097a063d3c7cee820bb1e1bd5b4fa2f5650a196fbcbdcf70a0a768dda90e1280ce2fd975a71c9cb0a288544d5f53b4cf65d1b8d32618340988aba7f9e529fb066d462b93639b3e58cc6a32736544016c686679ba188ee6ac1682ae8701dc5a80b0af85228d569893c4d20d1f8aa51a8d2af20947678940e6047858f7566ea09d36e384d866d2b32819b8a6afbc33498f002ea871a85ef878f5df8527f452b71a41e2e3b78c812a33f269702d77bff6c00b484b140974f774931277f90c4136c3776ab4603c3c0eb2fc9339ad0fb1d4b996aaf164c6b4e76c7eaa"},
    };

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
    void wait_done() {
        while (read_reg(Sha3Fc::REG_STATUS) == Sha3Fc::STATUS_BUSY) wait(10, sc_core::SC_NS);
    }

    static std::string hex(const uint8_t* p, size_t n) {
        static const char* d = "0123456789abcdef";
        std::string s;
        for (size_t i = 0; i < n; i++) { s += d[p[i] >> 4]; s += d[p[i] & 15]; }
        return s;
    }
    // 长输出只显示首尾各若干字符，完整比较在 check_text 内部完成
    static std::string brief(const std::string& s) {
        if (s.size() <= 32) return s;
        return s.substr(0, 16) + "..." + s.substr(s.size() - 8) + " (" + std::to_string(s.size() / 2) + " B)";
    }
    void check_text(const char* what, const std::string& got, const std::string& exp) {
        bool ok = got == exp;
        fmt::println("{} {}  {:<30} {}{}", fmt::styled(ok ? "[PASS]" : "[FAIL]", fmt::fg(ok ? fmt::color::green : fmt::color::red)),
                     sc_core::sc_time_stamp().to_string(), what, brief(got), ok ? "" : " (expect " + brief(exp) + ")");
        if (!ok) ++fail;
    }

    static std::vector<unsigned char> msg_of(const char* kind) {
        std::string k(kind);
        if (k == "abc") return {'a', 'b', 'c'};
        if (k == "A3x200") return std::vector<unsigned char>(200, 0xA3);
        if (k == "pat1000") {
            std::vector<unsigned char> v(1000);
            for (size_t i = 0; i < v.size(); i++) v[i] = static_cast<unsigned char>((131 * i + 7) & 0xFF);
            return v;
        }
        return {};
    }

    // 完整流程：设模式与输出长度 -> 写消息 -> 写长度 -> 启动 -> 等待 -> 读输出
    std::string hash_via_tlm(uint32_t mode, const std::vector<unsigned char>& msg, size_t out_len) {
        write_reg(Sha3Fc::REG_MODE, mode);
        write_reg(Sha3Fc::REG_OUT_LEN, out_len);
        if (!msg.empty()) access(tlm::TLM_WRITE_COMMAND, Sha3Fc::REG_DATA_IN, const_cast<unsigned char*>(msg.data()), msg.size());
        write_reg(Sha3Fc::REG_MSG_LEN, msg.size());
        write_reg(Sha3Fc::REG_CONTROL, Sha3Fc::CONTROL_START);
        wait_done();
        std::vector<uint8_t> digest(out_len, 0);
        access(tlm::TLM_READ_COMMAND, Sha3Fc::REG_DIGEST, digest.data(), out_len);
        return hex(digest.data(), out_len);
    }

    void run_test() {
        const auto& cfg = m_dut.get_configs();
        {
            info("模型信息接口");
            info((std::string("name: ") + m_dut.get_name() + ", category: " + cfg.category).c_str());
            check("version", m_dut.get_version(), 0.1, 0, "", fail);
            check("latency（单个 rate 分组）", m_dut.get_latency(), 130.0, 0, "ns", fail);
            check("latency = cycles / f", cfg.cycles_per_block * 1e3 / cfg.clock_frequency_mhz, m_dut.get_latency(), 1e-9, "ns", fail);
            check("power", m_dut.get_power(), 6.5, 0, "mW", fail);
            check("area", m_dut.get_area(), 1.0, 0, "mm2", fail);
            check("max_output_bytes", cfg.max_output_bytes, 256, 0, "B", fail);
        }
        {
            info("状态寄存器：RESET 默认值，IDLE -> READY -> BUSY -> DONE");
            write_reg(Sha3Fc::REG_CONTROL, Sha3Fc::CONTROL_RESET);
            check("复位后 STATUS = IDLE", read_reg(Sha3Fc::REG_STATUS), Sha3Fc::STATUS_IDLE, 0, "", fail);
            check("复位后 MODE = SHA3-256", read_reg(Sha3Fc::REG_MODE), Sha3Fc::MODE_SHA3_256, 0, "", fail);
            check("复位后 OUT_LEN = 32", read_reg(Sha3Fc::REG_OUT_LEN), 32, 0, "B", fail);
            unsigned char abc[3] = {'a', 'b', 'c'};
            access(tlm::TLM_WRITE_COMMAND, Sha3Fc::REG_DATA_IN, abc, 3);
            write_reg(Sha3Fc::REG_MSG_LEN, 3);
            check("写消息后 STATUS = READY", read_reg(Sha3Fc::REG_STATUS), Sha3Fc::STATUS_READY, 0, "", fail);
            write_reg(Sha3Fc::REG_CONTROL, Sha3Fc::CONTROL_START);
            const sc_core::sc_time t0 = sc_core::sc_time_stamp();
            check("启动后 STATUS = BUSY", read_reg(Sha3Fc::REG_STATUS), Sha3Fc::STATUS_BUSY, 0, "", fail);
            while (read_reg(Sha3Fc::REG_STATUS) == Sha3Fc::STATUS_BUSY) wait(1, sc_core::SC_NS);
            const double elapsed = (sc_core::sc_time_stamp() - t0).to_seconds() * 1e9;
            check("完成后 STATUS = DONE", read_reg(Sha3Fc::REG_STATUS), Sha3Fc::STATUS_DONE, 0, "", fail);
            check("1 个分组耗时", elapsed, m_dut.get_latency(), 1.0 + 2 * cfg.access_latency_ns, "ns", fail);
            check("BLOCKS（\"abc\" 1 次置换）", read_reg(Sha3Fc::REG_BLOCKS), 1, 0, "", fail);
        }
        {
            info("FIPS 202 向量：SHA3-224/256/384/512（空、\"abc\"、200 字节 0xA3、1000 字节模式消息）");
            for (size_t i = 0; i < 16; i++) {
                const Vector& v = kVectors[i];
                std::string what = std::string("SHA3 mode ") + std::to_string(v.mode) + " " + v.msg;
                check_text(what.c_str(), hash_via_tlm(v.mode, msg_of(v.msg), v.out_len), v.hex);
            }
        }
        {
            info("FIPS 202 向量：SHAKE128/256（输出 32/64/256 字节，消息同上）");
            for (size_t i = 16; i < 32; i++) {
                const Vector& v = kVectors[i];
                std::string what = std::string("SHAKE mode ") + std::to_string(v.mode) + " " + v.msg + " " + std::to_string(v.out_len) + "B";
                check_text(what.c_str(), hash_via_tlm(v.mode, msg_of(v.msg), v.out_len), v.hex);
            }
        }
        {
            info("时序：置换次数与完成时刻");
            struct Case { uint32_t mode; const char* msg; size_t out; unsigned perms; };
            // 置换次数 = floor(len/rate)+1 + ceil(out/rate)-1（FIPS 202 填充与挤压规则）
            const Case cases[] = {
                {Sha3Fc::MODE_SHA3_256, "A3x200", 32, 2},    // 200/136 -> 2 次吸收
                {Sha3Fc::MODE_SHAKE256, "pat1000", 256, 9},  // 吸收 8 次 + 挤压 1 次（256/136 -> 2 块）
                {Sha3Fc::MODE_SHA3_512, "pat1000", 64, 14},  // 1000/72 -> 吸收 14 次
            };
            for (const Case& c : cases) {
                write_reg(Sha3Fc::REG_MODE, c.mode);
                write_reg(Sha3Fc::REG_OUT_LEN, c.out);
                const auto msg = msg_of(c.msg);
                access(tlm::TLM_WRITE_COMMAND, Sha3Fc::REG_DATA_IN, const_cast<unsigned char*>(msg.data()), msg.size());
                write_reg(Sha3Fc::REG_MSG_LEN, msg.size());
                write_reg(Sha3Fc::REG_CONTROL, Sha3Fc::CONTROL_START);
                const sc_core::sc_time t0 = sc_core::sc_time_stamp();
                while (read_reg(Sha3Fc::REG_STATUS) == Sha3Fc::STATUS_BUSY) wait(1, sc_core::SC_NS);
                const double elapsed = (sc_core::sc_time_stamp() - t0).to_seconds() * 1e9;
                std::string what = "mode " + std::to_string(c.mode) + " " + c.msg + " perms";
                check(what.c_str(), read_reg(Sha3Fc::REG_BLOCKS), c.perms, 0, "", fail);
                what += " time";
                check(what.c_str(), elapsed, c.perms * m_dut.get_latency(), 1.0 + 2 * cfg.access_latency_ns, "ns", fail);
            }
        }
        {
            info("异常处理：参数错误、窗口越界、计算中操作");
            write_reg(Sha3Fc::REG_CONTROL, Sha3Fc::CONTROL_RESET);
            write_reg(Sha3Fc::REG_MODE, 6);
            check("非法模式 6 -> STATUS = ERROR", read_reg(Sha3Fc::REG_STATUS), Sha3Fc::STATUS_ERROR, 0, "", fail);
            write_reg(Sha3Fc::REG_CONTROL, Sha3Fc::CONTROL_START);
            check("ERROR 下启动无效", read_reg(Sha3Fc::REG_STATUS), Sha3Fc::STATUS_ERROR, 0, "", fail);
            write_reg(Sha3Fc::REG_MODE, Sha3Fc::MODE_SHAKE128);
            check("改为合法模式后 ERROR 清除", read_reg(Sha3Fc::REG_STATUS), Sha3Fc::STATUS_IDLE, 0, "", fail);
            write_reg(Sha3Fc::REG_OUT_LEN, 0);
            check("OUT_LEN = 0 -> ERROR", read_reg(Sha3Fc::REG_STATUS), Sha3Fc::STATUS_ERROR, 0, "", fail);
            write_reg(Sha3Fc::REG_OUT_LEN, cfg.max_output_bytes + 1);
            check("OUT_LEN 超过上限 -> ERROR", read_reg(Sha3Fc::REG_STATUS), Sha3Fc::STATUS_ERROR, 0, "", fail);
            write_reg(Sha3Fc::REG_OUT_LEN, cfg.max_output_bytes);
            check("OUT_LEN = 上限 -> IDLE", read_reg(Sha3Fc::REG_STATUS), Sha3Fc::STATUS_IDLE, 0, "", fail);

            std::vector<unsigned char> big(cfg.max_message_bytes + 1, 0);
            write_reg(Sha3Fc::REG_MSG_LEN, cfg.max_message_bytes + 1);
            check("消息长度越界 -> ERROR", read_reg(Sha3Fc::REG_STATUS), Sha3Fc::STATUS_ERROR, 0, "", fail);
            write_reg(Sha3Fc::REG_MSG_LEN, 0);
            check("消息长度改回 0 -> 清除 ERROR（READY）", read_reg(Sha3Fc::REG_STATUS), Sha3Fc::STATUS_READY, 0, "", fail);

            // 摘要窗口：未就绪 / 超出有效输出长度 -> 地址错误
            uint8_t digest[64];
            check("未就绪读摘要 -> 地址错误", access(tlm::TLM_READ_COMMAND, Sha3Fc::REG_DIGEST, digest, 32),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check_text("SHAKE128 \"abc\" 输出 32 B", hash_via_tlm(Sha3Fc::MODE_SHAKE128, msg_of("abc"), 32), kVectors[20].hex);
            check("读超出有效输出（33 B）-> 地址错误", access(tlm::TLM_READ_COMMAND, Sha3Fc::REG_DIGEST, digest, 33),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("窗口内读 32 B -> OK", access(tlm::TLM_READ_COMMAND, Sha3Fc::REG_DIGEST, digest, 32),
                  tlm::TLM_OK_RESPONSE, 0, "", fail);

            // SHA3 模式忽略 OUT_LEN：OUT_LEN = 5 时仍输出 32 字节 SHA3-256
            write_reg(Sha3Fc::REG_MODE, Sha3Fc::MODE_SHA3_256);
            write_reg(Sha3Fc::REG_OUT_LEN, 5);
            unsigned char abc[3] = {'a', 'b', 'c'};
            access(tlm::TLM_WRITE_COMMAND, Sha3Fc::REG_DATA_IN, abc, 3);
            write_reg(Sha3Fc::REG_MSG_LEN, 3);
            write_reg(Sha3Fc::REG_CONTROL, Sha3Fc::CONTROL_START);
            wait_done();
            std::vector<uint8_t> d32(32, 0);
            access(tlm::TLM_READ_COMMAND, Sha3Fc::REG_DIGEST, d32.data(), 32);
            check_text("SHA3-256 忽略 OUT_LEN=5", hex(d32.data(), 32), kVectors[5].hex);

            // 计算中的操作：重复启动、改模式、写消息 -> 地址错误；RESET 中止并恢复默认模式
            write_reg(Sha3Fc::REG_MODE, Sha3Fc::MODE_SHAKE256);
            write_reg(Sha3Fc::REG_OUT_LEN, 256);
            const auto big_msg = msg_of("pat1000");
            access(tlm::TLM_WRITE_COMMAND, Sha3Fc::REG_DATA_IN, const_cast<unsigned char*>(big_msg.data()), big_msg.size());
            write_reg(Sha3Fc::REG_MSG_LEN, big_msg.size());
            write_reg(Sha3Fc::REG_CONTROL, Sha3Fc::CONTROL_START);
            wait(100, sc_core::SC_NS);
            check("计算中 STATUS = BUSY", read_reg(Sha3Fc::REG_STATUS), Sha3Fc::STATUS_BUSY, 0, "", fail);
            check("计算中再次启动 -> 地址错误", write_reg(Sha3Fc::REG_CONTROL, Sha3Fc::CONTROL_START),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("计算中改模式 -> 地址错误", write_reg(Sha3Fc::REG_MODE, Sha3Fc::MODE_SHA3_512),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            write_reg(Sha3Fc::REG_CONTROL, Sha3Fc::CONTROL_RESET);
            check("计算中 RESET 后 STATUS = IDLE", read_reg(Sha3Fc::REG_STATUS), Sha3Fc::STATUS_IDLE, 0, "", fail);
            check("RESET 后 MODE 恢复为 SHA3-256", read_reg(Sha3Fc::REG_MODE), Sha3Fc::MODE_SHA3_256, 0, "", fail);
            wait(16 * m_dut.get_latency(), sc_core::SC_NS);
            check("RESET 后未再完成（仍 IDLE）", read_reg(Sha3Fc::REG_STATUS), Sha3Fc::STATUS_IDLE, 0, "", fail);

            // 地址与字节使能
            check("非法地址 -> 地址错误", write_reg(0x0020, 1), tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            check("写缓冲区越界 -> 地址错误", access(tlm::TLM_WRITE_COMMAND, Sha3Fc::REG_DATA_IN, big.data(), big.size()),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
            unsigned char be = 0xFF;
            uint32_t value = 1;
            check("字节使能非空 -> 通用错误", access(tlm::TLM_WRITE_COMMAND, Sha3Fc::REG_MODE, reinterpret_cast<unsigned char*>(&value), 4, &be),
                  tlm::TLM_GENERIC_ERROR_RESPONSE, 0, "", fail);
            check("MODE 写 2 字节 -> 地址错误", access(tlm::TLM_WRITE_COMMAND, Sha3Fc::REG_MODE, reinterpret_cast<unsigned char*>(&value), 2),
                  tlm::TLM_ADDRESS_ERROR_RESPONSE, 0, "", fail);
        }
        info((std::string("FAIL 数量: ") + std::to_string(fail)).c_str());
    }
};


int sc_main(int argc, char* argv[]) {
    const std::string config_file = (argc > 1) ? argv[1] : "../../json/sha3_fc.json";

    Sha3Fc dut("sha3_fc", config_file);
    Test_Initiator tb("Test_Initiator", dut);
    tb.initiator_socket.bind(dut.target_socket);

    std::cout << "--- Simulation begin ---" << std::endl;
    sc_core::sc_start();
    std::cout << "--- Simulation finished at " << sc_core::sc_time_stamp() << " ---" << std::endl;
    return tb.fail == 0 ? 0 : 1;
}
