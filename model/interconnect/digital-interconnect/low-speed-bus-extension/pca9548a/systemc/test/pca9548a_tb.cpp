#include "wave_observer.h"
// PCA9548A模型测试平台：器件地址、通道使能（单通道／多通道／全部）、转发与应答、读数据按位与、
// 地址不符、RESET#、上电默认、多字节写、时间（含穿通延迟）与功耗、json越界参数
// 用法：pca9548a [config.json] [--untimed]
//   --untimed：把json中的timing_enabled改为false后运行，只检查功能
#include "pca9548a.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>
#include <vector>

using namespace sc_core;
using namespace tlm;

static int failures = 0, checks = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failures; \
    std::printf("FAIL %s:%d %s @%s\n", __FILE__, __LINE__, #cond, sc_time_stamp().to_string().c_str()); } } while (0)

// 下游I2C目标（假器件）：挂在某个通道上，记录被ACK的写报文和读次数
class Dummy : public sc_module {
public:
    tlm_utils::simple_target_socket<Dummy> s;  // 下游I2C目标接口，接PCA9548A的ch[c]
    uint8_t addr_;                             // 器件7位地址
    uint8_t rdval_;                            // 读数据：每字节返回该值
    unsigned writes_ = 0, reads_ = 0;          // 被ACK的写报文数／读报文数
    std::vector<unsigned char> last_;          // 最近一次被ACK的写报文的数据字节

    Dummy(sc_module_name n, uint8_t a, uint8_t v) : sc_module(n), s("s"), addr_(a), rdval_(v) {
        s.register_b_transport(this, &Dummy::b_transport);
    }

    void b_transport(tlm_generic_payload& t, sc_time&) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", t);
        if (unsigned(t.get_address()) != addr_) { t.set_response_status(TLM_ADDRESS_ERROR_RESPONSE); return; }
        unsigned char* d = t.get_data_ptr();
        const unsigned n = t.get_data_length();
        if (t.get_command() == TLM_WRITE_COMMAND) {
            ++writes_;
            last_.assign(d, d + n);
        } else {
            ++reads_;
            for (unsigned i = 0; i < n; ++i) d[i] = rdval_;
        }
        t.set_response_status(TLM_OK_RESPONSE);
    }
};

class Host : public sc_module {
public:
    tlm_utils::simple_initiator_socket<Host> i2c;  // 上游I2C主机接口
    PCA9548A& dut;                                 // 被测器件
    sc_signal<bool>& reset_n;                      // RESET#信号
    std::vector<Dummy*>& dev;                      // 下游假器件，dev[c]接通道c
    bool timed;

    SC_HAS_PROCESS(Host);
    Host(sc_module_name n, PCA9548A& d, sc_signal<bool>& rst, std::vector<Dummy*>& devs, bool t)
        : sc_module(n), i2c("i2c"), dut(d), reset_n(rst), dev(devs), timed(t) {
        SC_THREAD(run);
    }

    // 一条I2C写报文：bytes为数据字节（第一个字节在器件地址之后）
    tlm_response_status write(uint8_t addr7, std::vector<uint8_t> bytes) {
        tlm_generic_payload t;
        sc_time delay = SC_ZERO_TIME;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_address(addr7);
        t.set_data_ptr(bytes.data());
        t.set_data_length(unsigned(bytes.size()));
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        wave::transport(std::string(this->name()) + ".i2c", i2c, t, delay);
        return t.get_response_status();
    }
    tlm_response_status read(uint8_t addr7, std::vector<uint8_t>& out, unsigned n) {
        tlm_generic_payload t;
        sc_time delay = SC_ZERO_TIME;
        out.assign(n, 0);
        t.set_command(TLM_READ_COMMAND);
        t.set_address(addr7);
        t.set_data_ptr(out.data());
        t.set_data_length(n);
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        wave::transport(std::string(this->name()) + ".i2c", i2c, t, delay);
        return t.get_response_status();
    }
    // 读器件地址的控制寄存器（1字节）
    unsigned read_ctrl(uint8_t a) {
        std::vector<uint8_t> rx;
        CHECK(read(a, rx, 1) == TLM_OK_RESPONSE);
        return rx.empty() ? 0x100 : rx[0];
    }
    void settle(sc_time t = SC_ZERO_TIME) { wait(t + sc_time(1, SC_NS)); }  // 越过生效时刻

    void run() {
        const uint8_t a = 0x75;   // 器件地址 0x70 + A2:A0=101
        const uint8_t a_other = 0x70;  // 另一个地址（A2:A0=000），不是器件地址
        const sc_time t_pd = timed ? sc_time(300, SC_PS) : SC_ZERO_TIME;  // 穿通延迟0.3 ns
        const sc_time t_scl9 = timed ? sc_time(90, SC_US) : SC_ZERO_TIME; // 每字节9个SCL @100kHz
        std::vector<uint8_t> rx;
        settle();

        Dummy& d0 = *dev[0];
        Dummy& d1 = *dev[1];
        Dummy& d2 = *dev[2];
        Dummy& d5 = *dev[5];  // 地址0x44，不与其他通道冲突
        std::printf("INFO port %s, %s\n", dut.ch[0].name(), dut.ch[7].name());

        // 0. 外部可读信息取自json
        CHECK(dut.get_name() == "pca9548a" && dut.get_version() == 0.1);
        CHECK(dut.get_latency() == 0.3 && dut.get_area() == 16.0 && std::fabs(dut.get_power() - 0.3575) < 1e-12);
        CHECK(dut.address() == a);
        std::printf("INFO name=%s version=%.1f latency=%.3f ns area=%.1f mm2 power=%.4f mW addr=0x%02X\n",
                    dut.get_name().c_str(), dut.get_version(), dut.get_latency(), dut.get_area(), dut.get_power(),
                    dut.address());

        // 1. 上电默认：控制寄存器为0，全部通道取消选择，无下游报文
        CHECK(dut.ctrl() == 0);
        CHECK(read_ctrl(a) == 0x00);
        CHECK(write(0x50, {0x01}) == TLM_ADDRESS_ERROR_RESPONSE);  // 无通道使能：不应答
        CHECK(d0.writes_ == 0 && d1.writes_ == 0);

        // 2. 地址：A2:A0不同的地址不是器件地址，不改寄存器（无通道使能时不应答）
        CHECK(write(a_other, {0x01}) == TLM_ADDRESS_ERROR_RESPONSE && dut.ctrl() == 0);

        // 3. 单通道：写0x01，只有通道0下游可见
        CHECK(write(a, {0x01}) == TLM_OK_RESPONSE);
        CHECK(dut.ctrl() == 0x01 && read_ctrl(a) == 0x01);
        const std::vector<uint8_t> want1 = {0x77};
        CHECK(write(0x50, {0x77}) == TLM_OK_RESPONSE);
        CHECK(d0.writes_ == 1 && d0.last_ == want1 && d1.writes_ == 0 && d2.writes_ == 0);
        std::vector<uint8_t> rx0;
        CHECK(read(0x50, rx0, 1) == TLM_OK_RESPONSE && rx0.size() == 1 && rx0[0] == 0xFE);  // ch0的读值
        CHECK(d0.reads_ == 1 && d1.reads_ == 0);

        // 4. 多通道：0x03使能通道0、1；读数据为各应答通道的按位与（0xFE & 0xFD = 0xFC）
        CHECK(write(a, {0x03}) == TLM_OK_RESPONSE && dut.ctrl() == 0x03);
        CHECK(read(0x50, rx, 1) == TLM_OK_RESPONSE && rx[0] == 0xFC);
        CHECK(d0.reads_ == 2 && d1.reads_ == 1 && d2.reads_ == 0);

        // 5. 数据字节原样转发到每个使能通道
        const std::vector<uint8_t> want2 = {0xAB, 0xCD};
        CHECK(write(0x50, {0xAB, 0xCD}) == TLM_OK_RESPONSE);
        CHECK(d0.last_ == want2 && d1.last_ == want2 && d0.writes_ == 2 && d1.writes_ == 1);
        CHECK(d2.writes_ == 0);  // 通道2未使能，不收到报文

        // 6. 通道5单独使能：其下游地址0x44，0x50无应答
        CHECK(write(a, {0x20}) == TLM_OK_RESPONSE);
        CHECK(write(0x50, {0x01}) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(write(0x44, {0x99}) == TLM_OK_RESPONSE && d5.writes_ == 1);

        // 7. 通道0与通道5同时使能：0x50由通道0应答，通道5不应答，读数据只取通道0（0xFE，两字节）
        CHECK(write(a, {0x21}) == TLM_OK_RESPONSE);
        CHECK(write(0x50, {0x55}) == TLM_OK_RESPONSE);
        CHECK(read(0x50, rx, 2) == TLM_OK_RESPONSE && rx.size() == 2 && rx[0] == 0xFE && rx[1] == 0xFE);

        // 8. 全部使能：0x50的应答通道为0–4、6、7（通道5的器件在0x44），读数据为其按位与 = 0x20
        CHECK(write(a, {0xFF}) == TLM_OK_RESPONSE && dut.ctrl() == 0xFF);
        CHECK(read(0x50, rx, 1) == TLM_OK_RESPONSE && rx[0] == 0x20);
        CHECK(write(0x44, {0x31}) == TLM_OK_RESPONSE && d5.writes_ == 2);  // 通道5已使能，0x44可见

        // 9. 多字节写到器件地址：控制寄存器取最后一个字节
        CHECK(write(a, {0x00, 0x05}) == TLM_OK_RESPONSE && dut.ctrl() == 0x05);
        CHECK(read_ctrl(a) == 0x05);

        // 10. 全部关闭：转发被取消，0x50不应答
        CHECK(write(a, {0x00}) == TLM_OK_RESPONSE && dut.ctrl() == 0x00);
        CHECK(write(0x50, {0x10}) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(read(0x50, rx, 1) == TLM_ADDRESS_ERROR_RESPONSE);

        // 11. RESET#：清控制寄存器；复位期间器件不应答，也不转发
        CHECK(write(a, {0x01}) == TLM_OK_RESPONSE && dut.ctrl() == 0x01);
        const unsigned w0 = unsigned(d0.writes_);
        reset_n.write(false);
        settle();
        CHECK(dut.ctrl() == 0x00);                                                    // 复位清控制寄存器
        CHECK(write(a, {0x0F}) == TLM_ADDRESS_ERROR_RESPONSE && dut.ctrl() == 0x00);  // 复位中器件不应答，不接受写
        CHECK(read(a, rx, 1) == TLM_ADDRESS_ERROR_RESPONSE);                          // 复位中读也不应答
        CHECK(write(0x50, {0x33}) == TLM_ADDRESS_ERROR_RESPONSE && d0.writes_ == w0);
        reset_n.write(true);
        settle();
        CHECK(dut.ctrl() == 0x00);  // 释放复位不恢复寄存器
        CHECK(write(0x50, {0x33}) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(write(a, {0x02}) == TLM_OK_RESPONSE && dut.ctrl() == 0x02);
        const unsigned w1 = unsigned(d1.writes_);
        CHECK(write(0x50, {0x44}) == TLM_OK_RESPONSE && d1.writes_ == w1 + 1);

        // 12. 时间（timing_enabled为true时检查）
        if (timed) {
            write(a, {0x00});  // 全部关闭，便于计时
            // 器件写：地址9 + 数据9 = 18 SCL = 180 us，无穿通延迟
            sc_time t0 = sc_time_stamp();
            CHECK(write(a, {0x01}) == TLM_OK_RESPONSE);
            CHECK(sc_time_stamp() - t0 == sc_time(180, SC_US));
            // 转发写（有使能通道、应答）：地址9 + 穿通0.3 ns + 数据2字节18 = 27 SCL = 270 us + 0.3 ns
            t0 = sc_time_stamp();
            CHECK(write(0x50, {0xAA, 0xBB}) == TLM_OK_RESPONSE);
            CHECK(sc_time_stamp() - t0 == sc_time(270, SC_US) + t_pd);
            // 转发读（1字节，应答）：18 SCL + 穿通延迟
            t0 = sc_time_stamp();
            CHECK(read(0x50, rx, 1) == TLM_OK_RESPONSE);
            CHECK(sc_time_stamp() - t0 == sc_time(180, SC_US) + t_pd);
            // 转发到无应答的地址（有通道使能）：只计地址字节 + 穿通延迟
            t0 = sc_time_stamp();
            CHECK(write(0x51, {0x01}) == TLM_ADDRESS_ERROR_RESPONSE);
            CHECK(sc_time_stamp() - t0 == t_scl9 + t_pd);
            // 无通道使能、不应答：只计地址字节，无穿通延迟
            CHECK(write(a, {0x00}) == TLM_OK_RESPONSE);
            t0 = sc_time_stamp();
            CHECK(write(0x50, {0x01}) == TLM_ADDRESS_ERROR_RESPONSE);
            CHECK(sc_time_stamp() - t0 == t_scl9);
            std::printf("METRIC device_write_1B_us %.1f forwarded_write_2B_us %.4f\n",
                        (sc_time(180, SC_US)).to_seconds() * 1e6,
                        (sc_time(270, SC_US) + t_pd).to_seconds() * 1e6);
        }

        // 13. 功耗：空闲取Istb，总线活动取IDD（timing_enabled为true时检查）
        if (timed) {
            double e0 = dut.energy_nj();
            wait(1, SC_MS);
            const double idle_nj = dut.energy_nj() - e0;  // 1 ms空闲
            e0 = dut.energy_nj();
            const sc_time tb = sc_time_stamp();
            for (int i = 0; i < 10; ++i) write(a, {0x01});
            const double busy_mw = (dut.energy_nj() - e0) / ((sc_time_stamp() - tb).to_seconds() * 1e6);
            std::printf("METRIC idle_mw %.6f bus_active_mw %.4f\n", idle_nj / 1e3, busy_mw);
            CHECK(std::fabs(idle_nj - 5.5 * 0.2e-3 * 1e-3 * 1e6) < 1e-9);       // 0.0011 mW x 1 ms = 1.1 nJ
            CHECK(std::fabs(busy_mw - 5.5 * 65e-3) < 1e-6);                     // 0.3575 mW
        } else {
            CHECK(dut.energy_nj() == 0.0);  // timing_enabled为false时能耗恒为0
        }
        sc_stop();
    }
};

int sc_main(int argc, char* argv[]) {
    std::string config_file = "../../json/pca9548a.json";
    bool timed = true;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) timed = false;
        else config_file = argv[i];
    }
    // 在配置副本上改参数：测试用器件地址0x75需要A2:A0=101；功能运行时关闭timing_enabled
    {
        std::ifstream in(config_file);
        nlohmann::json cfg = nlohmann::json::parse(in);
        nlohmann::json bad = cfg;
        bad["i2c_address_pins"]["value"] = 9;  // 越界（valid_range为0–7），构造时必须抛异常
        std::ofstream("pca9548a_bad.json") << bad.dump(4);
        cfg["i2c_address_pins"]["value"] = 5;
        if (!timed) cfg["timing_enabled"]["value"] = false;
        config_file = timed ? "pca9548a_test.json" : "pca9548a_untimed.json";
        std::ofstream(config_file) << cfg.dump(4);
    }
    {
        bool threw = false;
        try { PCA9548A bad("bad", "pca9548a_bad.json"); } catch (const std::runtime_error&) { threw = true; }
        CHECK(threw);  // json的valid_range检查：越界即抛异常，不修正
    }

    sc_signal<bool> reset_n("reset_n");
    reset_n.write(true);  // RESET#释放
    PCA9548A dut("pca9548a", config_file);
    dut.reset_n(reset_n);

    // 8个下游假器件：通道5的器件地址为0x44，其余为0x50；读值为0xFF^(1<<c)，便于检查按位与
    static const char* const names[8] = {"dev0", "dev1", "dev2", "dev3", "dev4", "dev5", "dev6", "dev7"};
    std::vector<std::unique_ptr<Dummy>> devs;
    std::vector<Dummy*> dev;
    for (unsigned c = 0; c < 8; ++c) {
        const uint8_t addr = c == 5 ? 0x44 : 0x50;
        devs.emplace_back(new Dummy(names[c], addr, uint8_t(0xFF ^ (1u << c))));
        dev.push_back(devs.back().get());
        dut.ch[c].bind(devs.back()->s);
    }

    Host host("host", dut, reset_n, dev, timed);
    host.i2c.bind(dut.i2c);

    wave::SignalObserver wave_pins("wave_pins"); sc_start();
    std::printf("%s (%s): %d checks, %d failures\n", failures ? "FAILED" : "PASSED",
                timed ? "timed" : "untimed", checks, failures);
    return failures ? 1 : 0;
}
