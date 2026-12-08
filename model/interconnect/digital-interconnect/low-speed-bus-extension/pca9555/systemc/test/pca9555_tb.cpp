#include "wave_observer.h"
// PCA9555模型测试平台：复位值、地址、寄存器对交替、输出生效时间、极性反转、分组中断与功耗
// 用法：pca9555 [config.json] [--untimed]
//   --untimed：把json中的timing_enabled改为false后运行，只检查功能
#include "pca9555.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <nlohmann/json.hpp>
#include <tlm_utils/simple_initiator_socket.h>

using namespace sc_core;
using namespace tlm;

static int failures = 0, checks = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failures; \
    std::printf("FAIL %s:%d %s @%s\n", __FILE__, __LINE__, #cond, sc_time_stamp().to_string().c_str()); } } while (0)

class Host : public sc_module {
public:
    tlm_utils::simple_initiator_socket<Host> i2c;
    PCA9555& dut;
    sc_signal<sc_dt::sc_uint<16>>& io_in;
    sc_signal<sc_dt::sc_uint<16>>& io_out;
    sc_signal<sc_dt::sc_uint<16>>& io_oe;
    sc_signal<bool>& int_n;
    bool timed;

    SC_HAS_PROCESS(Host);
    Host(sc_module_name n, PCA9555& d, sc_signal<sc_dt::sc_uint<16>>& in, sc_signal<sc_dt::sc_uint<16>>& out,
         sc_signal<sc_dt::sc_uint<16>>& oe, sc_signal<bool>& intn, bool t)
        : sc_module(n), i2c("i2c"), dut(d), io_in(in), io_out(out), io_oe(oe), int_n(intn), timed(t) {
        SC_THREAD(run);
    }

    // 一条I2C写报文：bytes[0]为命令字节
    tlm_response_status write(uint8_t addr7, std::vector<uint8_t> bytes, sc_time delay = SC_ZERO_TIME) {
        tlm_generic_payload t;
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
    unsigned read_reg(uint8_t a, uint8_t r) {
        std::vector<uint8_t> rx;
        CHECK(write(a, {r}) == TLM_OK_RESPONSE);  // 设置命令指针
        CHECK(read(a, rx, 1) == TLM_OK_RESPONSE);
        return rx.empty() ? 0x100 : rx[0];
    }
    void settle(sc_time t = SC_ZERO_TIME) { wait(t + sc_time(1, SC_NS)); }  // 越过生效时刻

    void run() {
        const uint8_t a = 0x25;  // 0x20 + A2:A0=101
        const sc_time t_out = timed ? sc_time(200, SC_NS) : SC_ZERO_TIME;
        const sc_time t_int = timed ? sc_time(4, SC_US) : SC_ZERO_TIME;
        std::vector<uint8_t> rx;
        settle();

        // 0. 外部可读信息取自json
        CHECK(dut.get_name() == "pca9555" && dut.get_version() == 0.1);
        CHECK(dut.get_latency() == 200.0 && dut.get_area() == 16.0 && std::fabs(dut.get_power() - 0.7425) < 1e-12);
        std::printf("INFO name=%s version=%.1f latency=%.3f ns area=%.1f mm2 power=%.4f mW\n", dut.get_name().c_str(),
                    dut.get_version(), dut.get_latency(), dut.get_area(), dut.get_power());  // 外部可读信息

        // 1. 上电默认：全部输入，输出锁存FF，极性0，无中断
        CHECK(io_oe.read() == 0 && int_n.read());
        CHECK(read_reg(a, 0) == 0xFF && read_reg(a, 2) == 0xFF && read_reg(a, 4) == 0x00 && read_reg(a, 7) == 0xFF);
        // The initiator arrives 7 us later. A timed address NACK costs another 9 SCL.
        const sc_time arrival_start = sc_time_stamp();
        CHECK(write(0x20, {0x02, 0x00}, sc_time(7, SC_US)) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(sc_time_stamp() - arrival_start == sc_time(timed ? 97 : 7, SC_US));

        // 2. 端口0设为输出并写0x55：输出在数据ACK后tv(Q)生效
        CHECK(write(a, {0x06, 0x00}) == TLM_OK_RESPONSE);
        settle(t_out);
        CHECK(io_oe.read() == 0x00FF);
        const sc_time t0 = sc_time_stamp();
        CHECK(write(a, {0x02, 0x55}) == TLM_OK_RESPONSE);
        const sc_time ack = sc_time_stamp();
        if (timed) {
            CHECK(ack - t0 == sc_time(270, SC_US));  // 27个SCL @100kHz
            wait(t_out - sc_time(1, SC_NS));
            CHECK((io_out.read() & 0xFF) == 0xFF);   // tv(Q)之前仍为旧值
            wait(2, SC_NS);
        }
        settle();
        CHECK((io_out.read() & 0xFF) == 0x55);
        if (timed) std::printf("METRIC write_to_pin_ns %.1f\n", (ack - t0 + t_out).to_seconds() * 1e9);
        CHECK(read_reg(a, 0) == 0x55);  // 输出引脚读回实际电平

        // 3. 寄存器对内交替：命令3后的第二个数据字节写入寄存器2
        CHECK(write(a, {0x03, 0xAA, 0x5A}) == TLM_OK_RESPONSE);
        CHECK(dut.reg(3) == 0xAA && dut.reg(2) == 0x5A);
        CHECK(write(a, {0x00}) == TLM_OK_RESPONSE && read(a, rx, 3) == TLM_OK_RESPONSE);
        CHECK(rx.size() == 3 && rx[0] == 0x5A && rx[1] == 0xFF && rx[2] == 0x5A);  // 0→1→0

        // 4. 端口1输入加极性反转
        CHECK(write(a, {0x05, 0xFF}) == TLM_OK_RESPONSE);
        io_in.write(0x0FFF);  // IO1_7..4拉低
        settle(t_int);
        CHECK(read_reg(a, 1) == 0xF0);
        settle(t_int);
        CHECK(int_n.read());  // 读端口1后基准更新，中断撤销

        // 5. 中断：端口1输入变化 → tv(INT_N)后有效；读端口0不清除，读端口1清除
        io_in.write(0x0EFF);
        if (timed) { wait(t_int - sc_time(1, SC_NS)); CHECK(int_n.read()); wait(2, SC_NS); }
        settle();
        CHECK(!int_n.read());
        read_reg(a, 0);
        settle(t_int);
        CHECK(!int_n.read());
        read_reg(a, 1);
        settle(t_int);
        CHECK(int_n.read());
        io_in.write(0x0FFF);  // 输入恢复到基准之前的状态也会撤销中断
        settle(t_int);
        CHECK(!int_n.read());
        io_in.write(0x0EFF);
        settle(t_int);
        CHECK(int_n.read());
        CHECK(write(a, {0x02, 0x00}) == TLM_OK_RESPONSE);  // 输出引脚不产生中断
        settle(t_int + t_out);
        CHECK(int_n.read() && (io_out.read() & 0xFF) == 0x00);

        // 6. 功耗：空闲取Istb并随拉低的输入数变化；总线访问期间取IDD
        if (timed) {
            io_in.write(0xFFFF);
            CHECK(write(a, {0x06, 0xFF}) == TLM_OK_RESPONSE);  // 全部恢复为输入
            settle(t_int);
            double e0 = dut.energy_nj();
            wait(1, SC_MS);
            const double idle_high_mw = (dut.energy_nj() - e0) / 1e3;
            io_in.write(0x00FF);  // 8个输入被拉低
            settle();
            e0 = dut.energy_nj();
            wait(1, SC_MS);
            const double idle_low8_mw = (dut.energy_nj() - e0) / 1e3;
            io_in.write(0xFFFF);
            settle();
            e0 = dut.energy_nj();
            const sc_time tb = sc_time_stamp();
            for (int i = 0; i < 10; ++i) write(a, {0x02, uint8_t(i)});
            const double busy_mw = (dut.energy_nj() - e0) / ((sc_time_stamp() - tb).to_seconds() * 1e6);
            std::printf("METRIC idle_inputs_high_mw %.6f idle_8_low_mw %.4f bus_active_mw %.4f\n",
                        idle_high_mw, idle_low8_mw, busy_mw);
            CHECK(std::fabs(idle_high_mw - 5.5 * 0.25e-3) < 1e-9);
            CHECK(std::fabs(idle_low8_mw - 5.5 * (0.25 + (1100 - 0.25) / 2) * 1e-3) < 1e-6);
            CHECK(std::fabs(busy_mw - 5.5 * 135e-3) < 1e-6);
        }
        sc_stop();
    }
};

int sc_main(int argc, char* argv[]) {
    std::string config_file = "../../json/pca9555.json";
    bool timed = true;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) timed = false;
        else config_file = argv[i];
    }
    // 在配置副本上改参数：测试用地址0x25需要A2:A0=101；功能运行时关闭timing_enabled
    {
        std::ifstream in(config_file);
        nlohmann::json cfg = nlohmann::json::parse(in);
        cfg["i2c_address_pins"]["value"] = 5;
        if (!timed) cfg["timing_enabled"]["value"] = false;
        config_file = timed ? "pca9555_test.json" : "pca9555_untimed.json";
        std::ofstream(config_file) << cfg.dump(4);
    }

    sc_signal<sc_dt::sc_uint<16>> io_in("io_in"), io_out("io_out"), io_oe("io_oe");
    sc_signal<bool> int_n("int_n");
    PCA9555 dut("pca9555", config_file);
    dut.io_in(io_in);
    dut.io_out(io_out);
    dut.io_oe(io_oe);
    dut.int_n(int_n);
    io_in.write(0xFFFF);  // 内部上拉：未驱动的引脚为高
    Host host("host", dut, io_in, io_out, io_oe, int_n, timed);
    host.i2c.bind(dut.i2c);

    wave::SignalObserver wave_pins("wave_pins"); sc_start();
    std::printf("%s (%s): %d checks, %d failures\n", failures ? "FAILED" : "PASSED",
                timed ? "timed" : "untimed", checks, failures);
    return failures ? 1 : 0;
}
