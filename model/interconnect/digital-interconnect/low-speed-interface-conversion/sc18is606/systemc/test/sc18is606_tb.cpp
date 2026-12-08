#include "wave_observer.h"
// SC18IS606模型测试平台
// 主场景按手册第8章的SPI EEPROM读写例子逐条执行，并检查地址、配置、片选、忙应答、中断、缓冲边界、
// GPIO、版本串、Idle功耗与复位。
// 用法：sc18is606 [config.json] [--untimed]
//   --untimed：在配置副本中把timing_enabled改为false后运行，只检查功能
#include "sc18is606.h"
#include "../../../../protocols/i2c.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>

using namespace sc_core;
using namespace tlm;

static int failures = 0, checks = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failures; \
    std::printf("FAIL %s:%d %s @%s\n", __FILE__, __LINE__, #cond, sc_time_stamp().to_string().c_str()); } } while (0)

// SPI总线：CS0、CS1上是回环设备（CITO = COTI异或0xA0|n），CS2上是25系列SPI EEPROM；
// 多个片选同时有效时各设备的CITO按线与合成；没有片选有效时不应答
class SpiBus : public sc_module {
public:
    struct Record { unsigned cs, mode; bool lsb_first; double sclk_hz; std::vector<uint8_t> mosi; sc_time t; };
    tlm_utils::simple_target_socket<SpiBus> socket;
    std::vector<Record> log;                 // 每次传输的记录，时刻为片选撤销时刻
    std::map<unsigned, uint8_t> eeprom;      // EEPROM存储，未写过的地址读出0xFF
    sc_time processing_delay = SC_ZERO_TIME;
    bool blocking_delay = false;
    bool write_enable = false;               // EEPROM写使能锁存（WREN=06h置位，写完后清除）

    SpiBus(sc_module_name n) : sc_module(n), socket("socket") { socket.register_b_transport(this, &SpiBus::b_transport); }

private:
    std::vector<uint8_t> eeprom_xfer(const std::vector<uint8_t>& mosi) {
        std::vector<uint8_t> miso(mosi.size(), 0x00);  // 命令与地址阶段CITO为0，与手册例子的哑字节一致
        if (mosi.empty()) return miso;
        if (mosi[0] == 0x06) write_enable = true;
        if ((mosi[0] == 0x02 || mosi[0] == 0x03) && mosi.size() >= 3) {
            const unsigned addr = unsigned(mosi[1]) << 8 | mosi[2];
            for (std::size_t i = 3; i < mosi.size(); ++i) {
                if (mosi[0] == 0x02 && write_enable) eeprom[addr + unsigned(i) - 3] = mosi[i];
                if (mosi[0] == 0x03) {
                    auto it = eeprom.find(addr + unsigned(i) - 3);
                    miso[i] = it == eeprom.end() ? 0xFF : it->second;
                }
            }
            if (mosi[0] == 0x02) write_enable = false;
        }
        return miso;
    }
    void b_transport(tlm_generic_payload& t, sc_time& delay) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", t);
        auto* ext = t.get_extension<SC18IS606::SpiExtension>();
        const unsigned cs = unsigned(t.get_address());
        std::vector<uint8_t> mosi(t.get_data_ptr(), t.get_data_ptr() + t.get_data_length());
        log.push_back({cs, ext ? ext->mode : 99, ext && ext->lsb_first, ext ? ext->sclk_hz : 0, mosi, sc_time_stamp()});
        if (cs == 0 || !ext) { t.set_response_status(TLM_ADDRESS_ERROR_RESPONSE); return; }
        std::vector<uint8_t> miso(mosi.size(), 0xFF);
        for (unsigned d = 0; d < 3; ++d) {
            if (!(cs >> d & 1)) continue;
            const std::vector<uint8_t> r = d == 2 ? eeprom_xfer(mosi) : [&] {
                std::vector<uint8_t> v(mosi);
                for (auto& b : v) b ^= uint8_t(0xA0 | d);
                return v;
            }();
            for (std::size_t i = 0; i < miso.size(); ++i) miso[i] &= r[i];
        }
        if (processing_delay != SC_ZERO_TIME) {
            if (blocking_delay) wait(processing_delay);
            else delay += processing_delay;
        }
        ext->miso = miso;
        t.set_response_status(TLM_OK_RESPONSE);
    }
};

class Host : public sc_module {
public:
    tlm_utils::simple_initiator_socket<Host> i2c;
    SC18IS606& dut;
    SpiBus& bus;
    sc_signal<bool>& int_n;
    sc_signal<bool, SC_MANY_WRITERS>& reset_n;  // 由run与resetter两个进程驱动
    sc_signal<sc_dt::sc_uint<3>>& cs_in;
    sc_signal<sc_dt::sc_uint<3>>& cs_out;
    sc_signal<sc_dt::sc_uint<3>>& cs_oe;
    bool timed;
    sc_event reset_req;      // 通知resetter在reset_after之后拉一次复位
    sc_time reset_after;

    SC_HAS_PROCESS(Host);
    Host(sc_module_name n, SC18IS606& d, SpiBus& b, sc_signal<bool>& intn, sc_signal<bool, SC_MANY_WRITERS>& rst,
         sc_signal<sc_dt::sc_uint<3>>& in, sc_signal<sc_dt::sc_uint<3>>& out, sc_signal<sc_dt::sc_uint<3>>& oe, bool t)
        : sc_module(n), i2c("i2c"), dut(d), bus(b), int_n(intn), reset_n(rst), cs_in(in), cs_out(out), cs_oe(oe), timed(t) {
        SC_THREAD(run);
        SC_THREAD(resetter);
    }

    tlm_response_status xfer(tlm_command cmd, uint8_t addr7, std::vector<uint8_t>& bytes,
                             interconnect::i2c::Extension* frame = nullptr) {
        tlm_generic_payload t;
        sc_time delay = SC_ZERO_TIME;
        t.set_command(cmd);
        t.set_address(addr7);
        t.set_data_ptr(bytes.data());
        t.set_data_length(unsigned(bytes.size()));
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        if (frame) t.set_extension(frame);
        wave::transport(std::string(this->name()) + ".i2c", i2c, t, delay);
        if (frame) t.clear_extension(frame);
        return t.get_response_status();
    }
    tlm_response_status write(uint8_t a, std::vector<uint8_t> b) { return xfer(TLM_WRITE_COMMAND, a, b); }
    tlm_response_status read(uint8_t a, std::vector<uint8_t>& out, unsigned n) {
        out.assign(n, 0);
        return xfer(TLM_READ_COMMAND, a, out);
    }
    void settle() { wait(SC_ZERO_TIME); wait(SC_ZERO_TIME); }  // 引脚经SC_METHOD在delta周期后更新
    void wait_int() { settle(); if (int_n.read()) wait(int_n.negedge_event()); settle(); }
    double us(sc_time t) { return t.to_seconds() * 1e6; }

    void resetter() {
        while (true) {
            wait(reset_req);
            wait(reset_after);
            reset_n.write(false);
            wait(1, SC_US);
            reset_n.write(true);
        }
    }

    void run() {
        const uint8_t a = 0x28;  // 0x28 + A2:A0=000，即手册例子中的8位地址50h
        std::vector<uint8_t> rx;
        settle();

        interconnect::i2c::Extension segment;
        segment.stop = false;
        std::vector<uint8_t> command{0xf1};
        const sc_time address_time = timed ? sc_time(9.0 / 400e3, SC_SEC) : SC_ZERO_TIME;
        sc_time begin = sc_time_stamp();
        CHECK(xfer(TLM_WRITE_COMMAND, a + 1, command, &segment) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(segment.nack_at == 0 && sc_time_stamp() - begin == address_time);
        begin = sc_time_stamp();
        CHECK(xfer(TLM_WRITE_COMMAND, a, command, &segment) == TLM_COMMAND_ERROR_RESPONSE);
        CHECK(sc_time_stamp() - begin == address_time);
        reset_n.write(false); settle();
        begin = sc_time_stamp();
        CHECK(xfer(TLM_WRITE_COMMAND, a, command, &segment) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(sc_time_stamp() - begin == address_time);
        reset_n.write(true); settle();

        // 0. 外部可读信息取自json
        CHECK(dut.get_name() == "sc18is606" && dut.get_version() == 0.1);
        CHECK(std::fabs(dut.get_latency() - 4266.667) < 1e-9 && dut.get_area() == 32.0 && dut.get_power() == 6.93);
        std::printf("INFO name=%s version=%.1f latency=%.3f ns area=%.1f mm2 power=%.4f mW\n", dut.get_name().c_str(),
                    dut.get_version(), dut.get_latency(), dut.get_area(), dut.get_power());  // 外部可读信息

        // 1. 复位后状态：三个引脚都是片选、不选中（高电平）；无中断；地址不符不应答
        CHECK(int_n.read() && cs_oe.read() == 7 && cs_out.read() == 7 && dut.spi_config() == 0);
        CHECK(write(0x29, {0xF1}) == TLM_ADDRESS_ERROR_RESPONSE);

        // 2. 手册第8章例子：读写CS2上的SPI EEPROM
        CHECK(write(a, {0xF0, 0x02}) == TLM_OK_RESPONSE);           // 步骤1：115 kHz，模式0
        CHECK(dut.spi_config() == 0x02);
        CHECK(write(a, {0x04, 0x06}) == TLM_OK_RESPONSE);           // 步骤2：CS2上发WREN
        wait_int();
        CHECK(!bus.log.empty() && bus.log.back().cs == 4 && bus.log.back().mosi == std::vector<uint8_t>({0x06}));
        CHECK(bus.log.back().mode == 0 && !bus.log.back().lsb_first && bus.log.back().sclk_hz == 115000.0);
        CHECK(write(a, {0xF1}) == TLM_OK_RESPONSE);                 // 步骤3：清中断
        settle();
        CHECK(int_n.read());

        const std::vector<uint8_t> wr = {0x04, 0x02, 0x00, 0x30, 1, 2, 3, 4, 5, 6, 7, 8};
        sc_time t0 = sc_time_stamp();
        CHECK(write(a, wr) == TLM_OK_RESPONSE);                    // 步骤4：写8字节
        const sc_time stop = sc_time_stamp();
        CHECK(dut.busy());
        if (timed) {
            CHECK(stop - t0 == sc_time(9.0 * 13 / 400e3, SC_SEC));  // 地址+12字节，每字节9个SCL
            settle();
            CHECK(cs_out.read() == 3);                               // 传输期间CS2为低，CS0/CS1为高
            CHECK(write(a, {0xF1}) == TLM_ADDRESS_ERROR_RESPONSE);  // 步骤5：忙时地址不应答（轮询）
        }
        wait_int();
        const sc_time spi_done = sc_time_stamp();
        CHECK(cs_out.read() == 7);
        if (timed) {
            CHECK(std::fabs(us(spi_done - stop) - 8.0 * 11 / 115e3 * 1e6) < 1e-3);  // 11字节@115 kHz
            std::printf("METRIC eeprom_write_8B  i2c_us %.3f  spi_us %.3f\n", us(stop - t0), us(spi_done - stop));
        }
        CHECK(bus.eeprom[0x30] == 1 && bus.eeprom[0x37] == 8);
        CHECK(write(a, {0xF1}) == TLM_OK_RESPONSE);

        t0 = sc_time_stamp();
        CHECK(write(a, {0x04, 0x03, 0x00, 0x30, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}) == TLM_OK_RESPONSE);  // 步骤6
        wait_int();
        CHECK(write(a, {0xF1}) == TLM_OK_RESPONSE);                 // 步骤7
        const sc_time r0 = sc_time_stamp();
        CHECK(read(a, rx, 11) == TLM_OK_RESPONSE);                  // 步骤8：读回11字节
        CHECK(rx == std::vector<uint8_t>({0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8}));
        if (timed) {
            CHECK(sc_time_stamp() - r0 == sc_time(9.0 * 12 / 400e3, SC_SEC));
            std::printf("METRIC eeprom_read_8B  request_to_data_us %.3f\n", us(sc_time_stamp() - t0));
        }

        // 3. 读缓冲不消耗数据，读后清中断
        CHECK(write(a, {0x01, 0x11}) == TLM_OK_RESPONSE);
        wait_int();
        CHECK(!int_n.read());
        CHECK(read(a, rx, 1) == TLM_OK_RESPONSE && rx[0] == (0x11 ^ 0xA0));
        settle();
        CHECK(int_n.read());
        CHECK(read(a, rx, 1) == TLM_OK_RESPONSE && rx[0] == (0x11 ^ 0xA0));

        // 4. ORDER=1、模式3、455 kHz：设置随扩展传给目标
        CHECK(write(a, {0xF0, 0x2D}) == TLM_OK_RESPONSE);
        CHECK(write(a, {0x01, 0x5A}) == TLM_OK_RESPONSE);
        wait_int();
        CHECK(bus.log.back().mode == 3 && bus.log.back().lsb_first && bus.log.back().sclk_hz == 455000.0);
        CHECK(write(a, {0xF1}) == TLM_OK_RESPONSE);  // 清中断，否则下一次等待会立即返回

        // 5. 多片选：CS0|CS1同时有效，CITO由总线一侧按线与合成
        CHECK(write(a, {0x03, 0x55}) == TLM_OK_RESPONSE);
        wait_int();
        CHECK(bus.log.back().cs == 3);
        CHECK(read(a, rx, 1) == TLM_OK_RESPONSE && rx[0] == ((0x55 ^ 0xA0) & (0x55 ^ 0xA1)));

        // 6. 缓冲边界：1024个数据字节可执行，1025个时第1025字节不应答、整条报文不执行
        CHECK(write(a, {0xF0, 0x00}) == TLM_OK_RESPONSE);  // 1875 kHz
        std::vector<uint8_t> big(1025, 0x5A);
        big[0] = 0x01;
        CHECK(write(a, big) == TLM_OK_RESPONSE);
        wait_int();
        CHECK(bus.log.back().mosi.size() == 1024);
        big.push_back(0x5A);
        std::size_t n_log = bus.log.size();
        CHECK(write(a, big) == TLM_GENERIC_ERROR_RESPONSE);
        settle();
        CHECK(!dut.busy() && bus.log.size() == n_log);

        // 7. GPIO：CS0改作GPIO后先为仅输入，再分别配置推挽、开漏，F5读回引脚电平
        CHECK(write(a, {0xF6, 0x01}) == TLM_OK_RESPONSE);
        settle();
        CHECK((cs_oe.read() & 1) == 0);
        cs_in.write(0x0);  // 外部把CS0拉低
        settle();
        CHECK(write(a, {0xF5}) == TLM_OK_RESPONSE && read(a, rx, 1) == TLM_OK_RESPONSE && rx[0] == 0x00);
        cs_in.write(0x7);
        settle();
        CHECK(write(a, {0xF5}) == TLM_OK_RESPONSE && read(a, rx, 1) == TLM_OK_RESPONSE && rx[0] == 0x01);
        CHECK(write(a, {0xF7, 0x01}) == TLM_OK_RESPONSE);         // CS0推挽，锁存为0
        settle();
        CHECK((cs_oe.read() & 1) == 1 && (cs_out.read() & 1) == 0);
        CHECK(write(a, {0xF4, 0x01}) == TLM_OK_RESPONSE);
        settle();
        CHECK((cs_out.read() & 1) == 1);
        CHECK(write(a, {0xF7, 0x03}) == TLM_OK_RESPONSE);         // 开漏：锁存为1时释放
        settle();
        CHECK((cs_oe.read() & 1) == 0);
        CHECK(write(a, {0xF4, 0x00}) == TLM_OK_RESPONSE);         // 锁存为0时拉低
        settle();
        CHECK((cs_oe.read() & 1) == 1 && (cs_out.read() & 1) == 0);
        CHECK(write(a, {0xF5}) == TLM_OK_RESPONSE && read(a, rx, 1) == TLM_OK_RESPONSE && rx[0] == 0x00);
        CHECK(write(a, {0x01, 0x33}) == TLM_OK_RESPONSE);         // CS0已是GPIO：传输时不选中任何目标
        wait_int();
        CHECK(bus.log.back().cs == 0);
        CHECK(read(a, rx, 1) == TLM_OK_RESPONSE && rx[0] == 0xFF);
        CHECK(write(a, {0xF6, 0x00}) == TLM_OK_RESPONSE);         // 恢复为片选
        settle();
        CHECK(cs_oe.read() == 7 && cs_out.read() == 7);

        // 8. 读版本串
        CHECK(write(a, {0xFE}) == TLM_OK_RESPONSE && read(a, rx, 16) == TLM_OK_RESPONSE);
        CHECK(std::memcmp(rx.data(), "SC18IS606 1.0.0", 16) == 0);

        // 9. 未定义的Function ID：应答但不执行（另有警告输出）
        CHECK(write(a, {0x08, 0x01}) == TLM_OK_RESPONSE);
        CHECK(!dut.busy() && dut.spi_config() == 0x00);

        // 10. Idle：功率降为Idle电流，本器件地址被识别时退出
        if (timed) {
            CHECK(write(a, {0xF2}) == TLM_OK_RESPONSE && dut.idle_mode());
            double e0 = dut.energy_nj();
            wait(1, SC_MS);
            const double idle_mw = (dut.energy_nj() - e0) / 1e3;
            CHECK(write(a, {0xF1}) == TLM_OK_RESPONSE && !dut.idle_mode());
            e0 = dut.energy_nj();
            wait(1, SC_MS);
            const double oper_mw = (dut.energy_nj() - e0) / 1e3;
            std::printf("METRIC power  idle_mw %.3f  oper_mw %.3f\n", idle_mw, oper_mw);
            CHECK(std::fabs(idle_mw - 3.3 * 1.3) < 1e-6 && std::fabs(oper_mw - 3.3 * 2.1) < 1e-6);
        }

        // 11. 复位打断SPI传输：不调用目标，不产生中断，寄存器回到复位值
        CHECK(write(a, {0xF0, 0x03}) == TLM_OK_RESPONSE);  // 58 kHz
        n_log = bus.log.size();
        CHECK(write(a, {0x01, 1, 2, 3, 4, 5, 6, 7, 8}) == TLM_OK_RESPONSE);
        if (timed) {
            reset_after = sc_time(100, SC_US);
            reset_req.notify();
            wait(2, SC_MS);
            CHECK(bus.log.size() == n_log && int_n.read() && !dut.busy() && dut.spi_config() == 0 && cs_out.read() == 7);
        } else {
            wait_int();
            CHECK(bus.log.size() == n_log + 1);
        }

        // 12. 复位打断I2C写报文：数据未应答，命令不执行；复位为低期间地址不应答
        if (timed) {
            n_log = bus.log.size();
            reset_after = sc_time(50, SC_US);
            reset_req.notify();
            std::vector<uint8_t> msg(21, 0x77);
            msg[0] = 0x01;
            CHECK(write(a, msg) == TLM_GENERIC_ERROR_RESPONSE);
            wait(2, SC_MS);
            CHECK(bus.log.size() == n_log && !dut.busy());
            reset_n.write(false);
            settle();
            CHECK(write(a, {0xF1}) == TLM_ADDRESS_ERROR_RESPONSE);
            reset_n.write(true);
            settle();
            CHECK(write(a, {0xF1}) == TLM_OK_RESPONSE);
        }
        if (timed) {
            // Reset after SPI delivery, both while inside a blocking target
            // and while the bridge is waiting for an annotated return delay.
            for (bool blocking : {false, true}) {
                bus.processing_delay = sc_time(100, SC_US);
                bus.blocking_delay = blocking;
                n_log = bus.log.size();
                CHECK(write(a, {0x01, 0x59}) == TLM_OK_RESPONSE);
                reset_after = sc_time(10, SC_US);
                reset_req.notify();
                wait(120, SC_US);
                CHECK(bus.log.size() == n_log + 1 && !dut.busy() && int_n.read());
                CHECK(dut.buffer_byte(0) == 0x59);  // stale MISO was never published
            }
            // The second request is queued during the reset transaction's
            // downstream callback. Its start notification must not be lost.
            bus.processing_delay = sc_time(200, SC_US);
            CHECK(write(a, {0x01, 0x5a}) == TLM_OK_RESPONSE);
            reset_after = sc_time(10, SC_US);
            reset_req.notify();
            wait(20, SC_US);
            bus.processing_delay = SC_ZERO_TIME;
            CHECK(write(a, {0x01, 0x24}) == TLM_OK_RESPONSE);
            wait(200, SC_US);
            CHECK(!dut.busy() && !int_n.read() && dut.buffer_byte(0) == (0x24 ^ 0xa0));
        }
        sc_stop();
    }
};

int sc_main(int argc, char* argv[]) {
    std::string config_file = "../../json/sc18is606.json";
    bool timed = true;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) timed = false;
        else config_file = argv[i];
    }
    if (!timed) {  // 功能运行：在配置副本中关闭timing_enabled
        std::ifstream in(config_file);
        nlohmann::json cfg = nlohmann::json::parse(in);
        cfg["timing_enabled"]["value"] = false;
        config_file = "sc18is606_untimed.json";
        std::ofstream(config_file) << cfg.dump(4);
    }
    sc_report_handler::set_actions(SC_WARNING, SC_DISPLAY);  // 未定义命令的警告只显示

    sc_signal<bool> int_n("int_n");
    sc_signal<bool, SC_MANY_WRITERS> reset_n("reset_n");
    sc_signal<sc_dt::sc_uint<3>> cs_in("cs_in"), cs_out("cs_out"), cs_oe("cs_oe");
    SC18IS606 dut("sc18is606", config_file);
    SpiBus bus("spi_bus");
    dut.int_n(int_n);
    dut.reset_n(reset_n);
    dut.cs_in(cs_in);
    dut.cs_out(cs_out);
    dut.cs_oe(cs_oe);
    dut.spi.bind(bus.socket);
    reset_n.write(true);
    cs_in.write(7);  // 未驱动时由外部上拉为高
    Host host("host", dut, bus, int_n, reset_n, cs_in, cs_out, cs_oe, timed);
    host.i2c.bind(dut.i2c);

    wave::SignalObserver wave_pins("wave_pins"); sc_start();
    std::printf("%s (%s): %d checks, %d failures\n", failures ? "FAILED" : "PASSED",
                timed ? "timed" : "untimed", checks, failures);
    return failures ? 1 : 0;
}
