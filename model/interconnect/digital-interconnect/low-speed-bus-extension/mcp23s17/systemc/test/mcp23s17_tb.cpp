#include "wave_observer.h"
// MCP23S17模型测试平台：SPI操作码与HAEN、上电后CS翻转、模式0/3与模式1/2及位序不应答、顺序／字节模式、BANK、
// 每个寄存器读写（两种模式）、输出生效时间（数据LSb后tGPOV）、引脚变化与DEFVAL中断及清除、INTA/INTB镜像、INTPOL／ODR、
// 上拉与功耗、RESET引脚与HAEN复位、第二器件（地址与SCK）、SPI字节时间
// 用法：mcp23s17 [config.json] [--untimed]
//   --untimed：把json中的timing_enabled改为false后运行，只检查功能
// 测试器件：A2:A0引脚=5（HAEN=1时地址0x25），第二器件引脚=2（HAEN=1时地址0x22）。
#include "mcp23s17.h"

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
#define CHECK_EQ(x, y) do { ++checks; const unsigned long long vx_ = (x), vy_ = (y); if (vx_ != vy_) { ++failures; \
    std::printf("FAIL %s:%d %s=0x%llX expected 0x%llX @%s\n", __FILE__, __LINE__, #x, vx_, vy_, \
                sc_time_stamp().to_string().c_str()); } } while (0)
#define CHECK_NEAR(x, y, tol) do { ++checks; const double vx_ = (x), vy_ = (y); \
    if (!(std::fabs(vx_ - vy_) <= (tol))) { ++failures; \
    std::printf("FAIL %s:%d %s=%.9g expected %.9g @%s\n", __FILE__, __LINE__, #x, vx_, vy_, \
                sc_time_stamp().to_string().c_str()); } } while (0)

typedef sc_signal<sc_dt::sc_uint<16>> sig16;

// 一次SPI传输的结果：响应与目标写回的miso
struct Rsp {
    tlm_response_status st;
    std::vector<uint8_t> miso;
};

class Host : public sc_module {
public:
    tlm_utils::simple_initiator_socket<Host> spi;   // 第一个器件
    tlm_utils::simple_initiator_socket<Host> spi2;  // 第二个器件
    MCP23S17& dut;
    MCP23S17& dut2;
    sig16& io_in;
    sig16& io_out;
    sig16& io_oe;
    sig16& io_in2;
    sig16& io_oe2;
    sc_signal<bool>& int_a;
    sc_signal<bool>& int_b;
    sc_signal<bool>& reset_n;
    bool timed;
    bool done = false;  // run()结束时置位，main据此判断测试是否跑完
    sc_time t_out;      // tGPOV：测试中的输出生效延迟
    sc_time t_int;      // tGPINT：测试中的中断延迟
    unsigned mode_ = 0;   // 当前传输的SPI模式
    double hz_ = 10e6;    // 当前传输的SCK频率，Hz
    uint8_t opw_ = 0x40;  // 第一个器件当前的写操作码（HAEN=0时为0x40，HAEN=1且引脚为5时为0x4A）

    SC_HAS_PROCESS(Host);
    Host(sc_module_name n, MCP23S17& d, MCP23S17& d2, sig16& in, sig16& out, sig16& oe, sig16& in2, sig16& oe2,
         sc_signal<bool>& ia, sc_signal<bool>& ib, sc_signal<bool>& rn, bool t)
        : sc_module(n), spi("spi"), spi2("spi2"), dut(d), dut2(d2), io_in(in), io_out(out), io_oe(oe),
          io_in2(in2), io_oe2(oe2), int_a(ia), int_b(ib), reset_n(rn), timed(t),
          t_out(t ? sc_time(500, SC_NS) : SC_ZERO_TIME), t_int(t ? sc_time(600, SC_NS) : SC_ZERO_TIME) {
        SC_THREAD(run);
    }

    // 一次SPI传输：片选期间的全部字节；扩展给出模式、位序和SCK，返回响应与miso
    template <class Sock>
    Rsp xfer(Sock& s, unsigned mode, double hz, const std::vector<uint8_t>& mosi, bool lsb = false) {
        std::vector<uint8_t> buf(mosi);
        tlm_generic_payload t;
        sc_time delay = SC_ZERO_TIME;
        MCP23S17::SpiExtension ext;
        ext.mode = mode;
        ext.lsb_first = lsb;
        ext.sclk_hz = hz;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_address(1);
        t.set_data_ptr(buf.data());
        t.set_data_length(unsigned(buf.size()));
        t.set_extension(&ext);
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        wave::transport(std::string(this->name()) + ".spi", s, t, delay);
        t.clear_extension(&ext);
        return {t.get_response_status(), ext.miso};
    }
    // 第一个器件的写传输：v = {寄存器地址, 数据...}
    Rsp W(std::vector<uint8_t> v) {
        std::vector<uint8_t> m{opw_};
        m.insert(m.end(), v.begin(), v.end());
        return xfer(spi, mode_, hz_, m);
    }
    void WK(std::vector<uint8_t> v) { CHECK(W(v).st == TLM_OK_RESPONSE); }
    // 第一个器件的读传输：读n字节，返回数据（读的操作码为写操作码|1，寄存器地址在第二字节）
    std::vector<uint8_t> RD(uint8_t reg, unsigned n) {
        std::vector<uint8_t> m{uint8_t(opw_ | 1), reg};
        m.resize(2 + n, 0);
        const Rsp r = xfer(spi, mode_, hz_, m);
        CHECK(r.st == TLM_OK_RESPONSE);
        std::vector<uint8_t> out(n, 0);
        if (r.miso.size() == m.size())
            for (unsigned i = 0; i < n; ++i) out[i] = r.miso[2 + i];
        return out;
    }
    uint8_t rreg(uint8_t r) { return RD(r, 1)[0]; }
    // 按字节数计算SPI传输时间（SCK=hz）；功能运行时为0
    sc_time dur(unsigned bytes, double hz) const {
        return timed ? sc_time(std::round(8.0 * bytes / hz * 1e9), SC_NS) : SC_ZERO_TIME;
    }
    // 越过时间，不检查
    void settle(sc_time t = SC_ZERO_TIME) { wait(t + sc_time(1, SC_NS)); }
    // 改变外部引脚：写入后让一个delta周期，untimed时b_transport不等待，需靠这里让信号生效
    void set_in(uint16_t v) { io_in.write(v); wait(SC_ZERO_TIME); }
    // 中断引脚：timed时t之前应为before，之后为after；untimed立即检查after
    void edge_check(sc_signal<bool>& pin, sc_time t, bool before, bool after) {
        if (timed) { wait(t - sc_time(1, SC_NS)); CHECK_EQ(pin.read(), before); wait(2, SC_NS); }
        else wait(1, SC_NS);
        CHECK_EQ(pin.read(), after);
    }
    // 输出引脚（mask选出的位）：timed时t_out之前为before，之后为after
    void out_check(sig16& s, unsigned before, unsigned after, unsigned mask) {
        if (timed) {
            wait(t_out - sc_time(1, SC_NS));
            CHECK_EQ(s.read().to_uint() & mask, before & mask);
            wait(2, SC_NS);
        } else wait(1, SC_NS);
        CHECK_EQ(s.read().to_uint() & mask, after & mask);
    }
    // 平均功率，mW：能耗增量除以时间，nJ = mW×s×1e6
    double avg_mw(double e0, sc_time t0) {
        return (dut.energy_nj() - e0) / ((sc_time_stamp() - t0).to_seconds() * 1e6);
    }

    void run() {
        settle();

        // 0. 外部可读信息取自json；上电后第一个模式3传输只是CS翻转（图1-5注1，p.8）
        CHECK(dut.get_name() == "mcp23s17" && dut.get_version() == 0.1);
        CHECK(dut.get_latency() == 500.0 && dut.get_area() == 36.0 && std::fabs(dut.get_power() - 5.5) < 1e-12);
        std::printf("INFO name=%s version=%.1f latency=%.3f ns area=%.1f mm2 power=%.4f mW\n", dut.get_name().c_str(),
                    dut.get_version(), dut.get_latency(), dut.get_area(), dut.get_power());
        CHECK_EQ(dut.address(), 0x20);   // HAEN=0：有效地址000，与引脚5无关（p.20）
        CHECK_EQ(dut2.address(), 0x20);
        mode_ = 3;
        Rsp r = W({0x00, 0x5A});
        CHECK(r.st == TLM_ADDRESS_ERROR_RESPONSE);  // 上电后第一个模式3传输：CS翻转，不解码
        CHECK(r.miso.empty());
        mode_ = 0;
        CHECK_EQ(rreg(0x00), 0xFF);                  // 未写入
        mode_ = 3;
        WK({0x00, 0x5A});                            // 第二个模式3传输：正常解码
        mode_ = 0;
        CHECK_EQ(rreg(0x00), 0x5A);
        WK({0x00, 0xFF});

        // 1. 上电默认值（BANK=0，表3-5，p.17–18）：全部输入，输出锁存为0，中断无效（INTPOL=0时为高）
        settle(t_out);                                // 前面的写入使引脚在tGPOV后才生效
        CHECK_EQ(io_oe.read().to_uint(), 0);
        CHECK_EQ(io_out.read().to_uint(), 0);
        CHECK(int_a.read() && int_b.read());
        const uint8_t dflt[22] = {0xFF, 0xFF, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                  0, 0, 0xFF, 0xFF, 0, 0};  // 00h–15h；12h/13h为引脚值（全高）
        for (uint8_t a = 0; a < 22; ++a) CHECK_EQ(rreg(a), dflt[a]);

        // 操作码地址（HAEN=0，p.15、p.20）：只有A2:A0=000应答；高4位不是0100不应答
        for (unsigned a = 0; a < 8; ++a) {
            r = xfer(spi, 0, hz_, {uint8_t(0x41 | (a << 1)), 0x00, 0x00});
            CHECK((r.st == TLM_OK_RESPONSE) == (a == 0));
        }
        CHECK(xfer(spi, 0, hz_, {0x4A, 0x00, 0xAA}).st == TLM_ADDRESS_ERROR_RESPONSE);  // A2:A0=101，HAEN=0时忽略引脚
        CHECK_EQ(rreg(0x00), 0xFF);
        CHECK(xfer(spi, 0, hz_, {0x50, 0x00, 0xAA}).st == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(xfer(spi, 0, hz_, {0x60, 0x00, 0xAA}).st == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(xfer(spi, 0, hz_, {0x00, 0x00, 0xAA}).st == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK_EQ(rreg(0x00), 0xFF);

        // 2. 模式与位序：只支持模式0、3和MSB先发；其他情况器件不应答且不改变寄存器（图1-5，p.8）
        mode_ = 1;
        CHECK(W({0x00, 0x77}).st == TLM_ADDRESS_ERROR_RESPONSE);
        mode_ = 2;
        CHECK(W({0x00, 0x77}).st == TLM_ADDRESS_ERROR_RESPONSE);
        mode_ = 0;
        CHECK(xfer(spi, 0, hz_, {0x40, 0x00, 0x77}, true).st == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK_EQ(rreg(0x00), 0xFF);

        // 3. 顺序模式（SEQOP=0，默认，p.13、p.15）：每字节递增，越过0x15回到0x00
        WK({0x00, 0x0F, 0xF0});                       // IODIRA=0F，IODIRB=F0
        CHECK_EQ(rreg(0x00), 0x0F);
        CHECK_EQ(rreg(0x01), 0xF0);
        {
            const std::vector<uint8_t> v = RD(0x00, 3);  // 读3字节：IODIRA、IODIRB、IPOLA
            CHECK_EQ(v[0], 0x0F);
            CHECK_EQ(v[1], 0xF0);
            CHECK_EQ(v[2], 0x00);
            CHECK_EQ(dut.pointer(), 3);               // 传输结束时指针停在第4个寄存器
            const Rsp q = xfer(spi, 0, hz_, {0x41, 0x12, 0, 0});  // 读GPIOA，只检查SPI字节（p.15）
            CHECK(q.miso[0] == 0xFF && q.miso[1] == 0xFF);       // 操作码与地址字节时SO不驱动
            CHECK_EQ(q.miso[2], 0x0F);                           // GPIOA：输入位全高，输出位（OLATA=0）为低
        }
        settle(t_out);
        CHECK_EQ(io_oe.read().to_uint(), 0x0FF0);     // IODIRA低4位输入、高4位输出；IODIRB高4位输入、低4位输出
        // 回绕读：14h、15h之后回到00h（IODIRA）
        {
            const std::vector<uint8_t> v = RD(0x14, 3);
            CHECK_EQ(v[0], 0x00);                     // OLATA
            CHECK_EQ(v[1], 0x00);                     // OLATB
            CHECK_EQ(v[2], 0x0F);                     // IODIRA
            CHECK_EQ(dut.pointer(), 1);
        }
        // 回绕写：写到15h后下一字节写入00h（IODIRA=33），再写回绕后的01h（IODIRB=44）
        WK({0x14, 0x11, 0x22, 0x33, 0x44});
        CHECK_EQ(rreg(0x14), 0x11);
        CHECK_EQ(rreg(0x15), 0x22);
        CHECK_EQ(rreg(0x00), 0x33);
        CHECK_EQ(rreg(0x01), 0x44);
        WK({0x00, 0x0F, 0xF0});                       // 恢复方向

        // 4. 时间（timed时检查，untimed时全部为0）：每字节8个SCK；一次片选传输的时间只计字节本身（p.8–9）
        {
            sc_time t0 = sc_time_stamp();
            W({0x14, 0});                             // 3字节：操作码、地址、1个数据字节
            CHECK(sc_time_stamp() - t0 == dur(3, 10e6));
            t0 = sc_time_stamp();
            CHECK(xfer(spi, 0, hz_, {0x41}).st == TLM_OK_RESPONSE);  // 只有操作码：8个SCK
            CHECK(sc_time_stamp() - t0 == dur(1, 10e6));
            t0 = sc_time_stamp();
            CHECK(xfer(spi, 0, hz_, {0x41, 0x12}).st == TLM_OK_RESPONSE);
            CHECK(sc_time_stamp() - t0 == dur(2, 10e6));
            t0 = sc_time_stamp();
            RD(0x12, 2);                              // 4字节
            CHECK(sc_time_stamp() - t0 == dur(4, 10e6));
            t0 = sc_time_stamp();
            CHECK(xfer(spi, 0, hz_, {0x4A, 0x00, 0x00}).st == TLM_ADDRESS_ERROR_RESPONSE);
            CHECK(sc_time_stamp() - t0 == dur(3, 10e6));  // 不应答的传输仍消耗总线时间
            t0 = sc_time_stamp();
            CHECK(xfer(spi, 1, hz_, {0x41, 0x12, 0}).st == TLM_ADDRESS_ERROR_RESPONSE);
            CHECK(sc_time_stamp() - t0 == dur(3, 10e6));
            t0 = sc_time_stamp();
            CHECK(xfer(spi, 0, 5e6, {0x41, 0x12, 0}).st == TLM_OK_RESPONSE);  // SCK由总线给出：5 MHz
            CHECK(sc_time_stamp() - t0 == dur(3, 5e6));
        }

        // 5. 每个可写寄存器（BANK=0）：写后读回，模式0与模式3各做一遍（p.17–20）
        const uint8_t pat[][2] = {{0x00, 0x3C}, {0x01, 0xC3}, {0x02, 0x5A}, {0x03, 0xA5}, {0x04, 0x81},
                                  {0x05, 0x18}, {0x06, 0x12}, {0x07, 0x34}, {0x08, 0x0F}, {0x09, 0xF0},
                                  {0x0C, 0x55}, {0x0D, 0xAA}, {0x14, 0x5A}, {0x15, 0xA5}};
        for (unsigned m : {0u, 3u}) {
            mode_ = m;
            for (const auto& p : pat) {
                CHECK(W({p[0], p[1]}).st == TLM_OK_RESPONSE);
                CHECK_EQ(rreg(p[0]), p[1]);
            }
        }
        mode_ = 0;
        // INTF、INTCAP为只读，写入被忽略
        const uint8_t intfa = rreg(0x0E), intfb = rreg(0x0F);
        WK({0x0E, 0xFF});
        WK({0x0F, 0xFF});
        CHECK_EQ(rreg(0x0E), intfa);
        CHECK_EQ(rreg(0x0F), intfb);
        const uint8_t capa = rreg(0x10), capb = rreg(0x11);
        WK({0x10, 0xFF});
        WK({0x11, 0xFF});
        CHECK_EQ(rreg(0x10), capa);
        CHECK_EQ(rreg(0x11), capb);
        // 无对应寄存器的地址（BANK=0的16h–1Ah）：写被忽略，读为0（模型限制）
        for (uint8_t a = 0x16; a <= 0x1A; ++a) {
            WK({a, 0x55});
            CHECK_EQ(rreg(a), 0);
        }
        // 恢复默认值：顺序写入02h–0Dh，再写IODIR与OLAT
        WK({0x00, 0xFF, 0xFF});
        WK({0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0});
        WK({0x14, 0, 0});

        // 6. 字节模式（SEQOP=1，BANK=0）：指针在IODIRA与IODIRB之间翻转，不递增（p.13）
        WK({0x0A, 0x20});                              // IOCON.SEQOP=1
        CHECK_EQ(rreg(0x0A), 0x20);
        WK({0x00, 0xAA, 0xBB, 0xCC});                  // AA→IODIRA，BB→IODIRB，CC→IODIRA
        CHECK_EQ(rreg(0x00), 0xCC);
        CHECK_EQ(rreg(0x01), 0xBB);
        {
            const std::vector<uint8_t> v = RD(0x00, 4);  // 读出也在两个寄存器间翻转
            CHECK_EQ(v[0], 0xCC);
            CHECK_EQ(v[1], 0xBB);
            CHECK_EQ(v[2], 0xCC);
            CHECK_EQ(v[3], 0xBB);
            CHECK_EQ(dut.pointer(), 0);
        }
        WK({0x0A, 0x00});                              // 回到顺序模式
        WK({0x00, 0x0F, 0xF0});

        // 7. BANK=1：PORTA为00h–0Ah，PORTB为10h–1Ah，IOCON在05h与15h（p.17–18，p.20）
        WK({0x0C, 0x55});                              // GPPUA（BANK=0）
        WK({0x0D, 0xAA});                              // GPPUB（BANK=0）
        WK({0x0A, 0x80});                              // IOCON.BANK=1（BANK=0时0Ah为IOCON）
        CHECK_EQ(rreg(0x06), 0x55);                    // GPPUA
        CHECK_EQ(rreg(0x16), 0xAA);                    // GPPUB
        CHECK_EQ(rreg(0x0C), 0);                       // BANK=1时0Ch无对应寄存器
        CHECK_EQ(rreg(0x05), 0x80);                    // IOCON
        WK({0x10, 0x3C});                              // IODIRB
        CHECK_EQ(rreg(0x10), 0x3C);
        WK({0x1A, 0x77});                              // OLATB，之后回绕到00h
        {
            const std::vector<uint8_t> v = RD(0x1A, 2);
            CHECK_EQ(v[0], 0x77);
            CHECK_EQ(v[1], 0x0F);                      // IODIRA
        }
        // BANK=1字节模式：指针保持不变
        WK({0x05, 0xA0});                              // BANK=1，SEQOP=1
        WK({0x10, 0x01, 0x02, 0x03});
        {
            const std::vector<uint8_t> v = RD(0x10, 3);
            CHECK_EQ(v[0], 0x03);
            CHECK_EQ(v[1], 0x03);
            CHECK_EQ(v[2], 0x03);
            CHECK_EQ(dut.pointer(), 0x10);
        }
        WK({0x10, 0xFF});
        WK({0x05, 0x00});                              // BANK=0，SEQOP=0
        CHECK_EQ(rreg(0x0C), 0x55);                    // BANK=0后GPPUA回到0Ch
        CHECK_EQ(rreg(0x0A), 0x00);
        WK({0x0C, 0x00, 0x00});                        // 清GPPUA、GPPUB
        WK({0x00, 0x0F, 0xF0});

        // 8. 输出：GPIO写入即写OLAT；输出位驱动引脚，输入位取外部电平（图1-7，表1-5，p.9–10）
        WK({0x14, 0, 0});
        settle(t_out);
        CHECK_EQ(io_out.read().to_uint(), 0);
        const sc_time t0 = sc_time_stamp();
        WK({0x12, 0x5A});                              // GPIOA写入 → OLATA
        CHECK(sc_time_stamp() - t0 == dur(3, 10e6));   // 3字节：LSb在传输结束时
        CHECK_EQ(io_out.read().to_uint() & 0xFF, 0x00);  // 数据LSb后tGPOV内仍为旧值
        out_check(io_out, 0x00, 0x50, 0xFF);             // 输出位：5Ah & F0h = 50h
        CHECK_EQ(io_oe.read().to_uint(), 0x0FF0);
        CHECK_EQ(rreg(0x14), 0x5A);                    // OLATA读回写入值
        CHECK_EQ(rreg(0x12), 0x5F);                    // GPIOA：输入位取引脚（全高），输出位取OLAT
        set_in(0xFFFE);                                // 输入位0拉低
        CHECK_EQ(rreg(0x12), 0x5E);
        set_in(0xFFFF);
        WK({0x15, 0x0A});                              // OLATB=0Ah：GPB3..0输出
        out_check(io_out, 0x0050, 0x0A50, 0xFFFF);
        CHECK_EQ(rreg(0x13), 0xFA);                    // GPIOB：高4位引脚，低4位OLAT
        WK({0x14, 0, 0});                              // OLAT清0
        settle(t_out);
        CHECK_EQ(io_out.read().to_uint(), 0);

        // 9. 引脚变化中断（INTCON=0）：INTA低有效，tGPINT后生效；读GPIO或INTCAP清除（p.25）
        WK({0x00, 0xFF, 0xFF});                        // 全部输入
        WK({0x0A, 0x00});                              // IOCON=0：不镜像，INT低有效，推挽
        WK({0x04, 0x01, 0x00});                        // GPINTENA=01，GPINTENB=00
        WK({0x08, 0x00, 0x00});                        // INTCONA/B=0
        settle(t_int);
        CHECK(int_a.read() && int_b.read());
        // 事件1：GPA0下降沿
        set_in(0xFFFE);
        edge_check(int_a, t_int, true, false);
        CHECK(int_b.read());
        CHECK_EQ(rreg(0x0E), 0x01);                    // INTFA
        // 事件2：GPA0再变化，中断仍有效，INTCAP保持事件1的值
        set_in(0xFFFF);
        edge_check(int_a, t_int, false, false);
        CHECK_EQ(rreg(0x0E), 0x01);
        CHECK_EQ(rreg(0x10), 0xFE);                    // INTCAPA：事件1时的引脚值；读INTCAPA清除
        edge_check(int_a, t_int, false, true);
        CHECK_EQ(rreg(0x0E), 0x00);
        // 读GPIOA清除
        set_in(0xFFFE);
        edge_check(int_a, t_int, true, false);
        CHECK_EQ(rreg(0x12), 0xFE);
        edge_check(int_a, t_int, false, true);
        // 上升沿同样是变化：重新置位，INTCAP为上升沿时的值
        set_in(0xFFFF);
        edge_check(int_a, t_int, true, false);
        CHECK_EQ(rreg(0x10), 0xFF);
        edge_check(int_a, t_int, false, true);
        // INTB独立：GPB7下降沿只影响INTB；读GPIOA不清除PORTB的中断
        WK({0x05, 0x80});                              // GPINTENB=80
        set_in(0x7FFF);
        edge_check(int_b, t_int, true, false);
        CHECK(int_a.read());
        CHECK_EQ(rreg(0x12), 0xFF);
        CHECK(!int_b.read());
        CHECK_EQ(rreg(0x13), 0x7F);                    // 读GPIOB清除
        edge_check(int_b, t_int, false, true);
        set_in(0xFFFF);
        edge_check(int_b, t_int, true, false);
        CHECK_EQ(rreg(0x13), 0xFF);
        edge_check(int_b, t_int, false, true);
        // 输出位的变化不产生中断：GPB7改为输出后，外部改变其电平不触发
        WK({0x01, 0x7F});                              // IODIRB：GPB7为输出
        WK({0x15, 0x80});                              // OLATB=80：GPB7驱动高
        settle(t_out);
        CHECK_EQ(io_oe.read().to_uint() & 0x8000, 0x8000);
        set_in(0x7FFF);
        edge_check(int_b, t_int, true, true);
        set_in(0xFFFF);
        edge_check(int_b, t_int, true, true);
        WK({0x01, 0xFF});                              // 恢复输入
        WK({0x15, 0x00});
        WK({0x04, 0x00, 0x00});                        // 关闭中断使能
        settle(t_int);
        CHECK(int_a.read() && int_b.read());

        // 10. INTA/INTB镜像（MIRROR）、INTPOL、ODR（p.20–22，表3-6 p.24）
        WK({0x04, 0x01, 0x00});                        // GPINTENA=01，GPINTENB=00：只有PORTA能中断
        WK({0x0A, 0x40});                              // MIRROR=1，INTPOL=0
        set_in(0xFFFE);
        edge_check(int_a, t_int, true, false);
        CHECK(!int_b.read());                          // 只有PORTA中断时，MIRROR=1使INTB也有效（低）
        CHECK_EQ(rreg(0x12), 0xFE);
        edge_check(int_a, t_int, false, true);
        CHECK(int_b.read());
        set_in(0xFFFF);
        edge_check(int_a, t_int, true, false);
        CHECK(!int_b.read());
        CHECK_EQ(rreg(0x12), 0xFF);
        edge_check(int_a, t_int, false, true);
        CHECK(int_b.read());
        WK({0x05, 0x80});                              // GPINTENB=80：两个端口都能中断
        set_in(0x7FFE);                                // GPA0与GPB7同时下降
        edge_check(int_a, t_int, true, false);
        CHECK(!int_b.read());                          // 镜像：INTB同时有效
        CHECK_EQ(rreg(0x12), 0xFE);                    // 读GPIOA只清PORTA，INT仍因PORTB有效
        CHECK(!int_a.read() && !int_b.read());
        CHECK_EQ(rreg(0x13), 0x7F);                    // 读GPIOB清PORTB，两个INT都无效
        edge_check(int_a, t_int, false, true);
        CHECK(int_b.read());
        set_in(0xFFFF);                                // 两个引脚都上升，两个INT同时有效
        edge_check(int_a, t_int, true, false);
        CHECK(!int_b.read());
        CHECK_EQ(rreg(0x12), 0xFF);
        CHECK_EQ(rreg(0x13), 0xFF);
        edge_check(int_a, t_int, false, true);
        CHECK(int_b.read());
        // INTPOL=1：高有效；无中断时两引脚为低
        WK({0x0A, 0x42});                              // MIRROR=1，INTPOL=1
        edge_check(int_a, t_int, true, false);
        CHECK(!int_b.read());
        set_in(0x7FFE);                                // GPA0与GPB7同时变化，两个INT同时有效
        edge_check(int_a, t_int, false, true);
        CHECK(int_b.read());
        CHECK_EQ(rreg(0x12), 0xFE);                    // 只清PORTA，PORTB仍有效，两个INT保持有效
        CHECK(int_a.read() && int_b.read());
        CHECK_EQ(rreg(0x13), 0x7F);                    // 清PORTB，两个INT都无效（低）
        edge_check(int_a, t_int, true, false);
        CHECK(!int_b.read());
        set_in(0xFFFF);
        edge_check(int_a, t_int, false, true);
        CHECK(int_b.read());
        CHECK_EQ(rreg(0x12), 0xFF);
        CHECK_EQ(rreg(0x13), 0xFF);
        edge_check(int_a, t_int, true, false);
        CHECK(!int_b.read());
        // ODR=1：开漏，有效时拉低，INTPOL被忽略
        WK({0x0A, 0x46});                              // MIRROR=1，ODR=1，INTPOL=1
        edge_check(int_a, t_int, false, true);
        CHECK(int_b.read());
        set_in(0x7FFE);
        edge_check(int_a, t_int, true, false);
        CHECK(!int_b.read());
        CHECK_EQ(rreg(0x12), 0xFE);
        CHECK_EQ(rreg(0x13), 0x7F);
        edge_check(int_a, t_int, false, true);
        CHECK(int_b.read());
        set_in(0xFFFF);
        CHECK_EQ(rreg(0x0A), 0x46);
        WK({0x0A, 0x00});                              // IOCON=0
        WK({0x04, 0x00, 0x00});
        settle(t_int);
        CHECK(int_a.read() && int_b.read());

        // 11. 与DEFVAL比较（INTCON=1）：条件持续有效，读GPIO或INTCAP不清除（p.19–20，p.25）
        WK({0x06, 0x00});                              // DEFVALA=00
        WK({0x08, 0x02});                              // INTCONA bit1：与DEFVAL比较
        WK({0x04, 0x02});                              // GPINTENA bit1
        edge_check(int_a, t_int, true, false);         // 引脚为高，与DEFVAL=0不同：立即有效
        CHECK_EQ(rreg(0x0E), 0x02);
        CHECK_EQ(rreg(0x10), 0xFF);                    // INTCAPA：引脚值
        CHECK_EQ(rreg(0x12), 0xFF);                    // 读GPIOA不清除
        CHECK(!int_a.read());
        set_in(0xFFFD);                                // 引脚与DEFVAL相同：条件消失
        edge_check(int_a, t_int, false, true);
        CHECK_EQ(rreg(0x0E), 0x00);
        WK({0x06, 0x02});                              // DEFVALA=02：bit1为低则不同
        edge_check(int_a, t_int, true, false);
        CHECK_EQ(rreg(0x10), 0xFD);                    // INTCAPA：引脚为FDh
        CHECK(!int_a.read());                          // 读INTCAP不清除条件
        set_in(0xFFFF);                                // 引脚恢复：与DEFVAL相同，撤销
        edge_check(int_a, t_int, false, true);
        WK({0x08, 0x00});
        WK({0x04, 0x00});
        WK({0x06, 0x00});
        settle(t_int);
        CHECK(int_a.read());

        // 12. 极性反转（IPOL）：只影响GPIO读出（寄存器3-2，p.18）
        WK({0x02, 0x0F});                              // IPOLA=0F
        CHECK_EQ(rreg(0x12), 0xF0);                    // FFh ^ 0Fh
        CHECK_EQ(rreg(0x02), 0x0F);
        WK({0x02, 0x00});
        CHECK_EQ(rreg(0x12), 0xFF);

        // 13. 上拉与功耗（GPPU、IDD、IPU；表1-1，p.4）：只在timed时检查
        WK({0x0C, 0x01});                              // GPPUA bit0
        CHECK_EQ(rreg(0x0C), 0x01);
        if (timed) {
            set_in(0xFFFF);
            wait(1, SC_NS);
            double e0 = dut.energy_nj();
            sc_time tw = sc_time_stamp();
            wait(1, SC_MS);
            CHECK_NEAR(avg_mw(e0, tw), 5.5 * 1e-3, 1e-9);     // 待机：5.5V×1uA，没有拉低输入
            set_in(0xFFFE);                                   // GPA0拉低，上拉耗电+75uA
            wait(1, SC_NS);
            e0 = dut.energy_nj();
            tw = sc_time_stamp();
            wait(1, SC_MS);
            CHECK_NEAR(avg_mw(e0, tw), 5.5 * (1 + 75) * 1e-3, 1e-6);
            e0 = dut.energy_nj();
            tw = sc_time_stamp();
            for (int i = 0; i < 10; ++i) WK({0x14, uint8_t(i)});  // 连续10次传输
            CHECK_NEAR(avg_mw(e0, tw), 5.5 * (1000 + 75) * 1e-3, 1e-6);  // 传输期间：IDD+上拉
            set_in(0xFFFF);
            wait(1, SC_NS);
            e0 = dut.energy_nj();
            tw = sc_time_stamp();
            for (int i = 0; i < 10; ++i) WK({0x14, uint8_t(i)});
            CHECK_NEAR(avg_mw(e0, tw), 5.5 * 1000 * 1e-3, 1e-6);  // 传输期间，无上拉：5.5 mW
        }
        WK({0x0C, 0x00});
        WK({0x14, 0, 0});

        // 14. HAEN（p.20–21）：HAEN=0时硬件地址为000，引脚被忽略；HAEN=1时与引脚5匹配
        WK({0x00, 0x0F, 0xF0});
        WK({0x0A, 0x08});                              // HAEN=1（写操作码仍为0x40，此时HAEN=0）
        CHECK_EQ(dut.address(), 0x25);
        CHECK(W({0x00, 0x00}).st == TLM_ADDRESS_ERROR_RESPONSE);  // 0x40：不再是有效地址
        CHECK(xfer(spi, 0, hz_, {0x41, 0x00, 0x00}).st == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(xfer(spi, 0, hz_, {0x44, 0x00, 0x00}).st == TLM_ADDRESS_ERROR_RESPONSE);  // A2:A0=010
        CHECK(xfer(spi, 0, hz_, {0x48, 0x00, 0x00}).st == TLM_ADDRESS_ERROR_RESPONSE);  // A2:A0=100
        CHECK(xfer(spi, 0, hz_, {0x4E, 0x00, 0x00}).st == TLM_ADDRESS_ERROR_RESPONSE);  // A2:A0=111
        CHECK(xfer(spi, 0, hz_, {0x4B, 0x00, 0x00}).st == TLM_OK_RESPONSE);              // A2:A0=101读
        CHECK(xfer(spi, 0, hz_, {0x4A, 0x00, 0x33}).st == TLM_OK_RESPONSE);              // 写
        opw_ = 0x4A;
        CHECK_EQ(rreg(0x00), 0x33);
        CHECK(W({0x00, 0x00}).st == TLM_OK_RESPONSE);
        CHECK(xfer(spi, 0, hz_, {0x40, 0x00, 0x0F}).st == TLM_ADDRESS_ERROR_RESPONSE);  // 不应答的写不改变寄存器
        CHECK_EQ(rreg(0x00), 0x00);
        WK({0x00, 0x0F, 0xF0});
        // IOCON：DISSLW（bit4）可写可读，对SPI型无作用；bit0不实现（p.21）
        WK({0x0A, 0x18});
        CHECK_EQ(rreg(0x0A), 0x18);
        WK({0x0A, 0x09});
        CHECK_EQ(rreg(0x0A), 0x08);
        settle(t_out);
        CHECK_EQ(io_oe.read().to_uint(), 0x0FF0);       // 方向不受影响
        // HAEN=1时写IOCON.HAEN=0，之后只有000应答
        WK({0x0A, 0x00});
        CHECK_EQ(dut.address(), 0x20);
        CHECK(xfer(spi, 0, hz_, {0x4A, 0x00, 0x00}).st == TLM_ADDRESS_ERROR_RESPONSE);
        opw_ = 0x40;
        CHECK_EQ(rreg(0x0A), 0x00);
        WK({0x0A, 0x08});                              // 再次启用HAEN（opw_=0x40，HAEN=0时写入）
        opw_ = 0x4A;
        CHECK_EQ(rreg(0x0A), 0x08);
        CHECK_EQ(dut.address(), 0x25);

        // 15. RESET引脚：低时寄存器取复位值、引脚高阻、INT撤销、不应答；复位清除HAEN（表1-2，p.5；p.20）
        WK({0x00, 0x0F, 0xF0});
        WK({0x14, 0xA5, 0x5A});
        WK({0x02, 0x0F});
        WK({0x04, 0x01});
        settle(t_out);
        CHECK_EQ(io_oe.read().to_uint(), 0x0FF0);
        WK({0x0A, 0x00});                              // HAEN=0：有效地址为000，40h正好匹配
        opw_ = 0x40;
        reset_n.write(false);
        settle();
        CHECK_EQ(io_oe.read().to_uint(), 0);
        CHECK_EQ(io_out.read().to_uint(), 0);
        CHECK(int_a.read() && int_b.read());
        CHECK(W({0x00, 0x00}).st == TLM_ADDRESS_ERROR_RESPONSE);  // 复位中不应答（即使操作码匹配）
        reset_n.write(true);
        settle();
        CHECK(xfer(spi, 0, hz_, {0x4B, 0x00, 0x00}).st == TLM_ADDRESS_ERROR_RESPONSE);  // HAEN已清除，A2:A0=101不应答
        opw_ = 0x40;
        CHECK_EQ(dut.address(), 0x20);
        CHECK_EQ(rreg(0x00), 0xFF);
        CHECK_EQ(rreg(0x02), 0x00);
        CHECK_EQ(rreg(0x04), 0x00);
        CHECK_EQ(rreg(0x14), 0x00);
        CHECK_EQ(rreg(0x0A), 0x00);
        CHECK_EQ(io_oe.read().to_uint(), 0);

        // 16. 第二个器件：引脚2（HAEN=1后地址0x22），SCK 5 MHz（只由总线给出的一次传输使用）
        {
            CHECK(xfer(spi2, 0, hz_, {0x41, 0x00, 0x00}).st == TLM_OK_RESPONSE);      // HAEN=0：000应答
            CHECK(xfer(spi2, 0, hz_, {0x45, 0x00, 0x00}).st == TLM_ADDRESS_ERROR_RESPONSE);  // 010在HAEN=0时不应答
            CHECK(xfer(spi2, 0, hz_, {0x40, 0x0A, 0x08}).st == TLM_OK_RESPONSE);      // HAEN=1
            CHECK_EQ(dut2.address(), 0x22);
            const sc_time u0 = sc_time_stamp();
            CHECK(xfer(spi2, 0, 5e6, {0x44, 0x00, 0x5C}).st == TLM_OK_RESPONSE);      // 写IODIRA，5 MHz
            CHECK(sc_time_stamp() - u0 == dur(3, 5e6));
            CHECK(xfer(spi2, 0, hz_, {0x40, 0x00, 0x00}).st == TLM_ADDRESS_ERROR_RESPONSE);  // 000不应答
            CHECK(xfer(spi, 0, hz_, {0x44, 0x00, 0xEE}).st == TLM_ADDRESS_ERROR_RESPONSE);   // 第一器件不应答0x44
            CHECK(xfer(spi2, 0, hz_, {0x45, 0x00, 0x00}).st == TLM_OK_RESPONSE);
            const Rsp q = xfer(spi2, 0, hz_, {0x45, 0x00, 0x00});
            CHECK_EQ(q.miso[2], 0x5C);                 // IODIRA读回
            settle(t_out);
            CHECK_EQ(io_oe2.read().to_uint() & 0xFF, 0xA3);  // IODIRA=5C：输出位为~5C
            CHECK(xfer(spi2, 0, hz_, {0x44, 0x00, 0xFF}).st == TLM_OK_RESPONSE);     // 恢复
            CHECK(xfer(spi2, 0, hz_, {0x40, 0x0A, 0x00}).st == TLM_ADDRESS_ERROR_RESPONSE);  // 000不应答（HAEN=1）
            CHECK(xfer(spi2, 0, hz_, {0x44, 0x0A, 0x00}).st == TLM_OK_RESPONSE);     // 关闭HAEN
            CHECK_EQ(dut2.address(), 0x20);
        }

        done = true;
        sc_stop();
    }
};

int sc_main(int argc, char* argv[]) {
    std::string config_file = "../json/mcp23s17.json";
    bool timed = true;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) timed = false;
        else config_file = argv[i];
    }
    // 在配置副本上改参数：第一个器件A2:A0=101；第二个器件A2:A0=010；功能运行时关闭timing_enabled
    const std::string file1 = timed ? "mcp23s17_test.json" : "mcp23s17_untimed.json";
    const std::string file2 = timed ? "mcp23s17_test2.json" : "mcp23s17_untimed2.json";
    {
        std::ifstream in(config_file);
        nlohmann::json cfg = nlohmann::json::parse(in);
        CHECK(std::fabs(cfg["spi_clock_max"]["value"].get<double>() - 10e6) < 1.0);  // FCLK最大10 MHz（表1-4，p.8）
        if (!timed) cfg["timing_enabled"]["value"] = false;
        nlohmann::json c1 = cfg, c2 = cfg;
        c1["spi_address_pins"]["value"] = 5;
        c2["spi_address_pins"]["value"] = 2;
        std::ofstream(file1) << c1.dump(4);
        std::ofstream(file2) << c2.dump(4);
    }

    sig16 io_in("io_in"), io_out("io_out"), io_oe("io_oe");
    sig16 io_in2("io_in2"), io_out2("io_out2"), io_oe2("io_oe2");
    sc_signal<bool> int_a("int_a"), int_b("int_b"), reset_n("reset_n");
    sc_signal<bool> int_a2("int_a2"), int_b2("int_b2"), reset_n2("reset_n2");
    MCP23S17 dut("mcp23s17", file1);
    MCP23S17 dut2("mcp23s17b", file2);
    dut.io_in(io_in);
    dut.io_out(io_out);
    dut.io_oe(io_oe);
    dut.int_a(int_a);
    dut.int_b(int_b);
    dut.reset_n(reset_n);
    dut2.io_in(io_in2);
    dut2.io_out(io_out2);
    dut2.io_oe(io_oe2);
    dut2.int_a(int_a2);
    dut2.int_b(int_b2);
    dut2.reset_n(reset_n2);
    io_in.write(0xFFFF);  // 内部上拉：未驱动的引脚为高
    io_in2.write(0xFFFF);
    reset_n.write(true);
    reset_n2.write(true);
    Host host("host", dut, dut2, io_in, io_out, io_oe, io_in2, io_oe2, int_a, int_b, reset_n, timed);
    host.spi.bind(dut.spi);
    host.spi2.bind(dut2.spi);

    wave::SignalObserver wave_pins("wave_pins"); sc_start(sc_time(100, SC_SEC));  // 有限时间上限；run()结束时调用sc_stop
    if (!host.done) { ++failures; std::printf("FAIL host run did not finish\n"); }
    std::printf("%s (%s): %d checks, %d failures\n", failures ? "FAILED" : "PASSED",
                timed ? "timed" : "untimed", checks, failures);
    return failures ? 1 : 0;
}
