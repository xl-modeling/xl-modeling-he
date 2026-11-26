#include "wave_observer.h"
// MCP23017模型测试平台：复位值、地址引脚、顺序／字节模式、BANK、寄存器读写、输出生效时间、
// 引脚变化与寄存器比较中断及其清除、INTA/INTB镜像、INTPOL／ODR、上拉与功耗、RESET引脚、第二器件（地址与时钟）
// 用法：mcp23017 [config.json] [--untimed]
//   --untimed：把json中的timing_enabled改为false后运行，只检查功能
// 测试器件地址0x25（A2:A0=101），第二器件地址0x22（A2:A0=010，400 kHz）。
#include "mcp23017.h"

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

static const uint8_t kA = 0x25;   // 第一个器件地址，A2:A0=101
static const uint8_t kA2 = 0x22;  // 第二个器件地址，A2:A0=010

typedef sc_signal<sc_dt::sc_uint<16>> sig16;

class Host : public sc_module {
public:
    tlm_utils::simple_initiator_socket<Host> i2c;   // 第一个器件
    tlm_utils::simple_initiator_socket<Host> i2c2;  // 第二个器件
    MCP23017& dut;
    MCP23017& dut2;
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

    SC_HAS_PROCESS(Host);
    Host(sc_module_name n, MCP23017& d, MCP23017& d2, sig16& in, sig16& out, sig16& oe, sig16& in2, sig16& oe2,
         sc_signal<bool>& ia, sc_signal<bool>& ib, sc_signal<bool>& rn, bool t)
        : sc_module(n), i2c("i2c"), i2c2("i2c2"), dut(d), dut2(d2), io_in(in), io_out(out), io_oe(oe),
          io_in2(in2), io_oe2(oe2), int_a(ia), int_b(ib), reset_n(rn), timed(t),
          t_out(t ? sc_time(500, SC_NS) : SC_ZERO_TIME), t_int(t ? sc_time(600, SC_NS) : SC_ZERO_TIME) {
        SC_THREAD(run);
    }

    // 一条I2C报文：b_transport，返回响应；读时d被填入返回字节
    template <class Sock>
    tlm_response_status xfer(Sock& s, uint8_t addr7, tlm_command cmd, std::vector<uint8_t>& d) {
        tlm_generic_payload t;
        sc_time delay = SC_ZERO_TIME;
        t.set_command(cmd);
        t.set_address(addr7);
        t.set_data_ptr(d.data());
        t.set_data_length(unsigned(d.size()));
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        wave::transport(std::string(this->name()) + ".i2c", s, t, delay);
        return t.get_response_status();
    }
    tlm_response_status wr(uint8_t a, std::vector<uint8_t> b) { return xfer(i2c, a, TLM_WRITE_COMMAND, b); }
    tlm_response_status rd(uint8_t a, std::vector<uint8_t>& out, unsigned n) {
        out.assign(n, 0);
        return xfer(i2c, a, TLM_READ_COMMAND, out);
    }
    tlm_response_status wr2(uint8_t a, std::vector<uint8_t> b) { return xfer(i2c2, a, TLM_WRITE_COMMAND, b); }
    tlm_response_status rd2(uint8_t a, std::vector<uint8_t>& out, unsigned n) {
        out.assign(n, 0);
        return xfer(i2c2, a, TLM_READ_COMMAND, out);
    }
    // 寄存器读：先写命令字节设置指针，再读一字节
    uint8_t rreg(uint8_t r) {
        std::vector<uint8_t> v;
        CHECK(wr(kA, {r}) == TLM_OK_RESPONSE);
        CHECK(rd(kA, v, 1) == TLM_OK_RESPONSE);
        return v.empty() ? 0 : v[0];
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
        std::vector<uint8_t> rx;
        settle();

        // 0. 外部可读信息取自json
        CHECK(dut.get_name() == "mcp23017" && dut.get_version() == 0.1);
        CHECK(dut.get_latency() == 500.0 && dut.get_area() == 36.0 && std::fabs(dut.get_power() - 5.5) < 1e-12);
        std::printf("INFO name=%s version=%.1f latency=%.3f ns area=%.1f mm2 power=%.4f mW\n", dut.get_name().c_str(),
                    dut.get_version(), dut.get_latency(), dut.get_area(), dut.get_power());
        CHECK_EQ(dut.address(), 0x25);
        CHECK_EQ(dut2.address(), 0x22);

        // 1. 上电默认值（BANK=0）：全部输入，输出锁存为0，中断无效（INTPOL=0时为高）
        CHECK_EQ(io_oe.read().to_uint(), 0);
        CHECK_EQ(io_out.read().to_uint(), 0);
        CHECK(int_a.read() && int_b.read());
        const uint8_t dflt[22] = {0xFF, 0xFF, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                  0, 0, 0xFF, 0xFF, 0, 0};  // 00h–15h，见表3-5，复位值表
        for (uint8_t r = 0; r < 22; ++r) CHECK_EQ(rreg(r), dflt[r]);

        // 地址：只有0x25应答；地址不符的报文不应答，数据也不写入
        for (unsigned ad = 0x20; ad <= 0x27; ++ad)
            CHECK((rd(uint8_t(ad), rx, 1) == TLM_OK_RESPONSE) == (ad == 0x25));
        CHECK(wr(0x20, {0x00, 0xAA}) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(wr(0x27, {0x00, 0xAA}) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK_EQ(rreg(0x00), 0xFF);

        // 2. 顺序模式（SEQOP=0，默认）：每字节递增，越过0x15回到0x00；指针在两条报文之间保持
        CHECK(wr(kA, {0x00, 0x0F, 0xF0}) == TLM_OK_RESPONSE);   // IODIRA=0F，IODIRB=F0
        CHECK_EQ(rreg(0x00), 0x0F);
        CHECK_EQ(rreg(0x01), 0xF0);
        CHECK(wr(kA, {0x00}) == TLM_OK_RESPONSE);
        CHECK(rd(kA, rx, 3) == TLM_OK_RESPONSE);
        CHECK_EQ(rx[0], 0x0F);
        CHECK_EQ(rx[1], 0xF0);
        CHECK_EQ(rx[2], 0x00);  // IPOLA
        // 输出使能：IODIRA低4位输入、高4位输出，IODIRB高4位输入、低4位输出 → io_oe=0FF0
        settle();
        CHECK_EQ(io_oe.read().to_uint(), 0x0FF0);

        // 回绕：读14h、15h后回到00h（IODIRA）
        CHECK(wr(kA, {0x14, 0x3C, 0x5A}) == TLM_OK_RESPONSE);  // OLATA=3C，OLATB=5A
        CHECK(wr(kA, {0x14}) == TLM_OK_RESPONSE);
        CHECK(rd(kA, rx, 3) == TLM_OK_RESPONSE);
        CHECK_EQ(rx[0], 0x3C);
        CHECK_EQ(rx[1], 0x5A);
        CHECK_EQ(rx[2], 0x0F);
        // 写回绕：写到15h后下一字节写入00h（IODIRA=33），再写回绕后的01h（IODIRB=44）
        CHECK(wr(kA, {0x14, 0x11, 0x22, 0x33, 0x44}) == TLM_OK_RESPONSE);
        CHECK_EQ(rreg(0x14), 0x11);
        CHECK_EQ(rreg(0x15), 0x22);
        CHECK_EQ(rreg(0x00), 0x33);
        CHECK_EQ(rreg(0x01), 0x44);
        CHECK(wr(kA, {0x00, 0x0F, 0xF0}) == TLM_OK_RESPONSE);  // 恢复方向

        // 3. 每个可写寄存器写入后读回（BANK=0）
        const uint8_t pat[][2] = {{0x00, 0x3C}, {0x01, 0xC3}, {0x02, 0x5A}, {0x03, 0xA5}, {0x04, 0x81},
                                  {0x05, 0x18}, {0x06, 0x12}, {0x07, 0x34}, {0x08, 0x0F}, {0x09, 0xF0},
                                  {0x0C, 0x55}, {0x0D, 0xAA}, {0x14, 0x5A}, {0x15, 0xA5}};
        for (const auto& p : pat) {
            CHECK(wr(kA, {p[0], p[1]}) == TLM_OK_RESPONSE);
            CHECK_EQ(rreg(p[0]), p[1]);
        }
        // INTF、INTCAP为只读，写入被忽略
        const uint8_t intfa = rreg(0x0E), intfb = rreg(0x0F);
        CHECK(wr(kA, {0x0E, 0xFF}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x0F, 0xFF}) == TLM_OK_RESPONSE);
        CHECK_EQ(rreg(0x0E), intfa);
        CHECK_EQ(rreg(0x0F), intfb);
        // 无对应寄存器的地址（BANK=0的16h–1Ah）：写被忽略，读为0（模型限制）
        CHECK(wr(kA, {0x16, 0x55}) == TLM_OK_RESPONSE);
        CHECK_EQ(rreg(0x16), 0);
        // 恢复默认值：顺序写入02h–0Dh，再写IODIR与OLAT
        CHECK(wr(kA, {0x00, 0xFF, 0xFF}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x14, 0, 0}) == TLM_OK_RESPONSE);

        // 4. 字节模式（SEQOP=1，BANK=0）：指针在IODIRA与IODIRB之间翻转，不递增
        CHECK(wr(kA, {0x0A, 0x20}) == TLM_OK_RESPONSE);  // IOCON.SEQOP=1
        CHECK_EQ(rreg(0x0A), 0x20);
        CHECK(wr(kA, {0x00, 0xAA, 0xBB, 0xCC}) == TLM_OK_RESPONSE);  // AA→IODIRA，BB→IODIRB，CC→IODIRA
        CHECK_EQ(rreg(0x00), 0xCC);
        CHECK_EQ(rreg(0x01), 0xBB);
        CHECK(wr(kA, {0x00}) == TLM_OK_RESPONSE);
        CHECK(rd(kA, rx, 4) == TLM_OK_RESPONSE);  // 读出也在两个寄存器间翻转
        CHECK_EQ(rx[0], 0xCC);
        CHECK_EQ(rx[1], 0xBB);
        CHECK_EQ(rx[2], 0xCC);
        CHECK_EQ(rx[3], 0xBB);
        CHECK(wr(kA, {0x0A, 0x00}) == TLM_OK_RESPONSE);  // 回到顺序模式
        CHECK(wr(kA, {0x00, 0x0F, 0xF0}) == TLM_OK_RESPONSE);

        // 5. BANK=1：PORTA为00h–0Ah，PORTB为10h–1Ah，IOCON在05h与15h
        CHECK(wr(kA, {0x0C, 0x55}) == TLM_OK_RESPONSE);  // GPPUA（BANK=0）
        CHECK(wr(kA, {0x0D, 0xAA}) == TLM_OK_RESPONSE);  // GPPUB（BANK=0）
        CHECK(wr(kA, {0x0A, 0x80}) == TLM_OK_RESPONSE);  // IOCON.BANK=1（BANK=0时0Ah为IOCON）
        CHECK_EQ(rreg(0x06), 0x55);  // GPPUA
        CHECK_EQ(rreg(0x16), 0xAA);  // GPPUB
        CHECK_EQ(rreg(0x0C), 0);     // BANK=1时0Ch无对应寄存器
        CHECK_EQ(rreg(0x05), 0x80);  // IOCON
        CHECK(wr(kA, {0x10, 0x3C}) == TLM_OK_RESPONSE);  // IODIRB
        CHECK_EQ(rreg(0x10), 0x3C);
        CHECK(wr(kA, {0x1A, 0x77}) == TLM_OK_RESPONSE);  // OLATB，之后回绕到00h
        CHECK(wr(kA, {0x1A}) == TLM_OK_RESPONSE);
        CHECK(rd(kA, rx, 2) == TLM_OK_RESPONSE);
        CHECK_EQ(rx[0], 0x77);
        CHECK_EQ(rx[1], 0x0F);  // IODIRA
        // BANK=1字节模式：指针保持不变
        CHECK(wr(kA, {0x05, 0xA0}) == TLM_OK_RESPONSE);  // BANK=1，SEQOP=1
        CHECK(wr(kA, {0x10, 0x01, 0x02, 0x03}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x10}) == TLM_OK_RESPONSE);
        CHECK(rd(kA, rx, 3) == TLM_OK_RESPONSE);
        CHECK_EQ(rx[0], 0x03);
        CHECK_EQ(rx[1], 0x03);
        CHECK_EQ(rx[2], 0x03);
        CHECK(wr(kA, {0x10, 0xFF}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x05, 0x00}) == TLM_OK_RESPONSE);  // BANK=0，SEQOP=0
        CHECK_EQ(rreg(0x0C), 0x55);  // BANK=0后GPPUA回到0Ch
        CHECK_EQ(rreg(0x0A), 0x00);
        CHECK(wr(kA, {0x0C, 0x00, 0x00}) == TLM_OK_RESPONSE);  // 清GPPUA、GPPUB
        CHECK(wr(kA, {0x00, 0x0F, 0xF0}) == TLM_OK_RESPONSE);

        // 6. 输出：GPIO写入即写OLAT；输出位驱动引脚，输入位取外部电平；读OLAT读锁存
        CHECK(wr(kA, {0x14, 0, 0}) == TLM_OK_RESPONSE);  // OLAT清0
        settle(t_out);
        CHECK_EQ(io_out.read().to_uint(), 0);
        const sc_time t0 = sc_time_stamp();
        CHECK(wr(kA, {0x12, 0x5A}) == TLM_OK_RESPONSE);  // GPIOA写入 → OLATA
        const sc_time ack = sc_time_stamp();
        if (timed) CHECK(ack - t0 == sc_time(270, SC_US));  // 9个SCL×3字节（地址、命令、数据）@100kHz
        CHECK_EQ(io_out.read().to_uint() & 0xFF, 0x00);  // 数据ACK后tGPOV内仍为旧值
        out_check(io_out, 0x00, 0x50, 0xFF);             // 输出位：5Ah & F0h = 50h
        CHECK_EQ(io_oe.read().to_uint(), 0x0FF0);
        CHECK_EQ(rreg(0x14), 0x5A);  // OLATA读回写入值
        CHECK_EQ(rreg(0x12), 0x5F);  // GPIOA：输入位取引脚（全高），输出位取OLAT
        set_in(0xFFFE);         // 输入位0拉低
        CHECK_EQ(rreg(0x12), 0x5E);
        set_in(0xFFFF);
        CHECK(wr(kA, {0x15, 0x0A}) == TLM_OK_RESPONSE);  // OLATB=0Ah：GPB3..0输出
        out_check(io_out, 0x0050, 0x0A50, 0xFFFF);
        CHECK_EQ(rreg(0x13), 0xFA);  // GPIOB：高4位引脚，低4位OLAT
        CHECK(wr(kA, {0x14, 0, 0}) == TLM_OK_RESPONSE);  // OLAT清0
        settle(t_out);
        CHECK_EQ(io_out.read().to_uint(), 0);

        // 8. 引脚变化中断（INTCON=0）：INTA低有效，tGPINT后生效；读GPIO或INTCAP清除
        CHECK(wr(kA, {0x00, 0xFF, 0xFF}) == TLM_OK_RESPONSE);  // 全部输入
        CHECK(wr(kA, {0x0A, 0x00}) == TLM_OK_RESPONSE);         // IOCON=0：不镜像，INT低有效，推挽
        CHECK(wr(kA, {0x04, 0x01, 0x00}) == TLM_OK_RESPONSE);  // GPINTENA=01，GPINTENB=00
        CHECK(wr(kA, {0x08, 0x00, 0x00}) == TLM_OK_RESPONSE);  // INTCONA/B=0
        settle(t_int);
        CHECK(int_a.read() && int_b.read());
        // 事件1：GPA0下降沿
        set_in(0xFFFE);
        edge_check(int_a, t_int, true, false);
        CHECK(int_b.read());
        CHECK_EQ(rreg(0x0E), 0x01);  // INTFA
        // 事件2：GPA0再变化，中断仍有效，INTCAP保持事件1的值
        set_in(0xFFFF);
        edge_check(int_a, t_int, false, false);
        CHECK_EQ(rreg(0x0E), 0x01);
        CHECK_EQ(rreg(0x10), 0xFE);  // INTCAPA：事件1时的引脚值；读INTCAPA清除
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
        CHECK(wr(kA, {0x05, 0x80}) == TLM_OK_RESPONSE);  // GPINTENB=80
        set_in(0x7FFF);
        edge_check(int_b, t_int, true, false);
        CHECK(int_a.read());
        CHECK_EQ(rreg(0x12), 0xFF);
        CHECK(!int_b.read());
        CHECK_EQ(rreg(0x13), 0x7F);  // 读GPIOB清除
        edge_check(int_b, t_int, false, true);
        set_in(0xFFFF);
        edge_check(int_b, t_int, true, false);
        CHECK_EQ(rreg(0x13), 0xFF);
        edge_check(int_b, t_int, false, true);
        // 输出位的变化不产生中断：GPB7改为输出后，外部改变其电平不触发
        CHECK(wr(kA, {0x01, 0x7F}) == TLM_OK_RESPONSE);  // IODIRB：GPB7为输出
        CHECK(wr(kA, {0x15, 0x80}) == TLM_OK_RESPONSE);  // OLATB=80：GPB7驱动高
        settle(t_out);
        CHECK_EQ(io_oe.read().to_uint() & 0x8000, 0x8000);
        set_in(0x7FFF);
        edge_check(int_b, t_int, true, true);
        set_in(0xFFFF);
        edge_check(int_b, t_int, true, true);
        CHECK(wr(kA, {0x01, 0xFF}) == TLM_OK_RESPONSE);  // 恢复输入
        CHECK(wr(kA, {0x15, 0x00}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x04, 0x00, 0x00}) == TLM_OK_RESPONSE);  // 关闭中断使能
        settle(t_int);
        CHECK(int_a.read() && int_b.read());

        // 9. INTA/INTB镜像（MIRROR）、INTPOL、ODR
        CHECK(wr(kA, {0x04, 0x01, 0x00}) == TLM_OK_RESPONSE);  // GPINTENA=01，GPINTENB=00：只有PORTA能中断
        CHECK(wr(kA, {0x0A, 0x40}) == TLM_OK_RESPONSE);         // MIRROR=1，INTPOL=0
        // 只有PORTA中断时，MIRROR=1使INTB也有效（低）
        set_in(0xFFFE);
        edge_check(int_a, t_int, true, false);
        CHECK(!int_b.read());
        CHECK_EQ(rreg(0x12), 0xFE);
        edge_check(int_a, t_int, false, true);
        CHECK(int_b.read());
        set_in(0xFFFF);
        edge_check(int_a, t_int, true, false);
        CHECK(!int_b.read());
        CHECK_EQ(rreg(0x12), 0xFF);
        edge_check(int_a, t_int, false, true);
        CHECK(int_b.read());
        CHECK(wr(kA, {0x05, 0x80}) == TLM_OK_RESPONSE);         // GPINTENB=80：两个端口都能中断
        set_in(0x7FFE);                                    // GPA0与GPB7同时下降
        edge_check(int_a, t_int, true, false);
        CHECK(!int_b.read());                                   // 镜像：INTB同时有效
        CHECK_EQ(rreg(0x12), 0xFE);                             // 读GPIOA只清PORTA，INT仍因PORTB有效
        CHECK(!int_a.read() && !int_b.read());
        CHECK_EQ(rreg(0x13), 0x7F);                             // 读GPIOB清PORTB，两个INT都无效
        edge_check(int_a, t_int, false, true);
        CHECK(int_b.read());
        set_in(0xFFFF);                                    // 两个引脚都上升，两个INT同时有效
        edge_check(int_a, t_int, true, false);
        CHECK(!int_b.read());
        CHECK_EQ(rreg(0x12), 0xFF);
        CHECK_EQ(rreg(0x13), 0xFF);
        edge_check(int_a, t_int, false, true);
        CHECK(int_b.read());
        // INTPOL=1：高有效；无中断时两引脚为低
        CHECK(wr(kA, {0x0A, 0x42}) == TLM_OK_RESPONSE);  // MIRROR=1，INTPOL=1
        edge_check(int_a, t_int, true, false);
        CHECK(!int_b.read());
        set_in(0x7FFE);                       // GPA0与GPB7同时变化，两个INT同时有效
        edge_check(int_a, t_int, false, true);
        CHECK(int_b.read());
        CHECK_EQ(rreg(0x12), 0xFE);                // 只清PORTA，PORTB仍有效，两个INT保持有效
        CHECK(int_a.read() && int_b.read());
        CHECK_EQ(rreg(0x13), 0x7F);                // 清PORTB，两个INT都无效（低）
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
        CHECK(wr(kA, {0x0A, 0x46}) == TLM_OK_RESPONSE);  // MIRROR=1，ODR=1，INTPOL=1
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
        CHECK(wr(kA, {0x0A, 0x00}) == TLM_OK_RESPONSE);  // IOCON=0
        CHECK(wr(kA, {0x04, 0x00, 0x00}) == TLM_OK_RESPONSE);
        settle(t_int);
        CHECK(int_a.read() && int_b.read());

        // 10. 与DEFVAL比较（INTCON=1）：条件持续有效，读GPIO或INTCAP不清除
        CHECK(wr(kA, {0x06, 0x00}) == TLM_OK_RESPONSE);  // DEFVALA=00
        CHECK(wr(kA, {0x08, 0x02}) == TLM_OK_RESPONSE);  // INTCONA bit1：与DEFVAL比较
        CHECK(wr(kA, {0x04, 0x02}) == TLM_OK_RESPONSE);  // GPINTENA bit1
        edge_check(int_a, t_int, true, false);           // 引脚为高，与DEFVAL=0不同：立即有效
        CHECK_EQ(rreg(0x0E), 0x02);
        CHECK_EQ(rreg(0x10), 0xFF);                      // INTCAPA：引脚值
        CHECK_EQ(rreg(0x12), 0xFF);                      // 读GPIOA不清除
        CHECK(!int_a.read());
        set_in(0xFFFD);                             // 引脚与DEFVAL相同：条件消失
        edge_check(int_a, t_int, false, true);
        CHECK_EQ(rreg(0x0E), 0x00);
        CHECK(wr(kA, {0x06, 0x02}) == TLM_OK_RESPONSE);  // DEFVALA=02：bit1为低则不同
        edge_check(int_a, t_int, true, false);
        CHECK_EQ(rreg(0x10), 0xFD);                      // INTCAPA：引脚为FDh
        CHECK(!int_a.read());                            // 读INTCAP不清除条件
        set_in(0xFFFF);                             // 引脚恢复：与DEFVAL相同，撤销
        edge_check(int_a, t_int, false, true);
        CHECK(wr(kA, {0x08, 0x00}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x04, 0x00}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x06, 0x00}) == TLM_OK_RESPONSE);
        settle(t_int);
        CHECK(int_a.read());

        // 11. 极性反转（IPOL）：只影响GPIO读出
        CHECK(wr(kA, {0x02, 0x0F}) == TLM_OK_RESPONSE);  // IPOLA=0F
        CHECK_EQ(rreg(0x12), 0xF0);                      // FFh ^ 0Fh
        CHECK_EQ(rreg(0x02), 0x0F);
        CHECK(wr(kA, {0x02, 0x00}) == TLM_OK_RESPONSE);
        CHECK_EQ(rreg(0x12), 0xFF);

        // 12. 上拉与功耗（GPPU、IDD、IPU）：只在timed时检查
        CHECK(wr(kA, {0x0C, 0x01}) == TLM_OK_RESPONSE);  // GPPUA bit0
        CHECK_EQ(rreg(0x0C), 0x01);
        if (timed) {
            set_in(0xFFFF);
            wait(1, SC_NS);
            double e0 = dut.energy_nj();
            sc_time tw = sc_time_stamp();
            wait(1, SC_MS);
            CHECK_NEAR(avg_mw(e0, tw), 5.5 * 1e-3, 1e-9);     // 待机：5.5V×1uA，没有拉低输入
            set_in(0xFFFE);                              // GPA0拉低，上拉耗电+75uA
            wait(1, SC_NS);
            e0 = dut.energy_nj();
            tw = sc_time_stamp();
            wait(1, SC_MS);
            CHECK_NEAR(avg_mw(e0, tw), 5.5 * (1 + 75) * 1e-3, 1e-6);
            e0 = dut.energy_nj();
            tw = sc_time_stamp();
            for (int i = 0; i < 10; ++i) CHECK(wr(kA, {0x14, uint8_t(i)}) == TLM_OK_RESPONSE);  // 连续10次总线访问
            CHECK_NEAR(avg_mw(e0, tw), 5.5 * (1000 + 75) * 1e-3, 1e-6);  // 总线活动：IDD+上拉
            set_in(0xFFFF);
            wait(1, SC_NS);
            e0 = dut.energy_nj();
            tw = sc_time_stamp();
            for (int i = 0; i < 10; ++i) CHECK(wr(kA, {0x14, uint8_t(i)}) == TLM_OK_RESPONSE);
            CHECK_NEAR(avg_mw(e0, tw), 5.5 * 1000 * 1e-3, 1e-6);  // 总线活动，无上拉：5.5 mW
        }
        CHECK(wr(kA, {0x0C, 0x00}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x14, 0, 0}) == TLM_OK_RESPONSE);

        // 13. RESET引脚：低时寄存器取复位值、引脚高阻、INT撤销、不应答
        CHECK(wr(kA, {0x00, 0x0F, 0xF0}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x14, 0xA5, 0x5A}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x02, 0x0F}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x04, 0x01}) == TLM_OK_RESPONSE);
        settle(t_out);
        CHECK_EQ(io_oe.read().to_uint(), 0x0FF0);
        reset_n.write(false);
        settle();
        CHECK_EQ(io_oe.read().to_uint(), 0);
        CHECK_EQ(io_out.read().to_uint(), 0);
        CHECK(int_a.read() && int_b.read());
        CHECK(wr(kA, {0x00, 0x00}) == TLM_ADDRESS_ERROR_RESPONSE);  // 复位中不应答
        reset_n.write(true);
        settle();
        CHECK_EQ(rreg(0x00), 0xFF);
        CHECK_EQ(rreg(0x02), 0x00);
        CHECK_EQ(rreg(0x04), 0x00);
        CHECK_EQ(rreg(0x14), 0x00);
        CHECK_EQ(rreg(0x0A), 0x00);
        CHECK_EQ(io_oe.read().to_uint(), 0);

        // 14. 第二个器件：地址0x22（A2:A0=010），400 kHz，地址0x25不应答
        const sc_time u0 = sc_time_stamp();
        CHECK(wr2(kA2, {0x00, 0x5C}) == TLM_OK_RESPONSE);
        if (timed) CHECK(sc_time_stamp() - u0 == sc_time(67500, SC_NS));  // 27个SCL @400kHz = 67.5 us
        CHECK(wr2(kA, {0x00, 0xEE}) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(wr2(kA2, {0x00}) == TLM_OK_RESPONSE);
        CHECK(rd2(kA2, rx, 1) == TLM_OK_RESPONSE);
        CHECK_EQ(rx[0], 0x5C);
        settle(t_out);
        CHECK_EQ(io_oe2.read().to_uint() & 0xFF, 0xA3);  // IODIRA=5C：输出位为~5C
        CHECK(wr2(kA2, {0x00, 0xFF}) == TLM_OK_RESPONSE);  // 恢复

        done = true;
        sc_stop();
    }
};

int sc_main(int argc, char* argv[]) {
    std::string config_file = "../json/mcp23017.json";
    bool timed = true;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) timed = false;
        else config_file = argv[i];
    }
    // 在配置副本上改参数：第一个器件A2:A0=101（0x25）；第二个器件A2:A0=010（0x22）且400 kHz；功能运行时关闭timing_enabled
    const std::string file1 = timed ? "mcp23017_test.json" : "mcp23017_untimed.json";
    const std::string file2 = timed ? "mcp23017_test2.json" : "mcp23017_untimed2.json";
    {
        std::ifstream in(config_file);
        nlohmann::json cfg = nlohmann::json::parse(in);
        if (!timed) cfg["timing_enabled"]["value"] = false;
        nlohmann::json c1 = cfg, c2 = cfg;
        c1["i2c_address_pins"]["value"] = 5;
        c2["i2c_address_pins"]["value"] = 2;
        c2["i2c_clock"]["value"] = 400000.0;
        std::ofstream(file1) << c1.dump(4);
        std::ofstream(file2) << c2.dump(4);
    }

    sig16 io_in("io_in"), io_out("io_out"), io_oe("io_oe");
    sig16 io_in2("io_in2"), io_out2("io_out2"), io_oe2("io_oe2");
    sc_signal<bool> int_a("int_a"), int_b("int_b"), reset_n("reset_n");
    sc_signal<bool> int_a2("int_a2"), int_b2("int_b2"), reset_n2("reset_n2");
    MCP23017 dut("mcp23017", file1);
    MCP23017 dut2("mcp23017b", file2);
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
    host.i2c.bind(dut.i2c);
    host.i2c2.bind(dut2.i2c);

    wave::SignalObserver wave_pins("wave_pins"); sc_start(sc_time(100, SC_SEC));  // 有限时间上限；run()结束时调用sc_stop
    if (!host.done) { ++failures; std::printf("FAIL host run did not finish\n"); }
    std::printf("%s (%s): %d checks, %d failures\n", failures ? "FAILED" : "PASSED",
                timed ? "timed" : "untimed", checks, failures);
    return failures ? 1 : 0;
}
