#include "wave_observer.h"
// MCP23008模型测试平台：复位值、地址引脚、顺序／字节模式、寄存器读写、无效地址、GP7只出不进、输出生效时间、
// 引脚变化与寄存器比较中断及其清除、INTPOL／ODR、IOCON位、上拉与功耗、RESET引脚、第二器件（地址、时钟与gp7选项）
// 用法：mcp23008 [config.json] [--untimed]
//   --untimed：把json中的timing_enabled改为false后运行，只检查功能
// 测试器件地址0x25（A2:A0=101），第二器件地址0x22（A2:A0=010，400 kHz，gp7_output_only=false）。
#include "mcp23008.h"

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

typedef sc_signal<sc_dt::sc_uint<8>> sig8;

class Host : public sc_module {
public:
    tlm_utils::simple_initiator_socket<Host> i2c;   // 第一个器件
    tlm_utils::simple_initiator_socket<Host> i2c2;  // 第二个器件
    MCP23008& dut;
    MCP23008& dut2;
    sig8& io_in;
    sig8& io_out;
    sig8& io_oe;
    sig8& io_in2;
    sig8* oe2 = nullptr;  // 第二个器件的io_oe，由main在构造后设置
    sc_signal<bool>& int_out;
    sc_signal<bool>& int_out2;
    sc_signal<bool>& reset_n;
    bool timed;
    bool done = false;  // run()结束时置位，main据此判断测试是否跑完
    sc_time t_out;      // tGPOV：测试中的输出生效延迟
    sc_time t_int;      // tGPINT：测试中的中断延迟

    SC_HAS_PROCESS(Host);
    Host(sc_module_name n, MCP23008& d, MCP23008& d2, sig8& in, sig8& out, sig8& oe, sig8& in2,
         sc_signal<bool>& ia, sc_signal<bool>& ia2, sc_signal<bool>& rn, bool t)
        : sc_module(n), i2c("i2c"), i2c2("i2c2"), dut(d), dut2(d2), io_in(in), io_out(out), io_oe(oe), io_in2(in2),
          int_out(ia), int_out2(ia2), reset_n(rn), timed(t),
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
    uint8_t rreg2(uint8_t r) {
        std::vector<uint8_t> v;
        CHECK(wr2(kA2, {r}) == TLM_OK_RESPONSE);
        CHECK(rd2(kA2, v, 1) == TLM_OK_RESPONSE);
        return v.empty() ? 0 : v[0];
    }
    // 越过时间，不检查
    void settle(sc_time t = SC_ZERO_TIME) { wait(t + sc_time(1, SC_NS)); }
    // 改变外部引脚：写入后让一个delta周期，untimed时b_transport不等待，需靠这里让信号生效
    void set_in(uint8_t v) { io_in.write(v); wait(SC_ZERO_TIME); }
    // 中断引脚：timed时t之前应为before，之后为after；untimed立即检查after
    void edge_check(sc_signal<bool>& pin, sc_time t, bool before, bool after) {
        if (timed) { wait(t - sc_time(1, SC_NS)); CHECK_EQ(pin.read(), before); wait(2, SC_NS); }
        else wait(1, SC_NS);
        CHECK_EQ(pin.read(), after);
    }
    // 输出引脚：timed时t_out之前为before，之后为after
    void out_check(sig8& s, unsigned before, unsigned after) {
        if (timed) {
            wait(t_out - sc_time(1, SC_NS));
            CHECK_EQ(s.read().to_uint(), before);
            wait(2, SC_NS);
        } else wait(1, SC_NS);
        CHECK_EQ(s.read().to_uint(), after);
    }
    // 平均功率，mW：能耗增量除以时间，nJ = mW×s×1e6
    double avg_mw(double e0, sc_time t0) {
        return (dut.energy_nj() - e0) / ((sc_time_stamp() - t0).to_seconds() * 1e6);
    }

    void run() {
        std::vector<uint8_t> rx;
        settle();

        // 0. 外部可读信息取自json
        CHECK(dut.get_name() == "mcp23008" && dut.get_version() == 0.1);
        CHECK(dut.get_latency() == 500.0 && dut.get_area() == 16.0 && std::fabs(dut.get_power() - 5.5) < 1e-12);
        std::printf("INFO name=%s version=%.1f latency=%.3f ns area=%.1f mm2 power=%.4f mW\n", dut.get_name().c_str(),
                    dut.get_version(), dut.get_latency(), dut.get_area(), dut.get_power());
        CHECK_EQ(dut.address(), 0x25);
        CHECK_EQ(dut2.address(), 0x22);

        // 1. 上电默认值：全部输入，输出锁存为0，中断无效（INTPOL=0时为高）
        CHECK_EQ(io_oe.read().to_uint(), 0);
        CHECK_EQ(io_out.read().to_uint(), 0);
        CHECK(int_out.read());
        const uint8_t dflt[11] = {0xFF, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};  // 00h–0Ah，表1-3 POR值
        for (uint8_t r = 0; r < 11; ++r) CHECK_EQ(rreg(r), r == 0x09 ? 0x7F : dflt[r]);  // GPIO读引脚：GP7只出不进，GP6:0被上拉为高
        CHECK_EQ(dut.reg(0x00), 0xFF);
        CHECK_EQ(dut.reg(0x0B), 0);  // 无寄存器

        // 地址：只有0x25应答；地址不符的报文不应答，数据也不写入
        for (unsigned ad = 0x20; ad <= 0x27; ++ad)
            CHECK((rd(uint8_t(ad), rx, 1) == TLM_OK_RESPONSE) == (ad == 0x25));
        CHECK(wr(0x20, {0x00, 0xAA}) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(wr(0x27, {0x00, 0xAA}) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(wr(0x48, {0x00, 0xAA}) == TLM_ADDRESS_ERROR_RESPONSE);  // 非0100前缀
        CHECK_EQ(rreg(0x00), 0xFF);

        // 2. 顺序模式（SEQOP=0，默认）：每字节递增，越过0Ah回到00h；指针在两条报文之间保持
        CHECK(wr(kA, {0x00, 0x0F, 0xF0}) == TLM_OK_RESPONSE);   // IODIR=0F，IPOL=F0
        CHECK_EQ(rreg(0x00), 0x0F);
        CHECK_EQ(rreg(0x01), 0xF0);
        CHECK(wr(kA, {0x00}) == TLM_OK_RESPONSE);
        CHECK(rd(kA, rx, 3) == TLM_OK_RESPONSE);
        CHECK_EQ(rx[0], 0x0F);
        CHECK_EQ(rx[1], 0xF0);
        CHECK_EQ(rx[2], 0x00);  // GPINTEN
        CHECK_EQ(dut.pointer(), 0x03);
        CHECK(rd(kA, rx, 1) == TLM_OK_RESPONSE);  // 指针在STOP后保持：继续从03h读
        CHECK_EQ(rx[0], 0x00);
        CHECK_EQ(dut.pointer(), 0x04);
        // 输出使能：IODIR=0F → io_oe=F0
        settle();
        CHECK_EQ(io_oe.read().to_uint(), 0xF0);

        // 回绕：读09h、0Ah后回到00h（IODIR）
        CHECK(wr(kA, {0x0A, 0x3C}) == TLM_OK_RESPONSE);  // OLAT=3C，指针回绕到00h
        CHECK_EQ(dut.pointer(), 0x00);
        CHECK(wr(kA, {0x0A}) == TLM_OK_RESPONSE);
        CHECK(rd(kA, rx, 3) == TLM_OK_RESPONSE);
        CHECK_EQ(rx[0], 0x3C);
        CHECK_EQ(rx[1], 0x0F);  // IODIR
        CHECK_EQ(rx[2], 0xF0);  // IPOL
        // 写回绕：写到0Ah后下一字节写入00h（IODIR=33），再写01h（IPOL=44）
        CHECK(wr(kA, {0x0A, 0x11, 0x33, 0x44}) == TLM_OK_RESPONSE);
        CHECK_EQ(rreg(0x0A), 0x11);
        CHECK_EQ(rreg(0x00), 0x33);
        CHECK_EQ(rreg(0x01), 0x44);
        CHECK(wr(kA, {0x00, 0x0F, 0x00}) == TLM_OK_RESPONSE);  // 恢复方向与极性

        // 3. 每个可写寄存器写入后读回（IOCON与GPIO另测）
        const uint8_t pat[][2] = {{0x00, 0x3C}, {0x01, 0xC3}, {0x02, 0x5A}, {0x03, 0xA5}, {0x04, 0x81},
                                  {0x06, 0x12}, {0x0A, 0x34}};
        for (const auto& p : pat) {
            CHECK(wr(kA, {p[0], p[1]}) == TLM_OK_RESPONSE);
            CHECK_EQ(rreg(p[0]), p[1]);
        }
        // IOCON：bit7:6与bit0不实现，读为0；SEQOP、DISSLW、HAEN、ODR、INTPOL可写
        CHECK(wr(kA, {0x05, 0xFF}) == TLM_OK_RESPONSE);
        CHECK_EQ(rreg(0x05), 0x3E);
        CHECK(wr(kA, {0x05, 0x10}) == TLM_OK_RESPONSE);  // DISSLW只存不用
        CHECK_EQ(rreg(0x05), 0x10);
        CHECK(wr(kA, {0x05, 0x08}) == TLM_OK_RESPONSE);  // HAEN在MCP23008上不起作用，地址仍然有效
        CHECK_EQ(rreg(0x05), 0x08);
        CHECK(rd(kA, rx, 1) == TLM_OK_RESPONSE);
        CHECK(wr(0x20, {0x05, 0x00}) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(wr(kA, {0x05, 0x00}) == TLM_OK_RESPONSE);
        // INTF、INTCAP为只读，写入被忽略
        const uint8_t intf0 = rreg(0x07), intcap0 = rreg(0x08);
        CHECK(wr(kA, {0x07, 0xFF}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x08, 0xFF}) == TLM_OK_RESPONSE);
        CHECK_EQ(rreg(0x07), intf0);
        CHECK_EQ(rreg(0x08), intcap0);
        // 无对应寄存器的地址（0Bh以上）：写被忽略，读为0（模型限制）；对0Bh–FFh指针都不影响已有寄存器
        CHECK(wr(kA, {0x0B, 0x55}) == TLM_OK_RESPONSE);
        CHECK_EQ(rreg(0x0B), 0);
        CHECK(wr(kA, {0x15, 0x55}) == TLM_OK_RESPONSE);  // MCP23017的IOCON地址之类，MCP23008无此寄存器
        CHECK_EQ(rreg(0x15), 0);
        CHECK_EQ(rreg(0x00), 0x3C);
        // 恢复默认值：顺序写入00h–04h，06h起清0
        CHECK(wr(kA, {0x00, 0xFF, 0, 0, 0, 0}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x06, 0}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x0A, 0}) == TLM_OK_RESPONSE);

        // 4. 字节模式（SEQOP=1）：指针不动，反复读写同一寄存器
        CHECK(wr(kA, {0x05, 0x20}) == TLM_OK_RESPONSE);  // IOCON.SEQOP=1
        CHECK_EQ(rreg(0x05), 0x20);
        CHECK(wr(kA, {0x01, 0xAA, 0xBB, 0xCC}) == TLM_OK_RESPONSE);  // 三个字节依次写入IPOL，最后为CC
        CHECK_EQ(rreg(0x01), 0xCC);
        CHECK_EQ(rreg(0x00), 0xFF);  // IODIR没被后续字节改动
        CHECK(wr(kA, {0x01}) == TLM_OK_RESPONSE);
        CHECK(rd(kA, rx, 4) == TLM_OK_RESPONSE);  // 连续读同一寄存器
        for (int i = 0; i < 4; ++i) CHECK_EQ(rx[i], 0xCC);
        CHECK_EQ(dut.pointer(), 0x01);
        CHECK(wr(kA, {0x05, 0x00}) == TLM_OK_RESPONSE);  // 回到顺序模式（指针在05h，写后进到06h）
        CHECK_EQ(dut.pointer(), 0x06);
        CHECK(wr(kA, {0x01, 0x00}) == TLM_OK_RESPONSE);

        // 5. GP7只出不进（gp7_output_only=true）：IODIR=7F时GP7为输出；GPIO.7读OLAT.7；GP7没有中断
        CHECK(wr(kA, {0x00, 0x7F, 0x00, 0x80, 0x00, 0x00}) == TLM_OK_RESPONSE);  // IODIR=7F，GPINTEN=80
        CHECK_EQ(rreg(0x09), 0x7F);   // 引脚全高；GP7输出位取OLAT.7=0
        CHECK(wr(kA, {0x0A, 0x80}) == TLM_OK_RESPONSE);
        CHECK_EQ(rreg(0x09), 0xFF);   // OLAT.7=1
        settle(t_out);
        CHECK_EQ(io_oe.read().to_uint(), 0x80);
        CHECK_EQ(io_out.read().to_uint(), 0x80);
        CHECK(wr(kA, {0x00, 0xFF}) == TLM_OK_RESPONSE);  // IODIR.7=1：驱动关闭，但GP7仍无输入通路
        CHECK_EQ(rreg(0x09), 0xFF);   // 读到OLAT.7，而不是外部电平
        set_in(0x7F);                 // 外部把GP7拉低：既不改GPIO.7，也不产生中断
        CHECK_EQ(rreg(0x09), 0xFF);
        settle(t_int);
        CHECK(int_out.read());
        CHECK_EQ(rreg(0x07), 0x00);
        set_in(0xFF);
        CHECK(wr(kA, {0x0A, 0x00}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x02, 0x00}) == TLM_OK_RESPONSE);

        // 6. 输出：GPIO写入即写OLAT；输出位驱动引脚，输入位取外部电平；读OLAT读锁存
        CHECK(wr(kA, {0x00, 0x0F}) == TLM_OK_RESPONSE);  // GP7:4输出
        CHECK(wr(kA, {0x0A, 0}) == TLM_OK_RESPONSE);
        settle(t_out);
        CHECK_EQ(io_out.read().to_uint(), 0);
        const sc_time t0 = sc_time_stamp();
        CHECK(wr(kA, {0x09, 0x5A}) == TLM_OK_RESPONSE);  // GPIO写入 → OLAT
        const sc_time ack = sc_time_stamp();
        if (timed) CHECK(ack - t0 == sc_time(270, SC_US));  // 9个SCL×3字节（地址、命令、数据）@100kHz
        CHECK_EQ(io_out.read().to_uint(), 0x00);  // 数据ACK后tGPOV内仍为旧值
        out_check(io_out, 0x00, 0x50);            // 输出位：5Ah & F0h = 50h
        CHECK_EQ(io_oe.read().to_uint(), 0xF0);
        CHECK_EQ(rreg(0x0A), 0x5A);  // OLAT读回写入值
        CHECK_EQ(rreg(0x09), 0x5F);  // GPIO：输入位取引脚（全高），输出位取OLAT
        set_in(0xFE);                // 输入位0拉低
        CHECK_EQ(rreg(0x09), 0x5E);
        set_in(0xFF);
        CHECK(wr(kA, {0x0A, 0}) == TLM_OK_RESPONSE);  // OLAT清0
        settle(t_out);
        CHECK_EQ(io_out.read().to_uint(), 0);
        // 输出到输入：IODIR改变使io_oe在tGPOV后改变
        CHECK(wr(kA, {0x0A, 0xFF}) == TLM_OK_RESPONSE);
        settle(t_out);
        CHECK_EQ(io_out.read().to_uint(), 0xF0);
        CHECK(wr(kA, {0x00, 0xFF}) == TLM_OK_RESPONSE);
        out_check(io_oe, 0xF0, 0x00);
        CHECK_EQ(io_out.read().to_uint(), 0x00);
        CHECK(wr(kA, {0x0A, 0x00}) == TLM_OK_RESPONSE);

        // 7. 引脚变化中断（INTCON=0）：INT低有效，tGPINT后生效；读GPIO或INTCAP清除
        CHECK(wr(kA, {0x05, 0x00}) == TLM_OK_RESPONSE);         // IOCON=0：INT低有效，推挽
        CHECK(wr(kA, {0x02, 0x01, 0x00, 0x00}) == TLM_OK_RESPONSE);  // GPINTEN=01，DEFVAL=0，INTCON=0
        settle(t_int);
        CHECK(int_out.read());
        // 事件1：GP0下降沿
        set_in(0xFE);
        edge_check(int_out, t_int, true, false);
        CHECK_EQ(rreg(0x07), 0x01);  // INTF
        // 事件2：GP0再变化，中断仍有效，INTCAP保持事件1的值
        set_in(0xFF);
        edge_check(int_out, t_int, false, false);
        CHECK_EQ(rreg(0x07), 0x01);
        CHECK_EQ(rreg(0x08), 0xFE & 0x7F);  // INTCAP：事件1时的引脚值；读INTCAP清除
        edge_check(int_out, t_int, false, true);
        CHECK_EQ(rreg(0x07), 0x00);
        // 读GPIO清除
        set_in(0xFE);
        edge_check(int_out, t_int, true, false);
        CHECK_EQ(rreg(0x09), 0xFE & 0x7F);
        edge_check(int_out, t_int, false, true);
        // 上升沿同样是变化：重新置位，INTCAP为上升沿时的值
        set_in(0xFF);
        edge_check(int_out, t_int, true, false);
        CHECK_EQ(rreg(0x08), 0xFF & 0x7F);
        edge_check(int_out, t_int, false, true);
        // 第二个引脚在中断未清除时变化：INTF反映，INTCAP不更新（p.16注）
        CHECK(wr(kA, {0x02, 0x03}) == TLM_OK_RESPONSE);  // GPINTEN=03
        set_in(0xFE);                                    // GP0下降
        edge_check(int_out, t_int, true, false);
        set_in(0xFC);                                    // GP1也下降
        wait(SC_ZERO_TIME);
        CHECK_EQ(rreg(0x07), 0x03);
        CHECK_EQ(rreg(0x08), 0xFE & 0x7F);                      // INTCAP仍为第一个事件
        edge_check(int_out, t_int, false, true);
        set_in(0xFF);
        CHECK_EQ(rreg(0x09), 0xFF & 0x7F);                      // 清除上升沿产生的中断
        wait(10, SC_US);
        CHECK(int_out.read());
        // 输出位的变化不产生中断：GP1改为输出后，外部改变其电平不触发
        CHECK(wr(kA, {0x00, 0xFD}) == TLM_OK_RESPONSE);  // IODIR：GP1为输出
        CHECK(wr(kA, {0x0A, 0x02}) == TLM_OK_RESPONSE);  // OLAT.1=1
        CHECK(wr(kA, {0x02, 0x02}) == TLM_OK_RESPONSE);  // 只使能GP1
        settle(t_out);
        CHECK_EQ(io_oe.read().to_uint() & 0x02, 0x02);
        set_in(0xFD);
        edge_check(int_out, t_int, true, true);
        set_in(0xFF);
        edge_check(int_out, t_int, true, true);
        CHECK(wr(kA, {0x00, 0xFF}) == TLM_OK_RESPONSE);  // 恢复输入
        CHECK(wr(kA, {0x0A, 0x00}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x02, 0x00}) == TLM_OK_RESPONSE);  // 关闭中断使能
        settle(t_int);
        CHECK(int_out.read());

        // 8. INTPOL、ODR
        CHECK(wr(kA, {0x02, 0x01}) == TLM_OK_RESPONSE);  // GPINTEN=01
        CHECK(wr(kA, {0x05, 0x02}) == TLM_OK_RESPONSE);  // INTPOL=1：高有效，无中断时为低
        edge_check(int_out, t_int, true, false);
        set_in(0xFE);
        edge_check(int_out, t_int, false, true);
        CHECK_EQ(rreg(0x09), 0xFE & 0x7F);
        edge_check(int_out, t_int, true, false);
        set_in(0xFF);
        edge_check(int_out, t_int, false, true);
        CHECK_EQ(rreg(0x08), 0xFF & 0x7F);
        edge_check(int_out, t_int, true, false);
        // ODR=1：开漏，有效时拉低，INTPOL被忽略
        CHECK(wr(kA, {0x05, 0x06}) == TLM_OK_RESPONSE);  // ODR=1，INTPOL=1
        edge_check(int_out, t_int, false, true);         // 无中断：释放，外部上拉为高
        set_in(0xFE);
        edge_check(int_out, t_int, true, false);         // 有效：拉低（INTPOL=1被忽略）
        CHECK_EQ(rreg(0x09), 0xFE & 0x7F);
        edge_check(int_out, t_int, false, true);
        set_in(0xFF);
        CHECK_EQ(rreg(0x09), 0xFF & 0x7F);
        CHECK_EQ(rreg(0x05), 0x06);
        CHECK(wr(kA, {0x05, 0x00}) == TLM_OK_RESPONSE);  // IOCON=0
        CHECK(wr(kA, {0x02, 0x00}) == TLM_OK_RESPONSE);
        settle(t_int);
        CHECK(int_out.read());

        // 9. 与DEFVAL比较（INTCON=1）：条件持续有效，读GPIO或INTCAP不清除
        CHECK(wr(kA, {0x03, 0x00}) == TLM_OK_RESPONSE);  // DEFVAL=00
        CHECK(wr(kA, {0x04, 0x02}) == TLM_OK_RESPONSE);  // INTCON bit1：与DEFVAL比较
        CHECK(wr(kA, {0x02, 0x02}) == TLM_OK_RESPONSE);  // GPINTEN bit1
        edge_check(int_out, t_int, true, false);         // 引脚为高，与DEFVAL=0不同：立即有效
        CHECK_EQ(rreg(0x07), 0x02);
        CHECK_EQ(rreg(0x08), 0xFF & 0x7F);                      // INTCAP：引脚值
        CHECK_EQ(rreg(0x09), 0xFF & 0x7F);                      // 读GPIO不清除
        CHECK(!int_out.read());
        set_in(0xFD);                                    // 引脚与DEFVAL相同：条件消失
        edge_check(int_out, t_int, false, true);
        CHECK_EQ(rreg(0x07), 0x00);
        CHECK(wr(kA, {0x03, 0x02}) == TLM_OK_RESPONSE);  // DEFVAL=02：bit1为低则不同
        edge_check(int_out, t_int, true, false);
        CHECK_EQ(rreg(0x08), 0xFD & 0x7F);                      // INTCAP：引脚为FDh
        CHECK(!int_out.read());                          // 读INTCAP不清除条件
        set_in(0xFF);                                    // 引脚恢复：与DEFVAL相同，撤销
        edge_check(int_out, t_int, false, true);
        CHECK(wr(kA, {0x04, 0x00}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x02, 0x00}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x03, 0x00}) == TLM_OK_RESPONSE);
        settle(t_int);
        CHECK(int_out.read());

        // 10. 极性反转（IPOL）：只影响GPIO读出
        CHECK(wr(kA, {0x01, 0x0F}) == TLM_OK_RESPONSE);  // IPOL=0F
        CHECK_EQ(rreg(0x09), 0xF0 & 0x7F);                      // FFh ^ 0Fh
        CHECK_EQ(rreg(0x01), 0x0F);
        // IPOL不影响中断比较（模型假设7）：IPOL=FF，GP1为高、DEFVAL.1=0，仍判为不同
        CHECK(wr(kA, {0x01, 0xFF, 0x02, 0x00, 0x02}) == TLM_OK_RESPONSE);  // IPOL=FF，GPINTEN=02，DEFVAL=00，INTCON=02
        settle(t_int);
        CHECK_EQ(rreg(0x07), 0x02);
        CHECK(!int_out.read());
        CHECK(wr(kA, {0x02, 0x00, 0x00, 0x00}) == TLM_OK_RESPONSE);  // GPINTEN、DEFVAL、INTCON清0
        settle(t_int);
        CHECK(int_out.read());
        CHECK(wr(kA, {0x01, 0x00}) == TLM_OK_RESPONSE);
        CHECK_EQ(rreg(0x09), 0xFF & 0x7F);

        // 11. 上拉与功耗（GPPU、IDD、IPU）：只在timed时检查
        CHECK(wr(kA, {0x06, 0x01}) == TLM_OK_RESPONSE);  // GPPU bit0
        CHECK_EQ(rreg(0x06), 0x01);
        if (timed) {
            set_in(0xFF);
            wait(1, SC_NS);
            double e0 = dut.energy_nj();
            sc_time tw = sc_time_stamp();
            wait(1, SC_MS);
            CHECK_NEAR(avg_mw(e0, tw), 5.5 * 1e-3, 1e-9);     // 待机：5.5V×1uA，没有拉低输入
            set_in(0xFE);                                // GP0拉低，上拉耗电+75uA
            wait(1, SC_NS);
            e0 = dut.energy_nj();
            tw = sc_time_stamp();
            wait(1, SC_MS);
            CHECK_NEAR(avg_mw(e0, tw), 5.5 * (1 + 75) * 1e-3, 1e-6);
            e0 = dut.energy_nj();
            tw = sc_time_stamp();
            for (int i = 0; i < 10; ++i) CHECK(wr(kA, {0x0A, uint8_t(i)}) == TLM_OK_RESPONSE);  // 连续10次总线访问
            CHECK_NEAR(avg_mw(e0, tw), 5.5 * (1000 + 75) * 1e-3, 1e-6);  // 总线活动：IDD+上拉
            set_in(0xFF);
            wait(1, SC_NS);
            e0 = dut.energy_nj();
            tw = sc_time_stamp();
            for (int i = 0; i < 10; ++i) CHECK(wr(kA, {0x0A, uint8_t(i)}) == TLM_OK_RESPONSE);
            CHECK_NEAR(avg_mw(e0, tw), 5.5 * 1000 * 1e-3, 1e-6);  // 总线活动，无上拉：5.5 mW
            // 输出位被拉低不耗上拉电流：GP0改为输出后，即使GPPU=1且外部为低也不计
            CHECK(wr(kA, {0x00, 0xFE}) == TLM_OK_RESPONSE);
            set_in(0xFE);
            wait(1, SC_NS);
            e0 = dut.energy_nj();
            tw = sc_time_stamp();
            wait(1, SC_MS);
            CHECK_NEAR(avg_mw(e0, tw), 5.5 * 1e-3, 1e-9);
            CHECK(wr(kA, {0x00, 0xFF}) == TLM_OK_RESPONSE);
            set_in(0xFF);
        }
        CHECK(wr(kA, {0x06, 0x00}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x0A, 0x00}) == TLM_OK_RESPONSE);

        // 12. RESET引脚：低时寄存器取复位值、引脚高阻、INT撤销、不应答
        CHECK(wr(kA, {0x00, 0x0F, 0xF0}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x0A, 0xA5}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x02, 0x01}) == TLM_OK_RESPONSE);
        CHECK(wr(kA, {0x05, 0x26}) == TLM_OK_RESPONSE);  // SEQOP、ODR、INTPOL
        settle(t_int);  // 等前面各次写入安排的INT刷新（t_int）全部过去，再制造新事件
        CHECK_EQ(io_oe.read().to_uint(), 0xF0);
        set_in(0xFE);                                    // 产生一个待处理的中断
        edge_check(int_out, t_int, true, false);
        reset_n.write(false);
        settle();
        CHECK_EQ(io_oe.read().to_uint(), 0);
        CHECK_EQ(io_out.read().to_uint(), 0);
        CHECK(int_out.read());
        CHECK(wr(kA, {0x00, 0x00}) == TLM_ADDRESS_ERROR_RESPONSE);  // 复位中不应答
        reset_n.write(true);
        settle();
        CHECK_EQ(rreg(0x00), 0xFF);
        CHECK_EQ(rreg(0x01), 0x00);
        CHECK_EQ(rreg(0x02), 0x00);
        CHECK_EQ(rreg(0x05), 0x00);
        CHECK_EQ(rreg(0x07), 0x00);
        CHECK_EQ(rreg(0x08), 0x00);
        CHECK_EQ(rreg(0x0A), 0x00);
        CHECK_EQ(io_oe.read().to_uint(), 0);
        CHECK(int_out.read());
        set_in(0xFF);

        // 13. 第二个器件：地址0x22（A2:A0=010），400 kHz，gp7_output_only=false，地址0x25不应答
        const sc_time u0 = sc_time_stamp();
        CHECK(wr2(kA2, {0x00, 0x5C}) == TLM_OK_RESPONSE);
        if (timed) CHECK(sc_time_stamp() - u0 == sc_time(67500, SC_NS));  // 27个SCL @400kHz = 67.5 us
        CHECK(wr2(kA, {0x00, 0xEE}) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(wr2(kA2, {0x00}) == TLM_OK_RESPONSE);
        CHECK(rd2(kA2, rx, 1) == TLM_OK_RESPONSE);
        CHECK_EQ(rx[0], 0x5C);
        settle(t_out);
        CHECK_EQ(oe2->read().to_uint(), 0xA3);  // IODIR=5C：输出位为~5C
        // GP7作输入（gp7_output_only=false）：读到外部电平，并能产生中断
        CHECK(wr2(kA2, {0x00, 0xFF, 0x00, 0x80}) == TLM_OK_RESPONSE);  // IODIR=FF，GPINTEN=80
        io_in2.write(0x7F);
        wait(SC_ZERO_TIME);
        edge_check(int_out2, t_int, true, false);
        CHECK_EQ(rreg2(0x07), 0x80);
        CHECK_EQ(rreg2(0x09), 0x7F);   // 读GPIO，GP7取外部电平；同时清除中断
        CHECK_EQ(rreg2(0x08), 0x7F);   // INTCAP：中断时的引脚值，清除后保持
        settle(t_int);
        CHECK(int_out2.read());
        CHECK(wr2(kA2, {0x02, 0x00}) == TLM_OK_RESPONSE);

        done = true;
        sc_stop();
    }
};

int sc_main(int argc, char* argv[]) {
    std::string config_file = "../json/mcp23008.json";
    bool timed = true;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) timed = false;
        else config_file = argv[i];
    }
    // 在配置副本上改参数：第一个器件A2:A0=101（0x25）；第二个器件A2:A0=010（0x22）、400 kHz、GP7可作输入；功能运行时关闭timing_enabled
    const std::string file1 = timed ? "mcp23008_test.json" : "mcp23008_untimed.json";
    const std::string file2 = timed ? "mcp23008_test2.json" : "mcp23008_untimed2.json";
    {
        std::ifstream in(config_file);
        nlohmann::json cfg = nlohmann::json::parse(in);
        if (!timed) cfg["timing_enabled"]["value"] = false;
        nlohmann::json c1 = cfg, c2 = cfg;
        c1["i2c_address_pins"]["value"] = 5;
        c2["i2c_address_pins"]["value"] = 2;
        c2["i2c_clock"]["value"] = 400000.0;
        c2["gp7_output_only"]["value"] = false;
        std::ofstream(file1) << c1.dump(4);
        std::ofstream(file2) << c2.dump(4);
    }

    sig8 io_in("io_in"), io_out("io_out"), io_oe("io_oe");
    sig8 io_in2("io_in2"), io_out2("io_out2"), io_oe2("io_oe2");
    sc_signal<bool> int_out("int_out"), reset_n("reset_n");
    sc_signal<bool> int_out2("int_out2"), reset_n2("reset_n2");
    MCP23008 dut("mcp23008", file1);
    MCP23008 dut2("mcp23008b", file2);
    dut.io_in(io_in);
    dut.io_out(io_out);
    dut.io_oe(io_oe);
    dut.int_out(int_out);
    dut.reset_n(reset_n);
    dut2.io_in(io_in2);
    dut2.io_out(io_out2);
    dut2.io_oe(io_oe2);
    dut2.int_out(int_out2);
    dut2.reset_n(reset_n2);
    io_in.write(0xFF);  // 内部上拉：未驱动的引脚为高
    io_in2.write(0xFF);
    reset_n.write(true);
    reset_n2.write(true);
    Host host("host", dut, dut2, io_in, io_out, io_oe, io_in2, int_out, int_out2, reset_n, timed);
    host.oe2 = &io_oe2;
    host.i2c.bind(dut.i2c);
    host.i2c2.bind(dut2.i2c);

    wave::SignalObserver wave_pins("wave_pins"); sc_start(sc_time(100, SC_SEC));  // 有限时间上限；run()结束时调用sc_stop
    if (!host.done) { ++failures; std::printf("FAIL host run did not finish\n"); }
    std::printf("%s (%s): %d checks, %d failures\n", failures ? "FAILED" : "PASSED",
                timed ? "timed" : "untimed", checks, failures);
    return failures ? 1 : 0;
}
