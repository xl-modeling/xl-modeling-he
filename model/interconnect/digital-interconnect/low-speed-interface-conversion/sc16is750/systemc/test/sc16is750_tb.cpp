#include "wave_observer.h"
// SC16IS750模型测试平台
// 主场景：上电与复位后的寄存器值、寄存器访问规则、波特率与帧格式时序、FIFO填充与排空、接收溢出、
// 触发级别与超时、IIR七级优先级、回环、自动CTS/RTS、软件流控与特殊字符、线路错误、间断、
// GPIO与调制解调器引脚、睡眠功耗、复位（硬件、软件、报文中途）、I2C时序。
// 用法：sc16is750 [config.json] [--untimed] [--spi]
//   --untimed：在配置副本中把timing_enabled改为false后运行，只检查功能
//   --spi：在配置副本中把spi_mode改为true后，运行SPI子集
// UART对端（UartPeer）模拟另一端的UART：向DUT发送字符，并记录DUT发出的字符及时刻。
#include "sc16is750.h"
#include "../../../../protocols/i2c.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <nlohmann/json.hpp>
#include <vector>

using namespace sc_core;
using namespace tlm;

static int failures = 0, checks = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failures; \
    std::printf("FAIL %s:%d %s @%s\n", __FILE__, __LINE__, #cond, sc_time_stamp().to_string().c_str()); } } while (0)
// 比较并打印实际值与期望值（十六进制），便于定位
#define CHECK_EQ(a, b) do { ++checks; const unsigned long long va_ = (unsigned long long)(a), vb_ = (unsigned long long)(b); \
    if (va_ != vb_) { ++failures; std::printf("FAIL %s:%d %s = 0x%llX, expected 0x%llX @%s\n", __FILE__, __LINE__, #a, va_, vb_, \
    sc_time_stamp().to_string().c_str()); } } while (0)

// 寄存器号（A3:A0），表10
namespace R {
const unsigned RHR = 0, THR = 0, IER = 1, IIR = 2, FCR = 2, LCR = 3, MCR = 4, LSR = 5, MSR = 6, SPR = 7, TCR = 6,
               TLR = 7, TXLVL = 8, RXLVL = 9, IODIR = 10, IOSTATE = 11, IOINTENA = 12, IOCONTROL = 14, EFCR = 15,
               DLL = 0, DLH = 1, EFR = 2, XON1 = 4, XON2 = 5, XOFF1 = 6, XOFF2 = 7;
}
const uint8_t NONE_FIFO = 0xC1;  // FIFO使能时无中断的IIR值（IIR[7:6]镜像FCR[0]），p.27
const uint8_t NONE_NOFIFO = 0x01;

// UART对端：向DUT的uart_rx发送字符（先等一帧时间），并记录DUT的uart_tx发出的字符
class UartPeer : public sc_module {
public:
    tlm_utils::simple_initiator_socket<UartPeer> out;   // 发往DUT的uart_rx
    tlm_utils::simple_target_socket<UartPeer> in;       // 接收DUT的uart_tx
    struct Rx { uint8_t c; bool brk; double bits; double baud; sc_time t; };  // 收到的字符、间断标志、帧位数、波特率、时刻
    std::vector<Rx> got;                                // DUT发出的字符
    tlm_response_status last = TLM_INCOMPLETE_RESPONSE; // 最近一次send的响应

    UartPeer(sc_module_name n) : sc_module(n), out("out"), in("in") { in.register_b_transport(this, &UartPeer::recv); }

    void recv(tlm_generic_payload& t, sc_time&) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", t);  // 记录DUT发出的字符
        auto* e = t.get_extension<SC16IS750::UartExtension>();
        got.push_back({*t.get_data_ptr(), e->break_condition, e->frame_bits, e->baud_hz, sc_time_stamp()});
        t.set_response_status(TLM_OK_RESPONSE);
    }
    void send(uint8_t c, sc_time ft, bool pe = false, bool fe = false, bool bi = false) {  // 先等一帧时间，再交给DUT
        wait(ft);
        SC16IS750::UartExtension* ext = new SC16IS750::UartExtension;  // 载荷持有，析构时释放
        ext->parity_error = pe;
        ext->framing_error = fe;
        ext->break_condition = bi;
        tlm_generic_payload t;
        sc_time d = SC_ZERO_TIME;
        uint8_t b = c;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_address(0);
        t.set_data_ptr(&b);
        t.set_data_length(1);
        t.set_streaming_width(1);
        t.set_byte_enable_ptr(nullptr);
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        t.set_extension(ext);
        wave::transport(std::string(this->name()) + ".out", out, t, d);
        last = t.get_response_status();
    }
};

class Host : public sc_module {
public:
    tlm_utils::simple_initiator_socket<Host> i2c;  // 接DUT的i2c
    tlm_utils::simple_initiator_socket<Host> spi;  // 接DUT的spi
    SC16IS750& dut;
    UartPeer& peer;
    sc_signal<bool, SC_MANY_WRITERS>& reset_sig;   // reset_n，由run与resetter两个进程驱动
    sc_signal<bool>& cts_sig;                      // cts_n
    sc_signal<bool>& irq_sig;                      // irq_n
    sc_signal<bool>& rts_sig;                      // rts_n
    sc_signal<sc_dt::sc_uint<8>>& gpio_in_sig;     // gpio_in
    sc_signal<sc_dt::sc_uint<8>>& gpio_out_sig;    // gpio_out
    sc_signal<sc_dt::sc_uint<8>>& gpio_oe_sig;     // gpio_oe
    bool timed, spi_only, finished = false;
    sc_event reset_req;                            // 通知resetter：reset_after后拉低复位reset_len
    sc_time reset_after, reset_len;
    uint8_t lcr_ = 0x1D;                           // 测试平台跟踪的LCR值

    SC_HAS_PROCESS(Host);
    Host(sc_module_name n, SC16IS750& d, UartPeer& p, sc_signal<bool, SC_MANY_WRITERS>& rst, sc_signal<bool>& cts,
         sc_signal<bool>& irq, sc_signal<bool>& rts, sc_signal<sc_dt::sc_uint<8>>& gin, sc_signal<sc_dt::sc_uint<8>>& gout,
         sc_signal<sc_dt::sc_uint<8>>& goe, bool t, bool s)
        : sc_module(n), i2c("i2c"), spi("spi"), dut(d), peer(p), reset_sig(rst), cts_sig(cts), irq_sig(irq), rts_sig(rts),
          gpio_in_sig(gin), gpio_out_sig(gout), gpio_oe_sig(goe), timed(t), spi_only(s) {
        SC_THREAD(run);
        SC_THREAD(resetter);
    }

    void resetter() {
        while (true) {
            wait(reset_req);
            wait(reset_after);
            reset_sig.write(false);
            wait(reset_len);
            reset_sig.write(true);
        }
    }

    // ---- I2C/SPI事务 ----
    tlm_response_status xfer(tlm_command cmd, std::vector<uint8_t>& b, SC16IS750::I2cReadExtension* ext = nullptr,
                             uint8_t addr = 0x48, interconnect::i2c::Extension* frame = nullptr) {
        tlm_generic_payload t;
        sc_time delay = SC_ZERO_TIME;
        t.set_command(cmd);
        t.set_address(addr);
        t.set_data_ptr(b.data());
        t.set_data_length(unsigned(b.size()));
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        if (ext) t.set_extension(new SC16IS750::I2cReadExtension(*ext));  // 载荷持有副本，析构时释放
        if (frame) t.set_extension(frame);
        wave::transport(std::string(this->name()) + ".i2c", i2c, t, delay);
        if (frame) t.clear_extension(frame);
        settle();  // 让收发线程在访问之间运行（untimed时也一样）
        return t.get_response_status();
    }
    tlm_response_status wst(unsigned reg, std::vector<uint8_t> v) {  // 写：子地址后依次写入同一寄存器
        v.insert(v.begin(), uint8_t(reg << 3));
        return xfer(TLM_WRITE_COMMAND, v);
    }
    void wr(unsigned reg, uint8_t v) { CHECK(wst(reg, {v}) == TLM_OK_RESPONSE); }
    void wrn(unsigned reg, const std::vector<uint8_t>& v) { CHECK(wst(reg, v) == TLM_OK_RESPONSE); }
    std::vector<uint8_t> rdn(unsigned reg, unsigned n) {  // 读：同一寄存器连续读n字节
        std::vector<uint8_t> b(n, 0);
        SC16IS750::I2cReadExtension e;
        e.subaddress = uint8_t(reg << 3);
        CHECK(xfer(TLM_READ_COMMAND, b, &e) == TLM_OK_RESPONSE);
        return b;
    }
    uint8_t rd(unsigned reg) { return rdn(reg, 1)[0]; }
    void set_lcr(uint8_t v) { wr(R::LCR, v); lcr_ = v; }
    void set_div(unsigned d) {  // 设置除数：DLAB期间保持字符格式位（LCR[5:0]），只置LCR[7]
        wr(R::LCR, uint8_t(0x80 | lcr_));
        wr(R::DLL, uint8_t(d & 0xFF));
        wr(R::DLH, uint8_t(d >> 8));
        wr(R::LCR, lcr_);
    }
    void set_efr(uint8_t v) {  // 通过LCR=0xBF访问EFR
        wr(R::LCR, 0xBF);
        wr(R::EFR, v);
        wr(R::LCR, lcr_);
    }
    tlm_response_status spi_xfer(std::vector<uint8_t>& b, double sclk, std::vector<uint8_t>& miso,
                                 bool wire_time_elapsed = false) {
        SC16IS750::SpiExtension* ext = new SC16IS750::SpiExtension;  // 载荷持有，析构时释放
        ext->sclk_hz = sclk;
        ext->wire_time_elapsed = wire_time_elapsed;
        tlm_generic_payload t;
        sc_time delay = SC_ZERO_TIME;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_address(1);  // CS0 is selected.
        t.set_data_ptr(b.data());
        t.set_data_length(unsigned(b.size()));
        t.set_streaming_width(unsigned(b.size()));
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        t.set_extension(ext);
        wave::transport(std::string(this->name()) + ".spi", spi, t, delay);
        miso = ext->miso;
        return t.get_response_status();
    }

    void settle() { wait(SC_ZERO_TIME); wait(SC_ZERO_TIME); }  // 引脚经SC_METHOD在delta周期后更新
    void wait_frames(double n) {                                 // n个字符帧（untimed时只让出时间片）
        wait(sc_time(n * dut.frame_time().to_seconds(), SC_SEC));
        settle();
    }

    void run() {
        settle();
        wait(sc_time(10, SC_US));  // 上电后3 µs才应答，此后再访问
        if (spi_only) {
            spi_tests();
            finish();
            return;
        }

        // 0. 外部可读信息
        CHECK(dut.get_name() == "sc16is750" && dut.get_version() == 0.1);
        CHECK(std::fabs(dut.get_latency() - 500.0) < 1e-9 && dut.get_area() == 52.14 && dut.get_power() == 19.8);
        CHECK(dut.address() == 0x48);
        std::printf("INFO name=%s version=%.1f latency=%.1f ns area=%.2f mm2 power=%.1f mW address=0x%02X\n",
                    dut.get_name().c_str(), dut.get_version(), dut.get_latency(), dut.get_area(), dut.get_power(),
                    unsigned(dut.address()));

        // 1. 上电复位值（表4、表5）
        CHECK(rd(R::IER) == 0x00);
        CHECK(rd(R::IIR) == NONE_NOFIFO);
        CHECK(rd(R::LCR) == 0x1D);
        CHECK(rd(R::MCR) == 0x00);
        CHECK(rd(R::LSR) == 0x60);
        CHECK(rd(R::MSR) == 0x00);
        CHECK(rd(R::SPR) == 0x00);
        CHECK(rd(R::TXLVL) == 0x40);
        CHECK(rd(R::RXLVL) == 0x00);
        CHECK(rd(R::IODIR) == 0x00);
        CHECK(rd(R::IOSTATE) == 0xFF);      // 输入引脚由外部上拉为高
        CHECK(rd(R::IOINTENA) == 0x00);
        CHECK(rd(R::IOCONTROL) == 0x00);
        CHECK(rd(R::EFCR) == 0x00);
        set_lcr(0x80);
        CHECK(rd(R::DLL) == 0x00 && rd(R::DLH) == 0x00);
        set_lcr(0xBF);
        CHECK(rd(R::EFR) == 0x00);
        set_lcr(0x1D);
        CHECK(irq_sig.read() && rts_sig.read() && gpio_oe_sig.read().to_uint() == 0);  // IRQ、RTS上电为高，GPIO为输入

        // 2. 寄存器访问规则：EFR[4]=0时IER[7:4]、MCR[7:5]/[2]、FCR[5:4]不可写（p.21–22、p.25–28）
        wr(R::IER, 0xF5);
        CHECK(rd(R::IER) == 0x05);
        wr(R::MCR, 0xE6);
        CHECK(rd(R::MCR) == 0x02);
        wr(R::FCR, 0x31);  // FIFO使能；FCR[5:4]不可写，TX触发级别仍为默认8
        CHECK(rd(R::IIR) == NONE_FIFO);
        wr(R::FCR, 0x00);
        CHECK(rd(R::IIR) == NONE_NOFIFO);
        wr(R::LCR, 0xBF);  // 增强寄存器只在LCR=0xBF时可访问，p.21脚注5
        wr(R::EFR, 0x10);  // EFR[4]=1：增强寄存器使能
        CHECK(rd(R::EFR) == 0x10);
        wr(R::XON1, 0x11);
        wr(R::XON2, 0x21);
        wr(R::XOFF1, 0x13);
        wr(R::XOFF2, 0x7E);
        CHECK(rd(R::XON1) == 0x11 && rd(R::XON2) == 0x21 && rd(R::XOFF1) == 0x13 && rd(R::XOFF2) == 0x7E);
        set_lcr(0x03);
        wr(R::IER, 0xF0);
        CHECK(rd(R::IER) == 0xF0);
        wr(R::IER, 0x00);
        wr(R::MCR, 0x02);
        CHECK(rd(R::MCR) == 0x02);
        wr(R::MCR, 0x00);

        // 3. 波特率与帧时序（p.18、p.23–24）
        set_div(1);
        CHECK(dut.baud_rate() == 115200.0);
        wr(R::MCR, 0x80);  // MCR[7]：预分频4
        CHECK(dut.baud_rate() == 28800.0);
        wr(R::MCR, 0x00);
        CHECK(dut.baud_rate() == 115200.0);
        if (timed) CHECK(dut.frame_time() == sc_time(10.0 / 115200, SC_SEC));
        peer.got.clear();
        wr(R::THR, 0x55);
        const sc_time t0 = sc_time_stamp();
        wait_frames(1.5);
        CHECK(peer.got.size() == 1 && peer.got[0].c == 0x55 && !peer.got[0].brk);
        if (timed && peer.got.size() == 1) CHECK(std::fabs((peer.got[0].t - t0).to_seconds() - 10.0 / 115200) < 1e-9);
        if (timed && peer.got.size() == 1) CHECK(std::fabs(peer.got[0].baud - 115200.0) < 1e-6);
        // 预分频：28800波特，10位帧
        wr(R::MCR, 0x80);
        peer.got.clear();
        wr(R::THR, 0x66);
        const sc_time t1 = sc_time_stamp();
        wait_frames(1.5);
        CHECK(peer.got.size() == 1 && peer.got[0].c == 0x66);
        if (timed && peer.got.size() == 1) CHECK(std::fabs((peer.got[0].t - t1).to_seconds() - 10.0 / 28800) < 1e-9);
        wr(R::MCR, 0x00);
        // 格式：0x1B为偶校验+8位，11位帧；0x04为5位+1.5停止，7.5位帧
        set_lcr(0x1B);
        if (timed) CHECK(dut.frame_time() == sc_time(11.0 / 115200, SC_SEC));
        set_lcr(0x04);
        if (timed) CHECK(dut.frame_time() == sc_time(7.5 / 115200, SC_SEC));
        set_lcr(0x03);
        // 5位字长：只发送与接收低5位（p.13、表15）
        set_lcr(0x00);
        peer.got.clear();
        wr(R::THR, 0xFF);
        wait_frames(1.5);
        CHECK(peer.got.size() == 1 && peer.got[0].c == 0x1F);
        peer.send(0xFF, dut.frame_time());
        CHECK_EQ(rd(R::RHR), 0x1F);
        set_lcr(0x03);
        set_div(12);
        CHECK(dut.baud_rate() == 9600.0);
        set_div(1);
        // 除数为0：UART不工作，发送被阻塞，接收被拒绝（p.18）
        set_div(0);
        CHECK(dut.baud_rate() == 0.0 && dut.frame_time() == SC_ZERO_TIME);
        wr(R::FCR, 0x00);  // FIFO禁用：1字节THR
        peer.got.clear();
        wr(R::THR, 0x77);
        wait_frames(3);
        CHECK(peer.got.empty() && dut.tx_level() == 1);
        peer.send(0x41, dut.frame_time());
        CHECK(peer.last == TLM_GENERIC_ERROR_RESPONSE && dut.rx_level() == 0);
        set_div(1);
        wait_frames(1.5);
        CHECK(peer.got.size() == 1 && peer.got[0].c == 0x77);

        // 4. FIFO：填充、满后丢弃、排空（p.22）
        set_div(0);
        wr(R::FCR, 0x07);  // FIFO使能并清空RX/TX
        CHECK(rd(R::TXLVL) == 0x40 && rd(R::RXLVL) == 0x00);
        peer.got.clear();
        for (unsigned i = 0; i < 64; ++i) wr(R::THR, uint8_t(0x40 + i));
        CHECK(rd(R::TXLVL) == 0x00 && (rd(R::LSR) & 0x20) == 0);
        wr(R::THR, 0xEE);  // 第65个字节：THR满，丢弃
        CHECK(rd(R::TXLVL) == 0x00 && dut.tx_level() == 64);
        set_div(1);
        wait_frames(70);
        CHECK(peer.got.size() == 64);
        bool fifo_ok = peer.got.size() == 64;
        for (unsigned i = 0; fifo_ok && i < 64; ++i) fifo_ok = peer.got[i].c == 0x40 + i;
        CHECK(fifo_ok);
        CHECK(rd(R::LSR) == 0x60 && rd(R::TXLVL) == 0x40);

        // 5. 接收FIFO：64字节，第65字节溢出（LSR[1]），读LSR清除溢出
        peer.got.clear();
        for (unsigned i = 0; i < 64; ++i) peer.send(uint8_t(i), dut.frame_time());
        CHECK(peer.last == TLM_OK_RESPONSE && rd(R::RXLVL) == 64);
        peer.send(0x99, dut.frame_time());
        CHECK(peer.last == TLM_OK_RESPONSE);
        CHECK(rd(R::LSR) == 0x63);      // DR、OE，THR与TSR空
        CHECK(rd(R::LSR) == 0x61);      // 溢出已清除
        CHECK(rd(R::RXLVL) == 64);
        std::vector<uint8_t> rx = rdn(R::RHR, 64);
        bool rx_ok = true;
        for (unsigned i = 0; i < 64; ++i) rx_ok = rx_ok && rx[i] == i;
        CHECK(rx_ok);                    // 溢出的0x99未入FIFO
        CHECK(rd(R::LSR) == 0x60 && rd(R::RXLVL) == 0);

        // 6. 接收触发级别与RX超时（p.16、p.18、p.22、p.29）
        wr(R::IER, 0x01);
        wr(R::FCR, 0x47);  // 触发级别16（FCR[7:6]=01）
        for (unsigned i = 0; i < 15; ++i) peer.send(uint8_t(0x30 + i), dut.frame_time());
        CHECK(rd(R::IIR) == NONE_FIFO);  // 15字符未达16
        if (timed) {
            wait_frames(5);             // 4字符时间后超时，p.18
            CHECK(rd(R::IIR) == 0xCC);
        }
        CHECK(rd(R::RHR) == 0x30);      // 读RHR清除超时
        CHECK(rd(R::IIR) == NONE_FIFO);
        peer.send(0x3F, dut.frame_time());
        peer.send(0x40, dut.frame_time());
        CHECK(rd(R::RXLVL) == 16 && rd(R::IIR) == 0xC4);  // RHR中断，p.16
        rx = rdn(R::RHR, 16);
        rx_ok = true;
        for (unsigned i = 0; i < 16; ++i) rx_ok = rx_ok && rx[i] == 0x31 + i;
        CHECK(rx_ok && rd(R::IIR) == NONE_FIFO);
        // TLR覆盖FCR：TLR[7:4]=2即8字符（p.29）
        wr(R::MCR, 0x04);  // TCR/TLR使能：需EFR[4]=1
        wr(R::TLR, 0x20);
        for (unsigned i = 0; i < 7; ++i) peer.send(uint8_t(0x50 + i), dut.frame_time());
        CHECK(rd(R::IIR) == NONE_FIFO);
        peer.send(0x57, dut.frame_time());
        CHECK(rd(R::IIR) == 0xC4);
        rdn(R::RHR, 8);
        wr(R::TLR, 0x00);
        wr(R::MCR, 0x00);
        CHECK(rd(R::IIR) == NONE_FIFO);
        wr(R::IER, 0x00);

        // 6b. FCR[7:6]=10为56字符触发，11为60字符触发（表11）
        wr(R::IER, 0x01);
        wr(R::FCR, 0x87);
        for (unsigned i = 0; i < 55; ++i) peer.send(uint8_t(i), dut.frame_time());
        CHECK_EQ(rd(R::IIR), NONE_FIFO);  // 55字符未达56
        peer.send(0x55, dut.frame_time());
        CHECK_EQ(rd(R::IIR), 0xC4);       // 第56字符达到触发级别
        rdn(R::RHR, 56);
        wr(R::FCR, 0xC7);
        for (unsigned i = 0; i < 59; ++i) peer.send(uint8_t(i), dut.frame_time());
        CHECK_EQ(rd(R::IIR), NONE_FIFO);  // 59字符未达60
        peer.send(0x66, dut.frame_time());
        CHECK_EQ(rd(R::IIR), 0xC4);       // 第60字符达到触发级别
        rdn(R::RHR, 60);
        wr(R::FCR, 0x07);
        wr(R::IER, 0x00);

        // 7. 发送触发级别（TX空位，默认8；p.16、p.22）：空位降到7以下后再回到8才产生中断
        wr(R::IER, 0x02);
        wr(R::FCR, 0x07);
        set_div(0);
        for (unsigned i = 0; i < 57; ++i) wr(R::THR, uint8_t(0xA0 + i));
        CHECK(dut.tx_level() == 57 && rd(R::IIR) == NONE_FIFO);
        peer.got.clear();
        set_div(1);
        settle();
        CHECK(rd(R::IIR) == 0xC2);      // 空位回到8，THR中断，p.16
        wait_frames(60);
        CHECK(peer.got.size() == 57);
        CHECK(rd(R::IIR) == 0xC2);      // 未写THR前中断保持

        // 7b. RHR与THR同时挂起：RHR优先（表21）；取空RHR后THR仍挂起
        wr(R::IER, 0x03);
        CHECK_EQ(rd(R::IIR), 0xC2);
        for (unsigned i = 0; i < 8; ++i) peer.send(uint8_t(0x70 + i), dut.frame_time());
        CHECK_EQ(rd(R::IIR), 0xC4);
        rdn(R::RHR, 8);
        CHECK_EQ(rd(R::IIR), 0xC2);
        wr(R::IER, 0x00);

        // 8. IIR优先级
        set_lcr(0x0B);                  // 奇偶校验使能，用于注入校验错误
        wr(R::IER, 0x0F);
        CHECK(rd(R::IIR) == 0xC2);      // 仅THR
        cts_sig.write(false);           // CTS有效：ΔCTS，但THR优先
        settle();
        CHECK(rd(R::IIR) == 0xC2);
        peer.got.clear();
        for (unsigned i = 0; i < 8; ++i) peer.send(uint8_t(0x60 + i), dut.frame_time(), i == 2);  // 第3字节校验错误
        CHECK(rd(R::IIR) == 0xC6);      // LS最高
        CHECK(rd(R::LSR) == 0xE1);      // 错误位在FIFO中，队首无错误
        rdn(R::RHR, 2);
        CHECK(rd(R::LSR) == 0xE5);      // 队首为校验错误字节
        CHECK(rd(R::IIR) == 0xC6);
        CHECK(rd(R::RHR) == 0x62);      // 出队后LS清除
        CHECK(rd(R::IIR) == 0xC2);      // RHR低于触发级别，THR仍挂起
        rdn(R::RHR, 5);
        CHECK(rd(R::IIR) == 0xC2);
        wr(R::THR, 0x21);               // 清THR挂起，MS显示
        CHECK(rd(R::IIR) == 0xC0);
        CHECK(rd(R::MSR) == 0x11);      // CTS有效，ΔCTS，读后清除
        CHECK(rd(R::IIR) == NONE_FIFO);
        cts_sig.write(true);
        settle();
        CHECK(rd(R::MSR) == 0x01);
        wait_frames(2);
        peer.got.clear();
        // IO中断（优先级5）、Xoff（6）、CTS/RTS（7）各自单独验证
        wr(R::IER, 0x00);
        set_efr(0x1A);                  // EFR[4]使能IER[7:4]；软件流控Xon1/Xoff1
        wr(R::IER, 0x20);
        peer.send(0x13, dut.frame_time());
        CHECK(rd(R::IIR) == 0xD0);      // Xoff中断（6），字符不入FIFO
        CHECK(rd(R::RXLVL) == 0);
        peer.send(0x11, dut.frame_time());
        CHECK(rd(R::IIR) == NONE_FIFO); // Xon清除Xoff中断
        wr(R::IER, 0x80);
        cts_sig.write(false);
        settle();
        CHECK(rd(R::IIR) == NONE_FIFO); // CTS变为有效，无CTS中断
        cts_sig.write(true);
        settle();
        CHECK(rd(R::IIR) == 0xE0);      // CTS由有效变无效（7）
        CHECK(rd(R::MSR) == 0x01);      // 读MSR清除
        CHECK(rd(R::IIR) == NONE_FIFO);
        wr(R::IER, 0x40);
        wr(R::MCR, 0x02);               // RTS有效
        settle();
        CHECK(rd(R::IIR) == NONE_FIFO);
        wr(R::MCR, 0x00);               // RTS无效：RTS中断（7）
        settle();
        CHECK(rd(R::IIR) == 0xE0);
        rd(R::MSR);
        wr(R::IER, 0x00);
        wr(R::IOCONTROL, 0x00);
        gpio_in_sig.write(0xFF);
        settle();
        wr(R::IODIR, 0x00);
        wr(R::IOINTENA, 0x01);
        gpio_in_sig.write(0xFE);        // GPIO0变化：IO中断（5）
        settle();
        CHECK(rd(R::IIR) == 0xF0);
        CHECK(rd(R::IOSTATE) == 0xFE);  // 读IOState清除中断
        CHECK(rd(R::IIR) == NONE_FIFO);
        gpio_in_sig.write(0xFF);        // 回到初始电平前，与上次读取不同，仍有中断
        settle();
        CHECK(rd(R::IIR) == 0xF0);
        CHECK(rd(R::IOSTATE) == 0xFF);
        CHECK(rd(R::IIR) == NONE_FIFO);
        // 锁存模式（IOCONTROL[0]=1）：变化瞬间的电平被保存，回到初始电平后仍保持
        wr(R::IOINTENA, 0x04);
        wr(R::IOCONTROL, 0x01);
        gpio_in_sig.write(0xFB);
        settle();
        gpio_in_sig.write(0xFF);
        settle();
        CHECK(rd(R::IIR) == 0xF0);
        CHECK_EQ(rd(R::IOSTATE), 0xFB);
        CHECK(rd(R::IIR) == NONE_FIFO && rd(R::IOSTATE) == 0xFF);
        wr(R::IOCONTROL, 0x00);
        wr(R::IOINTENA, 0x00);
        set_lcr(0x03);
        wr(R::IER, 0x00);

        // 9. 回环（MCR[4]）：TX不驱动引脚，字符回到RX；MCR[1:0]回到MSR[4:5]（p.25–26）
        wr(R::MCR, 0x10);
        peer.got.clear();
        wr(R::THR, 0x5A);
        wait_frames(1.5);
        CHECK(peer.got.empty());
        CHECK((rd(R::LSR) & 0x01) != 0);
        CHECK(rd(R::RHR) == 0x5A);
        wr(R::MCR, 0x13);
        CHECK(rd(R::MSR) == 0x33);     // 回环：CTS=MCR[1]，DSR=MCR[0]，ΔCTS、ΔDSR
        CHECK(rd(R::MSR) == 0x30);
        wr(R::MCR, 0x00);

        // 10. 自动CTS（EFR[7]，p.11）：CTS无效时不开始发送
        set_efr(0x80);
        cts_sig.write(true);
        settle();
        peer.got.clear();
        wr(R::THR, 0x31);
        wait_frames(3);
        CHECK(peer.got.empty() && rd(R::TXLVL) == 63);
        cts_sig.write(false);
        wait_frames(1.5);
        CHECK(peer.got.size() == 1 && peer.got[0].c == 0x31);
        cts_sig.write(true);
        wr(R::THR, 0x32);
        wait_frames(3);
        CHECK(peer.got.size() == 1);
        cts_sig.write(false);
        wait_frames(1.5);
        CHECK(peer.got.size() == 2 && peer.got[1].c == 0x32);
        set_efr(0x00);
        cts_sig.write(true);            // 恢复CTS无效（测试10结束时仍为有效）
        settle();
        rd(R::MSR);                     // 读MSR清除ΔCTS

        // 11. 软件流控（EFR[3:0]、Xoff/Xon、TCR级别，p.12–13）
        set_efr(0x1A);                  // 收发都用Xon1/Xoff1
        peer.got.clear();
        peer.send(0x13, dut.frame_time());  // 对端Xoff：DUT停止发送
        wr(R::THR, 0x41);
        wait_frames(3);
        CHECK(peer.got.empty());
        CHECK(rd(R::RXLVL) == 0);       // 流控字符不入FIFO
        peer.send(0x11, dut.frame_time());  // Xon：恢复
        wait_frames(1.5);
        CHECK(peer.got.size() == 1 && peer.got[0].c == 0x41);
        // DUT作为接收方：TCR停止级别16、恢复级别8
        peer.got.clear();
        wr(R::MCR, 0x04);
        wr(R::TCR, 0x24);
        for (unsigned i = 0; i < 16; ++i) peer.send(uint8_t(0x30 + i), dut.frame_time());
        wait_frames(1.5);
        CHECK(peer.got.size() == 1 && peer.got[0].c == 0x13);   // 发出Xoff1
        rdn(R::RHR, 8);                  // 降到恢复级别
        wait_frames(1.5);
        CHECK(peer.got.size() == 2 && peer.got[1].c == 0x11);   // 发出Xon1
        rdn(R::RHR, 8);
        wr(R::TCR, 0x00);
        wr(R::MCR, 0x00);
        // 特殊字符（EFR[5]）：等于XOFF2的字符入FIFO并置中断，读IIR清除（p.13、p.16）
        set_lcr(0xBF);
        wr(R::EFR, 0x30);
        wr(R::XOFF2, 0x7E);
        set_lcr(0x03);
        wr(R::IER, 0x20);
        peer.send(0x7E, dut.frame_time());
        CHECK(rd(R::IIR) == 0xD0);
        CHECK(rd(R::IIR) == NONE_FIFO);
        CHECK(rd(R::RXLVL) == 1 && rd(R::RHR) == 0x7E);
        wr(R::IER, 0x00);
        // Xon Any（MCR[5]）：Xoff后收到任意字符即恢复，该字符入FIFO（p.13、p.25）
        set_efr(0x1A);
        wr(R::MCR, 0x20);
        peer.got.clear();
        peer.send(0x13, dut.frame_time());
        wr(R::THR, 0x42);
        wait_frames(3);
        CHECK(peer.got.empty());
        peer.send(0x55, dut.frame_time());
        wait_frames(1.5);
        CHECK(peer.got.size() == 1 && peer.got[0].c == 0x42);
        CHECK(rd(R::RXLVL) == 1 && rd(R::RHR) == 0x55);
        wr(R::MCR, 0x00);
        set_efr(0x00);

        // 12. 线路错误（p.24–25）：FE、BI；校验错误仅在LCR[3]=1时有效
        set_lcr(0x03);
        peer.send(0x41, dut.frame_time(), false, true, false);
        peer.send(0x00, dut.frame_time(), false, false, true);
        CHECK(rd(R::LSR) == 0xE9);      // 队首FE
        CHECK(rd(R::RHR) == 0x41);
        CHECK(rd(R::LSR) == 0xF1);      // 队首BI
        CHECK(rd(R::RHR) == 0x00);
        CHECK(rd(R::LSR) == 0x60);
        peer.send(0x42, dut.frame_time(), true, false, false);   // LCR[3]=0：校验错误不计
        CHECK(rd(R::LSR) == 0x61);
        CHECK(rd(R::RHR) == 0x42 && rd(R::LSR) == 0x60);

        // 13. 间断（LCR[6]）：发出间断字符（数据0x00，间断标志）
        peer.got.clear();
        wr(R::LCR, 0x43);
        wait_frames(1.5);
        CHECK(peer.got.size() == 1 && peer.got[0].c == 0x00 && peer.got[0].brk);
        set_lcr(0x03);

        // 14. EFCR：RX禁用时拒收，TX禁用时不发送（p.31–32）
        wr(R::EFCR, 0x02);
        peer.send(0x43, dut.frame_time());
        CHECK(peer.last == TLM_GENERIC_ERROR_RESPONSE && rd(R::RXLVL) == 0);
        wr(R::EFCR, 0x04);
        peer.got.clear();
        wr(R::THR, 0x44);
        wait_frames(2);
        CHECK(peer.got.empty());
        wr(R::EFCR, 0x00);
        wait_frames(1.5);
        CHECK(peer.got.size() == 1 && peer.got[0].c == 0x44);

        // 15. GPIO输出（非调制解调器模式，p.30）
        wr(R::IOCONTROL, 0x00);
        gpio_in_sig.write(0xFA);
        settle();
        wr(R::IODIR, 0x0F);
        wr(R::IOSTATE, 0x05);
        settle();
        CHECK(gpio_oe_sig.read().to_uint() == 0x0F);
        CHECK((gpio_out_sig.read().to_uint() & 0x0F) == 0x05);
        CHECK(rd(R::IOSTATE) == 0xF5);  // 输出位为锁存值0101，输入位为外部电平1111
        CHECK(rd(R::IODIR) == 0x0F);
        wr(R::IODIR, 0x00);
        settle();
        CHECK(gpio_oe_sig.read().to_uint() == 0x00);

        // 16. 调制解调器引脚（IOControl[1]=1）：DSR、CD输入经MSR；DTR由MCR[0]控制（p.26、p.31）
        gpio_in_sig.write(0xFF);
        settle();
        wr(R::IOCONTROL, 0x02);
        gpio_in_sig.write(0xEF);        // DSR低：有效
        settle();
        CHECK_EQ(rd(R::MSR), 0x22);     // DSR有效+ΔDSR
        CHECK_EQ(rd(R::MSR), 0x20);
        wr(R::MCR, 0x01);               // DTR有效：GPIO5低
        settle();
        CHECK((gpio_oe_sig.read().to_uint() & 0x20) != 0 && (gpio_out_sig.read().to_uint() & 0x20) == 0);
        wr(R::MCR, 0x00);
        settle();
        CHECK((gpio_out_sig.read().to_uint() & 0x20) != 0);
        wr(R::IER, 0x08);
        gpio_in_sig.write(0xFF);        // DSR无效：ΔDSR触发MS中断（4）
        settle();
        CHECK(rd(R::IIR) == 0xC0);
        CHECK_EQ(rd(R::MSR), 0x02);
        CHECK(rd(R::IIR) == NONE_FIFO);
        gpio_in_sig.write(0xBF);        // CD有效
        settle();
        CHECK_EQ(rd(R::MSR), 0x88);
        gpio_in_sig.write(0xFF);
        settle();
        CHECK_EQ(rd(R::MSR), 0x08);
        CHECK_EQ(rd(R::MSR), 0x00);
        gpio_in_sig.write(0x7F);        // RI有效（低）：MSR[6]=1，ΔRI不产生（只在低→高时产生，p.26）
        settle();
        CHECK_EQ(rd(R::MSR), 0x40);
        gpio_in_sig.write(0xFF);        // RI无效（高）：ΔRI产生
        settle();
        CHECK_EQ(rd(R::MSR), 0x04);
        CHECK_EQ(rd(R::MSR), 0x00);
        wr(R::IER, 0x00);
        wr(R::IOCONTROL, 0x00);
        gpio_in_sig.write(0xFF);
        settle();

        // 17. 睡眠（EFR[4]与IER[4]，p.17–18、表36）
        CHECK(rd(R::IIR) == NONE_FIFO);
        set_efr(0x10);
        wr(R::IER, 0x10);
        CHECK(dut.sleeping());
        if (timed) {
            const double e0 = dut.energy_nj();
            wait(sc_time(1, SC_MS));
            const double e_sleep = dut.energy_nj() - e0;
            CHECK(std::fabs(e_sleep - 99.0) < 0.5);  // 3.3 V x 30 uA x 1 ms = 99 nJ（最大值）
            std::printf("METRIC sleep_1ms_nJ %.3f\n", e_sleep);
        }
        wr(R::IER, 0x00);
        CHECK(!dut.sleeping());
        if (timed) {
            const double e0 = dut.energy_nj();
            wait(sc_time(1, SC_MS));
            const double e_oper = dut.energy_nj() - e0;
            CHECK(std::fabs(e_oper - 19800.0) < 1.0);  // 3.3 V x 6 mA x 1 ms = 19800 nJ（最大值）
            std::printf("METRIC oper_1ms_nJ %.3f\n", e_oper);
        }
        set_efr(0x00);

        // 18. 硬件复位：先把寄存器改为非复位值，复位后检查复位值，DLL/DLH/SPR/XON保持（表4、表5）
        set_div(0x010C);
        wr(R::SPR, 0x5A);
        set_efr(0x10);
        wr(R::LCR, 0xBF);
        wr(R::XON1, 0x1A);
        set_lcr(0x03);
        wr(R::MCR, 0x06);
        wr(R::TLR, 0x22);
        wr(R::TCR, 0x42);
        wr(R::MCR, 0x02);
        set_lcr(0x1B);
        wr(R::IER, 0x0F);
        wr(R::FCR, 0x07);
        wr(R::IODIR, 0x0F);
        wr(R::IOINTENA, 0x0F);
        wr(R::IOCONTROL, 0x01);
        wr(R::EFCR, 0x02);
        wr(R::IOSTATE, 0x05);
        gpio_in_sig.write(0xFF);
        settle();
        reset_sig.write(false);
        wait(sc_time(2, SC_US));
        settle();
        CHECK(wst(R::IER, {0x00}) == TLM_ADDRESS_ERROR_RESPONSE);  // 复位为低：不应答
        wait(sc_time(3, SC_US));
        reset_sig.write(true);
        wait(sc_time(2, SC_US));        // 释放后td15内（1.085 µs）已可应答
        CHECK(rd(R::IER) == 0x00);
        CHECK(rd(R::IIR) == NONE_NOFIFO);
        CHECK(rd(R::LCR) == 0x1D);
        CHECK(rd(R::MCR) == 0x00);
        CHECK(rd(R::LSR) == 0x60);
        CHECK(rd(R::MSR) == 0x00);
        CHECK(rd(R::SPR) == 0x5A);      // SPR不复位
        CHECK(rd(R::TXLVL) == 0x40 && rd(R::RXLVL) == 0x00);
        CHECK(rd(R::IODIR) == 0x00 && rd(R::IOINTENA) == 0x00 && rd(R::IOCONTROL) == 0x00 && rd(R::EFCR) == 0x00);
        CHECK(rd(R::IOSTATE) == 0xFF);  // 复位后GPIO为输入
        set_lcr(0x80);
        CHECK(rd(R::DLL) == 0x0C && rd(R::DLH) == 0x01);  // 除数不复位
        set_lcr(0xBF);
        CHECK(rd(R::EFR) == 0x00);
        CHECK(rd(R::XON1) == 0x1A);     // XON1不复位
        set_lcr(0x1D);
        CHECK(irq_sig.read() && rts_sig.read() && gpio_oe_sig.read().to_uint() == 0);
        CHECK(dut.tx_level() == 0 && dut.rx_level() == 0);
        set_efr(0x10);                  // EFR[4]与MCR[2]打开后才能读TCR、TLR（LCR保持0x1D）
        wr(R::MCR, 0x04);
        CHECK_EQ(rd(R::TLR), 0x00);     // TLR复位为0
        CHECK_EQ(rd(R::TCR), 0x00);     // TCR复位为0
        wr(R::MCR, 0x00);
        set_efr(0x00);
        set_lcr(0x03);
        set_div(1);

        // 19. 复位打断I2C报文（timed）：数据未应答，前面字节已生效，器件复位
        if (timed) {
            wr(R::IER, 0x0F);
            std::vector<uint8_t> msg(21, 0x0F);
            msg[0] = uint8_t(R::IER << 3);
            reset_after = sc_time(60, SC_US);
            reset_len = sc_time(5, SC_US);
            reset_req.notify();
            CHECK(xfer(TLM_WRITE_COMMAND, msg) == TLM_GENERIC_ERROR_RESPONSE);
            wait(sc_time(10, SC_US));
            CHECK(rd(R::IER) == 0x00);
        }

        // 20. 软件复位：IOControl[3]写1，器件回NACK，寄存器复位，SPR与除数保持（表30注8、p.31）
        wr(R::SPR, 0x33);
        wr(R::IER, 0x0F);
        std::vector<uint8_t> soft_reset{uint8_t(R::IOCONTROL << 3), 0x08, 0, 0, 0};
        interconnect::i2c::Extension reset_result;
        CHECK(xfer(TLM_WRITE_COMMAND, soft_reset, nullptr, 0x48, &reset_result) == TLM_GENERIC_ERROR_RESPONSE);
        CHECK(reset_result.nack_at == 2); // Address=0, subaddress=1, reset byte=2.

        CHECK(rd(R::IER) == 0x00 && rd(R::SPR) == 0x33);
        CHECK(rd(R::IOCONTROL) == 0x00);

        // 21. I2C时序（timed）：每字节9个SCL（p.37、表37）；写报文 = 地址+子地址+2数据 = 4字节 = 36个SCL；读1字节 = 地址+子地址+重复START地址+1数据 = 4字节 = 36个SCL
        if (timed) {
            const sc_time a = sc_time_stamp();
            wrn(R::SPR, {0x12, 0x34});
            CHECK(sc_time_stamp() - a == sc_time(36.0 / 400e3, SC_SEC));
            const sc_time b = sc_time_stamp();
            CHECK(rd(R::SPR) == 0x34);
            CHECK(sc_time_stamp() - b == sc_time(36.0 / 400e3, SC_SEC));
            // 地址不符：只占地址字节的9个SCL
            const sc_time c = sc_time_stamp();
            std::vector<uint8_t> nb = {0x00, 0x00};
            CHECK(xfer(TLM_WRITE_COMMAND, nb, nullptr, 0x49) == TLM_ADDRESS_ERROR_RESPONSE);
            CHECK(sc_time_stamp() - c == sc_time(9.0 / 400e3, SC_SEC));
        }

        finish();
    }

    // ---- SPI子集（--spi）：I2C不应答，SPI读写寄存器，每字节8个SCLK（p.39）----
    void spi_tests() {
        std::vector<uint8_t> nb = {0x00};
        CHECK(xfer(TLM_WRITE_COMMAND, nb) == TLM_ADDRESS_ERROR_RESPONSE);  // SPI模式下I2C不应答
        std::vector<uint8_t> w = {0x38, 0x5A}, miso;  // 写SPR：R/W=0，A=0111，CH=00
        const sc_time t0 = sc_time_stamp();
        CHECK(spi_xfer(w, 4e6, miso) == TLM_OK_RESPONSE);
        if (timed) CHECK(sc_time_stamp() - t0 == sc_time(16.0 / 4e6, SC_SEC));
        std::vector<uint8_t> r = {0xB8, 0x00};         // 读SPR：R/W=1
        CHECK(spi_xfer(r, 4e6, miso) == TLM_OK_RESPONSE && miso[1] == 0x5A);
        std::vector<uint8_t> l = {0xA8, 0x00};         // 读LSR
        CHECK(spi_xfer(l, 4e6, miso) == TLM_OK_RESPONSE && miso[1] == 0x60);
        std::vector<uint8_t> f = {0x10, 0x07};         // 写FCR（A=0010）：FIFO使能并清空
        CHECK(spi_xfer(f, 1e6, miso) == TLM_OK_RESPONSE);
        std::vector<uint8_t> ii = {0x90, 0x00};        // 读IIR（R/W=1，A=0010）：FIFO使能时无中断为0xC1
        CHECK(spi_xfer(ii, 4e6, miso) == TLM_OK_RESPONSE && miso[1] == NONE_FIFO);

        // A software reset ends the frame at byte two in either delivery mode.
        std::vector<uint8_t> soft_reset = {0x70, 0x08, 0x01};
        std::vector<uint8_t> read_ioctl = {0xf0, 0};
        for (bool at_frame_end : {false, true}) {
            const sc_time start = sc_time_stamp();
            CHECK(spi_xfer(soft_reset, 4e6, miso, at_frame_end) == TLM_GENERIC_ERROR_RESPONSE);
            if (timed) CHECK(sc_time_stamp() - start == (at_frame_end ? SC_ZERO_TIME : sc_time(4, SC_US)));
            CHECK(spi_xfer(read_ioctl, 4e6, miso) == TLM_OK_RESPONSE && miso[1] == 0);
        }
    }

    void finish() {
        std::printf("%s (%s): %d checks, %d failures\n", failures ? "FAILED" : "PASSED",
                    spi_only ? "spi" : (timed ? "timed" : "untimed"), checks, failures);
        finished = true;
        sc_stop();
    }
};

int sc_main(int argc, char* argv[]) {
    std::string config_file = "../../json/sc16is750.json";
    bool timed = true, spi_only = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) timed = false;
        else if (std::strcmp(argv[i], "--spi") == 0) spi_only = true;
        else config_file = argv[i];
    }
    if (!timed || spi_only) {  // 在配置副本中改动参数
        std::ifstream in(config_file);
        nlohmann::json cfg = nlohmann::json::parse(in);
        if (!timed) cfg["timing_enabled"]["value"] = false;
        if (spi_only) cfg["spi_mode"]["value"] = true;
        config_file = spi_only ? "sc16is750_spi.json" : "sc16is750_untimed.json";
        std::ofstream(config_file) << cfg.dump(4);
    }

    sc_signal<bool, SC_MANY_WRITERS> reset_sig("reset_n");
    sc_signal<bool> cts_sig("cts_n"), irq_sig("irq_n"), rts_sig("rts_n");
    sc_signal<sc_dt::sc_uint<8>> gpio_in_sig("gpio_in"), gpio_out_sig("gpio_out"), gpio_oe_sig("gpio_oe");
    SC16IS750 dut("sc16is750", config_file);
    UartPeer peer("peer");
    dut.reset_n(reset_sig);
    dut.cts_n(cts_sig);
    dut.rts_n(rts_sig);
    dut.irq_n(irq_sig);
    dut.gpio_in(gpio_in_sig);
    dut.gpio_out(gpio_out_sig);
    dut.gpio_oe(gpio_oe_sig);
    dut.uart_tx.bind(peer.in);
    peer.out.bind(dut.uart_rx);
    reset_sig.write(true);
    cts_sig.write(true);      // CTS无效
    gpio_in_sig.write(0xFF);  // 输入由外部上拉为高
    Host host("host", dut, peer, reset_sig, cts_sig, irq_sig, rts_sig, gpio_in_sig, gpio_out_sig, gpio_oe_sig, timed,
              spi_only);
    host.i2c.bind(dut.i2c);
    host.spi.bind(dut.spi);

    wave::SignalObserver wave_pins("wave_pins"); sc_start(2, SC_SEC);  // 看门狗：正常情况下由finish()中的sc_stop结束
    if (!host.finished) {
        std::printf("FAILED (incomplete) %d checks, %d failures\n", checks, failures);
        return 1;
    }
    return failures ? 1 : 0;
}
