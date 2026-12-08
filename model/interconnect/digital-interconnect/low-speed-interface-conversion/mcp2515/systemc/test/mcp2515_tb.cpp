#include "wave_observer.h"
// MCP2515模型测试平台
// CAN侧是一个对端节点（CanPeer）：接收本器件发出的帧（可选应答或不应答，记录内容与到达时刻），并能向本器件发帧。
// 覆盖：寄存器复位值与镜像、SPI各指令（READ、WRITE、BIT MODIFY、LOAD TX BUFFER、READ RX BUFFER、RTS、READ STATUS、RX STATUS、RESET）、
// SPI模式与OST、配置模式限制、位时间与帧位数（含位填充，对照独立实现算出的值）、发送优先级与帧间隔、应答错误与重发、TEC、
// 单次发送、中止、回环、只听、睡眠与唤醒、验收滤波与屏蔽（含数据字节滤波）、RXB0→RXB1滚转与溢出、RXnIF锁定、
// 中断标志与ICOD优先级、RXnBF与TXnRTS引脚、复位、功耗。
// 用法：mcp2515 [config.json] [--untimed]
//   --untimed：在配置副本中把timing_enabled改为false后运行，只检查功能
#include "mcp2515.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <nlohmann/json.hpp>

using namespace sc_core;
using namespace tlm;

static int failures = 0, checks = 0, warnings = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failures; \
    std::printf("FAIL %s:%d %s @%s\n", __FILE__, __LINE__, #cond, sc_time_stamp().to_string().c_str()); } } while (0)
#define CHECK_EQ(x, y) do { ++checks; const unsigned long long vx_ = (x), vy_ = (y); if (vx_ != vy_) { ++failures; \
    std::printf("FAIL %s:%d %s=0x%llX expected 0x%llX @%s\n", __FILE__, __LINE__, #x, vx_, vy_, \
                sc_time_stamp().to_string().c_str()); } } while (0)
#define CHECK_TIME(x, y) do { ++checks; const sc_time vx_ = (x), vy_ = (y); if (vx_ != vy_) { ++failures; \
    std::printf("FAIL %s:%d %s=%s expected %s @%s\n", __FILE__, __LINE__, #x, vx_.to_string().c_str(), \
                vy_.to_string().c_str(), sc_time_stamp().to_string().c_str()); } } while (0)
#define CHECK_NEAR(x, y, tol) do { ++checks; const double vx_ = (x), vy_ = (y); \
    if (!(std::fabs(vx_ - vy_) <= (tol))) { ++failures; \
    std::printf("FAIL %s:%d %s=%.9g expected %.9g @%s\n", __FILE__, __LINE__, #x, vx_, vy_, \
                sc_time_stamp().to_string().c_str()); } } while (0)

// 警告计数：只计数，不打印
static void count_warnings(const sc_report& r, const sc_actions& a) {
    if (r.get_severity() == SC_WARNING) ++warnings;
    else sc_report_handler::default_handler(r, a);
}

typedef MCP2515::CanExtension CanF;

// 一帧CAN的简记
struct Fr {
    bool ext = false;
    uint32_t id = 0;
    bool rtr = false;
    uint8_t dlc = 0;
    uint8_t d[8] = {};
};
static Fr mk(bool ext, uint32_t id, uint8_t dlc, std::initializer_list<uint8_t> data = {}, bool rtr = false) {
    Fr f;
    f.ext = ext; f.id = id; f.dlc = dlc; f.rtr = rtr;
    unsigned i = 0;
    for (uint8_t x : data) f.d[i++] = x;
    return f;
}
static CanF to_can(const Fr& f) {
    CanF c;
    c.extended = f.ext; c.id = f.id; c.rtr = f.rtr; c.dlc = f.dlc;
    for (int i = 0; i < 8; ++i) c.data[i] = f.d[i];
    return c;
}
// LOAD TX BUFFER的数据：SIDH、SIDL、EID8、EID0、DLC、数据（p.18–22）
static std::vector<uint8_t> tx_bytes(const Fr& f, bool with_data = true) {
    std::vector<uint8_t> v;
    if (f.ext) {
        v = {uint8_t(f.id >> 21), uint8_t(((f.id >> 18) & 7) << 5 | 0x08 | ((f.id >> 16) & 3)), uint8_t(f.id >> 8), uint8_t(f.id)};
    } else {
        v = {uint8_t(f.id >> 3), uint8_t((f.id & 7) << 5), 0, 0};
    }
    v.push_back(uint8_t((f.rtr ? 0x40 : 0) | f.dlc));
    if (with_data && !f.rtr)
        for (unsigned i = 0; i < std::min<unsigned>(f.dlc, 8); ++i) v.push_back(f.d[i]);
    return v;
}
// 接收缓冲中应出现的内容（寄存器4-4–4-9，p.30–32）：SIDH、SIDL、EID8、EID0、DLC、D0–D7；SIDL的SRR位对扩展帧手册未规定，不比较
static std::vector<uint8_t> rx_regs(const Fr& f) {
    std::vector<uint8_t> v(13, 0);
    if (f.ext) {
        v[0] = uint8_t(f.id >> 21);
        v[1] = uint8_t(((f.id >> 18) & 7) << 5 | 0x08 | ((f.id >> 16) & 3));
        v[2] = uint8_t(f.id >> 8);
        v[3] = uint8_t(f.id);
        v[4] = uint8_t((f.rtr ? 0x40 : 0) | f.dlc);
    } else {
        v[0] = uint8_t(f.id >> 3);
        v[1] = uint8_t((f.id & 7) << 5 | (f.rtr ? 0x10 : 0));
        v[4] = f.dlc;
    }
    if (!f.rtr)
        for (unsigned i = 0; i < std::min<unsigned>(f.dlc, 8); ++i) v[5 + i] = f.d[i];
    return v;
}

// 对端CAN节点：目标套接字收本器件的帧，发起套接字向本器件发帧
class CanPeer : public sc_module {
public:
    struct Rec { CanF f; sc_time t; };
    tlm_utils::simple_target_socket<CanPeer> rx;      // 连本器件的can_tx
    tlm_utils::simple_initiator_socket<CanPeer> tx;   // 连本器件的can_rx
    bool ack_enable = true;                           // 收到本器件的帧时是否应答
    std::vector<Rec> got;                             // 收到的帧与到达时刻

    CanPeer(sc_module_name n) : sc_module(n), rx("rx"), tx("tx") { rx.register_b_transport(this, &CanPeer::b_transport); }

    // 向本器件发一帧：发送方负责帧时间，在帧结束时调用；返回本器件是否应答
    bool send(const Fr& f, sc_time frame_time) {
        wait(frame_time);
        CanF c = to_can(f);
        tlm_generic_payload t;
        sc_time delay = SC_ZERO_TIME;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_address(0);
        t.set_data_ptr(nullptr);
        t.set_data_length(0);
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        t.set_extension(&c);
        wave::transport(std::string(this->name()) + ".tx", tx, t, delay);
        t.clear_extension(&c);
        return c.ack;
    }

private:
    void b_transport(tlm_generic_payload& t, sc_time&) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", t);
        CanF* e = t.get_extension<CanF>();
        // CAN data is carried by the extension, not the generic payload buffer.
        wave::value(std::string(name()) + ".rx.can_id", e->id);
        wave::value(std::string(name()) + ".rx.dlc", e->dlc, 8);
        wave::value(std::string(name()) + ".rx.rtr", e->rtr, 1);
        if (!e->rtr && e->dlc) wave::value(std::string(name()) + ".rx.data0", e->data[0], 8);
        got.push_back({*e, sc_time_stamp()});
        e->ack = ack_enable;
        t.set_response_status(TLM_OK_RESPONSE);
    }
};

struct Rsp {
    tlm_response_status st;
    std::vector<uint8_t> miso;
};

class Host : public sc_module {
public:
    tlm_utils::simple_initiator_socket<Host> spi;
    MCP2515& dut;
    CanPeer& peer;
    sc_signal<bool>& int_n;
    sc_signal<sc_dt::sc_uint<2>>& rxbf_n;
    sc_signal<sc_dt::sc_uint<2>>& rxbf_oe;
    sc_signal<sc_dt::sc_uint<3>>& txrts_n;
    sc_signal<bool>& reset_n;
    bool timed;
    bool done = false;  // run()结束时置位，main据此判断测试是否跑完
    double hz = 10e6;   // SPI SCK频率
    unsigned smode = 0; // SPI模式

    SC_HAS_PROCESS(Host);
    Host(sc_module_name n, MCP2515& d, CanPeer& p, sc_signal<bool>& i, sc_signal<sc_dt::sc_uint<2>>& b, sc_signal<sc_dt::sc_uint<2>>& be,
         sc_signal<sc_dt::sc_uint<3>>& rts, sc_signal<bool>& rst, bool t)
        : sc_module(n), spi("spi"), dut(d), peer(p), int_n(i), rxbf_n(b), rxbf_oe(be), txrts_n(rts), reset_n(rst), timed(t) {
        SC_THREAD(run);
    }

    // ---- SPI ----
    Rsp xfer(const std::vector<uint8_t>& mosi, unsigned mode, double f, bool lsb = false) {
        std::vector<uint8_t> buf(mosi);
        tlm_generic_payload t;
        sc_time delay = SC_ZERO_TIME;
        MCP2515::SpiExtension ext;
        ext.mode = mode;
        ext.lsb_first = lsb;
        ext.sclk_hz = f;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_address(1);
        t.set_data_ptr(buf.data());
        t.set_data_length(unsigned(buf.size()));
        t.set_extension(&ext);
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        wave::transport(std::string(this->name()) + ".spi", spi, t, delay);
        t.clear_extension(&ext);
        return {t.get_response_status(), ext.miso};
    }
    Rsp X(const std::vector<uint8_t>& m) { return xfer(m, smode, hz); }
    void XK(const std::vector<uint8_t>& m) { CHECK(X(m).st == TLM_OK_RESPONSE); }
    // READ n字节
    std::vector<uint8_t> RD(unsigned a, unsigned n) {
        std::vector<uint8_t> m{0x03, uint8_t(a)};
        m.resize(2 + n, 0);
        const Rsp r = X(m);
        CHECK(r.st == TLM_OK_RESPONSE);
        std::vector<uint8_t> out(n, 0);
        if (r.miso.size() == m.size())
            for (unsigned i = 0; i < n; ++i) out[i] = r.miso[2 + i];
        return out;
    }
    uint8_t R(unsigned a) { return RD(a, 1)[0]; }
    void WR(unsigned a, std::vector<uint8_t> v) {
        std::vector<uint8_t> m{0x02, uint8_t(a)};
        m.insert(m.end(), v.begin(), v.end());
        XK(m);
    }
    void W(unsigned a, uint8_t v) { WR(a, {v}); }
    void BM(unsigned a, uint8_t mask, uint8_t data) { XK({0x05, uint8_t(a), mask, data}); }
    void LOAD(unsigned abc, const std::vector<uint8_t>& v) {
        std::vector<uint8_t> m{uint8_t(0x40 | abc)};
        m.insert(m.end(), v.begin(), v.end());
        XK(m);
    }
    void RTS(unsigned nnn) { XK({uint8_t(0x80 | nnn)}); }
    uint8_t STATUS() { const Rsp r = X({0xA0, 0}); CHECK(r.st == TLM_OK_RESPONSE); return r.miso.size() == 2 ? r.miso[1] : 0; }
    uint8_t RXSTATUS() { const Rsp r = X({0xB0, 0}); CHECK(r.st == TLM_OK_RESPONSE); return r.miso.size() == 2 ? r.miso[1] : 0; }
    std::vector<uint8_t> RXBUF(unsigned n, unsigned m, unsigned len) {  // READ RX BUFFER 1001 0nm0
        std::vector<uint8_t> msg{uint8_t(0x90 | (n << 2) | (m << 1))};
        msg.resize(1 + len, 0);
        const Rsp r = X(msg);
        CHECK(r.st == TLM_OK_RESPONSE);
        return r.miso.size() == msg.size() ? std::vector<uint8_t>(r.miso.begin() + 1, r.miso.end()) : std::vector<uint8_t>(len, 0);
    }

    // ---- 同步辅助 ----
    void settle() { for (int i = 0; i < 6; ++i) wait(SC_ZERO_TIME); }
    bool INT() { settle(); return int_n.read(); }  // 引脚由SC_METHOD在delta之后更新，读之前先让出几个delta
    void after_ost() { if (timed) wait(10, SC_US); }  // 起振定时器128个周期=8 µs，之后SPI才应答
    // 轮询dut.reg()直到条件成立；定时运行每次推进1 µs，功能运行只让出delta
    template <class P>
    bool until(P pred, int max_iter = 40000) {
        for (int i = 0; i < max_iter; ++i) {
            if (pred()) return true;
            if (timed) wait(1, SC_US); else wait(SC_ZERO_TIME);
        }
        return pred();
    }
    sc_time ft(const Fr& f) const { return dut.bit_time() * double(MCP2515::frame_bits(to_can(f))); }  // 帧时间
    sc_time bits(unsigned n) const { return dut.bit_time() * double(n); }
    // 请求模式并等待CANSTAT.OPMOD到位
    void setmode(unsigned req) {
        BM(0x0F, 0xE0, uint8_t(req << 5));
        CHECK(until([&] { return (unsigned(dut.reg(0x0E)) >> 5) == req; }));
    }
    // 位时间：250 kbps（CNF1=01h：BRP=1，TQ=250 ns；CNF2=B1h：BTLMODE=1、PHSEG1=6、PRSEG=1；CNF3=05h：PHSEG2=5；16 TQ=4 µs）
    void config_250k() { WR(0x28, {0x05, 0xB1, 0x01}); }
    void set_filter(unsigned i, bool ext, uint32_t id, uint8_t d0 = 0, uint8_t d1 = 0) {  // 标准帧的d0/d1是数据字节滤波值
        const unsigned base = (i < 3 ? 0x00 : 0x10) + 4 * (i % 3);
        if (ext) WR(base, {uint8_t(id >> 21), uint8_t(((id >> 18) & 7) << 5 | 0x08 | ((id >> 16) & 3)), uint8_t(id >> 8), uint8_t(id)});
        else WR(base, {uint8_t(id >> 3), uint8_t((id & 7) << 5), d0, d1});
    }
    void set_mask(unsigned i, uint32_t m, bool ext, uint8_t d0 = 0, uint8_t d1 = 0) {
        const unsigned base = 0x20 + 4 * i;
        if (ext) WR(base, {uint8_t(m >> 21), uint8_t(((m >> 18) & 7) << 5 | ((m >> 16) & 3)), uint8_t(m >> 8), uint8_t(m)});
        else WR(base, {uint8_t(m >> 3), uint8_t((m & 7) << 5), d0, d1});
    }
    // 对端发一帧并等其到达（定时运行peer.send内部等待帧时间）
    bool pf(const Fr& f) { const bool a = peer.send(f, ft(f)); settle(); return a; }
    // 把帧装入发送缓冲n（0–2）并请求发送（RTS）
    void load(unsigned n, const Fr& f, unsigned txp = 0) {
        LOAD(2 * n, tx_bytes(f));
        W(0x30 + 0x10 * n, uint8_t(txp));
    }
    void send_now(unsigned n, const Fr& f, unsigned txp = 0) { load(n, f, txp); RTS(1u << n); }
    void expect_rx(unsigned n, const Fr& f, const char* what) {  // 读回接收缓冲n并与帧比较
        const std::vector<uint8_t> exp = rx_regs(f);
        const std::vector<uint8_t> got = RD(0x61 + 0x10 * n, 13);
        for (unsigned i = 0; i < 13; ++i) {
            if (f.ext && i == 1) { CHECK_EQ(got[i] & 0xEF, exp[i] & 0xEF); continue; }
            if (!(i >= 5 && i - 5 >= std::min<unsigned>(f.dlc, 8))) { CHECK_EQ(got[i], exp[i]); }
        }
        (void)what;
    }
    void clear_rx(unsigned n) { BM(0x2C, uint8_t(1u << n), 0); }
    void clear_all_flags() { W(0x2C, 0); W(0x2D, 0); }

    // 向所有错误条件的出发点回到干净状态：配置模式、滤波器全清、中断全清、CNF为250k
    void fresh() {
        setmode(4);
        W(0x2C, 0); W(0x2B, 0); W(0x2D, 0);
        W(0x0C, 0);
        for (unsigned n = 0; n < 3; ++n) W(0x30 + 0x10 * n, 0);
        W(0x60, 0); W(0x70, 0);
        peer.ack_enable = true;
        peer.got.clear();
        BM(0x0F, 0x1F, 0x07);  // ABAT=0、OSM=0、CLKEN与CLKPRE保持复位值
    }

    void run();
};

void Host::run() {
    std::vector<uint8_t> rx;
    wait(SC_ZERO_TIME);

    // ======== 0. 外部可读信息与初始状态 ========
    CHECK(dut.get_name() == "mcp2515" && dut.get_version() == 0.1);
    CHECK(dut.get_latency() == 8000.0 && dut.get_area() == 16.0 && std::fabs(dut.get_power() - 25.0) < 1e-12);
    std::printf("INFO name=%s version=%.1f latency=%.3f ns area=%.1f mm2 power=%.4f mW\n", dut.get_name().c_str(),
                dut.get_version(), dut.get_latency(), dut.get_area(), dut.get_power());
    CHECK(INT());
    CHECK_EQ(rxbf_oe.read().to_uint(), 0);
    CHECK_EQ(dut.mode(), 4);

    // 振荡器起振定时器：上电后128个OSC1周期（16 MHz时8 µs）内SPI不应答（p.55）
    if (timed) {
        const sc_time t0 = sc_time_stamp();
        const Rsp r = X({0x03, 0x0E, 0});
        CHECK(r.st == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(r.miso.empty());
        CHECK_TIME(sc_time_stamp() - t0, sc_time(24.0 / 10e6, SC_SEC));  // 不应答时也消耗3个字节的SCK
        wait(sc_time(8, SC_US) - (sc_time_stamp() - t0));
    }
    CHECK_EQ(R(0x0E), 0x80);

    // ======== 1. 复位值与镜像（表11-2，p.63） ========
    {
        const std::vector<uint8_t> all = RD(0x00, 128);
        for (unsigned a = 0; a < 128; ++a) {
            unsigned exp = 0;
            if ((a & 0x0F) == 0x0E) exp = 0x80;       // CANSTAT：配置模式，无中断
            else if ((a & 0x0F) == 0x0F) exp = 0x87;  // CANCTRL
            else if (a == 0x0D) exp = 0x38;           // TXRTSCTRL：引脚数字输入模式，上拉为高
            CHECK_EQ(all[a], exp);
        }
        const std::vector<uint8_t> hi = RD(0x7E, 4);  // 越过7Fh：80h以上不存在，读0
        CHECK(hi == std::vector<uint8_t>({0x80, 0x87, 0, 0}));
        CHECK_EQ(R(0xFF), 0);
    }
    CHECK(INT());

    // ======== 2. SPI基本规则（p.65–66） ========
    {
        // 模式0,0与1,1应答；模式0,1、1,0与LSB先发不应答，数据也不起作用
        Rsp r = xfer({0x02, 0x2A, 0x77}, 3, 1e6);
        CHECK(r.st == TLM_OK_RESPONSE);
        CHECK_EQ(R(0x2A), 0x77);
        for (unsigned m = 1; m <= 2; ++m) {
            r = xfer({0x02, 0x2A, 0x11}, m, 1e6);
            CHECK(r.st == TLM_ADDRESS_ERROR_RESPONSE && r.miso.empty());
        }
        r = xfer({0x02, 0x2A, 0x11}, 0, 1e6, true);
        CHECK(r.st == TLM_ADDRESS_ERROR_RESPONSE && r.miso.empty());
        CHECK_EQ(R(0x2A), 0x77);
        // 时间：每字节8个SCK
        sc_time t0 = sc_time_stamp();
        r = xfer({0x03, 0x2A, 0, 0, 0}, 0, 2e6);
        if (timed) CHECK_TIME(sc_time_stamp() - t0, sc_time(40.0 / 2e6, SC_SEC));
        CHECK(r.miso.size() == 5 && r.miso[0] == 0xFF && r.miso[1] == 0xFF && r.miso[2] == 0x77);  // 指令与地址位置SO高阻（0xFF）
        // 顺序读：地址每字节加1，CANSTAT与CANCTRL在每行末尾镜像
        CHECK(RD(0x2D, 3) == std::vector<uint8_t>({0, 0x80, 0x87}));
        // CNF1–3：只有配置模式可写；CNF3的未实现位读0
        WR(0x28, {0xFF, 0x91, 0xC3});
        CHECK(RD(0x28, 3) == std::vector<uint8_t>({0xC7, 0x91, 0xC3}));
        config_250k();
        CHECK(RD(0x28, 3) == std::vector<uint8_t>({0x05, 0xB1, 0x01}));
        // 滤波器与屏蔽：配置模式可读写；SIDL中的未实现位读0
        WR(0x00, {0x11, 0xFF, 0x33, 0x44});                 // RXF0
        CHECK(RD(0x00, 4) == std::vector<uint8_t>({0x11, 0xEB, 0x33, 0x44}));
        WR(0x18, {0xA1, 0xA2, 0xA3, 0xA4});                 // RXF5
        CHECK(RD(0x18, 4) == std::vector<uint8_t>({0xA1, 0xA2 & 0xEB, 0xA3, 0xA4}));
        WR(0x20, {0x55, 0xFF, 0x66, 0x77});                 // RXM0
        CHECK(RD(0x20, 4) == std::vector<uint8_t>({0x55, 0xE3, 0x66, 0x77}));
        WR(0x24, {0x12, 0x34, 0x56, 0x78});                 // RXM1
        CHECK(RD(0x24, 4) == std::vector<uint8_t>({0x12, 0x34 & 0xE3, 0x56, 0x78}));
        for (unsigned f = 0; f < 6; ++f) {                  // 6个滤波器各自独立
            const unsigned base = (f < 3 ? 0x00 : 0x10) + 4 * (f % 3);
            WR(base, {uint8_t(0x10 + f), uint8_t(0x20 + f), uint8_t(0x30 + f), uint8_t(0x40 + f)});
        }
        for (unsigned f = 0; f < 6; ++f) {
            const unsigned base = (f < 3 ? 0x00 : 0x10) + 4 * (f % 3);
            CHECK(RD(base, 4) == std::vector<uint8_t>({uint8_t(0x10 + f), uint8_t((0x20 + f) & 0xEB), uint8_t(0x30 + f), uint8_t(0x40 + f)}));
        }
        // 非配置模式：滤波器、屏蔽读0，写入被忽略，CNF写入被忽略；回到配置模式后原值还在
        setmode(0);
        CHECK(RD(0x00, 4) == std::vector<uint8_t>({0, 0, 0, 0}));
        CHECK(RD(0x20, 8) == std::vector<uint8_t>({0, 0, 0, 0, 0, 0, 0, 0}));
        WR(0x00, {0xEE, 0xEE, 0xEE, 0xEE});
        W(0x2A, 0x3F);
        CHECK_EQ(R(0x2A), 0x01);
        setmode(4);
        CHECK(RD(0x00, 4) == std::vector<uint8_t>({0x10, 0x20, 0x30, 0x40}));
        for (unsigned a : {0x00u, 0x04u, 0x08u, 0x10u, 0x14u, 0x18u, 0x20u, 0x24u}) WR(a, {0, 0, 0, 0});
        // 只读寄存器与只读位：CANSTAT、TEC、REC、EFLG[5:0]、接收缓冲内容
        W(0x0E, 0x55); W(0x1C, 0x55); W(0x1D, 0x55); W(0x2D, 0x3F);
        W(0x61, 0xAA); W(0x66, 0xAA); W(0x71, 0xAA);
        CHECK_EQ(R(0x0E), 0x80);
        CHECK_EQ(R(0x1C), 0); CHECK_EQ(R(0x1D), 0); CHECK_EQ(R(0x2D), 0);
        CHECK_EQ(R(0x61), 0); CHECK_EQ(R(0x66), 0); CHECK_EQ(R(0x71), 0);
        // EFLG[7:6]可写（由MCU清除）：写1再清
        W(0x2D, 0xC0);
        CHECK_EQ(R(0x2D), 0xC0);
        BM(0x2D, 0x40, 0);
        CHECK_EQ(R(0x2D), 0x80);
        W(0x2D, 0);
    }

    // ======== 3. BIT MODIFY（图12-1，p.66）与LOAD TX BUFFER（图12-5） ========
    {
        W(0x2B, 0x51);
        BM(0x2B, 0x35, 0x21);                      // 图12-1：0101 0001，掩码0011 0101，数据xx10 x0x1 → 0110 0001
        CHECK_EQ(R(0x2B), 0x61);
        BM(0x2B, 0x00, 0xFF);                      // 掩码0：不变
        CHECK_EQ(R(0x2B), 0x61);
        BM(0x2B, 0xFF, 0x00);                      // 掩码FFh：整字节
        CHECK_EQ(R(0x2B), 0x00);
        W(0x31, 0x12);                             // TXB0SIDH不可位修改：掩码强制FFh，等于字节写
        BM(0x31, 0x0F, 0xAB);
        CHECK_EQ(R(0x31), 0xAB);
        BM(0x0E, 0xFF, 0x00);                      // CANSTAT只读：不变
        CHECK_EQ(R(0x0E), 0x80);
        BM(0x2A, 0x0F, 0xFF);                      // CNF1（配置模式，可位修改）
        CHECK_EQ(R(0x2A), 0x0F);
        BM(0x1F, 0x03, 0x01);                      // 各行的CANCTRL镜像都可位修改：改CLKPRE（位1:0）
        CHECK_EQ(R(0x0F), 0x85);
        BM(0x0F, 0x03, 0x03);
        CHECK_EQ(R(0x0F), 0x87);
        W(0x2A, 0x01);
        // LOAD TX BUFFER：abc = 000/001/010/011/100/101 分别从TXB0SIDH、TXB0D0、TXB1SIDH、TXB1D0、TXB2SIDH、TXB2D0起，地址顺序加1
        const unsigned start[6] = {0x31, 0x36, 0x41, 0x46, 0x51, 0x56};
        for (unsigned abc = 0; abc < 6; ++abc) {
            LOAD(abc, {uint8_t(0x90 + abc), uint8_t(0xA0 + abc), uint8_t(0xB0 + abc)});
            CHECK(RD(start[abc], 3) == std::vector<uint8_t>({uint8_t(0x90 + abc), uint8_t(abc == 0 || abc == 2 || abc == 4 ? (0xA0 + abc) & 0xEB : 0xA0 + abc),
                                                            uint8_t(abc == 0 || abc == 2 || abc == 4 ? 0xB0 + abc : 0xB0 + abc)}));
        }
        // 缓冲内寄存器的未实现位：TXBnSIDL掩码EBh，TXBnDLC掩码4Fh
        W(0x32, 0xFF); W(0x35, 0xFF);
        CHECK_EQ(R(0x32), 0xEB); CHECK_EQ(R(0x35), 0x4F);
        // 顺序写穿过整个缓冲：SIDH..D7共13字节
        LOAD(0, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13});
        CHECK(RD(0x31, 13) == std::vector<uint8_t>({1, 2 & 0xEB, 3, 4, 5 & 0x4F, 6, 7, 8, 9, 10, 11, 12, 13}));
        // abc=110/111无定义：忽略并警告
        const int w0 = warnings;
        LOAD(6, {0x99});
        XK({0x47, 0x99});
        CHECK_EQ(warnings, w0 + 2);
        CHECK_EQ(R(0x31), 1);
        // 未定义的SPI指令：忽略并警告
        XK({0x55, 0x12, 0x34});
        CHECK_EQ(warnings, w0 + 3);
        // RTS nnn=000被忽略
        RTS(0);
        CHECK_EQ(R(0x30), 0);
        for (unsigned a : {0x31u, 0x36u, 0x41u, 0x46u, 0x51u, 0x56u}) WR(a, {0, 0, 0, 0});
        for (unsigned n = 0; n < 3; ++n) WR(0x31 + 0x10 * n, std::vector<uint8_t>(13, 0));
    }

    // ======== 4. 位时间与帧位数 ========
    {
        // 位时间 = (1 + PRSEG+1 + PHSEG1+1 + PS2) × TQ，TQ = 2×(BRP+1)/FOSC（p.40–45）
        struct T { uint8_t c1, c2, c3; unsigned ntq; unsigned brp; };
        const T ts[] = {
            {0x01, 0xB1, 0x05, 1 + 2 + 7 + 6, 1},   // BTLMODE=1：PS2=PHSEG2+1=6
            {0x00, 0x91, 0x07, 1 + 2 + 3 + 8, 0},   // BTLMODE=1：PHSEG1=2、PS2=8
            {0x03, 0x09, 0x00, 1 + 2 + 2 + 2, 3},   // BTLMODE=0：PS2=max(PS1,2)，PS1=2 → 2
            {0x3F, 0x1F, 0x00, 1 + 8 + 4 + 4, 63},  // BTLMODE=0：PS1=4 → PS2=4，BRP最大
            {0x00, 0x00, 0x00, 1 + 1 + 1 + 2, 0},   // 全0：PS1=1，BTLMODE=0 → PS2=max(1,2)=2
        };
        for (const T& t : ts) {
            WR(0x28, {t.c3, t.c2, t.c1});
            if (timed) {
                CHECK_TIME(dut.bit_time(), sc_time(2.0 * (t.brp + 1) / 16e6, SC_SEC) * double(t.ntq));
            } else {
                CHECK_TIME(dut.bit_time(), SC_ZERO_TIME);
            }
        }
        config_250k();
        if (timed) CHECK_TIME(dut.bit_time(), sc_time(4, SC_US));
        // SAM位只记录，不改变位长
        W(0x29, 0xF1);
        if (timed) CHECK_TIME(dut.bit_time(), sc_time(4, SC_US));
        W(0x29, 0xB1);
        // 帧位数（SOF到EOF，含位填充）：期望值由独立实现（CAN 2.0B帧格式 + CRC-15 + 填充）算出
        struct V { Fr f; unsigned bits; };
        const V vs[] = {
            {mk(false, 0x123, 0), 45},
            {mk(false, 0x000, 0), 50},
            {mk(false, 0x7FF, 8, {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}), 123},
            {mk(false, 0x555, 8, {0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55}), 109},
            {mk(false, 0x100, 2, {0xAA, 0x55}), 62},
            {mk(false, 0x321, 4, {}, true), 45},
            {mk(true, 0x1ABCDEF0, 3, {0xAA, 0xBB, 0xCC}), 90},
            {mk(true, 0x12345678, 0, {}, true), 66},
            {mk(true, 0x00000000, 0), 71},
            {mk(false, 0x2A5, 12, {1, 2, 3, 4, 5, 6, 7, 8}), 116},
        };
        for (const V& v : vs) CHECK_EQ(MCP2515::frame_bits(to_can(v.f)), v.bits);
        // 无填充时的位数：标准帧44+8N、扩展帧64+8N（p.9–13）；0x123、DLC0的数据帧多1个填充位
        CHECK_EQ(MCP2515::frame_bits(to_can(mk(false, 0x123, 0))), 44 + 1);
        // DLC>8只发8字节：与DLC=8同长
        Fr a = mk(false, 0x2A5, 12, {1, 2, 3, 4, 5, 6, 7, 8}), b = a;
        b.dlc = 8;
        CHECK(MCP2515::frame_bits(to_can(a)) == MCP2515::frame_bits(to_can(b)));
    }

    // ======== 5. 发送：映射、时间、优先级 ========
    config_250k();
    setmode(0);
    fresh();
    config_250k();
    BM(0x2B, 0xFF, 0x1C);  // TX0IE TX1IE TX2IE
    setmode(0);
    {
        // 5a. 标准帧，TXB0
        const Fr f = mk(false, 0x123, 2, {0xDE, 0xAD});
        const sc_time t0 = sc_time_stamp();
        send_now(0, f, 1);
        const sc_time t_rts = sc_time_stamp();
        CHECK_EQ(R(0x30) & 0x0B, 0x09);                    // TXREQ=1，TXP=01
        (void)t0;
        CHECK(until([&] { return dut.reg(0x2C) & 0x04; }));
        CHECK_EQ(peer.got.size(), 1);
        if (!peer.got.empty()) {
            const CanF& g = peer.got[0].f;
            CHECK(!g.extended && g.id == 0x123 && !g.rtr && g.dlc == 2 && g.data[0] == 0xDE && g.data[1] == 0xAD);
            if (timed) CHECK_TIME(peer.got[0].t, t_rts + ft(f) - (t_rts - t_rts));  // 发送开始于RTS所在字节结束时
        }
        CHECK_EQ(R(0x30) & 0x78, 0);                       // TXREQ清除，ABTF/MLOA/TXERR=0
        CHECK_EQ(R(0x2C) & 0x04, 0x04);                    // TX0IF
        CHECK(!INT());                              // TX0IE使能，INT低
        CHECK_EQ(R(0x0E) & 0x0E, 0x06);                    // ICOD=011（TXB0）
        CHECK_EQ(STATUS() & 0x0C, 0x08);                   // READ STATUS：TX0IF=1，TXREQ0=0
        BM(0x2C, 0x04, 0);                                 // 清TX0IF，INT撤销
        CHECK(INT());
        CHECK_EQ(R(0x0E) & 0x0E, 0);
        CHECK_EQ(dut.tec(), 0);
        CHECK(!dut.tx_busy());
        // 5b. 扩展帧，TXB1；远程帧，TXB2；DLC>8，TXB0
        peer.got.clear();
        const Fr e = mk(true, 0x1ABCDEF0, 3, {0xAA, 0xBB, 0xCC});
        send_now(1, e);
        CHECK(until([&] { return dut.reg(0x2C) & 0x08; }));
        CHECK_EQ(peer.got.size(), 1);
        if (!peer.got.empty()) {
            const CanF& g = peer.got[0].f;
            CHECK(g.extended && g.id == 0x1ABCDEF0 && !g.rtr && g.dlc == 3 && g.data[0] == 0xAA && g.data[2] == 0xCC);
        }
        const Fr r = mk(false, 0x321, 3, {}, true);
        send_now(2, r);
        CHECK(until([&] { return dut.reg(0x2C) & 0x10; }));
        CHECK_EQ(peer.got.size(), 2);
        if (peer.got.size() > 1) {
            const CanF& g = peer.got[1].f;
            CHECK(!g.extended && g.id == 0x321 && g.rtr && g.dlc == 3);
        }
        const Fr x = mk(true, 0x0AAAAAAA, 12, {1, 2, 3, 4, 5, 6, 7, 8});
        clear_all_flags();
        send_now(0, x);
        CHECK(until([&] { return dut.reg(0x2C) & 0x04; }));
        CHECK_EQ(peer.got.size(), 3);
        if (peer.got.size() > 2) {
            const CanF& g = peer.got[2].f;
            CHECK(g.extended && g.id == 0x0AAAAAAA && g.dlc == 12 && g.data[7] == 8);
        }
        clear_all_flags();

        // 5c. 优先级：TXP高者先发；同级编号大者先发（p.15）；一次RTS同时请求三个缓冲
        struct Case { unsigned p[3]; unsigned order[3]; };
        const Case cs[] = {{{1, 3, 3}, {2, 1, 0}}, {{0, 0, 0}, {2, 1, 0}}, {{3, 2, 1}, {0, 1, 2}}, {{2, 3, 2}, {1, 2, 0}}, {{0, 1, 0}, {1, 2, 0}}};
        for (const Case& c : cs) {
            peer.got.clear();
            for (unsigned n = 0; n < 3; ++n) {
                LOAD(2 * n, tx_bytes(mk(false, 0x100 + n, 0)));
                W(0x30 + 0x10 * n, uint8_t(c.p[n]));
            }
            RTS(7);
            CHECK(until([&] { return dut.reg(0x2C) == 0x1C; }));
            CHECK_EQ(peer.got.size(), 3);
            for (unsigned i = 0; i < 3 && i < peer.got.size(); ++i) CHECK_EQ(peer.got[i].f.id, 0x100 + c.order[i]);
            if (timed && peer.got.size() == 3) {
                for (unsigned i = 1; i < 3; ++i)  // 帧间隔3位 + 后一帧的帧时间
                    CHECK_TIME(peer.got[i].t - peer.got[i - 1].t, bits(3) + ft(mk(false, 0x100 + c.order[i], 0)));
            }
            clear_all_flags();
        }
        // 5d. 发送期间到来的请求在帧结束后按优先级选择（优先级在SOF之前比较，p.15）
        if (timed) {
            peer.got.clear();
            const Fr big = mk(false, 0x200, 8, {1, 2, 3, 4, 5, 6, 7, 8});
            send_now(0, big, 0);
            wait(ft(big) / 2);
            CHECK(dut.tx_busy());
            load(1, mk(false, 0x201, 0), 3);
            load(2, mk(false, 0x202, 0), 1);
            RTS(6);
            CHECK(until([&] { return dut.reg(0x2C) == 0x1C; }));
            CHECK_EQ(peer.got.size(), 3);
            if (peer.got.size() == 3) {
                CHECK_EQ(peer.got[0].f.id, 0x200);
                CHECK_EQ(peer.got[1].f.id, 0x201);
                CHECK_EQ(peer.got[2].f.id, 0x202);
            }
            clear_all_flags();
        }
    }

    // ======== 6. 应答错误、TEC、重发、单次发送、中止 ========
    {
        fresh();
        config_250k();
        BM(0x2B, 0xFF, 0xFC);  // MERRE WAKIE ERRIE TX2IE TX1IE TX0IE
        setmode(0);
        peer.ack_enable = false;
        const Fr f = mk(false, 0x123, 0);
        send_now(0, f);
        CHECK(until([&] { return dut.reg(0x30) & 0x10; }));  // TXERR
        CHECK_EQ(R(0x30) & 0x78, 0x18);                      // TXREQ保持，TXERR=1
        CHECK_EQ(dut.tec(), 8);
        CHECK_EQ(R(0x1C), 8);
        CHECK_EQ(R(0x2C) & 0x84, 0x80);                      // MERRF置位，TX0IF未置位
        CHECK(!INT());
        CHECK_EQ(R(0x0E) & 0x0E, 0x02);                      // ICOD=001（错误）
        if (timed) {
            // 重发：每次失败后接错误帧（14位）与帧间隔（3位）；TEC达到128（错误被动）后不再增加，并多8位挂起（p.8、p.47）
            until([&] { return peer.got.size() >= 20; }, 100000);
            CHECK(peer.got.size() >= 20);
            const unsigned n = unsigned(ft(f) / bits(1));
            (void)n;
            for (unsigned k = 1; k + 1 <= 19 && k < peer.got.size(); ++k) {  // 第k次失败后TEC=min(8k,128)
                const unsigned gap = 3 + 14 + (std::min(8 * k, 128u) >= 128 ? 8 : 0);
                CHECK_TIME(peer.got[k].t - peer.got[k - 1].t, ft(f) + bits(gap));
            }
            CHECK_EQ(dut.tec(), 128);                        // 孤立节点停在错误被动，不进入总线关闭
            CHECK_EQ(R(0x1C), 128);
            CHECK_EQ(R(0x2D) & 0x3F, 0x15);                  // TXEP、TXWAR、EWARN
            CHECK_EQ(R(0x2D) & 0x20, 0);                     // TXBO（总线关闭）不建模
        } else {
            // 功能运行：失败后不靠时间重试，等总线上的新活动（这里由对端发一帧）
            CHECK_EQ(peer.got.size(), 1);
            CHECK_EQ(R(0x30) & 0x08, 0x08);
            peer.ack_enable = true;
            CHECK(pf(mk(false, 0x7FF, 0)));
            CHECK(until([&] { return dut.reg(0x2C) & 0x04; }));
            CHECK_EQ(peer.got.size(), 2);
            CHECK_EQ(R(0x30) & 0x08, 0);
            CHECK_EQ(dut.tec(), 7);                          // 成功一次，TEC减1
            peer.ack_enable = false;
        }
        // 应答后成功：TXREQ清除，TX0IF置位；TXERR保持到下次TXREQ置位（寄存器3-1）
        if (timed) {
            peer.ack_enable = true;
            CHECK(until([&] { return dut.reg(0x2C) & 0x04; }, 2000));
            CHECK_EQ(R(0x30) & 0x08, 0);
            CHECK_EQ(dut.tec(), 127);                        // 成功一次，TEC减1
            CHECK_EQ(R(0x2D) & 0x3F, 0x05);                  // TXEP清除，TXWAR、EWARN仍在（TEC≥96）
            peer.ack_enable = false;
        }
        clear_all_flags();
        // 再次置TXREQ清除ABTF/MLOA/TXERR
        setmode(4);
        W(0x30, 0x08);
        CHECK_EQ(R(0x30) & 0x70, 0);
        W(0x30, 0);
        CHECK_EQ(dut.tec(), 0);                              // 进入配置模式时错误计数清0（p.59）
        CHECK_EQ(R(0x2D) & 0x3F, 0);
        // 单次发送模式：只发一次，TXREQ清除，ABTF、TXERR置位（p.15–16）
        peer.got.clear();
        W(0x2C, 0);
        BM(0x0F, 0x08, 0x08);
        setmode(0);
        send_now(0, f);
        CHECK(until([&] { return dut.reg(0x30) & 0x40; }));
        CHECK_EQ(R(0x30) & 0x78, 0x50);                      // ABTF、TXERR；TXREQ已清
        CHECK_EQ(R(0x2C) & 0x84, 0x80);
        CHECK_EQ(dut.tec(), 8);
        if (timed) { wait(20 * ft(f)); }
        CHECK_EQ(peer.got.size(), 1);
        BM(0x0F, 0x08, 0x00);
        setmode(4);
        clear_all_flags();
        peer.ack_enable = true;

        // 中止：清TXREQ中止尚未开始的缓冲，不置ABTF（p.16）；配置模式下TXREQ置位但不发送
        W(0x30, 0x08);
        CHECK_EQ(R(0x30) & 0x08, 0x08);
        CHECK_EQ(STATUS() & 0x04, 0x04);                     // READ STATUS：TXREQ0
        W(0x30, 0x00);
        CHECK_EQ(R(0x30) & 0x78, 0);
        // ABAT：中止所有待发缓冲并置ABTF；ABAT=1期间新的请求也被中止
        W(0x30, 0x08); W(0x40, 0x08); W(0x50, 0x08);
        BM(0x0F, 0x10, 0x10);
        CHECK_EQ(R(0x30) & 0x48, 0x40); CHECK_EQ(R(0x40) & 0x48, 0x40); CHECK_EQ(R(0x50) & 0x48, 0x40);
        W(0x40, 0x08);
        CHECK_EQ(R(0x40) & 0x48, 0x40);
        BM(0x0F, 0x10, 0x00);
        W(0x40, 0x08);
        CHECK_EQ(R(0x40) & 0x48, 0x08);                      // ABAT清除后可再请求，ABTF随TXREQ清0
        W(0x40, 0x00);
        W(0x30, 0); W(0x50, 0);
        // 发送中请求中止：正在发送的帧继续发完（p.16注1）
        if (timed) {
            setmode(0);
            peer.got.clear();
            const Fr big = mk(false, 0x155, 8, {1, 2, 3, 4, 5, 6, 7, 8});
            send_now(0, big);
            wait(ft(big) / 2);
            CHECK(dut.tx_busy());
            W(0x30, 0);                                      // 清TXREQ：请求中止
            BM(0x0F, 0x10, 0x10);                            // ABAT
            CHECK(until([&] { return !dut.tx_busy(); }));
            CHECK_EQ(peer.got.size(), 1);                    // 这一帧仍然发出
            CHECK_EQ(R(0x2C) & 0x04, 0x04);                  // 并且成功
            BM(0x0F, 0x10, 0x00);
            // 发送中的帧失败时随即中止，不再重发（p.16注1）
            clear_all_flags();
            peer.ack_enable = false;
            peer.got.clear();
            send_now(0, big);
            wait(ft(big) / 2);
            W(0x30, 0);
            wait(ft(big));
            wait(100 * bits(1));
            CHECK_EQ(peer.got.size(), 1);
            CHECK_EQ(R(0x30) & 0x08, 0);                     // 失败后TXREQ清除，不重发
            peer.ack_enable = true;
            // 模式请求等发送结束：发送中请求配置模式，OPMOD保持，帧发完后才切换（p.59）
            clear_all_flags();
            peer.got.clear();
            send_now(0, big);
            wait(ft(big) / 4);
            BM(0x0F, 0xE0, 0x80);
            CHECK_EQ(R(0x0E) >> 5, 0);
            CHECK(dut.tx_busy());
            CHECK(until([&] { return (dut.reg(0x0E) >> 5) == 4; }));
            CHECK_EQ(peer.got.size(), 1);
            CHECK_EQ(R(0x2C) & 0x04, 0x04);
        }
        setmode(4);
        clear_all_flags();
    }

    // ======== 7. 回环、只听、配置与睡眠 ========
    {
        fresh();
        config_250k();
        BM(0x2B, 0xFF, 0xFF);
        // 回环：发送缓冲的帧在内部进入接收路径，不上总线，ACK被忽略（p.60）
        peer.ack_enable = false;
        W(0x60, 0x60);                                       // RXB0CTRL.RXM=11：接收任何报文
        setmode(2);
        CHECK_EQ(R(0x0F) >> 5, 2);
        const Fr f = mk(false, 0x1F5, 3, {0x11, 0x22, 0x33});
        const sc_time t0 = sc_time_stamp();
        send_now(1, f);
        CHECK(until([&] { return dut.reg(0x2C) & 0x09; }));
        CHECK_EQ(R(0x2C) & 0x0B, 0x09);                      // RX0IF与TX1IF
        CHECK(peer.got.empty());
        expect_rx(0, f, "loopback");
        if (timed) {
            const sc_time done = sc_time_stamp();
            CHECK(done - t0 >= ft(f));                       // 回环同样占一个帧时间（模型假设）
        }
        CHECK_EQ(R(0x30 + 0x10) & 0x08, 0);
        CHECK_EQ(dut.tec(), 0);
        // 回环模式忽略总线上来的帧，也不应答
        CHECK(!pf(mk(false, 0x7AA, 0)));
        clear_all_flags();
        // 只听模式：不发送、不应答；接收所有帧，不管滤波器与RXM（p.59）
        setmode(4);
        W(0x60, 0x00); W(0x70, 0x00);
        set_filter(0, false, 0x555);
        set_mask(0, 0x7FF, false);
        set_filter(2, false, 0x555);
        set_mask(1, 0x7FF, false);
        W(0x60, 0x04);                                       // BUKT=1：第二帧滚转到RXB1
        setmode(3);
        send_now(2, mk(false, 0x400, 0));                    // 只听模式不发送：TXREQ保持
        if (timed) wait(10 * ft(mk(false, 0x400, 0)));
        else settle();
        CHECK(peer.got.empty());
        CHECK_EQ(R(0x50) & 0x08, 0x08);
        const Fr g = mk(false, 0x123, 1, {0x5A});            // 不匹配任何滤波器
        CHECK(!pf(g));                                       // 不应答
        CHECK_EQ(R(0x2C) & 0x01, 0x01);
        expect_rx(0, g, "listen");
        const Fr h = mk(true, 0x0123456, 0);
        CHECK(!pf(h));
        CHECK_EQ(R(0x2C) & 0x03, 0x03);                      // RXB0已满，第二帧滚转进RXB1（只听模式对两个缓冲都不看滤波器）
        expect_rx(1, h, "listen2");
        clear_all_flags();
        W(0x50, 0);
        W(0x60, 0);
        // 配置模式：总线上的帧被忽略，不应答；发送缓冲不发送
        setmode(4);
        CHECK(!pf(g));
        CHECK_EQ(R(0x2C), 0);
        // 睡眠：SPI仍可读；总线活动在WAKIE置位时置WAKIF并唤醒到只听模式，引起唤醒的帧被忽略（p.59）
        BM(0x2B, 0xFF, 0x40);
        setmode(1);
        CHECK_EQ(R(0x2D), 0);
        CHECK(!pf(g));
        after_ost();
        CHECK_EQ(R(0x2C) & 0x40, 0x40);                      // WAKIF
        CHECK(!INT());
        CHECK_EQ(R(0x0E) & 0x0E, 0x04);                      // ICOD=010（唤醒）
        CHECK_EQ(R(0x0E) >> 5, 3);                           // 唤醒后进入只听模式
        CHECK_EQ(R(0x2C) & 0x03, 0);                         // 引起唤醒的帧没有进入接收缓冲
        BM(0x2C, 0x40, 0);
        // 唤醒后OST期间的帧也被忽略；之后（只听模式）正常接收
        if (timed) {
            CHECK(!pf(g));                                   // peer.send先等帧时间（>8 µs）再发，此时OST已过
        }
        clear_all_flags();
        // WAKIE未置位时，睡眠中的总线活动不唤醒
        setmode(4);
        BM(0x2B, 0xFF, 0x00);
        setmode(1);
        pf(g);
        CHECK_EQ(R(0x0E) >> 5, 1);
        CHECK_EQ(R(0x2C) & 0x40, 0);
        // MCU置WAKIF唤醒：需要WAKIE（p.59）
        BM(0x2C, 0x40, 0x40);
        settle();
        CHECK_EQ(R(0x0E) >> 5, 1);                           // WAKIE=0：仍在睡眠
        BM(0x2C, 0x40, 0);
        BM(0x2B, 0x40, 0x40);
        BM(0x2C, 0x40, 0x40);
        after_ost();
        CHECK_EQ(R(0x0E) >> 5, 3);                           // 唤醒到只听模式
        CHECK(!INT());
        clear_all_flags();
        // 睡眠请求遵守无效REQOP被忽略：请求101不改变模式
        BM(0x0F, 0xE0, 0xA0);
        settle();
        CHECK_EQ(R(0x0E) >> 5, 3);
        // 只听与配置模式清错误计数（p.59–60），正常与回环不清；在这里TEC为0
        setmode(4);
    }

    // ======== 8. 接收：映射、滤波器、屏蔽、滚转、溢出 ========
    {
        fresh();
        config_250k();
        setmode(4);
        // 屏蔽真值表（表4-2，p.33）：屏蔽位0 → 接受；屏蔽1、滤波器0 → 报文0接受、1拒绝；屏蔽1、滤波器1 → 报文1接受、0拒绝
        set_mask(0, 0x0F0, false);
        set_filter(0, false, 0x050);
        set_filter(1, false, 0x0F0);                         // RXF1：位[7:4]=F，所以0x0F0也进RXB0
        set_mask(1, 0x7FF, false);
        for (unsigned i = 2; i < 6; ++i) set_filter(i, false, 0x300 + i);
        setmode(0);
        BM(0x2B, 0x03, 0x03);
        struct M { uint32_t id; bool rx0; };
        const M ms[] = {{0x050, true}, {0x75F, true}, {0x7A5, false}, {0x0F0, true}, {0x15F, true}, {0x040, false}, {0x0A0, false}, {0x5A5, false}};
        // 屏蔽0F0：只比较位[7:4]；滤波器=0x050 → 位[7:4]=5；RXB0接受位[7:4]=5的帧
        for (const M& m : ms) {
            clear_all_flags();
            clear_rx(0); clear_rx(1);
            const Fr f = mk(false, m.id, 0);
            CHECK(pf(f));                                    // 正常模式下对所有无错误的帧应答，不管是否通过滤波（p.7）
            const bool rx0 = R(0x2C) & 1;
            CHECK_EQ(rx0, m.rx0 ? 1 : 0);
            CHECK_EQ(R(0x2C) & 2, 0);
            if (m.rx0) { CHECK_EQ(R(0x60) & 1, m.id == 0x0F0 ? 1 : 0); expect_rx(0, f, "mask"); }  // 0x0F0命中RXF1
        }
        // 滤波器与帧类型：EXIDE=0的滤波器只用于标准帧，EXIDE=1只用于扩展帧，与屏蔽无关（p.23、p.35）
        setmode(4);
        set_mask(0, 0, false);                               // 屏蔽全0：位全部接受
        set_mask(1, 0, false);
        set_filter(0, false, 0x000);                         // 标准帧滤波器
        for (unsigned i = 1; i < 6; ++i) set_filter(i, false, 0x000);
        setmode(0);
        clear_all_flags();
        CHECK(pf(mk(false, 0x2AA, 0)));
        CHECK_EQ(R(0x2C) & 3, 1);                            // 标准帧通过
        clear_all_flags();
        CHECK(pf(mk(true, 0x0AAAAAAA, 0)));
        CHECK_EQ(R(0x2C) & 3, 0);                            // 扩展帧被标准滤波器拒绝
        setmode(4);
        for (unsigned i = 0; i < 6; ++i) set_filter(i, true, 0x00000000);
        setmode(0);
        clear_all_flags();
        CHECK(pf(mk(true, 0x0AAAAAAA, 0)));
        CHECK_EQ(R(0x2C) & 3, 1);                            // 扩展帧通过
        clear_all_flags();
        CHECK(pf(mk(false, 0x2AA, 0)));
        CHECK_EQ(R(0x2C) & 3, 0);                            // 标准帧被扩展滤波器拒绝
        // 扩展帧的29位比较与映射
        setmode(4);
        set_mask(0, 0x1FFFFFFF, true);
        set_mask(1, 0x1FFFFFFF, true);
        set_filter(0, true, 0x1ABCDEF0);
        set_filter(1, true, 0x1ABCDEF1);
        set_filter(2, true, 0x12345678);
        set_filter(3, true, 0x00000001);
        set_filter(4, true, 0x1FFFFFFF);
        set_filter(5, true, 0x0AAAAAAA);
        setmode(0);
        struct E { uint32_t id; int buf; int hit; };
        const E es[] = {{0x1ABCDEF0, 0, 0}, {0x1ABCDEF1, 0, 1}, {0x12345678, 1, 2}, {0x00000001, 1, 3}, {0x1FFFFFFF, 1, 4}, {0x0AAAAAAA, 1, 5}};
        for (const E& e : es) {
            clear_all_flags();
            const Fr f = mk(true, e.id, 2, {0x12, 0x34});
            CHECK(pf(f));
            CHECK_EQ(R(0x2C) & 3, e.buf == 0 ? 1 : 2);
            expect_rx(unsigned(e.buf), f, "ext");
            CHECK_EQ(R(e.buf == 0 ? 0x60 : 0x70) & 7, e.buf == 0 ? (unsigned(e.hit) & 1) : unsigned(e.hit));  // FILHIT
            // RX STATUS（图12-9）：RXnIF、帧类型（扩展、数据）与滤波器号
            CHECK_EQ(RXSTATUS(), (e.buf == 0 ? 0x40 : 0x80) | 0x10 | e.hit);
        }
        clear_all_flags();
        CHECK(pf(mk(true, 0x1ABCDEF2, 0)));                  // 不匹配任何滤波器：丢弃，仍然应答
        CHECK_EQ(R(0x2C) & 3, 0);
        // 标准帧数据字节滤波（p.33，图4-4）：RXFnEID15:0与屏蔽的EID15:0用于数据字节0、1
        setmode(4);
        set_mask(0, 0x7FF, false, 0xFF, 0x0F);               // 数据：字节0全比较，字节1只比较低4位
        set_filter(0, false, 0x123, 0xA5, 0x03);
        set_filter(1, false, 0x7FE, 0, 0);
        setmode(0);
        clear_all_flags();
        CHECK(pf(mk(false, 0x123, 2, {0xA5, 0xF3})));        // 字节1的高4位不比较
        CHECK_EQ(R(0x2C) & 3, 1);
        clear_all_flags();
        CHECK(pf(mk(false, 0x123, 2, {0xA4, 0xF3})));        // 字节0不同
        CHECK_EQ(R(0x2C) & 3, 0);
        CHECK(pf(mk(false, 0x123, 2, {0xA5, 0xF4})));        // 字节1低4位不同
        CHECK_EQ(R(0x2C) & 3, 0);
        CHECK(pf(mk(false, 0x123, 1, {0xA5})));              // 数据不足两字节：缺的字节按0比较，0与03不同（模型假设）
        CHECK_EQ(R(0x2C) & 3, 0);
        CHECK(pf(mk(false, 0x123, 2, {0xA5, 0x03}, false)));
        CHECK_EQ(R(0x2C) & 3, 1);
        clear_all_flags();
        CHECK(pf(mk(false, 0x123, 4, {}, true)));            // 标准远程帧没有数据场，不做数据比较（模型假设）
        CHECK_EQ(R(0x2C) & 3, 1);
        CHECK_EQ(R(0x60) & 0x08, 0x08);                      // RXRTR
        expect_rx(0, mk(false, 0x123, 4, {}, true), "remote");
        CHECK_EQ(RXSTATUS(), 0x40 | 0x08 | 0);               // RXB0、标准远程帧、RXF0
        clear_all_flags();
        // 扩展远程帧：RTR在RXBnDLC[6]（寄存器4-8）
        setmode(4);
        for (unsigned i = 0; i < 6; ++i) set_filter(i, true, 0x00000000);
        set_mask(0, 0, true);
        setmode(0);
        CHECK(pf(mk(true, 0x155AA55, 5, {}, true)));
        CHECK_EQ(R(0x60) & 0x08, 0x08);
        CHECK_EQ(R(0x65) & 0x40, 0x40);
        CHECK_EQ(R(0x65) & 0x0F, 5);
        CHECK_EQ(RXSTATUS() & 0x18, 0x18);
        clear_all_flags();
        // 多个滤波器匹配取编号最小者；RXM=11接收一切
        setmode(4);
        set_mask(0, 0, false); set_mask(1, 0, false);
        for (unsigned i = 0; i < 6; ++i) set_filter(i, false, 0x000);
        W(0x70, 0x00);
        setmode(0);
        CHECK(pf(mk(false, 0x321, 0)));                      // RXF0与RXF1都匹配：命中RXF0，进RXB0
        CHECK_EQ(R(0x2C) & 3, 1);
        CHECK_EQ(R(0x60) & 1, 0);
        clear_all_flags();
        setmode(4);
        set_filter(0, false, 0x7FF); set_filter(1, false, 0x7FF);
        set_mask(0, 0x7FF, false);
        W(0x70, 0x60);                                       // RXB1CTRL.RXM=11
        set_filter(2, false, 0x7FF); set_filter(3, false, 0x7FF); set_filter(4, false, 0x7FF); set_filter(5, false, 0x7FF);
        set_mask(1, 0x7FF, false);
        setmode(0);
        CHECK(pf(mk(false, 0x321, 0)));                      // RXB0不接受，RXB1的RXM=11接收一切
        CHECK_EQ(R(0x2C) & 3, 2);
        CHECK_EQ(RXSTATUS() & 0xD8, 0x80);                   // RXB1、标准数据帧；RXM=11时滤波器命中号手册未规定（模型取0），不比较
        clear_all_flags();
    }

    // ======== 9. 滚转、溢出、RXnIF锁定、READ RX BUFFER ========
    {
        fresh();
        config_250k();
        setmode(4);
        set_mask(0, 0x7FF, false); set_mask(1, 0x7FF, false);
        set_filter(0, false, 0x100); set_filter(1, false, 0x101);
        for (unsigned i = 2; i < 6; ++i) set_filter(i, false, 0x200 + i);
        setmode(0);
        // 9a. BUKT=0：RXB0满后再来RXB0的帧 → RX0OVR，新帧丢弃，RXB0内容不变（p.26，图4-3）
        const Fr a = mk(false, 0x100, 2, {1, 2}), b = mk(false, 0x100, 2, {3, 4});
        CHECK(pf(a));
        CHECK_EQ(R(0x2C) & 3, 1);
        CHECK(pf(b));
        CHECK_EQ(R(0x2C) & 3, 1);
        CHECK_EQ(R(0x2D) & 0xC0, 0x40);                      // RX0OVR
        CHECK_EQ(R(0x2C) & 0x20, 0x20);                      // ERRIF
        expect_rx(0, a, "lockout");                          // RXnIF锁定：旧内容保持
        BM(0x2D, 0x40, 0);                                   // MCU清RX0OVR
        CHECK_EQ(R(0x2D) & 0xC0, 0);
        // READ RX BUFFER（图12-3）：n选缓冲，m选从SIDH还是D0开始；CS升高清RXnIF
        std::vector<uint8_t> v = RXBUF(0, 0, 13);
        CHECK(v == rx_regs(a));
        CHECK_EQ(R(0x2C) & 1, 0);                            // RX0IF已清
        CHECK(pf(b));                                        // 现在能接收
        v = RXBUF(0, 1, 2);                                  // m=1：从RXB0D0起
        CHECK(v == std::vector<uint8_t>({3, 4}));
        CHECK_EQ(R(0x2C) & 1, 0);
        clear_all_flags();
        // 9b. BUKT=1：RXB0满时，RXB0的帧滚转到RXB1，FILHIT反映命中的滤波器0/1（p.23、p.28）
        W(0x60, 0x04);
        CHECK_EQ(R(0x60), 0x06);                             // BUKT与它的只读副本BUKT1
        const Fr c = mk(false, 0x101, 1, {0x77});
        CHECK(pf(c));                                        // 命中RXF1 → RXB0
        CHECK_EQ(R(0x2C) & 3, 1);
        CHECK_EQ(R(0x60) & 7, 0x07);                         // BUKT BUKT1 FILHIT0=1
        CHECK(pf(c));                                        // 滚转到RXB1
        CHECK_EQ(R(0x2C) & 3, 3);
        CHECK_EQ(R(0x2D) & 0xC0, 0);
        CHECK_EQ(R(0x70) & 7, 1);                            // RXB1CTRL.FILHIT=001：RXF1（仅BUKT=1时出现）
        expect_rx(1, c, "rollover");
        CHECK_EQ(RXSTATUS() & 0xC7, 0xC1);                   // 两个缓冲都有报文，RXB0优先：RXF1
        v = RXBUF(0, 0, 1);                                  // 读走RXB0
        CHECK_EQ(RXSTATUS() & 0xC7, 0x80 | 7);               // 只剩RXB1，来自RXB0的滚转：111（RXF1滚转）
        const Fr d = mk(false, 0x100, 0);
        CHECK(pf(d));                                        // RXB0空了，直接进RXB0
        CHECK_EQ(R(0x2C) & 3, 3);
        CHECK(pf(d));                                        // 两个缓冲都满：RX1OVR（滚转目标满）
        CHECK_EQ(R(0x2D) & 0xC0, 0x80);
        BM(0x2D, 0x80, 0);
        // 9c. 滚转的是RXF0：FILHIT=000，RX STATUS编码110
        clear_all_flags();
        CHECK(pf(d));
        CHECK(pf(d));
        CHECK_EQ(R(0x70) & 7, 0);
        CHECK_EQ(RXSTATUS() & 0xC7, 0xC0);
        clear_rx(0);
        CHECK_EQ(RXSTATUS() & 0xC7, 0x80 | 6);
        clear_all_flags();
        // 9d. 直接命中RXB1的滤波器（RXF2–5），RX1IF置位时再来 → RX1OVR；FILHIT=滤波器号
        for (unsigned i = 2; i < 6; ++i) {
            clear_all_flags();
            CHECK(pf(mk(false, 0x200 + i, 0)));
            CHECK_EQ(R(0x2C) & 3, 2);
            CHECK_EQ(R(0x70) & 7, i);
            CHECK_EQ(RXSTATUS() & 0xC7, 0x80 | i);
        }
        CHECK(pf(mk(false, 0x203, 0)));
        CHECK_EQ(R(0x2D) & 0xC0, 0x80);
        BM(0x2D, 0x80, 0);
        // READ RX BUFFER n=1：m=0从RXB1SIDH起
        v = RXBUF(1, 0, 5);
        CHECK_EQ(v[0], 0x200 >> 3);
        CHECK_EQ(R(0x2C) & 2, 0);
        // 9e. 滤波命中后寄存器映射：标准帧SIDL含SRR（=RTR）、IDE=0；EID8/EID0为0；DLC>8照存
        clear_all_flags();
        const Fr e = mk(false, 0x100, 12, {1, 2, 3, 4, 5, 6, 7, 8});
        CHECK(pf(e));
        CHECK_EQ(R(0x65) & 0x0F, 12);
        expect_rx(0, e, "dlc12");
        CHECK_EQ(R(0x62) & 0x18, 0);
        clear_all_flags();
    }

    // ======== 10. 中断标志、INT与ICOD（p.51–54） ========
    {
        fresh();
        // MCU可以写CANINTF的任何位（置位同样产生中断，p.51）；INT = CANINTF & CANINTE ≠ 0
        W(0x2B, 0x00);
        W(0x2C, 0xFF);
        CHECK(INT());
        CHECK_EQ(R(0x0E) & 0x0E, 0);
        struct P { uint8_t flag; unsigned code; };
        const P ps[] = {{0x20, 1}, {0x80, 1}, {0x40, 2}, {0x04, 3}, {0x08, 4}, {0x10, 5}, {0x01, 6}, {0x02, 7}};
        for (const P& p : ps) {                              // 单个已使能的中断：ICOD为该中断的码
            W(0x2B, p.flag);
            W(0x2C, p.flag);
            CHECK(!INT());
            CHECK_EQ(R(0x0E) & 0x0E, p.code << 1);
            W(0x2C, 0);
            CHECK(INT());
            CHECK_EQ(R(0x0E) & 0x0E, 0);
        }
        // 优先级：编号小的先（表7-1）：错误 > 唤醒 > TX0 > TX1 > TX2 > RX0 > RX1；INT保持低直到全部清除
        W(0x2B, 0xFF);
        W(0x2C, 0xFF);
        const unsigned order[] = {0xA0, 0x40, 0x04, 0x08, 0x10, 0x01, 0x02};   // 依次清除的位
        const unsigned codes[] = {2, 3, 4, 5, 6, 7, 0};                         // 清除后的ICOD
        CHECK_EQ(R(0x0E) & 0x0E, 1 << 1);
        for (unsigned i = 0; i < 7; ++i) {
            BM(0x2C, uint8_t(order[i]), 0);
            CHECK_EQ(R(0x0E) & 0x0E, codes[i] << 1);
            CHECK(INT() == (i == 6));
        }
        // 只有已使能的才反映：CANINTE=RX0IE，标志=全部
        W(0x2B, 0x01);
        W(0x2C, 0xFF);
        CHECK_EQ(R(0x0E) & 0x0E, 6 << 1);
        W(0x2B, 0x00);
        CHECK(INT());
        CHECK_EQ(R(0x0E) & 0x0E, 0);                         // 标志仍在，但没有已使能的
        CHECK_EQ(R(0x2C), 0xFF);
        W(0x2B, 0x80);
        CHECK(!INT());                                // 使能后立即有效
        CHECK_EQ(R(0x0E) & 0x0E, 1 << 1);
        W(0x2C, 0);
        W(0x2B, 0);
        // 接收中断：RXnIE使能时，收到帧后INT有效（p.51“EOF之后立即激活”）；READ RX BUFFER清标志时INT撤销
        setmode(4);
        config_250k();
        W(0x60, 0x60); W(0x70, 0x60);
        W(0x2B, 0x03);
        setmode(0);
        const sc_time tq0 = sc_time_stamp();
        const Fr f = mk(false, 0x321, 0);
        const bool ack = peer.send(f, ft(f));
        CHECK(ack);
        CHECK(!INT());                                // b_transport返回时INT已经（至少已在同一delta内）有效
        (void)tq0;
        CHECK_EQ(R(0x0E) & 0x0E, 6 << 1);
        RXBUF(0, 0, 1);
        CHECK(INT());
        // 溢出错误 → ERRIF（需ERRIE才有INT）；两个缓冲的RXM=11，帧都先送RXB0，BUKT=0时RXB0满即溢出
        W(0x2B, 0x20);
        pf(f);                                               // RXB0
        CHECK(INT());                                 // 只有RX0IF，ERRIE使能的是错误中断
        pf(f);                                               // RXB0满：RX0OVR与ERRIF
        CHECK_EQ(R(0x2D) & 0xC0, 0x40);
        CHECK(!INT());
        CHECK_EQ(R(0x0E) & 0x0E, 1 << 1);
        clear_all_flags();
    }

    // ======== 11. RXnBF与TXnRTS引脚（p.16、p.24–25、表4-1） ========
    {
        fresh();
        config_250k();
        setmode(4);
        set_mask(0, 0, false); set_mask(1, 0, false);
        for (unsigned i = 0; i < 6; ++i) set_filter(i, false, 0x000);
        W(0x60, 0x60); W(0x70, 0x60);
        // 禁用：高阻
        CHECK_EQ(rxbf_oe.read().to_uint(), 0);
        // 数字输出：BnBFE=1、BnBFM=0，电平取BnBFS；读回BnBFS
        W(0x0C, 0x1C);                                       // B0BFS=1，B1BFS=0，两脚使能
        settle();
        CHECK_EQ(rxbf_oe.read().to_uint(), 3);
        CHECK_EQ(rxbf_n.read().to_uint(), 1);
        CHECK_EQ(R(0x0C), 0x1C);
        BM(0x0C, 0x30, 0x20);                                // 用BIT MODIFY改BnBFS：B1BFS=1，B0BFS=0
        settle();
        CHECK_EQ(rxbf_n.read().to_uint(), 2);
        BM(0x0C, 0x08, 0x00);                                // 关闭RX1BF
        settle();
        CHECK_EQ(rxbf_oe.read().to_uint(), 1);
        // 中断模式：BnBFE=1、BnBFM=1，RXnIF置位时为低，清除后为高；与RXnIE无关；BnBFS读0
        W(0x0C, 0x0F);
        settle();
        CHECK_EQ(rxbf_oe.read().to_uint(), 3);
        CHECK_EQ(rxbf_n.read().to_uint(), 3);
        CHECK_EQ(R(0x0C), 0x0F);
        W(0x0C, 0x3F);
        CHECK_EQ(R(0x0C), 0x0F);                             // 中断模式下BnBFS读0
        W(0x0C, 0x0F);
        setmode(0);
        CHECK(pf(mk(false, 0x123, 0)));
        settle();
        CHECK_EQ(rxbf_n.read().to_uint(), 2);                // RX0BF低
        CHECK(INT());                                 // RX0IE未使能，INT不动
        CHECK(pf(mk(false, 0x124, 0)));                      // RXB0满、BUKT=0：溢出，RXB1不接收（RXM=11且先送RXB0）
        CHECK_EQ(rxbf_n.read().to_uint(), 2);
        BM(0x2C, 0x01, 0);
        settle();
        CHECK_EQ(rxbf_n.read().to_uint(), 3);
        W(0x2D, 0);
        // 滚转进RXB1时RX1BF变低
        W(0x60, 0x64);                                       // RXM=11、BUKT=1
        CHECK(pf(mk(false, 0x123, 0)));
        CHECK(pf(mk(false, 0x124, 0)));
        settle();
        CHECK_EQ(rxbf_n.read().to_uint(), 0);
        clear_all_flags();
        W(0x0C, 0);
        settle();
        CHECK_EQ(rxbf_oe.read().to_uint(), 0);
        W(0x60, 0x60);

        // TXnRTS：RTS模式（TXRTSCTRL.BnRTSM=1，仅配置模式可写）下降沿请求发送；数字输入模式读引脚（寄存器3-2，p.19）
        setmode(4);
        W(0x0D, 0x00);
        CHECK_EQ(R(0x0D), 0x38);                             // 三个引脚都为高
        txrts_n.write(0x5);                                  // TX1RTS低
        settle();
        CHECK_EQ(R(0x0D), 0x28);
        txrts_n.write(0x7);
        settle();
        W(0x0D, 0x05);                                       // TX0RTS、TX2RTS为RTS模式，TX1RTS数字输入
        CHECK_EQ(R(0x0D), 0x05 | 0x10);                      // RTS模式的引脚读0，数字输入读引脚
        setmode(0);
        W(0x0D, 0x07);                                       // 非配置模式写入被忽略
        CHECK_EQ(R(0x0D), 0x15);
        peer.got.clear();
        load(0, mk(false, 0x300, 0), 0);
        load(1, mk(false, 0x301, 0), 0);
        load(2, mk(false, 0x302, 0), 0);
        txrts_n.write(0x6);                                  // TX0RTS下降沿
        CHECK(until([&] { return dut.reg(0x2C) & 0x04; }));
        CHECK_EQ(peer.got.size(), 1);
        CHECK_EQ(R(0x40) & 0x08, 0);
        txrts_n.write(0x2);                                  // TX1RTS（数字输入模式）与TX2RTS同时下降：只有TX2RTS请求发送
        CHECK(until([&] { return dut.reg(0x2C) & 0x10; }));
        CHECK_EQ(peer.got.size(), 2);
        CHECK_EQ(peer.got[1].f.id, 0x302);
        CHECK_EQ(R(0x40) & 0x08, 0);                         // TXB1没有被请求
        txrts_n.write(0x7);                                  // 上升沿不请求
        settle();
        CHECK_EQ(peer.got.size(), 2);
        clear_all_flags();
        setmode(4);
        W(0x0D, 0);
    }

    // ======== 12. 复位 ========
    {
        fresh();
        config_250k();
        setmode(4);
        set_filter(3, true, 0x1234567);
        set_mask(1, 0x1FFFFFFF, true);
        W(0x2B, 0xFF);
        W(0x0C, 0x1C);
        setmode(0);
        W(0x2C, 0x55);
        const Fr big = mk(false, 0x155, 8, {1, 2, 3, 4, 5, 6, 7, 8});
        peer.got.clear();
        send_now(0, big);
        if (timed) {
            wait(ft(big) / 2);
            CHECK(dut.tx_busy());
        }
        // RESET引脚：寄存器取复位值、配置模式、打断发送；INT与RXnBF撤销（p.57）
        reset_n.write(false);
        wait(SC_ZERO_TIME);
        settle();
        CHECK(!dut.tx_busy());
        CHECK_EQ(dut.mode(), 4);
        CHECK(INT());
        CHECK_EQ(rxbf_oe.read().to_uint(), 0);
        const Rsp rr = X({0x03, 0x0E, 0});                   // 复位期间不应答
        CHECK(rr.st == TLM_ADDRESS_ERROR_RESPONSE && rr.miso.empty());
        if (timed) wait(2, SC_US);
        reset_n.write(true);
        wait(SC_ZERO_TIME);
        if (timed) {
            const Rsp r2 = X({0x03, 0x0E, 0});               // 释放后OST（128个OSC周期=8 µs）内仍不应答
            CHECK(r2.st == TLM_ADDRESS_ERROR_RESPONSE);
            wait(10, SC_US);
            wait(ft(big));
            CHECK(peer.got.empty());                         // 被打断的帧没有发出
        }
        settle();
        const std::vector<uint8_t> all = RD(0x00, 0x80);
        for (unsigned a = 0; a < 0x80; ++a) {
            unsigned exp = 0;
            if ((a & 0x0F) == 0x0E) exp = 0x80;
            else if ((a & 0x0F) == 0x0F) exp = 0x87;
            else if (a == 0x0D) exp = 0x38;
            CHECK_EQ(all[a], exp);
        }
        CHECK_EQ(dut.tec(), 0);
        // SPI RESET指令：等同RESET引脚（p.65）
        setmode(4);
        config_250k();
        W(0x2B, 0x0F);
        setmode(1);
        CHECK_EQ(dut.mode(), 1);
        XK({0xC0});
        CHECK_EQ(dut.mode(), 4);
        if (timed) {
            const Rsp r3 = X({0x03, 0x2A, 0});
            CHECK(r3.st == TLM_ADDRESS_ERROR_RESPONSE);      // 复位后的OST期间不应答
            wait(8, SC_US);
        }
        CHECK_EQ(R(0x2A), 0);
        CHECK_EQ(R(0x2B), 0);
        CHECK_EQ(R(0x0F), 0x87);
        peer.ack_enable = true;
    }

    // ======== 13. 功耗（定时运行） ========
    if (timed) {
        // 非睡眠状态取IDD典型值5 mA×5.0 V=25 mW；睡眠取IDDS典型值1 uA×5.0 V=0.005 mW（p.1）
        fresh();
        setmode(4);
        double e0 = dut.energy_nj();
        sc_time t0 = sc_time_stamp();
        wait(1, SC_MS);
        CHECK_NEAR(dut.energy_nj() - e0, 25.0 * 1e-3 * 1e6, 1e-6);   // 1 ms × 25 mW = 25000 nJ
        setmode(1);
        e0 = dut.energy_nj();
        t0 = sc_time_stamp();
        wait(1, SC_MS);
        CHECK_NEAR(dut.energy_nj() - e0, 0.005 * 1e-3 * 1e6, 1e-9);  // 5 nJ
        CHECK_EQ(R(0x0E) >> 5, 1);
        // 总线唤醒后回到工作电流
        BM(0x2B, 0x40, 0x40);
        pf(mk(false, 0x100, 0));
        after_ost();
        CHECK_EQ(R(0x0E) >> 5, 3);
        e0 = dut.energy_nj();
        wait(1, SC_MS);
        CHECK_NEAR(dut.energy_nj() - e0, 25.0 * 1e-3 * 1e6, 1e-6);
        (void)t0;
    } else {
        CHECK_EQ(unsigned(dut.energy_nj()), 0);
    }

    done = true;
    sc_stop();
}

int sc_main(int argc, char* argv[]) {
    std::string config_file = "../json/mcp2515.json";
    bool timed = true;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) timed = false;
        else config_file = argv[i];
    }
    sc_report_handler::set_handler(count_warnings);
    // 在配置副本上改参数：功能运行时关闭timing_enabled；越界副本用来检查valid_range
    const std::string file1 = timed ? "mcp2515_test.json" : "mcp2515_untimed.json";
    const std::string file_bad = "mcp2515_bad.json";
    {
        std::ifstream in(config_file);
        nlohmann::json cfg = nlohmann::json::parse(in);
        nlohmann::json bad = cfg;
        if (!timed) cfg["timing_enabled"]["value"] = false;
        bad["oscillator_frequency"]["value"] = 50.0e6;  // 超出valid_range [1 MHz, 40 MHz]
        std::ofstream(file1) << cfg.dump(4);
        std::ofstream(file_bad) << bad.dump(4);
    }
    bool thrown = false;
    try { MCP2515 bad_dut("bad", file_bad); } catch (const std::exception&) { thrown = true; }
    CHECK(thrown);
    thrown = false;
    try { MCP2515 bad_dut("bad2", "no_such_file.json"); } catch (const std::exception&) { thrown = true; }
    CHECK(thrown);

    sc_signal<bool> int_n("int_n"), reset_n("reset_n");
    sc_signal<sc_dt::sc_uint<2>> rxbf_n("rxbf_n"), rxbf_oe("rxbf_oe");
    sc_signal<sc_dt::sc_uint<3>> txrts_n("txrts_n");
    MCP2515 dut("mcp2515", file1);
    CanPeer peer("peer");
    dut.int_n(int_n);
    dut.rxbf_n(rxbf_n);
    dut.rxbf_oe(rxbf_oe);
    dut.txrts_n(txrts_n);
    dut.reset_n(reset_n);
    dut.can_tx.bind(peer.rx);
    peer.tx.bind(dut.can_rx);
    txrts_n.write(7);  // 内部上拉：未驱动的引脚为高
    reset_n.write(true);
    Host host("host", dut, peer, int_n, rxbf_n, rxbf_oe, txrts_n, reset_n, timed);
    host.spi.bind(dut.spi);

    wave::SignalObserver wave_pins("wave_pins"); sc_start(sc_time(100, SC_SEC));  // 有限时间上限；run()结束时调用sc_stop
    if (!host.done) { ++failures; std::printf("FAIL host run did not finish\n"); }
    std::printf("%s (%s): %d checks, %d failures\n", failures ? "FAILED" : "PASSED",
                timed ? "timed" : "untimed", checks, failures);
    return failures ? 1 : 0;
}
