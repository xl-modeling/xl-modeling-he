#include "wave_observer.h"
// LAN9514模型测试平台：上电启动时序、集线器配置字节默认值与枚举、端口1–5（含内部以太网控制器）供电与状态、
// 以太网控制器枚举与描述符、寄存器读写与非法偏移、USB→以太网（TX命令字、补零与FCS、标志位、FIFO满NAK、清空、线路时间精确值）、
// 以太网→USB（RX状态字、RXDOFF、MEF多帧、地址过滤：本机／广播／组播哈希／全部组播／混杂、FCS与长度错误、FIFO溢出）、
// 中断端点与链路变化、全双工与半双工线路占用、10／100 Mbit/s、USB高速与全速主机、过流、挂起模式功耗、nRESET、功耗与能耗
// 用法：lan9514 [config.json] [--untimed]
//   --untimed：timing_enabled改为false后运行，只检查功能
// 三个场景各用一个实例：A 100 Mbit/s全双工＋高速主机（默认）；B 10 Mbit/s半双工＋全速主机＋小FIFO；C 总线供电＋端口2禁用＋成组供电与成组过流。
// 下游设备与以太网对端都是本测试平台内的桩，不编译其他芯粒源码：外部口2全速、3高速、4低速、5不接。
// 配置副本写入当前目录（ctest中为构建目录），源json不被修改。
#include "lan9514.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <nlohmann/json.hpp>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

using namespace sc_core;
using namespace tlm;
using Hs = LAN9514::Handshake;
using Ty = LAN9514::TransferType;
using Spd = LAN9514::Speed;
using Ev = LAN9514::BusEvent;
using Bytes = std::vector<uint8_t>;

static int failures = 0, checks = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failures; \
    std::printf("FAIL %s:%d %s @%s\n", __FILE__, __LINE__, #cond, sc_time_stamp().to_string().c_str()); } } while (0)

static int warnings = 0;  // 未建模功能收到命令时的SC_REPORT_WARNING计数
static void report_handler(const sc_report& rep, const sc_actions& act) {
    if (rep.get_severity() == SC_WARNING) ++warnings;
    else sc_report_handler::default_handler(rep, act);
}

namespace {

// 一次USB传输的线上时间（秒），与模型的wire_time相同的公式：载荷＋控制传输的8字节SETUP＋每包开销
double wire_s(unsigned n, bool control, double bps, unsigned mps, unsigned overhead) {
    const unsigned dp = n ? (n + mps - 1) / mps : 0;
    const unsigned packets = control ? dp + 2 : std::max(1u, dp);
    return (n + (control ? 8 : 0) + packets * overhead) * 8.0 / bps;
}
bool near(double a, double b) { return std::fabs(a - b) < 1e-11; }  // 10 ps，sc_time分辨率为1 ps
// 以太网帧线路时间（秒）与帧间隔
double eth_s(unsigned bytes, unsigned mbps) { return (bytes + 8) * 8.0 / (mbps * 1e6); }
double ifg_s(unsigned mbps) { return 96.0 / (mbps * 1e6); }

// 测试侧的CRC：FCS（反射CRC-32）与组播哈希（大端CRC-32），用已知向量"123456789"校验算法本身
uint32_t crc32_ref(const uint8_t* p, std::size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < n; ++i) {
        c ^= p[i];
        for (int b = 0; b < 8; ++b) c = (c >> 1) ^ ((c & 1) ? 0xEDB88320u : 0);
    }
    return ~c;
}
uint32_t crc32_be(const uint8_t* p, std::size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < n; ++i) {
        c ^= uint32_t(p[i]) << 24;
        for (int b = 0; b < 8; ++b) c = (c & 0x80000000u) ? (c << 1) ^ 0x04C11DB7u : (c << 1);
    }
    return c;
}
Bytes with_fcs(Bytes f) {
    const uint32_t c = crc32_ref(f.data(), f.size());
    for (int i = 0; i < 4; ++i) f.push_back(uint8_t(c >> (8 * i)));
    return f;
}
// 不含FCS的帧：DA(6) SA(6) 类型(2) 载荷；载荷按序号填充
Bytes make_frame(const std::array<uint8_t, 6>& da, unsigned total_no_fcs, uint8_t seed = 0) {
    Bytes f(da.begin(), da.end());
    const uint8_t sa[6] = {0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0x01};
    f.insert(f.end(), sa, sa + 6);
    f.push_back(0x08);
    f.push_back(0x00);
    while (f.size() < total_no_fcs) f.push_back(uint8_t(seed + f.size()));
    return f;
}
const std::array<uint8_t, 6> kMac = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};  // 本机MAC
const std::array<uint8_t, 6> kBcast = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
const std::array<uint8_t, 6> kMcast = {0x01, 0x00, 0x5E, 0x00, 0x00, 0xFB};
const std::array<uint8_t, 6> kOther = {0x02, 0x99, 0x99, 0x99, 0x99, 0x99};

// USB设备桩：探测时回写速率；总线复位使地址回到0；按地址认领传输；批量OUT保存数据，IN回环；中断IN返回4字节；控制IN返回全0xA5。
struct UsbDevice : sc_module {
    tlm_utils::simple_target_socket<UsbDevice> usb;
    Spd spd;
    uint8_t addr = 0;
    bool suspended = false;
    Bytes stored;  // 最近一次批量OUT的数据

    UsbDevice(sc_module_name n, Spd s) : sc_module(n), usb("usb"), spd(s) {
        usb.register_b_transport(this, &UsbDevice::b_transport);
    }
    void b_transport(tlm_generic_payload& t, sc_time&) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", t);
        LAN9514::UsbExtension& e = *t.get_extension<LAN9514::UsbExtension>();
        if (t.get_command() == TLM_IGNORE_COMMAND) {
            if (e.bus_event == Ev::reset) { addr = 0; suspended = false; }
            if (e.bus_event == Ev::suspend) suspended = true;
            if (e.bus_event == Ev::resume) suspended = false;
            e.speed = spd;
            t.set_response_status(TLM_OK_RESPONSE);
            return;
        }
        if (e.device_address != addr) {
            t.set_response_status(TLM_ADDRESS_ERROR_RESPONSE);
            return;
        }
        e.handshake = Hs::ack;
        t.set_response_status(TLM_OK_RESPONSE);
        const unsigned n = t.get_data_length();
        unsigned char* d = t.get_data_ptr();
        if (e.type == Ty::control) {
            if (e.setup.bmRequestType == 0x00 && e.setup.bRequest == 5) addr = uint8_t(e.setup.wValue);
            else if (e.in) { std::fill(d, d + n, uint8_t(0xA5)); e.actual_length = n; }
            return;
        }
        if (e.type == Ty::interrupt) {
            const unsigned m = std::min(n, 4u);
            for (unsigned i = 0; i < m; ++i) d[i] = uint8_t(i + 1);
            e.actual_length = m;
            return;
        }
        if (!e.in) {
            stored.assign(d, d + n);
            e.actual_length = n;
        } else {
            const unsigned m = std::min<unsigned>(n, unsigned(stored.size()));
            std::copy(stored.begin(), stored.begin() + m, d);
            e.actual_length = m;
        }
    }
};

// 以太网对端桩：记录hub的eth_tx上收到的帧与到达时刻；send()从hub的eth_rx送入一帧（调用者须在SC_THREAD中）
struct EthPeer : sc_module {
    tlm_utils::simple_target_socket<EthPeer> rx;     // 接hub.eth_tx
    tlm_utils::simple_initiator_socket<EthPeer> tx;  // 接hub.eth_rx
    std::vector<Bytes> got;                          // 收到的帧
    std::vector<sc_time> when;                       // 到达时刻（帧末位）

    EthPeer(sc_module_name n) : sc_module(n), rx("rx"), tx("tx") { rx.register_b_transport(this, &EthPeer::b_transport); }
    void b_transport(tlm_generic_payload& t, sc_time&) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", t);
        got.emplace_back(t.get_data_ptr(), t.get_data_ptr() + t.get_data_length());
        when.push_back(sc_time_stamp());
        t.set_response_status(TLM_OK_RESPONSE);
    }
    void send(const Bytes& frame) {
        Bytes f = frame;
        tlm_generic_payload t;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_data_ptr(f.data());
        t.set_data_length(unsigned(f.size()));
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        sc_time d = SC_ZERO_TIME;
        wave::transport(std::string(this->name()) + ".tx", tx, t, d);
    }
};

struct Rig : sc_module {
    bool timed;
    int scen;
    sc_signal<bool> nreset, vbus, link, ocs[4], pwr[4], fdx_n, lnk_n, spd_n;
    LAN9514 hub;
    UsbDevice d2, d3, d4;  // 外部口2全速、3高速、4低速；口5不接
    EthPeer peer;
    tlm_utils::simple_initiator_socket<Rig> host_port;  // 主机侧：接集线器上游口
    uint8_t ha = 0;   // 主机当前使用的集线器地址
    uint8_t ea = 0;   // 以太网控制器的USB地址
    bool fs_host = false;

    struct Xfer {  // 一次USB传输的结果
        tlm_response_status status = TLM_INCOMPLETE_RESPONSE;
        Hs hs = Hs::none;
        unsigned actual = 0;
        Bytes data;
    };

    SC_HAS_PROCESS(Rig);
    Rig(sc_module_name n, const std::string& cfg, bool t, int s)
        : sc_module(n), timed(t), scen(s), hub("hub", cfg), d2("d2", Spd::full), d3("d3", Spd::high), d4("d4", Spd::low),
          peer("peer"), host_port("host_port") {
        host_port.bind(hub.upstream);
        hub.downstream[0].bind(d2.usb);
        hub.downstream[1].bind(d3.usb);
        hub.downstream[2].bind(d4.usb);
        hub.eth_tx.bind(peer.rx);
        peer.tx.bind(hub.eth_rx);
        hub.nreset(nreset);
        hub.vbus_det(vbus);
        hub.eth_link(link);
        for (unsigned i = 0; i < 4; ++i) {
            hub.ocs_n[i](ocs[i]);
            hub.prtpwr[i](pwr[i]);
            ocs[i].write(true);
        }
        hub.led_fdx_n(fdx_n);
        hub.led_lnk_n(lnk_n);
        hub.led_spd_n(spd_n);
        nreset.write(true);
        vbus.write(true);
        link.write(true);
        SC_THREAD(host);
    }

    // ---- USB主机辅助 ----
    Xfer send(Ty type, uint8_t addr, uint8_t ep, bool in, const LAN9514::SetupPacket& s, Bytes data) {
        LAN9514::UsbExtension e;
        e.device_address = addr;
        e.endpoint = ep;
        e.type = type;
        e.in = in;
        e.setup = s;
        tlm_generic_payload t;
        t.set_command(in ? TLM_READ_COMMAND : TLM_WRITE_COMMAND);
        t.set_data_ptr(data.data());
        t.set_data_length(unsigned(data.size()));
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        t.set_extension(&e);
        sc_time d = SC_ZERO_TIME;
        wave::transport(std::string(this->name()) + ".usb", host_port, t, d);
        t.clear_extension(&e);  // 扩展在栈上，载荷析构前摘下
        Xfer r;
        r.status = t.get_response_status();
        r.hs = e.handshake;
        r.actual = e.actual_length;
        r.data = data;
        return r;
    }
    static LAN9514::SetupPacket setup(uint8_t rt, uint8_t rq, uint16_t val, uint16_t idx, uint16_t len) {
        LAN9514::SetupPacket s;
        s.bmRequestType = rt;
        s.bRequest = rq;
        s.wValue = val;
        s.wIndex = idx;
        s.wLength = len;
        return s;
    }
    Xfer ctrl(uint8_t addr, uint8_t rt, uint8_t rq, uint16_t val, uint16_t idx, uint16_t len, Bytes out = {}) {
        const bool in = (rt & 0x80) != 0;
        return send(Ty::control, addr, 0, in, setup(rt, rq, val, idx, len), in ? Bytes(len) : out);
    }
    Xfer bulk_out(uint8_t addr, uint8_t ep, Bytes d) { return send(Ty::bulk, addr, ep, false, LAN9514::SetupPacket(), d); }
    Xfer bulk_in(uint8_t addr, uint8_t ep, unsigned len) { return send(Ty::bulk, addr, ep, true, LAN9514::SetupPacket(), Bytes(len)); }
    Xfer intr_in(uint8_t addr, uint8_t ep, unsigned len) { return send(Ty::interrupt, addr, ep, true, LAN9514::SetupPacket(), Bytes(len)); }
    tlm_response_status bus_event(Ev ev, Spd host_speed = Spd::high) {
        LAN9514::UsbExtension e;
        e.bus_event = ev;
        e.speed = host_speed;
        tlm_generic_payload t;
        t.set_command(TLM_IGNORE_COMMAND);
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        t.set_extension(&e);
        sc_time d = SC_ZERO_TIME;
        wave::transport(std::string(this->name()) + ".usb", host_port, t, d);
        t.clear_extension(&e);
        return t.get_response_status();
    }
    static unsigned le(const Bytes& b, unsigned off = 0) {
        return unsigned(b[off]) | (unsigned(b[off + 1]) << 8) | (unsigned(b[off + 2]) << 16) | (unsigned(b[off + 3]) << 24);
    }
    unsigned port_status(unsigned l) {
        const Xfer r = ctrl(ha, 0xA3, 0, 0, uint16_t(l), 4);
        return r.hs == Hs::ack ? le(r.data) : 0xFFFFFFFFu;
    }
    unsigned hub_status() { return le(ctrl(ha, 0xA0, 0, 0, 0, 4).data); }
    unsigned change_bitmap(Hs* h = nullptr) {
        const Xfer r = intr_in(ha, 1, 1);
        if (h) *h = r.hs;
        return r.hs == Hs::ack ? r.data[0] : 0;
    }
    bool wait_change(unsigned l) {
        for (int i = 0; i < 200; ++i) {
            if (change_bitmap() & (1u << l)) return true;
            wait(500, SC_US);
        }
        return false;
    }
    void feature(bool set, unsigned l, unsigned f) { ctrl(ha, 0x23, set ? 3 : 1, uint16_t(f), uint16_t(l), 0); }
    void enum_port(unsigned l, uint8_t new_addr) {
        feature(false, l, 16);
        CHECK(ctrl(ha, 0x23, 3, 4, uint16_t(l), 0).hs == Hs::ack);
        CHECK(wait_change(l));
        const unsigned st = port_status(l);
        CHECK((st & 0x2) != 0 && (st & 0x10) == 0 && ((st >> 16) & 0x10) != 0);
        feature(false, l, 20);
        CHECK(ctrl(0, 0x00, 5, new_addr, 0, 0).hs == Hs::ack);
    }
    void hub_up() {
        CHECK(ctrl(0, 0x00, 5, 1, 0, 0).hs == Hs::ack);
        ha = 1;
        CHECK(ctrl(ha, 0x00, 9, 1, 0, 0).hs == Hs::ack);
    }
    void power_all(unsigned n) { for (unsigned l = 1; l <= n; ++l) feature(true, l, 8); }

    // ---- 以太网控制器辅助 ----
    void reg_write(unsigned off, uint32_t v) {
        ctrl(ea, 0x40, 0xA0, 0, uint16_t(off), 4, Bytes{uint8_t(v), uint8_t(v >> 8), uint8_t(v >> 16), uint8_t(v >> 24)});
    }
    uint32_t reg_read(unsigned off) { return le(ctrl(ea, 0xC0, 0xA1, 0, uint16_t(off), 4).data); }
    // TX命令字＋帧：A = 缓冲区字节数|FIRST|LAST，B = 帧长|标志
    Bytes tx_cmd(const Bytes& frame, uint32_t flags_b = 0, uint32_t flags_a = 0x3000) {
        const uint32_t a = flags_a | uint32_t(frame.size()), b = flags_b | uint32_t(frame.size());
        Bytes m{uint8_t(a), uint8_t(a >> 8), uint8_t(a >> 16), uint8_t(a >> 24), uint8_t(b), uint8_t(b >> 8), uint8_t(b >> 16), uint8_t(b >> 24)};
        m.insert(m.end(), frame.begin(), frame.end());
        return m;
    }
    Xfer tx(const Bytes& frame, uint32_t flags_b = 0, uint32_t flags_a = 0x3000) { return bulk_out(ea, 2, tx_cmd(frame, flags_b, flags_a)); }
    Xfer rx(unsigned len) { return bulk_in(ea, 1, len); }
    // 主机USB传输的线上时间（秒）：高速经中继，或全速经中继（全速主机）
    double usb_bulk_s(unsigned n) const {
        return fs_host ? wire_s(n, false, 12e6, 64, 16) + 160e-9 : wire_s(n, false, 480e6, 512, 40) + 160e-9;
    }

    void host() {
        if (scen == 0) scen_a();
        else if (scen == 1) scen_b();
        else scen_c();
    }

    // 启动：等集线器连接上游，给集线器与端口分配地址，枚举以太网控制器（端口1）；返回时以太网控制器已配置
    void bring_up_eth() {
        hub_up();
        power_all(1);
        enum_port(1, 2);
        ea = 2;
        CHECK(ctrl(ea, 0x00, 9, 1, 0, 0).hs == Hs::ack && hub.eth_configured());
    }

    // ---- 场景A：100 Mbit/s全双工，高速主机，默认配置 ----
    void scen_a() {
        const double v = 3.3;
        // 0. 辅助函数自检（已知向量）
        const uint8_t vec[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
        CHECK(crc32_ref(vec, 9) == 0xCBF43926u && (crc32_be(vec, 9) == 0x0376E6E7u));
        // 1. 上电与连接时序：nRESET在0时刻释放，启动31.08 µs后连接上游
        CHECK(!hub.online());
        CHECK(ctrl(0, 0x80, 6, 0x0100, 0, 18).status == TLM_ADDRESS_ERROR_RESPONSE);
        if (timed) {
            wait(31.0, SC_US);
            CHECK(!hub.online());
            wait(0.2, SC_US);
            CHECK(hub.online());
        }
        wait(1, SC_US);
        CHECK(hub.online() && hub.link_up() && !hub.configured());
        CHECK(near(hub.power_now_mw(), v * 288));  // 100BASE-TX、USB高速：Table 4-4 288 mA
        CHECK(!lnk_n.read() && !fdx_n.read() && !spd_n.read());  // LED：链路、全双工、100 Mbit/s（低有效）
        CHECK(near(hub.get_power(), 950.4) && hub.get_name() == "lan9514" && hub.get_version() == 0.1);
        CHECK(near(hub.get_latency(), 160.0) && near(hub.get_area(), 81.0));
        // 2. 集线器配置字节默认值（Table 3-3）
        const unsigned dflt[][2] = {{0x20, 0x24}, {0x21, 0x04}, {0x22, 0x14}, {0x23, 0x95}, {0x24, 0x00}, {0x25, 0x01}, {0x26, 0x9B},
                                    {0x27, 0x18}, {0x28, 0x00}, {0x29, 0x02}, {0x2A, 0}, {0x2B, 0}, {0x2C, 1}, {0x2D, 0}, {0x2E, 1},
                                    {0x2F, 0}, {0x30, 0x32}, {0x36, 0x21}, {0x37, 0x43}, {0x38, 0x05}, {0x39, 0x01}};
        for (const auto& r : dflt) CHECK(hub.hub_reg(r[0]) == r[1]);
        CHECK(hub.logical_ports() == 5);
        // 3. 集线器枚举：设备描述符（VID 0x0424，PID 0x9514）、地址、配置、集线器描述符（5口，端口1非可拆卸，复合设备）
        const Xfer dd = ctrl(0, 0x80, 6, 0x0100, 0, 18);
        CHECK(dd.hs == Hs::ack && dd.actual == 18 && dd.data[4] == 9 && dd.data[6] == 2);
        CHECK(dd.data[8] == 0x24 && dd.data[9] == 0x04 && dd.data[10] == 0x14 && dd.data[11] == 0x95);
        hub_up();
        const Xfer cd = ctrl(ha, 0x80, 6, 0x0200, 0, 255);
        CHECK(cd.actual == 41 && cd.data[7] == 0xC0 && cd.data[8] == 1);
        const Xfer hd = ctrl(ha, 0xA0, 6, 0x2900, 0, 255);
        CHECK(hd.actual == 9 && hd.data[2] == 5 && hd.data[3] == 0x0D && hd.data[4] == 0 && hd.data[5] == 50 && hd.data[6] == 2);
        CHECK(hd.data[7] == 0x02 && hd.data[8] == 0xFF);
        CHECK(ctrl(ha, 0x80, 6, 0x0300, 0, 255).hs == Hs::stall);  // 字符串描述符来自EEPROM，未建模
        // 4. 端口供电与状态：端口1内部以太网控制器（恒连接、高速），2全速，3高速，4低速，5无设备
        CHECK(port_status(1) == 0 && port_status(5) == 0);
        power_all(5);
        wait(1, SC_US);
        for (unsigned i = 0; i < 4; ++i) CHECK(pwr[i].read() && hub.port_power(i + 2));  // PRTCTL[2..5]
        CHECK(hub.port_power(1));                                                      // 端口1没有引脚，但有供电状态
        CHECK(port_status(1) == (0x501u | (0x01u << 16)));
        CHECK(port_status(2) == (0x101u | (0x01u << 16)));
        CHECK(port_status(3) == (0x501u | (0x01u << 16)));
        CHECK(port_status(4) == (0x301u | (0x01u << 16)));
        CHECK(port_status(5) == 0x100u);                                               // 无设备：只有供电位
        CHECK(change_bitmap() == 0x1E);
        for (unsigned l = 1; l <= 4; ++l) feature(false, l, 16);
        CHECK(ctrl(ha, 0x23, 3, 4, 5, 0).hs == Hs::stall);                             // 空口不能复位
        // 5. 端口1复位恰好10 ms，随后以太网控制器分配地址2
        CHECK(ctrl(ha, 0x23, 3, 4, 1, 0).hs == Hs::ack);
        const sc_time tr = sc_time_stamp();
        CHECK((port_status(1) & 0x10) != 0 && !hub.port_enabled(1));
        if (timed) {
            wait(sc_time(10, SC_MS) - (sc_time_stamp() - tr) - sc_time(1, SC_NS));
            CHECK(!hub.port_enabled(1));
            wait(2, SC_NS);
            CHECK(hub.port_enabled(1));
        } else {
            wait(1, SC_US);
        }
        CHECK(port_status(1) == (0x503u | (0x10u << 16)));
        feature(false, 1, 20);
        CHECK(hub.eth_address() == 0);
        CHECK(ctrl(0, 0x00, 5, 2, 0, 0).hs == Hs::ack && hub.eth_address() == 2);
        ea = 2;
        enum_port(3, 4);  // 外部高速设备同样枚举
        CHECK(d3.addr == 4);
        // 6. 以太网控制器枚举：设备描述符、配置描述符（39 B）、状态、端点在配置前无效
        const Xfer ed = ctrl(ea, 0x80, 6, 0x0100, 0, 18);
        CHECK(ed.actual == 18 && ed.data[4] == 0xFF && ed.data[5] == 0 && ed.data[6] == 0xFF && ed.data[7] == 64);
        CHECK(ed.data[8] == 0x24 && ed.data[9] == 0x04 && ed.data[10] == 0x00 && ed.data[11] == 0xEC && ed.data[12] == 0x00 && ed.data[13] == 0x01);
        const Xfer ec = ctrl(ea, 0x80, 6, 0x0200, 0, 255);
        CHECK(ec.actual == 39 && ec.data[2] == 39 && ec.data[4] == 1 && ec.data[7] == 0xE0 && ec.data[8] == 1);
        CHECK(ec.data[9 + 4] == 3 && ec.data[9 + 5] == 0xFF && ec.data[9 + 6] == 0 && ec.data[9 + 7] == 0xFF);
        CHECK(ec.data[18 + 2] == 0x81 && ec.data[18 + 3] == 2 && ec.data[18 + 4] == 0 && ec.data[18 + 5] == 2);   // 批量IN，512字节
        CHECK(ec.data[25 + 2] == 0x02 && ec.data[25 + 3] == 2);                                                  // 批量OUT
        CHECK(ec.data[32 + 2] == 0x83 && ec.data[32 + 3] == 3 && ec.data[32 + 4] == 16 && ec.data[32 + 6] == 4); // 中断IN，16字节，高速轮询4
        CHECK(ctrl(ea, 0x80, 6, 0x0600, 0, 10).hs == Hs::ack && ctrl(ea, 0x80, 6, 0x0300, 0, 8).hs == Hs::stall);
        CHECK(ctrl(ea, 0x80, 0, 0, 0, 2).data[0] == 1);                                  // 自供电
        CHECK(ctrl(ea, 0x00, 3, 1, 0, 0).hs == Hs::ack && ctrl(ea, 0x80, 0, 0, 0, 2).data[0] == 3);  // 远程唤醒（配置标志bit2）
        CHECK(ctrl(ea, 0x00, 1, 1, 0, 0).hs == Hs::ack && ctrl(ea, 0x80, 0, 0, 0, 2).data[0] == 1);
        CHECK(ctrl(ea, 0x80, 8, 0, 0, 1).data[0] == 0);
        CHECK(bulk_in(ea, 1, 64).status == TLM_ADDRESS_ERROR_RESPONSE);                  // 未配置：端点无效
        CHECK(ctrl(ea, 0x00, 9, 2, 0, 0).hs == Hs::stall);
        CHECK(ctrl(ea, 0x00, 9, 1, 0, 0).hs == Hs::ack && hub.eth_configured() && ctrl(ea, 0x80, 8, 0, 0, 1).data[0] == 1);
        CHECK(ctrl(ea, 0x81, 10, 0, 0, 1).data[0] == 0 && ctrl(ea, 0x01, 11, 0, 0, 0).hs == Hs::ack);
        CHECK(ctrl(ea, 0x01, 11, 1, 0, 0).hs == Hs::stall);                              // 只有备用设置0
        CHECK(ctrl(ea, 0x02, 1, 0, 0x81, 0).hs == Hs::ack);                              // CLEAR_FEATURE(ENDPOINT_HALT)
        CHECK(bulk_out(ea, 3, Bytes(8)).status == TLM_ADDRESS_ERROR_RESPONSE);           // 没有这个端点
        CHECK(bulk_in(ea, 2, 64).status == TLM_ADDRESS_ERROR_RESPONSE);                  // 方向不符
        const sc_time absent_start = sc_time_stamp();
        const auto absent = bulk_in(126, 1, 1024);
        CHECK(absent.status == TLM_ADDRESS_ERROR_RESPONSE && absent.hs == Hs::none && absent.actual == 0);
        const sc_time empty_slot = timed ? sc_time(40 * 8 / 480e6, SC_SEC) : SC_ZERO_TIME;
        CHECK(sc_time_stamp() - absent_start == empty_slot);
        // 7. 寄存器复位值、读写、只读、非法偏移
        CHECK(reg_read(LAN9514::ID_REV) == 0xEC000001u && reg_read(LAN9514::MAC_CR) == 0 && reg_read(LAN9514::TX_CFG) == 0);
        CHECK(reg_read(LAN9514::PM_CTRL) == 0x40 && reg_read(LAN9514::HW_CFG) == 0 && reg_read(LAN9514::INT_STS) == 0);
        CHECK(reg_read(LAN9514::ADDRL) == 0xFFFFFFFFu && reg_read(LAN9514::ADDRH) == 0xFFFFu);  // 无EEPROM：全1，Table 3-11
        reg_write(LAN9514::ID_REV, 0);
        CHECK(reg_read(LAN9514::ID_REV) == 0xEC000001u);                                  // 只读
        reg_write(LAN9514::ADDRL, 0x33221102);
        reg_write(LAN9514::ADDRH, 0x5544);
        CHECK(reg_read(LAN9514::ADDRL) == 0x33221102u && reg_read(LAN9514::ADDRH) == 0x5544u && hub.eth_reg(LAN9514::ADDRH) == 0x5544u);
        CHECK(ctrl(ea, 0xC0, 0xA1, 0, 0x300, 4).hs == Hs::stall);                        // 非法偏移
        CHECK(ctrl(ea, 0x40, 0xA0, 0, 0x300, 4, Bytes(4)).hs == Hs::stall);
        const int w0 = warnings;
        CHECK(ctrl(ea, 0xC0, 0xA2, 0, 0, 4).hs == Hs::stall && warnings == w0 + 1);     // 未建模的厂商请求：警告＋STALL
        CHECK(ctrl(ea, 0x80, 6, 0x0100, 0, 18).hs == Hs::ack);
        // 8. TX路径（USB→以太网）：TX_ON未使能时NAK
        const Bytes f1 = make_frame(kBcast, 34, 1);  // 34字节，补零到60，加FCS = 64字节
        const auto disabled_tx = sc_time_stamp();
        CHECK(tx(f1).hs == Hs::nak && hub.stats().tx_fifo_naks == 1);
        CHECK(near((sc_time_stamp() - disabled_tx).to_seconds(), timed ? usb_bulk_s(8 + f1.size()) : 0.0));
        reg_write(LAN9514::TX_CFG, LAN9514::TXCFG_ON);
        CHECK(tx(f1).hs == Hs::ack && hub.tx_fifo_used() == 64);                         // TXEN未使能：帧留在FIFO
        wait(1, SC_MS);
        CHECK(peer.got.empty() && hub.tx_fifo_used() == 64);
        reg_write(LAN9514::MAC_CR, LAN9514::MAC_TXEN | LAN9514::MAC_RXEN);
        wait(1, SC_MS);
        CHECK(peer.got.size() == 1 && hub.tx_fifo_used() == 0 && hub.stats().tx_frames == 1);
        Bytes exp1 = f1;
        exp1.resize(60, 0);
        CHECK(peer.got[0] == with_fcs(exp1));                                            // 补零到60字节，FCS正确
        // 线路时间精确值：帧在USB传输结束后开始发送，(64+8)×8÷100 Mbit/s = 5.76 µs
        peer.got.clear();
        peer.when.clear();
        CHECK(tx(f1).hs == Hs::ack);
        const sc_time t_enq = sc_time_stamp();
        wait(1, SC_MS);
        CHECK(peer.got.size() == 1);
        if (timed) CHECK(near((peer.when[0] - t_enq).to_seconds(), eth_s(64, 100)));
        // 9. 两帧连续发送：间隔 = 第二帧线路时间 + 帧间隔96位；第二个USB传输与第一帧发送重叠
        peer.got.clear();
        peer.when.clear();
        const Bytes f2 = make_frame(kOther, 100, 3);  // 100字节 + FCS = 104
        CHECK(tx(f1).hs == Hs::ack && tx(f2).hs == Hs::ack);
        wait(1, SC_MS);
        CHECK(peer.got.size() == 2 && peer.got[1] == with_fcs(f2));
        if (timed) {
            CHECK(near((peer.when[1] - peer.when[0]).to_seconds(), ifg_s(100) + eth_s(104, 100)));
            std::printf("METRIC %s tx_gap_us %.3f\n", name(), (peer.when[1] - peer.when[0]).to_seconds() * 1e6);
        }
        // 10. TX_CMD_B标志：禁止补零、禁止加FCS；超长帧丢弃；多段帧警告
        peer.got.clear();
        const Bytes f3 = make_frame(kOther, 40, 5);
        CHECK(tx(f3, 0x1000).hs == Hs::ack);                                             // DISABLE_PADDING：40字节＋FCS = 44
        const Bytes f4 = with_fcs(make_frame(kOther, 60, 7));
        CHECK(tx(f4, 0x2000).hs == Hs::ack);                                             // ADD_CRC_DISABLE：数据已含FCS
        wait(1, SC_MS);
        CHECK(peer.got.size() == 2 && peer.got[0] == with_fcs(f3) && peer.got[0].size() == 44 && peer.got[1] == f4);
        const Bytes big = make_frame(kOther, 1515, 9);                                   // +FCS = 1519 > 1518
        CHECK(tx(big).hs == Hs::ack && hub.stats().tx_oversize == 1);
        wait(1, SC_MS);
        CHECK(peer.got.size() == 2 && hub.tx_fifo_used() == 0);
        const Bytes maxf = make_frame(kOther, 1514, 11);                                 // 1518字节：最大合法
        peer.when.clear();
        CHECK(tx(maxf).hs == Hs::ack);
        const sc_time t_max = sc_time_stamp();
        wait(1, SC_MS);
        CHECK(peer.got.size() == 3 && peer.got[2] == with_fcs(maxf) && peer.got[2].size() == 1518);
        if (timed) CHECK(near((peer.when[0] - t_max).to_seconds(), eth_s(1518, 100)));  // 122.08 µs
        const int w1 = warnings;
        CHECK(tx(f1, 0, 0x2000).hs == Hs::stall && warnings == w1 + 1);                 // 只有FIRST_SEG：多段帧未建模
        // 11. TX FIFO满：关TXEN，1004字节的帧放4个（4016 B），第5个NAK
        reg_write(LAN9514::MAC_CR, LAN9514::MAC_RXEN);
        peer.got.clear();
        peer.when.clear();
        const Bytes f1k = make_frame(kOther, 1000, 13);
        for (int i = 0; i < 4; ++i) CHECK(tx(f1k).hs == Hs::ack);
        const unsigned naks = unsigned(hub.stats().tx_fifo_naks);
        const auto full_fifo = sc_time_stamp();
        CHECK(hub.tx_fifo_used() == 4016 && tx(f1k).hs == Hs::nak && hub.stats().tx_fifo_naks == naks + 1);
        CHECK(near((sc_time_stamp() - full_fifo).to_seconds(), timed ? usb_bulk_s(512) : 0.0));
        reg_write(LAN9514::TX_CFG, LAN9514::TXCFG_ON | LAN9514::TXCFG_FLUSH);            // 清空TX FIFO
        CHECK(hub.tx_fifo_used() == 0 && (reg_read(LAN9514::TX_CFG) & 1) == 0);
        for (int i = 0; i < 4; ++i) CHECK(tx(f1k).hs == Hs::ack);
        reg_write(LAN9514::MAC_CR, LAN9514::MAC_RXEN | LAN9514::MAC_TXEN);
        const sc_time t_drain = sc_time_stamp();
        wait(1, SC_MS);
        CHECK(peer.got.size() == 4 && hub.tx_fifo_used() == 0);
        if (timed) {
            const double each = eth_s(1004, 100) + ifg_s(100);
            CHECK(near((peer.when[3] - peer.when[0]).to_seconds(), 3 * each));
            CHECK((peer.when[0] - t_drain).to_seconds() <= eth_s(1004, 100) + 1e-9);
        }
        // 12. RX路径（以太网→USB）：本机单播，线路时间＋帧间隔后返回
        const Bytes r1 = with_fcs(make_frame(kMac, 60, 21));  // 64字节
        sc_time ts = sc_time_stamp();
        peer.send(r1);
        if (timed) CHECK(near((sc_time_stamp() - ts).to_seconds(), eth_s(64, 100) + ifg_s(100)));  // 5.76 µs + 0.96 µs
        CHECK(hub.rx_fifo_frames() == 1 && hub.rx_fifo_used() == 68 && hub.stats().rx_frames == 1);
        peer.send(with_fcs(make_frame(kMac, 100, 22)));                                  // 104字节，条目108
        CHECK(reg_read(LAN9514::RX_FIFO_INF) == ((2u << 16) | 176u));
        ts = sc_time_stamp();
        const Xfer x1 = rx(2048);                                                        // MEF=0：一次一帧
        CHECK(x1.hs == Hs::ack && x1.actual == 68 && le(x1.data) == (64u << 16));
        CHECK(Bytes(x1.data.begin() + 4, x1.data.begin() + 68) == r1);
        if (timed) CHECK(near((sc_time_stamp() - ts).to_seconds(), usb_bulk_s(68)));
        CHECK(rx(50).hs == Hs::stall && hub.rx_fifo_frames() == 1);                      // 主机缓冲区放不下头部帧
        const Xfer x2 = rx(2048);
        CHECK(x2.actual == 108 && le(x2.data) == (104u << 16) && hub.rx_fifo_frames() == 0 && hub.rx_fifo_used() == 0);
        Hs h;
        const Xfer x3 = rx(2048);
        h = x3.hs;
        CHECK(h == Hs::nak && x3.actual == 0);                                           // FIFO空：NAK
        if (timed) {
            ts = sc_time_stamp();
            rx(64);
            CHECK(near((sc_time_stamp() - ts).to_seconds(), usb_bulk_s(0)));
        }
        // 13. MEF多帧与RXDOFF
        reg_write(LAN9514::HW_CFG, LAN9514::HW_MEF);
        for (int i = 0; i < 3; ++i) peer.send(r1);
        const Xfer m2 = rx(150);                                                         // 放得下2帧（136字节）
        CHECK(m2.actual == 136 && le(m2.data, 68) == (64u << 16) && hub.rx_fifo_frames() == 1);
        CHECK(rx(512).actual == 68);
        reg_write(LAN9514::HW_CFG, 2u << LAN9514::HW_RXDOFF_SHIFT);                      // RXDOFF=2：状态字后2字节填充，条目72字节
        peer.send(r1);
        CHECK(hub.rx_fifo_used() == 72);
        const Xfer o = rx(512);
        CHECK(o.actual == 72 && le(o.data) == (64u << 16) && o.data[4] == 0 && o.data[5] == 0 && Bytes(o.data.begin() + 6, o.data.begin() + 70) == r1);
        reg_write(LAN9514::HW_CFG, 0);
        // 14. 地址过滤与帧类别
        const Bytes ucast_other = with_fcs(make_frame(kOther, 60, 31));
        const Bytes bc = with_fcs(make_frame(kBcast, 60, 32));
        const Bytes mc = with_fcs(make_frame(kMcast, 60, 33));
        auto filtered = [&]() { return hub.stats().rx_filtered; };
        uint64_t f0 = filtered();
        peer.send(ucast_other);
        CHECK(filtered() == f0 + 1 && hub.rx_fifo_frames() == 0);                        // 他人单播：丢弃
        peer.send(bc);
        const Xfer xb = rx(512);
        CHECK(xb.actual == 68 && (le(xb.data) & 0x2000) != 0 && (le(xb.data) & 0x400) == 0);  // 广播：状态字bit13
        reg_write(LAN9514::MAC_CR, LAN9514::MAC_RXEN | LAN9514::MAC_TXEN | LAN9514::MAC_BCAST_DIS);
        f0 = filtered();
        peer.send(bc);
        CHECK(filtered() == f0 + 1 && hub.rx_fifo_frames() == 0);                        // BCAST位：禁止接收广播
        reg_write(LAN9514::MAC_CR, LAN9514::MAC_RXEN | LAN9514::MAC_TXEN);
        f0 = filtered();
        peer.send(mc);
        CHECK(filtered() == f0 + 1);                                                     // 组播：哈希表为空，丢弃
        const unsigned hi = crc32_be(kMcast.data(), 6) >> 26;                            // 哈希下标
        reg_write(hi < 32 ? LAN9514::HASHL : LAN9514::HASHH, 1u << (hi & 31));
        peer.send(mc);
        const Xfer xm = rx(512);
        CHECK(xm.actual == 68 && (le(xm.data) & 0x400) != 0 && (le(xm.data) & 0x2000) == 0);  // 哈希命中：状态字bit10
        reg_write(LAN9514::HASHL, 0);
        reg_write(LAN9514::HASHH, 0);
        reg_write(LAN9514::MAC_CR, LAN9514::MAC_RXEN | LAN9514::MAC_TXEN | LAN9514::MAC_MCPAS);
        peer.send(mc);
        CHECK(rx(512).actual == 68);                                                     // 接收所有组播
        reg_write(LAN9514::MAC_CR, LAN9514::MAC_RXEN | LAN9514::MAC_TXEN | LAN9514::MAC_PRMS);
        peer.send(ucast_other);
        CHECK(rx(512).actual == 68);                                                     // 混杂：接收所有帧
        reg_write(LAN9514::MAC_CR, LAN9514::MAC_RXEN | LAN9514::MAC_TXEN);
        // 15. 错误帧：FCS错、过短、过长（1518可以）、RXEN关闭
        Bytes bad = r1;
        bad[20] ^= 0x01;
        peer.send(bad);
        CHECK(hub.stats().rx_crc_errors == 1);
        peer.send(with_fcs(make_frame(kMac, 56, 41)));                                   // 60字节：短于64
        CHECK(hub.stats().rx_length_errors == 1);
        peer.send(with_fcs(make_frame(kMac, 1515, 42)));                                 // 1519字节：超过1518
        CHECK(hub.stats().rx_length_errors == 2);
        peer.send(with_fcs(make_frame(kMac, 1514, 43)));                                 // 1518字节：最大合法，条目1524
        CHECK(hub.rx_fifo_frames() == 1 && hub.rx_fifo_used() == 1524);
        CHECK(rx(2048).actual == 1524);
        reg_write(LAN9514::MAC_CR, LAN9514::MAC_TXEN);                                   // RXEN关闭
        peer.send(r1);
        CHECK(hub.stats().rx_dropped_down == 1 && hub.rx_fifo_frames() == 0);
        reg_write(LAN9514::MAC_CR, LAN9514::MAC_RXEN | LAN9514::MAC_TXEN);
        // 16. RX FIFO溢出：16384字节放10个1524字节的条目，第11个丢弃并置INT_STS.RXDF；中断端点
        CHECK(intr_in(ea, 3, 4).hs == Hs::nak);                                          // 无使能的中断
        reg_write(LAN9514::INT_EP_CTL, LAN9514::INT_RXDF | LAN9514::INT_PHY);
        CHECK(intr_in(ea, 3, 4).hs == Hs::nak);
        const Bytes rbig = with_fcs(make_frame(kMac, 1514, 51));
        for (int i = 0; i < 10; ++i) peer.send(rbig);
        CHECK(hub.rx_fifo_frames() == 10 && hub.rx_fifo_used() == 15240 && hub.stats().rx_fifo_overflow == 0);
        peer.send(rbig);
        CHECK(hub.stats().rx_fifo_overflow == 1 && hub.rx_fifo_frames() == 10 && (reg_read(LAN9514::INT_STS) & LAN9514::INT_RXDF));
        const Xfer ie = intr_in(ea, 3, 4);
        CHECK(ie.hs == Hs::ack && ie.actual == 4 && le(ie.data) == LAN9514::INT_RXDF);
        reg_write(LAN9514::INT_STS, LAN9514::INT_RXDF);                                  // 写1清除
        CHECK(reg_read(LAN9514::INT_STS) == 0 && intr_in(ea, 3, 4).hs == Hs::nak);
        for (int i = 0; i < 10; ++i) CHECK(rx(2048).actual == 1524);
        CHECK(hub.rx_fifo_used() == 0 && rx(2048).hs == Hs::nak);
        peer.send(r1);
        CHECK(hub.rx_fifo_frames() == 1);
        reg_write(LAN9514::HW_CFG, LAN9514::HW_SRST);                                    // 软复位：寄存器与FIFO回复位值
        CHECK(hub.rx_fifo_frames() == 0 && reg_read(LAN9514::MAC_CR) == 0 && reg_read(LAN9514::ADDRL) == 0xFFFFFFFFu);
        reg_write(LAN9514::ADDRL, 0x33221102);
        reg_write(LAN9514::ADDRH, 0x5544);
        reg_write(LAN9514::TX_CFG, LAN9514::TXCFG_ON);
        reg_write(LAN9514::MAC_CR, LAN9514::MAC_RXEN | LAN9514::MAC_TXEN);
        reg_write(LAN9514::INT_EP_CTL, LAN9514::INT_PHY);
        // 17. 链路变化：PHY_INT中断、LED、功耗行；链路断开时RX丢弃、TX帧留在FIFO，恢复后继续发送
        link.write(false);
        wait(1, SC_US);
        CHECK(!hub.link_up() && lnk_n.read() && fdx_n.read() && spd_n.read());
        CHECK(near(hub.power_now_mw(), v * 243));                                        // 无链路取10BASE-T行（模型假设）
        const Xfer il = intr_in(ea, 3, 4);
        CHECK(il.hs == Hs::ack && le(il.data) == LAN9514::INT_PHY);
        reg_write(LAN9514::INT_STS, LAN9514::INT_PHY);
        CHECK(intr_in(ea, 3, 4).hs == Hs::nak);
        const uint64_t dd0 = hub.stats().rx_dropped_down;
        peer.got.clear();
        peer.send(r1);
        CHECK(hub.stats().rx_dropped_down == dd0 + 1 && hub.rx_fifo_frames() == 0);
        CHECK(tx(f1).hs == Hs::ack);
        wait(1, SC_MS);
        CHECK(peer.got.empty() && hub.tx_fifo_used() == 64);
        link.write(true);
        wait(1, SC_MS);
        CHECK(hub.link_up() && peer.got.size() == 1 && hub.tx_fifo_used() == 0 && !lnk_n.read() && !fdx_n.read() && !spd_n.read());
        CHECK(near(hub.power_now_mw(), v * 288));
        CHECK(intr_in(ea, 3, 4).hs == Hs::ack);                                          // 链路恢复也是链路变化
        reg_write(LAN9514::INT_STS, LAN9514::INT_PHY);
        // 18. 全双工：TX与RX互不占用线路（RX返回时间只含自己的线路时间）
        peer.got.clear();
        CHECK(tx(maxf).hs == Hs::ack);
        wait(SC_ZERO_TIME);
        ts = sc_time_stamp();
        peer.send(r1);
        if (timed) CHECK(near((sc_time_stamp() - ts).to_seconds(), eth_s(64, 100) + ifg_s(100)));
        wait(1, SC_MS);
        CHECK(peer.got.size() == 1);
        rx(512);
        // 19. 外部口与以太网并发：外部全速设备的批量传输不受影响
        enum_port(2, 3);
        CHECK(bulk_out(3, 1, Bytes(64, 0x11)).hs == Hs::ack && d2.stored.size() == 64);  // 口2的全速设备（经该口TT）
        // 20. 过流（逐口，OC_TIMER = 100 ns）：PRTCTL[3]（端口3）
        const sc_time to = sc_time_stamp();
        ocs[1].write(false);
        if (timed) {
            wait(99, SC_NS);
            CHECK(pwr[1].read());
            wait(2, SC_NS);
            CHECK(!pwr[1].read());
            CHECK((sc_time_stamp() - to) < sc_time(101, SC_NS) + sc_time(1, SC_PS));
        }
        wait(1, SC_US);
        CHECK(!pwr[1].read() && pwr[0].read() && pwr[2].read() && pwr[3].read() && hub.port_power(1));
        CHECK(port_status(3) == (0x008u | (0x08u << 16)) && (change_bitmap() & 0x08));   // 逻辑口3 = 物理口3 = 引脚PRTCTL[3]
        ocs[1].write(true);
        wait(1, SC_US);
        CHECK(port_status(3) == (0x000u | (0x08u << 16)));
        feature(false, 3, 19);
        // 21. 上游挂起：功耗取SUSPEND0／1／2（PM_CTRL.SUS_MODE），挂起期间RX丢弃、TX暂停，恢复后继续
        for (unsigned mode = 0; mode < 3; ++mode) {
            reg_write(LAN9514::PM_CTRL, mode << 5);
            CHECK(bus_event(Ev::suspend) == TLM_OK_RESPONSE);
            wait(1, SC_US);
            const double ma = mode == 0 ? 74 : mode == 1 ? 68 : 4.2;
            CHECK(hub.suspended() && near(hub.power_now_mw(), v * ma));
            if (mode == 2) {
                const uint64_t d1 = hub.stats().rx_dropped_down;
                peer.send(r1);
                CHECK(hub.stats().rx_dropped_down == d1 + 1);
            }
            CHECK(bus_event(Ev::resume) == TLM_OK_RESPONSE);
            wait(1, SC_US);
            CHECK(!hub.suspended() && near(hub.power_now_mw(), v * 288));
        }
        // 22. 总线复位：以太网控制器回到未编址状态（FIFO不变），重新枚举后可用
        peer.send(r1);
        CHECK(bus_event(Ev::reset) == TLM_OK_RESPONSE);
        wait(1, SC_US);
        CHECK(hub.eth_address() == 0 && !hub.eth_configured() && !hub.port_power(1) && hub.rx_fifo_frames() == 1);
        CHECK(!pwr[0].read() && !pwr[3].read());
        bring_up_eth();
        CHECK(rx(512).actual == 68);
        // 23. nRESET：寄存器与FIFO回复位值，功耗取SUSPEND2（模型假设），释放后31.08 µs再连接
        reg_write(LAN9514::HASHL, 0x1234);
        nreset.write(false);
        wait(2, SC_US);
        CHECK(!hub.online() && near(hub.power_now_mw(), v * 4.2));
        CHECK(hub.eth_reg(LAN9514::HASHL) == 0 && hub.eth_reg(LAN9514::MAC_CR) == 0 && hub.eth_reg(LAN9514::ADDRL) == 0xFFFFFFFFu);
        CHECK(hub.eth_address() == 0 && !hub.port_power(1));
        nreset.write(true);
        if (timed) {
            wait(31.0, SC_US);
            CHECK(!hub.online());
            wait(0.2, SC_US);
            CHECK(hub.online());
        }
        wait(1, SC_US);
        CHECK(hub.online() && hub.hub_reg(0x26) == 0x9B && near(hub.power_now_mw(), v * 288));
        // 24. 能耗：时间运行为正，功能运行为0
        const double e = hub.energy_nj();
        CHECK(timed ? e > 0 : e == 0.0);
    }

    // ---- 场景B：10 Mbit/s半双工，全速主机，小FIFO（TX 2048 B、RX 3200 B） ----
    void scen_b() {
        const double v = 3.3;
        wait(1, SC_MS);
        CHECK(hub.online() && near(hub.power_now_mw(), v * 243));                        // 10BASE-T、USB高速（总线复位事件前按高速主机）
        CHECK(!lnk_n.read() && fdx_n.read() && spd_n.read());                            // LED：链路，半双工，10 Mbit/s
        CHECK(bus_event(Ev::reset, Spd::full) == TLM_OK_RESPONSE);
        wait(1, SC_US);
        fs_host = true;
        CHECK(!hub.upstream_high_speed() && near(hub.power_now_mw(), v * 180));          // 10BASE-T、USB全速：Table 4-4 180 mA
        bring_up_eth();
        CHECK(port_status(1) == (0x103u));                                               // 全速集线器：内部口也显示全速（无HS位）
        const Xfer ec = ctrl(ea, 0x80, 6, 0x0200, 0, 255);
        CHECK(ec.actual == 39 && ec.data[18 + 4] == 64 && ec.data[18 + 5] == 0 && ec.data[32 + 6] == 1);  // 全速：批量64字节，中断轮询1 ms
        reg_write(LAN9514::ADDRL, 0x33221102);
        reg_write(LAN9514::ADDRH, 0x5544);
        reg_write(LAN9514::TX_CFG, LAN9514::TXCFG_ON);
        reg_write(LAN9514::MAC_CR, LAN9514::MAC_TXEN | LAN9514::MAC_RXEN);
        // 10 Mbit/s线路时间：(64+8)×8÷10 Mbit/s = 57.6 µs；USB全速传输时间
        const Bytes f1 = make_frame(kBcast, 34, 1);
        sc_time ts = sc_time_stamp();
        CHECK(tx(f1).hs == Hs::ack);
        const sc_time t_enq = sc_time_stamp();
        if (timed) CHECK(near((t_enq - ts).to_seconds(), usb_bulk_s(8 + 34)));         // 全速：42字节，1个包
        wait(1, SC_MS);
        CHECK(peer.got.size() == 1);
        if (timed) CHECK(near((peer.when[0] - t_enq).to_seconds(), eth_s(64, 10)));
        // 半双工：TX占用线路，RX须等TX（含帧间隔）结束再占用线路
        peer.got.clear();
        CHECK(tx(f1).hs == Hs::ack);
        wait(SC_ZERO_TIME);
        ts = sc_time_stamp();
        const Bytes r1 = with_fcs(make_frame(kMac, 60, 21));
        peer.send(r1);
        if (timed) CHECK(near((sc_time_stamp() - ts).to_seconds(), (eth_s(64, 10) + ifg_s(10)) + (eth_s(64, 10) + ifg_s(10))));  // 134.4 µs
        if (timed) std::printf("METRIC %s halfduplex_tx_rx_us %.3f\n", name(), (sc_time_stamp() - ts).to_seconds() * 1e6);
        wait(1, SC_MS);
        CHECK(hub.rx_fifo_frames() == 1 && peer.got.size() == 1 && hub.tx_fifo_used() == 0);
        CHECK(rx(512).actual == 68);
        // 小FIFO：TX 2048 B放2个1004字节的帧，第3个NAK；RX 3200 B放2个1524字节的条目，第3个溢出
        reg_write(LAN9514::MAC_CR, LAN9514::MAC_RXEN);
        const Bytes f1k = make_frame(kOther, 1000, 13);
        CHECK(tx(f1k).hs == Hs::ack && tx(f1k).hs == Hs::ack);
        const auto full_fifo = sc_time_stamp();
        CHECK(hub.tx_fifo_used() == 2008 && tx(f1k).hs == Hs::nak);
        CHECK(near((sc_time_stamp() - full_fifo).to_seconds(), timed ? usb_bulk_s(64) : 0.0));
        const Bytes rbig = with_fcs(make_frame(kMac, 1514, 51));
        peer.send(rbig);
        peer.send(rbig);
        CHECK(hub.rx_fifo_used() == 3048 && hub.stats().rx_fifo_overflow == 0);
        peer.send(rbig);
        CHECK(hub.stats().rx_fifo_overflow == 1 && hub.rx_fifo_frames() == 2);
        // 全速集线器下外部全速设备：直接传输，无TT；USB全速批量64字节 = (64+16)×8÷12 Mbit/s + 中继
        power_all(2);
        enum_port(2, 3);
        ts = sc_time_stamp();
        CHECK(bulk_out(3, 1, Bytes(64, 0x22)).hs == Hs::ack);
        if (timed) CHECK(near((sc_time_stamp() - ts).to_seconds(), usb_bulk_s(64)));
        // 链路速率与LED在链路变化后保持；10 Mbit/s全速功耗；链路断开仍取10BASE-T行
        link.write(false);
        wait(1, SC_US);
        CHECK(near(hub.power_now_mw(), v * 180) && lnk_n.read());
        link.write(true);
        wait(1, SC_US);
        CHECK(!lnk_n.read() && fdx_n.read() && spd_n.read());
    }

    // ---- 场景C：总线供电（PDB禁用端口2）、成组供电与成组过流 ----
    void scen_c() {
        wait(1, SC_MS);
        CHECK(hub.online());
        CHECK(hub.logical_ports() == 4);                                                 // 端口2被禁用，其余重新排号
        const Xfer dd = ctrl(0, 0x80, 6, 0x0100, 0, 18);
        CHECK(dd.data[6] == 1);                                                          // MTT_ENABLE=0：高速单TT
        hub_up();
        CHECK(ctrl(ha, 0x80, 0, 0, 0, 2).data[0] == 0);                                  // 总线供电
        const Xfer cd = ctrl(ha, 0x80, 6, 0x0200, 0, 255);
        CHECK(cd.actual == 25 && cd.data[7] == 0x80 && cd.data[8] == 0);                 // MAXPB默认00h
        const Xfer hd = ctrl(ha, 0xA0, 6, 0x2900, 0, 255);
        CHECK(hd.data[2] == 4 && hd.data[3] == 0x04 && hd.data[6] == 0 && hd.data[7] == 0x02);  // 成组、整体过流、复合；端口1非可拆卸
        CHECK(ctrl(ha, 0x01, 11, 1, 0, 0).hs == Hs::stall && !hub.multi_tt_active());
        // 逻辑口1–4 = 物理口1、3、4、5；成组供电：任一口上电 → 所有未禁用的口上电
        feature(true, 2, 8);
        wait(1, SC_US);
        CHECK(hub.port_power(1) && !hub.port_power(2) && hub.port_power(3) && hub.port_power(4) && hub.port_power(5));
        CHECK(!pwr[0].read() && pwr[1].read() && pwr[2].read() && pwr[3].read());
        CHECK(port_status(2) == (0x501u | (0x01u << 16)));                               // 逻辑口2 = 物理口3（高速设备）
        CHECK(port_status(3) == (0x301u | (0x01u << 16)));                               // 逻辑口3 = 物理口4（低速）
        CHECK(port_status(4) == 0x100u);                                                 // 逻辑口4 = 物理口5（无设备）
        CHECK(ctrl(ha, 0xA3, 0, 0, 5, 4).hs == Hs::stall);
        // 枚举以太网控制器，然后成组过流：任一PRTCTL过流 → 所有口（含端口1）断电，以太网控制器回到未编址
        enum_port(1, 2);
        ea = 2;
        CHECK(ctrl(ea, 0x00, 9, 1, 0, 0).hs == Hs::ack && hub.eth_configured());
        const sc_time to = sc_time_stamp();
        ocs[3].write(false);
        if (timed) {
            wait(99, SC_NS);
            CHECK(pwr[1].read());
            wait(2, SC_NS);
            CHECK((sc_time_stamp() - to) < sc_time(101, SC_NS) + sc_time(1, SC_PS));
        }
        wait(1, SC_US);
        CHECK(!pwr[0].read() && !pwr[1].read() && !pwr[2].read() && !pwr[3].read() && !hub.port_power(1));
        CHECK(hub.eth_address() == 0 && !hub.eth_configured());
        CHECK(hub_status() == (0x2u | (0x2u << 16)) && (change_bitmap() & 1) && (port_status(1) & 0x8));
        feature(true, 1, 8);                                                             // 过流期间不能上电
        wait(1, SC_US);
        CHECK(!hub.port_power(1));
        ocs[3].write(true);
        wait(1, SC_US);
        ctrl(ha, 0x20, 1, 1, 0, 0);
        for (unsigned l = 1; l <= 4; ++l) feature(false, l, 19);
        CHECK(hub_status() == 0 && port_status(1) == 0);
        feature(true, 1, 8);
        wait(1, SC_US);
        CHECK(hub.port_power(1) && pwr[1].read());
        CHECK(near(hub.power_now_mw(), 3.3 * 288));
    }
};

// 写出配置副本：mod修改json；功能运行时timing_enabled为false
std::string make_config(const std::string& src, const std::string& out, bool timing, const std::function<void(nlohmann::json&)>& mod) {
    std::ifstream in(src);
    nlohmann::json cfg = nlohmann::json::parse(in);
    if (mod) mod(cfg);
    if (!timing) cfg["timing_enabled"]["value"] = false;
    std::ofstream(out) << cfg.dump(4) << "\n";
    return out;
}

}  // namespace

int sc_main(int argc, char* argv[]) {
    std::string src = "../../json/lan9514.json";
    bool timed = true;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) timed = false;
        else src = argv[i];
    }
    const std::string tag = timed ? "timed" : "untimed";
    sc_report_handler::set_handler(report_handler);
    auto cfg = [&](const char* n, const std::function<void(nlohmann::json&)>& mod) {
        return make_config(src, std::string("lan9514_") + n + "_" + tag + ".json", timed, mod);
    };
    const std::string ca = cfg("a", nullptr);
    const std::string cb = cfg("b", [](nlohmann::json& j) {
        j["phy_speed"]["value"] = 10;
        j["phy_full_duplex"]["value"] = false;
        j["tx_fifo_bytes"]["value"] = 2048;
        j["rx_fifo_bytes"]["value"] = 3200;
    });
    const std::string cc = cfg("c", [](nlohmann::json& j) {
        j["self_powered"]["value"] = false;
        j["port_disable_bus"]["value"] = 4;
        j["port_power_switching"]["value"] = 0;
        j["over_current_sense"]["value"] = 0;
        j["multi_tt_enable"]["value"] = false;
    });

    // 越界参数抛异常（须在仿真开始前，且只检查json，不绑定端口）
    const std::string bad = cfg("bad", [](nlohmann::json& j) { j["phy_speed"]["value"] = 50; });
    bool threw = false;
    try {
        LAN9514 h("bad", bad);
    } catch (const std::exception&) {
        threw = true;
    }
    CHECK(threw);

    Rig a("a", ca, timed, 0), b("b", cb, timed, 1), c("c", cc, timed, 2);
    wave::SignalObserver wave_pins("wave_pins"); sc_start(5, SC_SEC);

    std::printf("%s (%s): %d checks, %d failures\n", failures ? "FAILED" : "PASSED", tag.c_str(), checks, failures);
    return failures ? 1 : 0;
}
