#include "wave_observer.h"
// USB2514B模型测试平台：上电恢复与连接时序、寄存器默认值、集线器枚举（设备／配置／集线器／字符串描述符）、端口供电与状态位、
// 逐口复位（10 ms精确）与挂起恢复（20 ms精确）、状态变化端点、高速／全速／低速传输时间的精确值、单TT与多TT并发、
// 过流（OC_TIMER滤波、逐口与成组）、PRTPWR／SUSP_IND／HS_IND引脚、上游挂起／总线复位／全速主机、RESET_N与VBUS_DET、
// SMBus配置（块写块读、写保护、禁用口重新编号、字符串）、strap（非可拆卸、端口禁用、电池充电、总线供电）、动态供电、功耗与能耗
// 用法：usb2514b [config.json] [--untimed]
//   --untimed：timing_enabled改为false后运行，只检查功能
// 五个场景各用一个集线器实例：A默认配置（多TT、逐口）、B成组供电＋成组过流＋仅单TT、C SMBus配置、D strap＋总线供电＋电池充电、E动态供电。
// 下游设备是本测试平台内的桩，不编译其他芯粒源码：设备1高速、2与3全速、4低速（物理口1–4），逻辑口号与物理口号一致，除非端口被禁用。
// 配置副本写入当前目录（ctest中为构建目录），源json不被修改。
#include "usb2514b.h"

#include <algorithm>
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
using Hs = USB2514B::Handshake;
using Ty = USB2514B::TransferType;
using Spd = USB2514B::Speed;
using Ev = USB2514B::BusEvent;

static int failures = 0, checks = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failures; \
    std::printf("FAIL %s:%d %s @%s\n", __FILE__, __LINE__, #cond, sc_time_stamp().to_string().c_str()); } } while (0)

static int warnings = 0;  // 未建模功能收到命令时的SC_REPORT_WARNING计数
static void report_handler(const sc_report& rep, const sc_actions& act) {
    if (rep.get_severity() == SC_WARNING) ++warnings;
    else sc_report_handler::default_handler(rep, act);
}

namespace {

// 一次传输的线上时间（秒），与模型的wire_time相同的公式：载荷＋控制传输的8字节SETUP＋每包开销
double wire_s(unsigned n, bool control, double bps, unsigned mps, unsigned overhead) {
    const unsigned dp = n ? (n + mps - 1) / mps : 0;
    const unsigned packets = control ? dp + 2 : std::max(1u, dp);
    return (n + (control ? 8 : 0) + packets * overhead) * 8.0 / bps;
}
bool near(double a, double b) { return std::fabs(a - b) < 1e-11; }  // 10 ps，sc_time分辨率为1 ps

// USB设备桩：探测时回写速率；总线复位使地址回到0；按地址认领传输；批量OUT保存数据，IN回环（nak_in时NAK）；中断IN返回4字节；
// 控制IN返回全0xA5。记录收到的挂起／恢复事件。
struct UsbDevice : sc_module {
    tlm_utils::simple_target_socket<UsbDevice> usb;
    Spd spd;
    uint8_t addr = 0;
    bool suspended = false;
    bool nak_in = false;
    unsigned resets = 0;
    std::vector<uint8_t> stored;  // 最近一次批量OUT的数据

    UsbDevice(sc_module_name n, Spd s) : sc_module(n), usb("usb"), spd(s) {
        usb.register_b_transport(this, &UsbDevice::b_transport);
    }
    void b_transport(tlm_generic_payload& t, sc_time&) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", t);
        USB2514B::UsbExtension& e = *t.get_extension<USB2514B::UsbExtension>();
        if (t.get_command() == TLM_IGNORE_COMMAND) {
            if (e.bus_event == Ev::reset) { addr = 0; suspended = false; ++resets; }
            if (e.bus_event == Ev::suspend) suspended = true;
            if (e.bus_event == Ev::resume) suspended = false;
            e.speed = spd;
            t.set_response_status(TLM_OK_RESPONSE);
            return;
        }
        if (e.device_address != addr) {
            t.set_response_status(TLM_ADDRESS_ERROR_RESPONSE);  // 不是发给我的
            return;
        }
        e.handshake = Hs::ack;
        t.set_response_status(TLM_OK_RESPONSE);
        const unsigned n = t.get_data_length();
        unsigned char* d = t.get_data_ptr();
        if (e.type == Ty::control) {
            if (e.setup.bmRequestType == 0x00 && e.setup.bRequest == 5) addr = uint8_t(e.setup.wValue);  // SET_ADDRESS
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
        } else if (nak_in) {
            e.handshake = Hs::nak;
            e.actual_length = 0;
        } else {
            const unsigned m = std::min<unsigned>(n, unsigned(stored.size()));
            std::copy(stored.begin(), stored.begin() + m, d);
            e.actual_length = m;
        }
    }
};

// 一个测试场景：集线器、4个设备桩、输入输出信号、上游与SMBus主机口，以及主机线程
struct Rig : sc_module {
    bool timed;
    int scen;
    sc_signal<bool> reset_n, vbus, local, ocs[4], pwr[4], susp, hsind;
    USB2514B hub;
    UsbDevice d1, d2, d3, d4;
    tlm_utils::simple_initiator_socket<Rig> host_port;  // 主机侧：接集线器上游口
    tlm_utils::simple_initiator_socket<Rig> smb_port;   // SMBus主控侧：接集线器smbus口
    uint8_t ha = 0;  // 主机当前使用的集线器地址
    sc_event go_aux, aux_finished_ev;
    bool aux_done_flag = false;
    sc_time aux_done;
    double pair_single_us = 0, pair_multi_us = 0;  // 两个全速设备并发传输640字节的完成时间，us

    struct Xfer {  // 一次USB传输的结果
        tlm_response_status status = TLM_INCOMPLETE_RESPONSE;
        Hs hs = Hs::none;
        unsigned actual = 0;
        std::vector<uint8_t> data;
    };

    SC_HAS_PROCESS(Rig);
    Rig(sc_module_name n, const std::string& cfg, bool t, int s)
        : sc_module(n), timed(t), scen(s), hub("hub", cfg), d1("d1", Spd::high), d2("d2", Spd::full), d3("d3", Spd::full),
          d4("d4", Spd::low), host_port("host_port"), smb_port("smb_port") {
        host_port.bind(hub.upstream);
        smb_port.bind(hub.smbus);
        hub.downstream[0].bind(d1.usb);
        hub.downstream[1].bind(d2.usb);
        hub.downstream[2].bind(d3.usb);
        hub.downstream[3].bind(d4.usb);
        hub.reset_n(reset_n);
        hub.vbus_det(vbus);
        hub.local_pwr(local);
        for (unsigned i = 0; i < 4; ++i) {
            hub.ocs_n[i](ocs[i]);
            hub.prtpwr[i](pwr[i]);
            ocs[i].write(true);
        }
        hub.susp_ind(susp);
        hub.hs_ind(hsind);
        reset_n.write(true);
        vbus.write(true);
        local.write(true);
        SC_THREAD(host);
        SC_THREAD(aux_host);
    }

    // ---- USB主机辅助 ----
    Xfer send(Ty type, uint8_t addr, uint8_t ep, bool in, const USB2514B::SetupPacket& s, std::vector<uint8_t> data) {
        USB2514B::UsbExtension e;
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
    static USB2514B::SetupPacket setup(uint8_t rt, uint8_t rq, uint16_t val, uint16_t idx, uint16_t len) {
        USB2514B::SetupPacket s;
        s.bmRequestType = rt;
        s.bRequest = rq;
        s.wValue = val;
        s.wIndex = idx;
        s.wLength = len;
        return s;
    }
    Xfer ctrl(uint8_t addr, uint8_t rt, uint8_t rq, uint16_t val, uint16_t idx, uint16_t len, std::vector<uint8_t> out = {}) {
        const bool in = (rt & 0x80) != 0;
        return send(Ty::control, addr, 0, in, setup(rt, rq, val, idx, len), in ? std::vector<uint8_t>(len) : out);
    }
    Xfer bulk_out(uint8_t addr, std::vector<uint8_t> d) { return send(Ty::bulk, addr, 1, false, USB2514B::SetupPacket(), d); }
    Xfer bulk_in(uint8_t addr, unsigned len) { return send(Ty::bulk, addr, 1, true, USB2514B::SetupPacket(), std::vector<uint8_t>(len)); }
    Xfer intr_in(uint8_t addr, uint8_t ep, unsigned len) {
        return send(Ty::interrupt, addr, ep, true, USB2514B::SetupPacket(), std::vector<uint8_t>(len));
    }
    tlm_response_status bus_event(Ev ev, Spd host_speed = Spd::high) {
        USB2514B::UsbExtension e;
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

    // 端口状态：低16位wPortStatus，高16位wPortChange
    unsigned port_status(unsigned l) {
        const Xfer r = ctrl(ha, 0xA3, 0, 0, uint16_t(l), 4);
        if (r.hs != Hs::ack) return 0xFFFFFFFFu;
        return unsigned(r.data[0]) | (unsigned(r.data[1]) << 8) | (unsigned(r.data[2]) << 16) | (unsigned(r.data[3]) << 24);
    }
    unsigned hub_status() {
        const Xfer r = ctrl(ha, 0xA0, 0, 0, 0, 4);
        return unsigned(r.data[0]) | (unsigned(r.data[1]) << 8) | (unsigned(r.data[2]) << 16) | (unsigned(r.data[3]) << 24);
    }
    // 读状态变化端点：返回位图，NAK时返回0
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

    // 复位逻辑口l并给其设备分配地址；设备复位后位于地址0
    void enum_port(unsigned l, uint8_t new_addr) {
        feature(false, l, 16);                                      // CLEAR_FEATURE(C_PORT_CONNECTION)：之后只有复位结束才会产生变化
        CHECK(ctrl(ha, 0x23, 3, 4, uint16_t(l), 0).hs == Hs::ack);  // SET_FEATURE(PORT_RESET)
        CHECK(wait_change(l));
        const unsigned st = port_status(l);
        CHECK((st & 0x2) != 0 && (st & 0x10) == 0 && ((st >> 16) & 0x10) != 0);  // 已使能、复位结束、C_PORT_RESET
        feature(false, l, 20);                                                 // CLEAR_FEATURE(C_PORT_RESET)
        CHECK(ctrl(0, 0x00, 5, new_addr, 0, 0).hs == Hs::ack);                 // SET_ADDRESS
    }
    void hub_up() {  // 给集线器分配地址1并配置
        CHECK(ctrl(0, 0x00, 5, 1, 0, 0).hs == Hs::ack);
        ha = 1;
        CHECK(ctrl(ha, 0x00, 9, 1, 0, 0).hs == Hs::ack);
    }
    void power_all(unsigned n) { for (unsigned l = 1; l <= n; ++l) feature(true, l, 8); }

    // ---- SMBus主控辅助 ----
    tlm_response_status smb_raw(bool write, unsigned addr, std::vector<uint8_t>& buf) {
        tlm_generic_payload t;
        t.set_command(write ? TLM_WRITE_COMMAND : TLM_READ_COMMAND);
        t.set_address(addr);
        t.set_data_ptr(buf.data());
        t.set_data_length(unsigned(buf.size()));
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        sc_time d = SC_ZERO_TIME;
        wave::transport(std::string(this->name()) + ".smbus", smb_port, t, d);
        return t.get_response_status();
    }
    tlm_response_status smb_write(unsigned reg, const std::vector<uint8_t>& data, unsigned addr = 0x2C) {
        std::vector<uint8_t> m{uint8_t(reg), uint8_t(data.size())};
        m.insert(m.end(), data.begin(), data.end());
        return smb_raw(true, addr, m);
    }
    tlm_response_status smb_read(unsigned reg, unsigned n, std::vector<uint8_t>& out) {
        std::vector<uint8_t> a{uint8_t(reg)};
        tlm_response_status st = smb_raw(true, 0x2C, a);
        if (st != TLM_OK_RESPONSE) return st;
        std::vector<uint8_t> m(n + 1);
        st = smb_raw(false, 0x2C, m);
        out.assign(m.begin() + 1, m.end());
        if (st == TLM_OK_RESPONSE && m[0] != n) return TLM_GENERIC_ERROR_RESPONSE;  // 字节数字段
        return st;
    }

    void host() {
        switch (scen) {
        case 0: scen_a(); break;
        case 1: scen_b(); break;
        case 2: scen_c(); break;
        case 3: scen_d(); break;
        default: scen_e(); break;
        }
    }

    // ---- 场景A：默认配置，4口逐口供电，多TT ----
    void scen_a() {
        const double v = 3.3;
        // 1. 上电与连接时序：RESET_N在0时刻释放，恢复500 µs＋strap读取3 µs后连接上游
        CHECK(!hub.online());
        CHECK(ctrl(0, 0x80, 6, 0x0100, 0, 18).status == TLM_ADDRESS_ERROR_RESPONSE);  // 尚未连接：无应答
        if (timed) {
            wait(502.9, SC_US);
            CHECK(!hub.online());
            wait(0.2, SC_US);
            CHECK(hub.online());
        }
        wait(1, SC_US);
        CHECK(hub.online() && !hub.configured() && hub.hub_address() == 0);
        CHECK(hsind.read() && !susp.read());  // 以高速连接，未配置
        CHECK(near(hub.power_now_mw(), v * 45));  // 表6-2：未配置、高速主机45 mA
        // 2. 寄存器默认值（表5-1，USB2514B列）
        const unsigned dflt[][2] = {{0, 0x24}, {1, 0x04}, {2, 0x14}, {3, 0x25}, {4, 0xB3}, {5, 0x0B}, {6, 0x9B}, {7, 0x20}, {8, 0x02},
                                    {9, 0x00}, {0x0A, 0}, {0x0B, 0}, {0x0C, 0x01}, {0x0D, 0x32}, {0x0E, 0x01}, {0x0F, 0x32},
                                    {0x10, 0x32}, {0xD0, 0}, {0xFF, 0}};
        for (const auto& r : dflt) CHECK(hub.reg(r[0]) == r[1]);
        CHECK(hub.logical_ports() == 4 && hub.upstream_high_speed());
        CHECK(near(hub.get_power(), 231.0) && hub.get_name() == "usb2514b" && hub.get_version() == 0.1);
        CHECK(near(hub.get_latency(), 160.0) && near(hub.get_area(), 36.0));
        // 3. 集线器枚举：设备描述符（地址0）→ SET_ADDRESS → 配置描述符 → 集线器描述符 → SET_CONFIGURATION
        const Xfer dd = ctrl(0, 0x80, 6, 0x0100, 0, 18);
        CHECK(dd.hs == Hs::ack && dd.actual == 18 && dd.data[0] == 18 && dd.data[1] == 1 && dd.data[4] == 9);
        CHECK(dd.data[6] == 2 && dd.data[7] == 64);                                  // 高速多TT集线器
        CHECK(dd.data[8] == 0x24 && dd.data[9] == 0x04 && dd.data[10] == 0x14 && dd.data[11] == 0x25);  // VID 0x0424，PID 0x2514
        CHECK(dd.data[12] == 0xB3 && dd.data[13] == 0x0B && dd.data[17] == 1);       // DID 0x0BB3
        CHECK(ctrl(0, 0x80, 6, 0x0100, 0, 8).actual == 8);                           // wLength截断
        const Xfer q = ctrl(0, 0x80, 6, 0x0600, 0, 10);                              // 设备限定符
        CHECK(q.hs == Hs::ack && q.data[1] == 6 && q.data[6] == 2);
        const sc_time t0 = sc_time_stamp();
        CHECK(ctrl(0, 0x00, 5, 1, 0, 0).hs == Hs::ack);
        if (timed) CHECK(near((sc_time_stamp() - t0).to_seconds(), wire_s(0, true, 480e6, 64, 40)));  // 无数据控制传输：SETUP＋状态两包
        ha = 1;
        CHECK(hub.hub_address() == 1);
        const Xfer cd = ctrl(ha, 0x80, 6, 0x0200, 0, 255);
        CHECK(cd.hs == Hs::ack && cd.actual == 41 && cd.data[2] == 41 && cd.data[7] == 0xC0 && cd.data[8] == 1);  // 自供电，2 mA
        CHECK(cd.data[9 + 5] == 9 && cd.data[9 + 7] == 1 && cd.data[9 + 9 + 2] == 0x81 && cd.data[9 + 9 + 3] == 3);  // 接口0备用0、端点1中断
        CHECK(cd.data[25 + 3] == 1 && cd.data[25 + 7] == 2);                                                      // 备用设置1：多TT
        const Xfer hd = ctrl(ha, 0xA0, 6, 0x2900, 0, 255);
        CHECK(hd.hs == Hs::ack && hd.actual == 9 && hd.data[0] == 9 && hd.data[1] == 0x29 && hd.data[2] == 4);
        CHECK(hd.data[3] == 0x09 && hd.data[4] == 0 && hd.data[5] == 50 && hd.data[6] == 2 && hd.data[7] == 0 && hd.data[8] == 0xFF);
        CHECK(ctrl(ha, 0x80, 6, 0x0300, 0, 255).hs == Hs::stall);                    // 字符串未启用
        CHECK(ctrl(ha, 0x80, 6, 0x0900, 0, 255).hs == Hs::stall);                    // 未知描述符类型
        const Xfer gs = ctrl(ha, 0x80, 0, 0, 0, 2);
        CHECK(gs.hs == Hs::ack && gs.data[0] == 1);                                  // GET_STATUS(device)：自供电
        CHECK(ctrl(ha, 0x80, 8, 0, 0, 1).data[0] == 0);                              // GET_CONFIGURATION：未配置
        CHECK(ctrl(ha, 0x00, 9, 2, 0, 0).hs == Hs::stall);                           // 只有配置1
        CHECK(ctrl(ha, 0x00, 9, 1, 0, 0).hs == Hs::ack);
        CHECK(ctrl(ha, 0x80, 8, 0, 0, 1).data[0] == 1 && hub.configured());
        wait(1, SC_US);
        CHECK(susp.read());                                                          // SUSP_IND：已配置且未挂起
        CHECK(near(hub.power_now_mw(), v * 70) && near(hub.power_now_mw(), hub.get_power()));  // 表6-4：1口基础70 mA
        CHECK(ctrl(ha, 0x01, 3, 1, 0, 0).hs == Hs::stall);                           // 接收者为接口的SET_FEATURE未建模
        CHECK(ctrl(ha, 0x00, 3, 1, 0, 0).hs == Hs::ack && ctrl(ha, 0x80, 0, 0, 0, 2).data[0] == 3);  // DEVICE_REMOTE_WAKEUP：置位后GET_STATUS bit1
        CHECK(ctrl(ha, 0x00, 1, 1, 0, 0).hs == Hs::ack && ctrl(ha, 0x80, 0, 0, 0, 2).data[0] == 1);
        const int w0 = warnings;
        CHECK(ctrl(ha, 0x00, 3, 2, 0, 0).hs == Hs::stall);                           // TEST_MODE：警告＋STALL
        CHECK(ctrl(ha, 0x23, 3, 21, 1, 0).hs == Hs::stall);                          // PORT_TEST：警告＋STALL
        CHECK(ctrl(ha, 0x00, 7, 0, 0, 0).hs == Hs::stall);                           // SET_DESCRIPTOR：警告＋STALL
        CHECK(ctrl(ha, 0xA3, 10, 0, 1, 8).hs == Hs::stall);                          // GET_TT_STATE：警告＋STALL
        CHECK(warnings == w0 + 4);
        // 4. 接口备用设置：默认单TT；备用设置1＝多TT
        CHECK(ctrl(ha, 0x81, 10, 0, 0, 1).data[0] == 0 && !hub.multi_tt_active());
        CHECK(ctrl(ha, 0x01, 11, 2, 0, 0).hs == Hs::stall);                          // 没有备用设置2
        // 5. 端口供电与状态：口1高速、口2与口3全速、口4低速；状态位与变化位
        CHECK(hub_status() == 0);
        CHECK(port_status(1) == 0 && port_status(4) == 0);                           // 未供电：不显示连接
        CHECK(ctrl(ha, 0xA3, 0, 0, 5, 4).hs == Hs::stall && ctrl(ha, 0xA3, 0, 0, 0, 4).hs == Hs::stall);  // 无效口号
        power_all(4);
        wait(1, SC_US);
        for (unsigned i = 0; i < 4; ++i) CHECK(pwr[i].read() && hub.port_power(i + 1));  // PRTPWR引脚
        CHECK(port_status(1) == (0x501u | (0x01u << 16)));   // 连接＋供电＋高速，C_PORT_CONNECTION
        CHECK(port_status(2) == (0x101u | (0x01u << 16)));   // 全速：无速率位
        CHECK(port_status(4) == (0x301u | (0x01u << 16)));   // 低速：bit9
        CHECK(change_bitmap() == 0x1E);                      // 口1–4有变化，集线器无变化
        for (unsigned l = 1; l <= 4; ++l) feature(false, l, 16);
        Hs h;
        CHECK(change_bitmap(&h) == 0 && h == Hs::nak);       // 无变化：NAK
        if (timed) {
            const sc_time t1 = sc_time_stamp();
            change_bitmap();
            CHECK(near((sc_time_stamp() - t1).to_seconds(), wire_s(0, false, 480e6, 1024, 40)));  // NAK仍占一个包的开销
        }
        CHECK(ctrl(ha, 0x23, 3, 4, 1, 0).hs == Hs::ack);     // 口1复位：精确的TDRST检查，从请求完成时刻算起
        const sc_time tr = sc_time_stamp();
        CHECK((port_status(1) & 0x10) != 0 && !hub.port_enabled(1));  // 复位中：状态位bit4，未使能
        CHECK(ctrl(ha, 0x23, 3, 4, 1, 0).hs == Hs::ack);     // 复位期间再次复位：忽略
        if (timed) {
            wait(sc_time(10, SC_MS) - (sc_time_stamp() - tr) - sc_time(1, SC_NS));
            CHECK(!hub.port_enabled(1));
            wait(2, SC_NS);
            CHECK(hub.port_enabled(1));                      // TDRST = 10 ms 精确
            CHECK(near((sc_time_stamp() - tr).to_seconds(), 10e-3 + 1e-9));
        } else {
            wait(1, SC_US);
        }
        CHECK(port_status(1) == (0x503u | (0x10u << 16)) && d1.resets == 1);  // 使能、C_PORT_RESET，设备收到总线复位
        feature(false, 1, 20);
        CHECK(ctrl(0, 0x00, 5, 2, 0, 0).hs == Hs::ack && d1.addr == 2);
        // 6. 逐口枚举其余口；4个口使能后的配置电流：70＋3×25 = 145 mA
        enum_port(2, 3);
        enum_port(3, 4);
        enum_port(4, 5);
        CHECK(d2.addr == 3 && d3.addr == 4 && d4.addr == 5);
        CHECK(near(hub.power_now_mw(), v * 145));
        CHECK(change_bitmap() == 0);
        // 7. 传输：高速批量4096字节（8包）、全速批量64字节（经TT）、低速中断、NAK、无设备
        std::vector<uint8_t> blob(4096);
        for (std::size_t i = 0; i < blob.size(); ++i) blob[i] = uint8_t(i * 7);
        sc_time ts = sc_time_stamp();
        CHECK(bulk_out(2, blob).hs == Hs::ack);
        const double hs_s = (sc_time_stamp() - ts).to_seconds();
        const Xfer rb = bulk_in(2, 4096);
        CHECK(rb.hs == Hs::ack && rb.data == blob && rb.actual == 4096);
        if (timed) {
            CHECK(near(hs_s, wire_s(4096, false, 480e6, 512, 40) + 160e-9));          // 8个512字节包＋两次中继延迟
            std::printf("METRIC %s hs_bulk_4096B_us %.3f (%.1f Mbit/s)\n", name(), hs_s * 1e6, 4096 * 8 / hs_s / 1e6);
        }
        ts = sc_time_stamp();
        CHECK(bulk_out(3, std::vector<uint8_t>(64, 0x11)).hs == Hs::ack && d2.stored.size() == 64);
        if (timed) CHECK(near((sc_time_stamp() - ts).to_seconds(), wire_s(64, false, 480e6, 512, 40) + wire_s(64, false, 12e6, 64, 16)));  // start-split＋TT全速＋complete-split
        ts = sc_time_stamp();
        const Xfer ri = intr_in(5, 1, 8);                                              // 低速设备，中断IN，设备只回4字节
        CHECK(ri.hs == Hs::ack && ri.actual == 4 && ri.data[0] == 1 && ri.data[3] == 4);
        if (timed) CHECK(near((sc_time_stamp() - ts).to_seconds(), wire_s(4, false, 480e6, 1024, 40) + wire_s(4, false, 1.5e6, 8, 16)));
        d2.nak_in = true;
        ts = sc_time_stamp();
        const Xfer rn = bulk_in(3, 64);
        CHECK(rn.status == TLM_OK_RESPONSE && rn.hs == Hs::nak && rn.actual == 0);
        if (timed) CHECK(near((sc_time_stamp() - ts).to_seconds(), wire_s(0, false, 480e6, 512, 40) + wire_s(0, false, 12e6, 64, 16)));
        d2.nak_in = false;
        ts = sc_time_stamp();
        CHECK(bulk_out(9, {1, 2, 3}).status == TLM_ADDRESS_ERROR_RESPONSE);
        if (timed) CHECK(near((sc_time_stamp() - ts).to_seconds(), wire_s(3, false, 480e6, 512, 40)));  // 无应答仍占用上游，不含中继
        // 8. 单TT与多TT：两个全速设备并发640字节（默认单TT，共用一个TT）
        const std::vector<uint8_t> pkt(640, 0x5A);
        go_aux.notify();
        const sc_time t2 = sc_time_stamp();
        CHECK(bulk_out(3, pkt).hs == Hs::ack);
        if (!aux_done_flag) wait(aux_finished_ev);
        pair_single_us = (std::max(sc_time_stamp(), aux_done) - t2).to_seconds() * 1e6;
        CHECK(d2.stored == pkt && d3.stored == pkt);
        CHECK(ctrl(ha, 0x01, 11, 1, 0, 0).hs == Hs::ack && ctrl(ha, 0x81, 10, 0, 0, 1).data[0] == 1 && hub.multi_tt_active());
        aux_done_flag = false;
        go_aux.notify();
        const sc_time t3 = sc_time_stamp();
        CHECK(bulk_out(3, pkt).hs == Hs::ack);
        if (!aux_done_flag) wait(aux_finished_ev);
        pair_multi_us = (std::max(sc_time_stamp(), aux_done) - t3).to_seconds() * 1e6;
        if (timed) {
            const double one_us = wire_s(640, false, 12e6, 64, 16) * 1e6;  // 单次全速640字节（10包×16字节开销）
            std::printf("METRIC %s two_fs_640B_us single_tt %.3f multi_tt %.3f\n", name(), pair_single_us, pair_multi_us);
            CHECK(pair_single_us > 1.9 * one_us);   // 单TT串行
            CHECK(pair_multi_us < 1.2 * one_us);    // 多TT并行
        }
        CHECK(ctrl(ha, 0x23, 9, 0, 2, 0).hs == Hs::ack && ctrl(ha, 0x23, 8, 0, 2, 0).hs == Hs::ack);  // RESET_TT、CLEAR_TT_BUFFER
        // 9. 口2挂起与恢复（TDRSMDN = 20 ms 精确）：挂起后不转发传输，口数电流不计该口
        CHECK(ctrl(ha, 0x23, 3, 2, 2, 0).hs == Hs::ack);
        CHECK((port_status(2) & 0x4) != 0 && d2.suspended && hub.port_suspended(2));
        CHECK(bulk_out(3, {1}).status == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(near(hub.power_now_mw(), v * 120));                                         // 3个口：70＋2×25
        CHECK(ctrl(ha, 0x23, 1, 2, 2, 0).hs == Hs::ack);                                  // CLEAR_FEATURE(PORT_SUSPEND)：开始恢复
        const sc_time tc2 = sc_time_stamp();
        CHECK(!d2.suspended);                                                             // 设备收到恢复事件
        if (timed) {
            wait(sc_time(20, SC_MS) - (sc_time_stamp() - tc2) - sc_time(1, SC_NS));
            CHECK(hub.port_suspended(2));
            wait(2, SC_NS);
            CHECK(!hub.port_suspended(2));
            CHECK(near((sc_time_stamp() - tc2).to_seconds(), 20e-3 + 1e-9));
        } else {
            wait(1, SC_US);
        }
        CHECK(port_status(2) == (0x103u | (0x04u << 16)) && (change_bitmap() & 0x04));    // C_PORT_SUSPEND
        feature(false, 2, 18);
        CHECK(bulk_out(3, {1}).hs == Hs::ack);
        CHECK(ctrl(ha, 0x23, 3, 2, 4, 0).hs == Hs::ack);                                  // 口4挂起后用CLEAR_FEATURE(PORT_ENABLE)禁用
        feature(false, 4, 1);
        CHECK(!hub.port_enabled(4) && !hub.port_suspended(4) && (port_status(4) & 0x6) == 0);
        CHECK(ctrl(ha, 0x23, 3, 2, 4, 0).hs == Hs::stall);                                // 未使能的口不能挂起
        CHECK(ctrl(ha, 0x23, 3, 1, 4, 0).hs == Hs::ack && !hub.port_enabled(4));         // SET_FEATURE(PORT_ENABLE)无效果（只能由复位使能）
        enum_port(4, 5);
        // 10. 过流（逐口，OC_TIMER = 8 ms）：滤波后断电、置状态与变化位，其他口不受影响
        const sc_time to = sc_time_stamp();
        ocs[1].write(false);
        if (timed) wait(8, SC_MS);  // OC_TIMER = 8 ms
        wait(1, SC_US);
        CHECK(!pwr[1].read() && !hub.port_power(2));
        if (timed) CHECK((sc_time_stamp() - to) < sc_time(8.01, SC_MS));
        CHECK(port_status(2) == (0x008u | (0x08u << 16)));                                // 过流位，C_PORT_OVER_CURRENT；断电后连接位为0
        CHECK(pwr[0].read() && pwr[2].read() && pwr[3].read() && hub_status() == 0);      // 逐口检测：集线器状态无过流
        CHECK((change_bitmap() & 0x04) != 0);
        feature(true, 2, 8);                                                              // 过流期间不能上电
        wait(1, SC_US);
        CHECK(!pwr[1].read());
        ocs[1].write(true);
        wait(1, SC_US);
        CHECK(port_status(2) == (0x000u | (0x08u << 16)));                                // 过流消失：状态位清除，变化位保持
        feature(false, 2, 19);
        feature(true, 2, 8);
        wait(1, SC_US);
        CHECK(pwr[1].read() && (port_status(2) & 0x101) == 0x101);
        enum_port(2, 3);
        if (timed) {  // 短于滤波时间的毛刺不算过流
            ocs[2].write(false);
            wait(1, SC_MS);
            ocs[2].write(true);
            wait(20, SC_MS);
            CHECK(pwr[2].read() && (port_status(3) >> 16) == 0);
        }
        // 11. 过流精确滤波：OCS_N拉低后恰好8 ms生效
        if (timed) {
            const sc_time tf = sc_time_stamp();
            ocs[3].write(false);
            wait(sc_time(8, SC_MS) - sc_time(1, SC_US));
            CHECK(pwr[3].read());
            wait(2, SC_US);
            CHECK(!pwr[3].read());
            CHECK((sc_time_stamp() - tf) < sc_time(8.01, SC_MS));
            ocs[3].write(true);
            wait(1, SC_US);
            feature(false, 4, 19);
            feature(true, 4, 8);
            enum_port(4, 5);
        }
        // 12. 本地电源（自供电配置）：LOCAL_PWR低 → 集线器状态bit0与C_HUB_LOCAL_POWER
        local.write(false);
        wait(1, SC_US);
        CHECK(hub_status() == (0x1u | (0x1u << 16)) && (change_bitmap() & 1));
        ctrl(ha, 0x20, 1, 0, 0, 0);                                                       // CLEAR_FEATURE(C_HUB_LOCAL_POWER)
        CHECK(hub_status() == 0x1u);
        local.write(true);
        wait(1, SC_US);
        ctrl(ha, 0x20, 1, 0, 0, 0);
        CHECK(ctrl(ha, 0x20, 1, 5, 0, 0).hs == Hs::stall && ctrl(ha, 0x20, 3, 0, 0, 0).hs == Hs::stall);
        // 13. 上游挂起（表6-6：550 µA）与恢复
        CHECK(bus_event(Ev::suspend) == TLM_OK_RESPONSE);
        wait(1, SC_US);
        CHECK(hub.suspended() && near(hub.power_now_mw(), v * 0.55) && !susp.read());
        CHECK(bulk_out(2, {1}).status == TLM_ADDRESS_ERROR_RESPONSE && ctrl(ha, 0xA0, 0, 0, 0, 4).status == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(bus_event(Ev::resume) == TLM_OK_RESPONSE);
        wait(1, SC_US);
        CHECK(!hub.suspended() && susp.read() && bulk_out(2, {1}).hs == Hs::ack);
        CHECK(near(hub.power_now_mw(), v * 145));
        // 14. 上游总线复位（§5.5.2）：地址0、未配置、端口断电；高速主机
        CHECK(bus_event(Ev::reset) == TLM_OK_RESPONSE);
        wait(1, SC_US);
        CHECK(hub.hub_address() == 0 && !hub.configured() && !hub.port_power(1) && !hub.port_enabled(1));
        CHECK(!pwr[0].read() && !pwr[3].read() && !susp.read() && hsind.read());
        CHECK(near(hub.power_now_mw(), v * 45));
        ha = 0;
        // 15. 全速主机：集线器工作为全速集线器，高速设备按全速工作，无TT，功耗取全速主机行
        CHECK(bus_event(Ev::reset, Spd::full) == TLM_OK_RESPONSE);
        wait(1, SC_US);
        CHECK(!hub.upstream_high_speed() && !hsind.read() && near(hub.power_now_mw(), v * 35));  // 表6-3：全速主机未配置35 mA
        CHECK(ctrl(0, 0x80, 6, 0x0100, 0, 18).data[6] == 0);                               // 全速集线器 bDeviceProtocol 0
        hub_up();
        CHECK(near(hub.power_now_mw(), v * 50));                                           // 表6-5：全速主机已配置，1口基础50 mA
        power_all(2);
        CHECK(port_status(1) == (0x101u | (0x01u << 16)));                                  // 高速设备显示为全速：无速率位
        enum_port(1, 2);
        enum_port(2, 3);
        CHECK(near(hub.power_now_mw(), v * 58));                                           // 2个口：50＋8
        ts = sc_time_stamp();
        CHECK(bulk_out(2, std::vector<uint8_t>(512, 3)).hs == Hs::ack);
        if (timed) CHECK(near((sc_time_stamp() - ts).to_seconds(), wire_s(512, false, 12e6, 64, 16) + 160e-9));  // 直接全速：8包，中继两次
        // 16. VBUS_DET与RESET_N
        vbus.write(false);
        wait(1, SC_US);
        CHECK(!hub.online() && !hsind.read() && ctrl(ha, 0xA0, 0, 0, 0, 4).status == TLM_ADDRESS_ERROR_RESPONSE);
        vbus.write(true);
        wait(1, SC_US);
        CHECK(hub.online() && hub.hub_address() == 0);
        CHECK(bus_event(Ev::reset) == TLM_OK_RESPONSE);
        hub_up();
        power_all(1);
        wait(1, SC_US);
        CHECK(pwr[0].read());
        reset_n.write(false);
        wait(2, SC_US);
        CHECK(!hub.online() && !pwr[0].read() && !hub.port_power(1) && hub.hub_address() == 0 && !hub.configured());
        CHECK(near(hub.power_now_mw(), v * 0.75));                                         // 表6-7：RESET_N有效750 µA
        CHECK(bus_event(Ev::reset) == TLM_ADDRESS_ERROR_RESPONSE);
        reset_n.write(true);
        if (timed) {
            wait(502.9, SC_US);
            CHECK(!hub.online());
            wait(0.2, SC_US);
            CHECK(hub.online());                                                           // 释放后500 µs＋3 µs
        }
        wait(1, SC_US);
        CHECK(hub.online() && hub.reg(6) == 0x9B);
        // 17. 能耗：时间运行为正，功能运行为0
        const double e = hub.energy_nj();
        CHECK(timed ? e > 0 : e == 0.0);
    }

    void aux_host() {
        wait(go_aux);
        for (;;) {
            CHECK(bulk_out(4, std::vector<uint8_t>(640, 0x5A)).hs == Hs::ack);
            aux_done = sc_time_stamp();
            aux_done_flag = true;
            aux_finished_ev.notify();
            wait(go_aux);
        }
    }

    // ---- 场景B：成组供电＋成组过流检测＋MTT_ENABLE=0（只有单TT），OC_TIMER = 0.1 ms ----
    void scen_b() {
        wait(1, SC_MS);
        CHECK(hub.online());
        const Xfer dd = ctrl(0, 0x80, 6, 0x0100, 0, 18);
        CHECK(dd.data[6] == 1);                                                            // 高速单TT
        hub_up();
        CHECK(ctrl(ha, 0x80, 6, 0x0200, 0, 255).actual == 25);                              // 只有备用设置0
        CHECK(ctrl(ha, 0x01, 11, 1, 0, 0).hs == Hs::stall && !hub.multi_tt_active());      // 无多TT
        const Xfer hd = ctrl(ha, 0xA0, 6, 0x2900, 0, 9);
        CHECK(hd.data[3] == 0x00 && hd.data[4] == 0);                                       // 成组供电、整体过流
        feature(true, 2, 8);                                                               // 任一口上电 → 全部上电
        wait(1, SC_US);
        for (unsigned i = 0; i < 4; ++i) CHECK(pwr[i].read());
        CHECK((port_status(4) & 0x100) != 0);
        feature(false, 3, 8);                                                              // 任一口断电 → 全部断电
        wait(1, SC_US);
        for (unsigned i = 0; i < 4; ++i) CHECK(!pwr[i].read());
        power_all(1);
        wait(1, SC_US);
        enum_port(1, 2);
        CHECK(near(hub.power_now_mw(), 3.3 * 70));
        // 成组过流：任一OCS_N有效 → 所有口断电，集线器过流位与C_HUB_OVER_CURRENT
        const sc_time to = sc_time_stamp();
        ocs[2].write(false);
        if (timed) {
            wait(sc_time(0.1, SC_MS) - sc_time(1, SC_US));
            CHECK(pwr[0].read());
            wait(2, SC_US);
            CHECK((sc_time_stamp() - to) < sc_time(0.11, SC_MS));
        } else {
            wait(1, SC_US);
        }
        for (unsigned i = 0; i < 4; ++i) CHECK(!pwr[i].read());
        CHECK(hub_status() == (0x2u | (0x2u << 16)));
        CHECK((change_bitmap() & 1) && (port_status(1) & 0x8) && (port_status(4) & 0x8));
        ctrl(ha, 0x20, 1, 1, 0, 0);                                                        // CLEAR_FEATURE(C_HUB_OVER_CURRENT)
        CHECK(hub_status() == 0x2u);
        ocs[2].write(true);
        wait(1, SC_US);
        CHECK(hub_status() == (0x0u | (0x2u << 16)));
        ctrl(ha, 0x20, 1, 1, 0, 0);
        CHECK(hub_status() == 0 && (port_status(1) & 0x8) == 0);
    }

    // ---- 场景C：SMBus配置（CFG_SEL=01） ----
    void scen_c() {
        std::vector<uint8_t> rd;
        if (timed) {
            wait(100, SC_US);
            CHECK(smb_write(0, {1}) == TLM_ADDRESS_ERROR_RESPONSE);                        // 恢复时间内接口无响应
        }
        wait(1, SC_MS);
        CHECK(!hub.online());                                                              // 一直等待SMBus写USB_ATTACH
        CHECK(ctrl(0, 0x80, 6, 0x0100, 0, 18).status == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(smb_read(0, 6, rd) == TLM_OK_RESPONSE && rd == std::vector<uint8_t>({0x24, 0x04, 0x14, 0x25, 0xB3, 0x0B}));
        CHECK(smb_write(0x00, {0x34, 0x12, 0xAA, 0xBB}) == TLM_OK_RESPONSE);               // VID 0x1234，PID 0xBBAA
        CHECK(smb_read(0, 4, rd) == TLM_OK_RESPONSE && rd == std::vector<uint8_t>({0x34, 0x12, 0xAA, 0xBB}));
        CHECK(smb_write(0x0A, {0x08}) == TLM_OK_RESPONSE);                                 // 自供电时禁用口3（bit3）
        CHECK(smb_write(0x0B, {0x08}) == TLM_OK_RESPONSE);
        CHECK(smb_write(0x08, {0x03}) == TLM_OK_RESPONSE);                                 // STRING_EN
        CHECK(smb_write(0x11, {0x04, 0x09}) == TLM_OK_RESPONSE);                           // 语言ID 0x0409
        CHECK(smb_write(0x13, {3}) == TLM_OK_RESPONSE);                                    // 制造商字符串3个字符
        CHECK(smb_write(0x16, {'A', 0, 'B', 0, 'C', 0}) == TLM_OK_RESPONSE);
        CHECK(hub.reg(0x0A) == 0x08 && hub.reg(0x16) == 'A' && hub.reg(0x1B) == 0);
        // 无效协议与无效寄存器
        CHECK(smb_write(0, {1}, 0x2D) == TLM_ADDRESS_ERROR_RESPONSE);                      // 地址不是0x2C
        std::vector<uint8_t> bad{0x00, 3, 0x77, 0x77};                                     // 字节数与数据个数不符
        CHECK(smb_raw(true, 0x2C, bad) == TLM_GENERIC_ERROR_RESPONSE && hub.reg(0) == 0x34);
        CHECK(smb_write(0x00, {}) == TLM_GENERIC_ERROR_RESPONSE);                          // 字节数为0
        CHECK(smb_write(0x00, std::vector<uint8_t>(33, 1)) == TLM_GENERIC_ERROR_RESPONSE && hub.reg(0) == 0x34);  // 超过32字节
        CHECK(smb_write(0x54, std::vector<uint8_t>(32, 1)) == TLM_OK_RESPONSE && hub.reg(0x73) == 1 && hub.reg(0x74) == 0);  // 32字节可以
        CHECK(smb_write(0xE0, {1}) == TLM_GENERIC_ERROR_RESPONSE);                         // 保留寄存器无响应
        CHECK(smb_read(0xF0, 1, rd) == TLM_GENERIC_ERROR_RESPONSE);
        CHECK(smb_read(0xD0, 1, rd) == TLM_OK_RESPONSE && rd[0] == 0 && smb_read(0x0, 0, rd) == TLM_GENERIC_ERROR_RESPONSE);
        CHECK(smb_read(0, 33, rd) == TLM_GENERIC_ERROR_RESPONSE);
        CHECK(smb_write(0xFF, {0x01}) == TLM_OK_RESPONSE);                                 // USB_ATTACH
        wait(1, SC_MS);
        CHECK(hub.online() && hub.reg(0xFF) == 1);
        // 写保护：命令被应答但00h–FEh不改变
        CHECK(smb_write(0x00, {0x99, 0x99}) == TLM_OK_RESPONSE && hub.reg(0) == 0x34);
        // 已连接：设备描述符带新VID／PID，3个口，口3被禁用后口4变为逻辑口3
        const Xfer dd = ctrl(0, 0x80, 6, 0x0100, 0, 18);
        CHECK(dd.data[8] == 0x34 && dd.data[9] == 0x12 && dd.data[10] == 0xAA && dd.data[11] == 0xBB && dd.data[14] == 1);
        hub_up();
        CHECK(hub.logical_ports() == 3);
        const Xfer hd = ctrl(ha, 0xA0, 6, 0x2900, 0, 255);
        CHECK(hd.data[2] == 3 && hd.actual == 9);
        const Xfer s0 = ctrl(ha, 0x80, 6, 0x0300, 0, 255), s1 = ctrl(ha, 0x80, 6, 0x0301, 0, 255);
        CHECK(s0.hs == Hs::ack && s0.actual == 4 && s0.data[2] == 0x09 && s0.data[3] == 0x04);
        CHECK(s1.hs == Hs::ack && s1.actual == 8 && s1.data[0] == 8 && s1.data[1] == 3 && s1.data[2] == 'A' && s1.data[6] == 'C');
        CHECK(ctrl(ha, 0x80, 6, 0x0302, 0, 255).hs == Hs::stall);                          // 产品字符串长度为0
        power_all(3);
        wait(1, SC_US);
        CHECK(pwr[0].read() && pwr[1].read() && !pwr[2].read() && pwr[3].read());         // 逻辑口3 = 物理口4
        CHECK(port_status(3) == (0x301u | (0x01u << 16)));                                 // 物理口4的低速设备
        CHECK(ctrl(ha, 0xA3, 0, 0, 4, 4).hs == Hs::stall);
        enum_port(3, 5);
        CHECK(d4.addr == 5 && hub.port_enabled(4) && !hub.port_enabled(3));
        CHECK(intr_in(5, 1, 4).actual == 4);
        // 寄存器复位位与接口掉电
        CHECK(smb_write(0xFF, {0x03}) == TLM_OK_RESPONSE && hub.reg(0) == 0x24 && hub.reg(0x0A) == 0);  // RESET：寄存器回默认
        CHECK(smb_write(0xFF, {0x05}) == TLM_OK_RESPONSE);                                 // INTF_PW_DN
        CHECK(smb_read(0, 1, rd) == TLM_ADDRESS_ERROR_RESPONSE);                           // 接口掉电后无应答
        reset_n.write(false);
        wait(1, SC_US);
        reset_n.write(true);
        wait(1, SC_MS);
        CHECK(!hub.online() && smb_read(0, 2, rd) == TLM_OK_RESPONSE && rd[0] == 0x24);    // 复位后接口恢复，集线器重新等待SMBus
    }

    // ---- 场景D：CFG_SEL=10（总线供电覆盖）＋strap：口1–2非可拆卸、口2禁用、口4电池充电 ----
    void scen_d() {
        const double v = 3.3;
        wait(1, SC_MS);
        CHECK(hub.online());
        CHECK(hub.reg(0x06) == 0x1B && hub.reg(0x09) == 0x06 && hub.reg(0x0A) == 0x04 && hub.reg(0x0B) == 0x04 && hub.reg(0xD0) == 0x10);
        CHECK(hub.reg(0x07) == 0x28);                                                      // NON_REM非0：自动为复合设备（07h bit3）
        CHECK(hub.logical_ports() == 3);
        CHECK(pwr[3].read() && !pwr[0].read() && !pwr[1].read());                         // 电池充电口配置后立即上电，无需枚举
        CHECK(smb_write(0, {1}) == TLM_ADDRESS_ERROR_RESPONSE);                            // 非SMBus模式：接口无响应
        const Xfer dd = ctrl(0, 0x80, 6, 0x0100, 0, 18);
        CHECK(dd.data[14] == 0);
        hub_up();
        CHECK(ctrl(ha, 0x80, 0, 0, 0, 2).data[0] == 0);                                    // 总线供电
        const Xfer cd = ctrl(ha, 0x80, 6, 0x0200, 0, 255);
        CHECK(cd.data[7] == 0x80 && cd.data[8] == 0x32);                                   // 总线供电，100 mA（0Dh）
        const Xfer hd = ctrl(ha, 0xA0, 6, 0x2900, 0, 255);
        CHECK(hd.data[2] == 3 && hd.data[3] == (0x09 | 0x04) && hd.data[6] == 100);        // 复合，hub控制器电流100 mA（0Fh）
        CHECK(hd.data[7] == 0x02);                                                         // 逻辑口1（物理口1）非可拆卸
        CHECK(ctrl(ha, 0xA3, 0, 0, 4, 4).hs == Hs::stall);
        power_all(3);
        wait(1, SC_US);
        CHECK(pwr[0].read() && !pwr[1].read() && pwr[2].read());                           // 物理口2被禁用，逻辑口2 = 物理口3
        CHECK(near(hub.power_now_mw(), v * 70));
        // 总线复位与RESET_N不移除电池充电口的供电，其他口断电
        CHECK(bus_event(Ev::reset) == TLM_OK_RESPONSE);
        wait(1, SC_US);
        CHECK(pwr[3].read() && !pwr[0].read() && !pwr[2].read());
        reset_n.write(false);
        wait(1, SC_US);
        CHECK(pwr[3].read());
        reset_n.write(true);
        wait(1, SC_MS);
        CHECK(hub.online() && pwr[3].read());
        // 电池充电口过流：断电，之后只能由主机再次上电
        hub_up();
        ocs[3].write(false);
        wait(20, SC_MS);
        CHECK(!pwr[3].read());
        ocs[3].write(true);
        wait(1, SC_MS);
        CHECK(!pwr[3].read());
        feature(false, 3, 19);
        feature(true, 3, 8);
        wait(1, SC_US);
        CHECK(pwr[3].read());
    }

    // ---- 场景E：动态供电（DYNAMIC=1）：LOCAL_PWR决定自供电／总线供电，变化时重新连接 ----
    void scen_e() {
        wait(1, SC_MS);
        CHECK(hub.online() && hub.reg(0x07) == 0xA0);
        hub_up();
        CHECK(ctrl(ha, 0x80, 0, 0, 0, 2).data[0] == 1);                                    // LOCAL_PWR高：自供电
        CHECK(ctrl(ha, 0x80, 6, 0x0200, 0, 255).data[7] == 0xC0);
        power_all(2);
        local.write(false);                                                                // 本地电源消失：断开、断电、按总线供电重新连接
        wait(1, SC_US);
        CHECK(hub.reattach_count() == 1 && hub.hub_address() == 0 && !hub.configured());
        CHECK(!hub.port_power(1) && !hub.port_power(2) && hub.online());
        ha = 0;
        hub_up();
        CHECK(ctrl(ha, 0x80, 0, 0, 0, 2).data[0] == 0);
        CHECK(ctrl(ha, 0x80, 6, 0x0200, 0, 255).data[7] == 0x80 && ctrl(ha, 0x80, 6, 0x0200, 0, 255).data[8] == 0x32);
        CHECK(hub_status() == 0);                                                          // 动态供电：不报告本地电源丢失
        local.write(true);
        wait(1, SC_US);
        CHECK(hub.reattach_count() == 2 && hub.hub_address() == 0);
        ha = 0;
        hub_up();
        CHECK(ctrl(ha, 0x80, 0, 0, 0, 2).data[0] == 1);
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
    std::string src = "../../json/usb2514b.json";
    bool timed = true;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) timed = false;
        else src = argv[i];
    }
    const std::string tag = timed ? "timed" : "untimed";
    sc_report_handler::set_handler(report_handler);
    auto cfg = [&](const char* n, const std::function<void(nlohmann::json&)>& mod) {
        return make_config(src, std::string("usb2514b_") + n + "_" + tag + ".json", timed, mod);
    };
    const std::string ca = cfg("a", nullptr);
    const std::string cb = cfg("b", [](nlohmann::json& j) {
        j["port_power_switching"]["value"] = 0;
        j["over_current_sense"]["value"] = 0;
        j["multi_tt_enable"]["value"] = false;
        j["oc_timer"]["value"] = 0;
    });
    const std::string cc = cfg("c", [](nlohmann::json& j) { j["cfg_sel"]["value"] = 1; });
    const std::string cd = cfg("d", [](nlohmann::json& j) {
        j["cfg_sel"]["value"] = 2;
        j["strap_non_removable"]["value"] = 2;
        j["strap_port_disable"]["value"] = 2;
        j["strap_battery_charging"]["value"] = 8;
    });
    const std::string ce = cfg("e", [](nlohmann::json& j) { j["dynamic_power"]["value"] = true; });

    // 越界参数抛异常（须在仿真开始前，且只检查json，不绑定端口）
    const std::string bad = cfg("bad", [](nlohmann::json& j) { j["cfg_sel"]["value"] = 3; });
    bool threw = false;
    try {
        USB2514B h("bad", bad);
    } catch (const std::exception&) {
        threw = true;
    }
    CHECK(threw);

    Rig a("a", ca, timed, 0), b("b", cb, timed, 1), c("c", cc, timed, 2), d("d", cd, timed, 3), e("e", ce, timed, 4);
    wave::SignalObserver wave_pins("wave_pins"); sc_start(5, SC_SEC);

    std::printf("%s (%s): %d checks, %d failures\n", failures ? "FAILED" : "PASSED", tag.c_str(), checks, failures);
    return failures ? 1 : 0;
}
