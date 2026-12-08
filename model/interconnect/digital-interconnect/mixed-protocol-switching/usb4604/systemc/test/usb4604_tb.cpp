#include "wave_observer.h"
// USB4604模型测试平台：端口连接与复位、逐口枚举、高速批量传输、HFC描述符、USB→I2C直通（含从机应答与拒绝）、
// 多TT与单TT的并发、功耗随端口状态变化、timing_enabled与能耗
// 用法：usb4604 [config.json] [--untimed]
//   --untimed：timing_enabled改为false后运行，只检查功能
// 每个场景在两个集线器实例上运行：多TT（mtt）与单TT（stt）；另有一个I2C口未连接的实例（nobus）检查HFC的失败路径。
// 从机是本测试平台内的桩，不编译其他芯粒源码：地址0x31，寄存器指针＋256字节；按约定每字节9个SCL计时（62.5 kHz），
// 地址字节同样计9个SCL；寄存器0xF0为只读，写入其后的数据字节时拒收（TLM_GENERIC_ERROR_RESPONSE）。
// 配置副本写入当前目录（ctest中为构建目录），源json不被修改。
#include "usb4604.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <nlohmann/json.hpp>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

using namespace sc_core;
using namespace tlm;
using Hs = USB4604::Handshake;
using Ty = USB4604::TransferType;
using Spd = USB4604::Speed;

static int failures = 0, checks = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failures; \
    std::printf("FAIL %s:%d %s @%s\n", __FILE__, __LINE__, #cond, sc_time_stamp().to_string().c_str()); } } while (0)

namespace {

const double kI2cHz = 62500.0;   // AN1941 p.3，桩从机按此频率计时
const unsigned kI2cAddr = 0x31;  // 桩从机的7位地址

// USB设备桩：探测时回写速率（总线复位时回到地址0）；按地址认领传输；批量OUT保存数据，IN回环返回
struct UsbDevice : sc_module {
    tlm_utils::simple_target_socket<UsbDevice> usb;
    Spd spd;
    uint8_t addr = 0;
    Hs data_handshake = Hs::ack;
    std::vector<uint8_t> stored;  // 最近一次批量OUT的数据

    UsbDevice(sc_module_name n, Spd s) : sc_module(n), usb("usb"), spd(s) {
        usb.register_b_transport(this, &UsbDevice::b_transport);
    }
    void b_transport(tlm_generic_payload& t, sc_time&) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", t);
        USB4604::UsbExtension& e = *t.get_extension<USB4604::UsbExtension>();
        if (t.get_command() == TLM_IGNORE_COMMAND) {
            if (e.bus_reset) addr = 0;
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
            // Vendor request 0x51 exercises an IN/OUT control data stage.
            if (e.setup.bRequest != 0x51) return;
        }
        e.handshake = data_handshake;
        if (e.handshake != Hs::ack) {
            e.actual_length = 0;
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

// I2C从机桩：一次b_transport = 一条报文。写：data[0]为寄存器指针，其后写入寄存器；读：从指针处连续读
struct I2cStub : sc_module {
    tlm_utils::simple_target_socket_optional<I2cStub> i2c;  // 可不绑定：nobus实例中I2C口未连接
    bool timed;
    bool report_extra_delay = false;
    uint8_t regs[256] = {};
    uint8_t ptr = 0;

    I2cStub(sc_module_name n, bool t) : sc_module(n), i2c("i2c"), timed(t) {
        i2c.register_b_transport(this, &I2cStub::b_transport);
    }
    void b_transport(tlm_generic_payload& t, sc_time& delay) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", t);
        auto* segment = t.get_extension<interconnect::i2c::Extension>();
        const double clock_hz = interconnect::i2c::target_clock(t, kI2cHz, timed);
        if (report_extra_delay) {
            segment->stretch_s = 7e-6;
            delay += sc_time(3, SC_US);
        }
        if (timed) wait(sc_time(9.0 / clock_hz, SC_SEC));  // 地址字节，应答与否都计时
        if (t.get_address() != kI2cAddr) {
            t.set_response_status(TLM_ADDRESS_ERROR_RESPONSE);
            return;
        }
        const unsigned n = t.get_data_length();
        unsigned char* d = t.get_data_ptr();
        const bool rejects_data = t.is_write() && n > 1 && d[0] == 0xF0;
        if (timed) wait(sc_time(9.0 * (rejects_data ? 2 : n) / clock_hz, SC_SEC));
        if (t.get_command() == TLM_READ_COMMAND) {
            for (unsigned i = 0; i < n; ++i) d[i] = regs[ptr++];
        } else {
            if (rejects_data) {  // Address and register pointer ACKed; next data byte NACKed.
                segment->nack_at = 2;
                t.set_response_status(TLM_GENERIC_ERROR_RESPONSE);
                return;
            }
            for (unsigned i = 0; i < n; ++i) {
                if (i == 0) ptr = d[0];
                else regs[ptr++] = d[i];
            }
        }
        t.set_response_status(TLM_OK_RESPONSE);
    }
};

// 一个测试场景：集线器、两个全速设备、一个高速设备、I2C从机桩，以及主机线程
struct Bench : sc_module {
    bool timed;
    bool i2c_on;
    USB4604 hub;
    UsbDevice hs_dev;
    UsbDevice fs_a;
    UsbDevice fs_b;
    I2cStub eeprom;
    tlm_utils::simple_initiator_socket<Bench> host_port;  // 主机侧：接集线器上游口
    sc_event go_aux, aux_finished_ev;
    bool aux_done_flag = false;
    sc_time aux_done;
    double pair_us = 0;  // 两个全速设备并发传输640字节的完成时间，us

    struct Xfer {  // 一次USB传输的结果
        tlm_response_status status = TLM_INCOMPLETE_RESPONSE;
        Hs hs = Hs::none;
        unsigned actual = 0;
        std::vector<uint8_t> data;
    };

    SC_HAS_PROCESS(Bench);
    Bench(sc_module_name n, const std::string& cfg, bool t, bool i2c)
        : sc_module(n), timed(t), i2c_on(i2c), hub("hub", cfg), hs_dev("hs_dev", Spd::high),
          fs_a("fs_a", Spd::full), fs_b("fs_b", Spd::full), eeprom("eeprom", t), host_port("host_port") {
        host_port.bind(hub.upstream);
        hub.downstream[0].bind(hs_dev.usb);  // 下游口1：高速设备
        hub.downstream[1].bind(fs_a.usb);    // 下游口2：全速设备
        hub.downstream[2].bind(fs_b.usb);    // 下游口3：全速设备；下游口4不连接
        if (i2c_on) hub.i2c.bind(eeprom.i2c);
        SC_THREAD(host);
        SC_THREAD(aux_host);
    }

    // 一次USB传输：控制或批量；IN时data为接收缓冲（长度即请求长度）
    Xfer send(Ty type, uint8_t addr, uint8_t ep, bool in, const USB4604::SetupPacket& s, std::vector<uint8_t> data) {
        USB4604::UsbExtension e;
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
    static USB4604::SetupPacket setup(uint8_t rt, uint8_t rq, uint16_t val, uint16_t idx, uint16_t len) {
        USB4604::SetupPacket s;
        s.bmRequestType = rt;
        s.bRequest = rq;
        s.wValue = val;
        s.wIndex = idx;
        s.wLength = len;
        return s;
    }
    // 控制传输：数据阶段长度为len；IN时接收len字节，OUT时发送out
    Xfer ctrl(uint8_t addr, uint8_t rt, uint8_t rq, uint16_t val, uint16_t idx, uint16_t len,
              std::vector<uint8_t> out = {}) {
        const bool in = (rt & 0x80) != 0;
        return send(Ty::control, addr, 0, in, setup(rt, rq, val, idx, len), in ? std::vector<uint8_t>(len) : out);
    }
    Xfer bulk_out(uint8_t addr, std::vector<uint8_t> d) { return send(Ty::bulk, addr, 1, false, USB4604::SetupPacket(), d); }
    Xfer bulk_in(uint8_t addr, unsigned len) {
        return send(Ty::bulk, addr, 1, true, USB4604::SetupPacket(), std::vector<uint8_t>(len));
    }

    // A single short IN transaction still occupies a token/handshake slot, in
    // both the high-speed relay and the high-speed/full-speed translator.
    void check_bulk_in(UsbDevice& device) {
        const std::vector<uint8_t> payload{0x84, 0x19, 0xf7};
        CHECK(bulk_out(device.addr, payload).hs == Hs::ack);
        for (Hs handshake : {Hs::ack, Hs::nak, Hs::stall}) {
            device.data_handshake = handshake;
            const sc_time start = sc_time_stamp();
            const auto reply = bulk_in(device.addr, 1024);
            const unsigned returned = handshake == Hs::ack ? unsigned(payload.size()) : 0;
            CHECK(reply.status == TLM_OK_RESPONSE && reply.hs == handshake && reply.actual == returned);
            if (handshake == Hs::ack)
                CHECK(std::equal(payload.begin(), payload.end(), reply.data.begin()));
            const double hs_seconds = (returned + 40) * 8 / 480e6;
            const double fs_seconds = (returned + 16) * 8 / 12e6;
            const double wire = hs_seconds + (device.spd == Spd::high ? 160e-9 : fs_seconds);
            CHECK(std::fabs((sc_time_stamp() - start).to_seconds() - (timed ? wire : 0.0)) < 2e-12);
        }
        device.data_handshake = Hs::ack;
    }

    void check_forwarded_responses(UsbDevice& device) {
        const std::vector<uint8_t> payload{0x67, 0x35, 0xa1};
        CHECK(bulk_out(device.addr, payload).hs == Hs::ack);
        for (Hs handshake : {Hs::ack, Hs::nak, Hs::stall}) {
            device.data_handshake = handshake;
            const auto start = sc_time_stamp();
            const auto reply = ctrl(device.addr, 0xc0, 0x51, 0, 0, 64);
            const unsigned bytes = handshake == Hs::ack ? unsigned(payload.size()) : 0;
            CHECK(reply.status == TLM_OK_RESPONSE && reply.hs == handshake && reply.actual == bytes);
            if (bytes) CHECK(std::equal(payload.begin(), payload.end(), reply.data.begin()));
            // Model accounting: SETUP (8 bytes), protocol slots for SETUP
            // and status, plus a data slot only when a payload was returned.
            const unsigned slots = bytes ? 3 : 2;
            const double hs = (bytes + 8 + slots * 40) * 8.0 / 480e6;
            const double fs = (bytes + 8 + slots * 16) * 8.0 / 12e6;
            const double expected = hs + (device.spd == Spd::high ? 160e-9 : fs);
            CHECK(std::fabs((sc_time_stamp() - start).to_seconds() - (timed ? expected : 0.0)) < 2e-12);
        }
        for (Hs handshake : {Hs::nak, Hs::stall}) {
            device.data_handshake = handshake;
            const auto control_start = sc_time_stamp();
            const auto rejected_control = ctrl(device.addr, 0x40, 0x51, 0, 0, payload.size(), payload);
            CHECK(rejected_control.status == TLM_OK_RESPONSE && rejected_control.hs == handshake &&
                  rejected_control.actual == 0);
            const double control_hs = (8 + 2 * 40) * 8.0 / 480e6;
            const double control_fs = (8 + 2 * 16) * 8.0 / 12e6;
            const double control_wire = control_hs + (device.spd == Spd::high ? 160e-9 : control_fs);
            CHECK(std::fabs((sc_time_stamp() - control_start).to_seconds() - (timed ? control_wire : 0.0)) < 2e-12);
            for (unsigned requested : {3u, 1024u}) {
                const auto start = sc_time_stamp();
                const auto reply = bulk_out(device.addr, std::vector<uint8_t>(requested, 0x31));
                CHECK(reply.status == TLM_OK_RESPONSE && reply.hs == handshake && !reply.actual);
                // One OUT DATA packet is on the wire before the endpoint handshake.
                const unsigned bytes = std::min(requested, device.spd == Spd::high ? 512u : 64u);
                const double hs = (bytes + 40) * 8.0 / 480e6;
                const double fs = (bytes + 16) * 8.0 / 12e6;
                const double expected = hs + (device.spd == Spd::high ? 160e-9 : fs);
                CHECK(std::fabs((sc_time_stamp() - start).to_seconds() - (timed ? expected : 0.0)) < 2e-12);
            }
        }
        device.data_handshake = Hs::ack;
    }

    // GET_STATUS(port)：低16位为wPortStatus，高16位为wPortChange
    unsigned port_status(unsigned p) {
        const Xfer r = ctrl(1, 0xA3, 0, 0, uint16_t(p), 4);
        if (r.data.size() != 4) return 0;
        return unsigned(r.data[0]) | (unsigned(r.data[1]) << 8) | (unsigned(r.data[2]) << 16) | (unsigned(r.data[3]) << 24);
    }

    // 端口复位并给该口的设备分配新地址（设备复位后位于地址0）
    void enumerate(unsigned p, uint8_t new_addr) {
        const sc_time t0 = sc_time_stamp();
        CHECK(ctrl(1, 0x23, 3, 4, uint16_t(p), 0).hs == Hs::ack);  // SET_FEATURE(PORT_RESET)
        if (timed) CHECK(sc_time_stamp() - t0 >= sc_time(10, SC_MS) && sc_time_stamp() - t0 < sc_time(10.1, SC_MS));
        const unsigned st = port_status(p);
        CHECK((st & 0x2) != 0 && ((st >> 16) & 0x10) != 0);  // 已使能，C_PORT_RESET
        ctrl(1, 0x23, 1, 20, uint16_t(p), 0);                // CLEAR_FEATURE(C_PORT_RESET)
        CHECK(ctrl(0, 0x00, 5, new_addr, 0, 0).hs == Hs::ack);  // SET_ADDRESS
    }

    void host() {
        // 1. 集线器地址与配置；上电后为未配置状态，功耗取未配置行（Table 9.2，69.0 mW）
        CHECK(std::fabs(hub.power_now_mw() - (3.3 * 10 + 1.8 * 20)) < 1e-9);
        CHECK(ctrl(0, 0x00, 5, 1, 0, 0).hs == Hs::ack);  // 集线器地址0 → 1
        CHECK(ctrl(1, 0x00, 9, 1, 0, 0).hs == Hs::ack);  // SET_CONFIGURATION

        // 2. 端口供电与连接：1为高速，2与3为全速，4未连接，5为HFC
        for (unsigned p = 1; p <= 5; ++p) ctrl(1, 0x23, 3, 8, uint16_t(p), 0);  // SET_FEATURE(PORT_POWER)
        CHECK((port_status(1) & 0x401) == 0x401);                  // 连接＋高速
        CHECK((port_status(2) & 0x401) == 0x001);                  // 连接＋全速
        CHECK((port_status(4) & 0x001) == 0);                      // 未连接
        CHECK(((port_status(1) >> 16) & 0x01) == 1);               // C_PORT_CONNECTION
        CHECK(ctrl(1, 0x23, 3, 4, 4, 0).hs == Hs::stall);          // 空口不能复位

        // 3. 逐口枚举；HFC在第5口，复位后回到地址0
        enumerate(1, 2);
        enumerate(2, 3);
        enumerate(3, 4);
        enumerate(5, 5);
        CHECK(hs_dev.addr == 2 && fs_a.addr == 3 && fs_b.addr == 4);
        CHECK(hub.port_enabled(1) && hub.port_enabled(2) && hub.port_enabled(3) && hub.port_enabled(5));
        CHECK(!hub.port_enabled(4));
        CHECK(hub.hfc_address() == 5);
        const Xfer desc = ctrl(5, 0x80, 6, 0x0100, 0, 18);  // HFC设备描述符
        CHECK(desc.hs == Hs::ack && desc.data.size() == 18 && desc.data[8] == 0x24 && desc.data[9] == 0x04 &&
              desc.data[10] == 0x30 && desc.data[11] == 0x25);  // VID 0x0424，PID 0x2530
        // 1个高速设备＋2个全速设备：有高速设备时按高速行，1设备 → 171.0 mW
        CHECK(std::fabs(hub.power_now_mw() - (3.3 * 30 + 1.8 * 40)) < 1e-9);
        if (timed) std::printf("METRIC %s power_1hs_2fs_mw %.1f\n", name(), hub.power_now_mw());

        // 4. 高速批量传输：4096字节回环；发给不存在的地址无应答
        std::vector<uint8_t> blob(4096);
        for (std::size_t i = 0; i < blob.size(); ++i) blob[i] = uint8_t(i * 7);
        sc_time t0 = sc_time_stamp();
        CHECK(bulk_out(2, blob).hs == Hs::ack);
        const double hs_us = (sc_time_stamp() - t0).to_seconds() * 1e6;
        const Xfer r = bulk_in(2, 4096);
        CHECK(r.hs == Hs::ack && r.data == blob && r.actual == 4096);
        CHECK(bulk_out(9, {1, 2, 3}).status == TLM_ADDRESS_ERROR_RESPONSE);
        if (timed) {
            // 8个512字节包的开销（40字节/包）＋两次中继延迟
            CHECK(std::fabs(hs_us - ((4096 + 8 * 40) * 8 / 480e6 * 1e6 + 0.16)) < 1e-6);
            std::printf("METRIC %s hs_bulk_4096B_us %.3f (%.1f Mbit/s)\n", name(), hs_us, 4096 * 8 / hs_us);
        }

        // An IN token to an absent address has no data phase or downstream relay.
        const sc_time absent_start = sc_time_stamp();
        const auto absent = bulk_in(9, 1024);
        CHECK(absent.status == TLM_ADDRESS_ERROR_RESPONSE && absent.hs == Hs::none && absent.actual == 0);
        const sc_time empty_slot = timed ? sc_time(40 * 8 / 480e6, SC_SEC) : SC_ZERO_TIME;
        CHECK(sc_time_stamp() - absent_start == empty_slot);
        check_bulk_in(hs_dev);
        check_bulk_in(fs_a);
        check_forwarded_responses(hs_dev);
        check_forwarded_responses(fs_a);

        // 5. 跨协议路径：USB厂商请求 → HFC → I2C（AN1941 §4、§5）
        if (i2c_on) {
            CHECK(ctrl(5, 0x41, 0x71, 0x0762, 0, 2, {0x15, 0x12}).hs == Hs::stall);  // 未进入直通
            CHECK(ctrl(5, 0x41, 0x70, 0, 0, 0).hs == Hs::ack);                      // ENTER_PASSTHRU
            const sc_time t1 = sc_time_stamp();
            const Xfer w = ctrl(5, 0x41, 0x71, 0x0762, 0, 2, {0x15, 0x12});         // 写寄存器0x15=0x12
            const double i2c_us = (sc_time_stamp() - t1).to_seconds() * 1e6;
            CHECK(w.hs == Hs::ack);
            CHECK(eeprom.regs[0x15] == 0x12);
            if (timed) {
                // USB：2字节＋8字节SETUP＋3包×40字节；HFC固件20 us；I2C：从机计9×3个SCL
                const double expect = (2 + 8 + 3 * 40) * 8 / 480e6 * 1e6 + 20 + 9.0 * 3 / 62.5e3 * 1e6;
                CHECK(std::fabs(i2c_us - expect) < 1e-6);
                std::printf("METRIC %s usb_to_i2c_write_2B_us %.3f\n", name(), i2c_us);
            }
            // The target can either time SCL itself or leave that to the HFC.
            // Its 7 µs of stretching and 3 µs annotated delay apply in either case.
            eeprom.report_extra_delay = true;
            for (bool target_clocks : {true, false}) {
                eeprom.timed = timed && target_clocks;
                const auto start = sc_time_stamp();
                CHECK(ctrl(5, 0x41, 0x71, 0x0762, 0, 2, {0x15, 0x12}).hs == Hs::ack);
                const sc_time expected = timed ? sc_time(i2c_us + 10, SC_US) : SC_ZERO_TIME;
                CHECK(sc_time_stamp() - start == expected);
            }
            const auto reject_start = sc_time_stamp();
            CHECK(ctrl(5, 0x41, 0x71, 0x0762, 0, 4, {0xF0, 0, 0, 0}).hs == Hs::stall);
            // Two extra USB payload bytes (4 vs 2). Only 3 I²C bytes through NACK index 2.
            const double nack_us = i2c_us + 10 + 2 * 8 / 480.0;
            CHECK(sc_time_stamp() - reject_start == (timed ? sc_time(nack_us, SC_US) : SC_ZERO_TIME));
            eeprom.report_extra_delay = false;
            eeprom.timed = timed;
            CHECK(ctrl(5, 0x41, 0x71, 0x0762, 0, 1, {0x15}).hs == Hs::ack);  // 设置寄存器指针
            const Xfer rd = ctrl(5, 0xC1, 0x72, 0x0763, 0, 1);               // 读1字节，设备→主机方向
            CHECK(rd.hs == Hs::ack && rd.data.size() == 1 && rd.data[0] == 0x12);
            CHECK(ctrl(5, 0x41, 0x71, 0x07A0, 0, 1, {0}).hs == Hs::stall);   // 地址0x50无应答
            CHECK(ctrl(5, 0x41, 0x72, 0x0762, 0, 1).hs == Hs::stall);        // 读命令地址的R/W位为写
            CHECK(ctrl(5, 0x41, 0x71, 0x0762, 0, 2, {0xF0, 0x01}).hs == Hs::stall);  // 从机拒收数据字节
            CHECK(ctrl(5, 0x41, 0x71, 0x0762, 0, 256, std::vector<uint8_t>(256)).hs == Hs::stall);  // 超过255字节
            CHECK(ctrl(5, 0x41, 0x71, 0x0762, 0, 255, std::vector<uint8_t>(255)).hs == Hs::ack);    // 255字节可以
        } else {
            // An empty bus NACKs the address after nine SCL edges.
            CHECK(ctrl(5, 0x41, 0x70, 0, 0, 0).hs == Hs::ack);
            const auto start = sc_time_stamp();
            CHECK(ctrl(5, 0x41, 0x71, 0x0762, 0, 2, {0x15, 0x12}).hs == Hs::stall);
            const double elapsed_us = 130 * 8 / 480.0 + 20 + 9e6 / kI2cHz;
            CHECK(sc_time_stamp() - start == (timed ? sc_time(elapsed_us, SC_US) : SC_ZERO_TIME));
        }

        // 6. 两个全速设备并发：多TT时两口的TT并行；单TT时共用一个TT，两次全速传输串行
        const std::vector<uint8_t> pkt(640, 0x5A);
        go_aux.notify();
        const sc_time t2 = sc_time_stamp();
        CHECK(bulk_out(3, pkt).hs == Hs::ack);
        if (!aux_done_flag) wait(aux_finished_ev);
        const sc_time last = std::max(sc_time_stamp(), aux_done);
        pair_us = (last - t2).to_seconds() * 1e6;
        CHECK(fs_a.stored == pkt && fs_b.stored == pkt);
        if (timed) std::printf("METRIC %s two_fs_640B_pair_us %.3f\n", name(), pair_us);

        // 7. 禁用高速端口：功耗改按2个全速设备行（Table 9.2，138.0 mW）
        ctrl(1, 0x23, 1, 1, 1, 0);  // CLEAR_FEATURE(PORT_ENABLE)，端口1
        CHECK(bulk_out(2, {1}).status == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(std::fabs(hub.power_now_mw() - (3.3 * 20 + 1.8 * 40)) < 1e-9);
        if (timed) std::printf("METRIC %s power_2fs_mw %.1f\n", name(), hub.power_now_mw());

        // 8. 能耗：功能运行为0，时间运行为正
        const double e = hub.energy_nj();
        CHECK(timed ? e > 0 : e == 0.0);
    }

    void aux_host() {
        wait(go_aux);
        CHECK(bulk_out(4, std::vector<uint8_t>(640, 0x5A)).hs == Hs::ack);
        aux_done = sc_time_stamp();
        aux_done_flag = true;
        aux_finished_ev.notify();
    }
};

// 写出配置副本：multi_tt按参数设置；功能运行时timing_enabled为false
std::string make_config(const std::string& src, const std::string& out, bool multi_tt, bool timing) {
    std::ifstream in(src);
    nlohmann::json cfg = nlohmann::json::parse(in);
    cfg["multi_tt"]["value"] = multi_tt;
    if (!timing) cfg["timing_enabled"]["value"] = false;
    std::ofstream(out) << cfg.dump(4) << "\n";
    return out;
}

}  // namespace

int sc_main(int argc, char* argv[]) {
    std::string src = "../../json/usb4604.json";
    bool timed = true;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) timed = false;
        else src = argv[i];
    }
    const std::string tag = timed ? "timed" : "untimed";
    const std::string mtt_cfg = make_config(src, "usb4604_mtt_" + tag + ".json", true, timed);
    const std::string stt_cfg = make_config(src, "usb4604_stt_" + tag + ".json", false, timed);

    Bench mtt("mtt", mtt_cfg, timed, true);
    Bench stt("stt", stt_cfg, timed, true);
    Bench nobus("nobus", mtt_cfg, timed, false);
    wave::SignalObserver wave_pins("wave_pins"); sc_start(2, SC_SEC);

    if (timed) {
        std::printf("METRIC two_fs_640B_done_us multi_tt %.3f single_tt %.3f\n", mtt.pair_us, stt.pair_us);
        const double one_us = (640 + 10 * 16) * 8 / 12e6 * 1e6;  // 单次全速640字节（10包×16字节开销）
        CHECK(mtt.pair_us < 1.2 * one_us);  // 两个TT并行，接近单次时间
        CHECK(stt.pair_us > 1.9 * one_us);  // 单TT串行，接近两倍
    }
    std::printf("%s (%s): %d checks, %d failures\n", failures ? "FAILED" : "PASSED", tag.c_str(), checks, failures);
    return failures ? 1 : 0;
}
