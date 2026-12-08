#include "wave_observer.h"
// KSZ9897S模型测试平台
// 用法：ksz9897s_tb [config.json] [--untimed]
//   --untimed：四个实例的timing_enabled均改为false后运行，只检查功能
// 同一仿真内有四个相互独立的交换器实例，每个带7台对端主机（Host）：
//   main：json默认配置（全部1 Gb/s，VLAN关闭，CRC哈希，老化300 s）。学习、泛洪、本地过滤、长度检查、迁移、
//         组播源地址、64 B延迟、两路争用、功耗、老化。
//   vlan：802.1Q开启，入口与出口VLAN过滤开启，直接寻址哈希。VID无效、入口过滤、VLAN内泛洪、FID隔离、
//         出口过滤、FO位、null VID、地址表桶满时覆盖最久未见项、端口7为100 Mb/s时的延迟。
//   qos ：4队列，检查严格优先级；巨帧开启，检查9018 B帧（含标签9022 B）接受、超出则丢弃。
//   drop：全部端口100 Mb/s（端口6为RMII），8 KB缓存。检查缓存溢出丢弃。
// 配置副本写入当前工作目录（ctest中即构建目录）。
#include "ksz9897s.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fstream>
#include <functional>
#include <memory>
#include <nlohmann/json.hpp>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

using namespace sc_core;
using namespace tlm;

static int failures = 0, checks = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failures; \
    std::printf("FAIL %s:%d %s @%s\n", __FILE__, __LINE__, #cond, sc_time_stamp().to_string().c_str()); } } while (0)

static bool g_timed = true;  // false时为功能运行，时间相关检查跳过

static const uint64_t kBcast = 0xFFFFFFFFFFFFULL;
static uint64_t mac(unsigned n) { return 0x020000000000ULL | n; }  // 本地管理单播地址，n为主机号

// 以太网帧（DA起至FCS）：DA(6) SA(6) [802.1Q标签4] 类型(2) 载荷 FCS(4，置0，交换器不检查）。
// 载荷开头4字节为大端序号，用于在对端识别帧；vid≥0时带标签，pcp为标签优先级，vid为0时为null VID。
static std::vector<uint8_t> make_frame(uint64_t da, uint64_t sa, std::size_t len, uint32_t seq, int vid = -1, unsigned pcp = 0) {
    std::vector<uint8_t> f(len, 0);
    for (unsigned i = 0; i < 6; ++i) {
        f[i] = uint8_t(da >> (40 - 8 * i));
        f[6 + i] = uint8_t(sa >> (40 - 8 * i));
    }
    std::size_t payload = 14;
    if (vid >= 0) {
        f[12] = 0x81; f[13] = 0x00;
        f[14] = uint8_t(pcp << 5 | (vid >> 8 & 0x0F));  // PCP位于TCI高3位，VID高4位在低4位
        f[15] = uint8_t(vid);
        f[16] = 0x08; f[17] = 0x00;
        payload = 18;
    } else {
        f[12] = 0x08; f[13] = 0x00;
    }
    for (unsigned i = 0; i < 4; ++i) f[payload + i] = uint8_t(seq >> (24 - 8 * i));
    return f;
}

// 取出帧中的序号，与make_frame对应
static uint32_t seq_of(const std::vector<uint8_t>& f) {
    const std::size_t off = f[12] == 0x81 ? 18 : 14;
    uint32_t s = 0;
    for (unsigned i = 0; i < 4; ++i) s = s << 8 | f[off + i];
    return s;
}

// 对端主机：入口侧经tx逐帧发送，每帧的b_transport在帧末位及帧间隔后返回；
// 出口侧rx收到帧时记录时刻，不做任何等待（与交换器不能被对端背压一致）。
class Host : public sc_module {
public:
    struct Rx { std::vector<uint8_t> bytes; sc_time t; };  // 收到的帧与到达时刻（帧末位离开交换器的时刻）
    tlm_utils::simple_initiator_socket<Host> tx;   // 发往交换器入口
    tlm_utils::simple_target_socket<Host> rx;      // 接收交换器出口
    std::vector<Rx> got;                           // 收到的全部帧，按到达顺序
    sc_event rx_ev;                                // 每收到一帧通知一次
    std::deque<std::vector<uint8_t>> txq;          // 待发送的帧
    sc_event kick;                                 // 有新帧待发
    bool sending = false;                          // b_transport尚未返回，即正在发送一帧

    SC_HAS_PROCESS(Host);
    explicit Host(sc_module_name n) : sc_module(n), tx("tx"), rx("rx") {
        rx.register_b_transport(this, &Host::on_rx);
        SC_THREAD(sender);
    }
    void post(std::vector<uint8_t> f) { txq.push_back(std::move(f)); kick.notify(); }
    bool idle() const { return txq.empty() && !sending; }

private:
    void sender() {
        while (true) {
            if (txq.empty()) { wait(kick); continue; }
            std::vector<uint8_t> f = txq.front();
            txq.pop_front();
            sending = true;
            tlm_generic_payload t;
            sc_time delay = SC_ZERO_TIME;
            t.set_command(TLM_WRITE_COMMAND);
            t.set_address(0);
            t.set_data_ptr(f.data());
            t.set_data_length(unsigned(f.size()));
            t.set_response_status(TLM_INCOMPLETE_RESPONSE);
            wave::transport(std::string(this->name()) + ".tx", tx, t, delay);
            sending = false;
        }
    }
    void on_rx(tlm_generic_payload& t, sc_time&) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", t);
        got.push_back({std::vector<uint8_t>(t.get_data_ptr(), t.get_data_ptr() + t.get_data_length()), sc_time_stamp()});
        t.set_response_status(TLM_OK_RESPONSE);
        rx_ev.notify();
    }
};

// 测试场景：一个交换器实例加7台对端，场景线程按kind执行对应的检查
enum class Kind { Main, Vlan, Qos, Drop };

class Bench : public sc_module {
public:
    KSZ9897S dut;                               // 被测交换器；端口号1–7对应下标0–6
    std::vector<std::unique_ptr<Host>> host;    // 7台对端，host[i]接端口i+1
    Kind kind;
    bool done = false;                          // 场景线程已执行完毕

    SC_HAS_PROCESS(Bench);
    Bench(sc_module_name n, const std::string& cfg, Kind k) : sc_module(n), dut("dut", cfg), kind(k) {
        for (unsigned p = 0; p < KSZ9897S::kPorts; ++p) {
            const std::string hn = "host" + std::to_string(p + 1);
            host.emplace_back(new Host(hn.c_str()));
            host[p]->tx.bind(dut.ingress[p]);
            dut.egress[p].bind(host[p]->rx);
        }
        SC_THREAD(scenario);
    }

private:
    void send(unsigned port, std::vector<uint8_t> f) { host[port - 1]->post(std::move(f)); }
    int count(unsigned port, uint32_t seq) const {
        int n = 0;
        for (const auto& r : host[port - 1]->got) n += seq_of(r.bytes) == seq;
        return n;
    }
    // 某序号的帧在所有端口的总送达次数
    int total(uint32_t seq) const {
        int n = 0;
        for (unsigned q = 1; q <= KSZ9897S::kPorts; ++q) n += count(q, seq);
        return n;
    }
    sc_time when(unsigned port, uint32_t seq) const {  // 首次收到的时刻，调用前应先确认count为正
        for (const auto& r : host[port - 1]->got)
            if (seq_of(r.bytes) == seq) return r.t;
        return SC_ZERO_TIME;
    }
    void settle(sc_time t = sc_time(50, SC_US)) { wait(t); }
    void until(sc_time t) { if (t > sc_time_stamp()) wait(t - sc_time_stamp()); }
    // 每台主机广播一帧，使交换器把各端口的源地址学到对应入口
    void learn_all(uint32_t base) {
        for (unsigned p = 1; p <= KSZ9897S::kPorts; ++p) {
            send(p, make_frame(kBcast, mac(p), 64, base + p));
            settle(sc_time(10, SC_US));
        }
    }

    void scenario() {
        switch (kind) {
        case Kind::Main: main_tests(); break;
        case Kind::Vlan: vlan_tests(); break;
        case Kind::Qos: qos_tests(); break;
        case Kind::Drop: drop_tests(); break;
        }
        done = true;
    }

    void main_tests() {
        settle(sc_time(1, SC_US));

        // 0. 外部可读信息与上电状态：VLAN表仅VID 1有效且全部端口，FID 0
        CHECK(dut.get_name() == "ksz9897s");
        CHECK(std::fabs(dut.get_version() - 0.1) < 1e-12);
        CHECK(dut.get_latency() == 1152.0 && dut.get_area() == 196.0 && std::fabs(dut.get_power() - 2493.5) < 1e-9);
        CHECK(dut.lookup(mac(1)) == -1 && dut.buffer_used() == 0 && dut.stats().rx_frames == 0);
        CHECK(dut.vlan(1).valid && dut.vlan(1).members == 0x7F && dut.vlan(1).fid == 0 && !dut.vlan(2).valid);

        // 1. 学习与广播：每台主机的广播帧泛洪到其它6口，学到的源地址落在对应入口（7个端口均作为入口和出口）
        learn_all(10);  // 序号11–17
        for (unsigned p = 1; p <= KSZ9897S::kPorts; ++p) CHECK(dut.lookup(mac(p)) == int(p) - 1);
        for (unsigned p = 1; p <= KSZ9897S::kPorts; ++p)
            for (unsigned q = 1; q <= KSZ9897S::kPorts; ++q)
                CHECK(count(q, 10 + p) == (q == p ? 0 : 1));

        // 2. 已知单播：64 B从端口1到端口2，只在端口2输出；存储转发 576＋0＋576 ns（处理时间为假设0）
        sc_time t0 = sc_time_stamp();
        send(1, make_frame(mac(2), mac(1), 64, 100));
        settle();
        for (unsigned q = 1; q <= KSZ9897S::kPorts; ++q) CHECK(count(q, 100) == (q == 2 ? 1 : 0));
        const sc_time lat = when(2, 100) - t0;
        if (g_timed) {
            CHECK(lat == sc_time(1152, SC_NS));
            std::printf("METRIC unicast_64B_latency_ns %.0f\n", lat.to_seconds() * 1e9);
        } else {
            CHECK(lat == SC_ZERO_TIME);
        }

        // 3. 未知单播与广播泛洪
        const uint64_t fl0 = dut.stats().flooded;
        send(1, make_frame(mac(0xFE), mac(1), 64, 110));  // 地址表中没有的目的地址
        settle();
        for (unsigned q = 1; q <= KSZ9897S::kPorts; ++q) CHECK(count(q, 110) == (q == 1 ? 0 : 1));
        CHECK(dut.stats().flooded == fl0 + 1);
        send(4, make_frame(kBcast, mac(4), 64, 111));
        settle();
        for (unsigned q = 1; q <= KSZ9897S::kPorts; ++q) CHECK(count(q, 111) == (q == 4 ? 0 : 1));

        // 4. 本地帧：目的端口与入口相同，不转发；源地址仍被学习
        const uint64_t fi0 = dut.stats().filtered;
        send(3, make_frame(mac(3), mac(0x0A), 64, 120));
        settle();
        for (unsigned q = 1; q <= KSZ9897S::kPorts; ++q) CHECK(count(q, 120) == 0);
        CHECK(dut.stats().filtered == fi0 + 1);
        CHECK(dut.lookup(mac(0x0A)) == 2);

        // 5. 长度检查：短于64 B、超过1518 B（无标签）或1522 B（有标签）的帧丢弃；1518 B与1522 B合法
        const uint64_t re0 = dut.stats().rx_errors;
        send(1, make_frame(mac(2), mac(1), 63, 130));
        send(1, make_frame(mac(2), mac(1), 1519, 131));
        send(1, make_frame(mac(2), mac(1), 1523, 132, 1));
        settle(sc_time(100, SC_US));
        CHECK(total(130) == 0 && total(131) == 0 && total(132) == 0);
        CHECK(dut.stats().rx_errors == re0 + 3);
        send(1, make_frame(mac(2), mac(1), 1518, 133));
        send(1, make_frame(mac(2), mac(1), 1522, 134, 1));
        settle(sc_time(100, SC_US));
        CHECK(count(2, 133) == 1 && count(2, 134) == 1);
        CHECK(dut.stats().rx_errors == re0 + 3);

        // 6. 迁移：端口5发送源地址为主机2的帧，表项迁到端口5；此后发往主机2的帧走端口5
        send(5, make_frame(mac(1), mac(2), 64, 140));
        settle();
        CHECK(dut.lookup(mac(2)) == 4);
        CHECK(count(1, 140) == 1);
        send(1, make_frame(mac(2), mac(1), 64, 141));
        settle();
        CHECK(count(5, 141) == 1 && count(2, 141) == 0);

        // 7. 组播源地址不学习，但帧照常转发
        send(4, make_frame(mac(1), 0x030000000004ULL, 64, 150));
        settle();
        CHECK(dut.lookup(0x030000000004ULL) == -1);
        CHECK(count(1, 150) == 1);

        // 8. 两路争用：端口1与端口2同时向端口3发送1518 B帧，第二帧在出口排队，等待第一帧发完再加一个帧间隔
        //    1526 B×8÷1 Gb/s＝12208 ns；第一帧 12208＋12208＝24416 ns；第二帧 24416＋96＋12208＝36720 ns
        t0 = sc_time_stamp();
        send(1, make_frame(mac(3), mac(1), 1518, 170));
        send(2, make_frame(mac(3), mac(2), 1518, 171));
        settle(sc_time(100, SC_US));
        CHECK(count(3, 170) == 1 && count(3, 171) == 1);
        if (g_timed) {
            sc_time a = when(3, 170) - t0, b = when(3, 171) - t0;
            if (b < a) std::swap(a, b);
            CHECK(a == sc_time(24416, SC_NS));
            CHECK(b == sc_time(36720, SC_NS));
            std::printf("METRIC contention_first_ns %.0f second_ns %.0f\n", a.to_seconds() * 1e9, b.to_seconds() * 1e9);
        }

        // 9. 功耗（仅定时）；功能运行时能耗恒为0
        if (g_timed) power_tests();
        else CHECK(dut.energy_nj() == 0.0);

        // 10. 老化：主机4的表项在300 s后失效，之后发往主机4的帧泛洪
        send(4, make_frame(mac(1), mac(4), 64, 160));
        settle();
        wait(sc_time(299, SC_SEC));
        CHECK(dut.lookup(mac(4)) == 3);
        wait(sc_time(2, SC_SEC));
        CHECK(dut.lookup(mac(4)) == -1);
        send(1, make_frame(mac(4), mac(1), 64, 161));
        settle();
        for (unsigned q = 1; q <= KSZ9897S::kPorts; ++q) CHECK(count(q, 161) == (q == 1 ? 0 : 1));
    }

    // 功耗：空载为Energy Detect下的功率；单流满速时，能耗＝空载功率×时间＋每帧收、发的动态能耗
    void power_tests() {
        settle(sc_time(100, SC_US));
        double e0 = dut.energy_nj();
        sc_time t0 = sc_time_stamp();
        wait(sc_time(1, SC_MS));
        const double idle_dt_us = (sc_time_stamp() - t0).to_seconds() * 1e6;
        const double idle_mw = (dut.energy_nj() - e0) / idle_dt_us;  // nJ÷µs＝mW
        CHECK(std::fabs(idle_mw - 433.0) < 1e-6);

        const int n = 200;
        const std::size_t before = host[1]->got.size();
        e0 = dut.energy_nj();
        t0 = sc_time_stamp();
        for (int i = 0; i < n; ++i) send(1, make_frame(mac(2), mac(1), 1518, 1000 + i));
        while (host[1]->got.size() < before + n) wait(host[1]->rx_ev);
        const double dt_us = (sc_time_stamp() - t0).to_seconds() * 1e6;
        const double de = dut.energy_nj() - e0;
        const double loaded_mw = de / dt_us;
        // 动态能耗标定：（2493.5－433.0）mW ÷ 14（两方向×7口的1 Gb/s通道）＝0.14718 nJ/bit，每帧含前导码与帧间隔12304 bit，收发各计一次
        const double nj_per_bit = (2493.5 - 433.0) * 1e-3 / 14.0;
        const double dyn_expect_nj = 2.0 * n * 12304.0 * nj_per_bit;
        CHECK(std::fabs(de - (433.0 * dt_us + dyn_expect_nj)) < 1.0);
        std::printf("METRIC power_idle_mw %.1f power_loaded_mw %.1f\n", idle_mw, loaded_mw);
    }

    void vlan_tests() {
        settle(sc_time(1, SC_US));
        // 配置：VID 10＝端口1–3、FID 1；VID 20＝端口4–7、FID 2；VID 30＝端口1–2、FID 2（与VID 20共享FID）；
        //       VID 50＝端口1、FID 4；VID 51＝端口2–4、FID 4、FO位为1
        dut.vlan_write(10, true, 0x07, 1, false);
        dut.vlan_write(20, true, 0x78, 2, false);
        dut.vlan_write(30, true, 0x03, 2, false);
        dut.vlan_write(50, true, 0x01, 4, false);
        dut.vlan_write(51, true, 0x0E, 4, true);
        CHECK(dut.vlan(10).members == 0x07 && dut.vlan(10).fid == 1 && dut.vlan(10).valid);

        // a. VID无效：丢弃且不学习，计入vid_drops
        const uint64_t vd0 = dut.stats().vid_drops;
        send(1, make_frame(kBcast, mac(0x0A), 64, 200, 99));
        settle();
        CHECK(total(200) == 0 && dut.stats().vid_drops == vd0 + 1);
        CHECK(dut.lookup(mac(0x0A), 0) == -1);

        // b. 入口VLAN过滤：端口5不在VID 10的端口映射中，丢弃且不学习
        const uint64_t if0 = dut.stats().ingress_filtered;
        send(5, make_frame(kBcast, mac(5), 64, 201, 10));
        settle();
        CHECK(total(201) == 0 && dut.stats().ingress_filtered == if0 + 1);
        CHECK(dut.lookup(mac(5), 1) == -1);

        // c. VLAN内泛洪：端口1发VID 10广播，只到端口2、3；学到mac(1)在FID 1上对应端口1
        send(1, make_frame(kBcast, mac(1), 64, 202, 10));
        settle();
        for (unsigned q = 1; q <= KSZ9897S::kPorts; ++q) CHECK(count(q, 202) == (q == 2 || q == 3 ? 1 : 0));
        CHECK(dut.lookup(mac(1), 1) == 0);

        // d. VLAN内单播：端口2发VID 10给mac(1)，已学到，只送端口1
        send(2, make_frame(mac(1), mac(2), 64, 203, 10));
        settle();
        for (unsigned q = 1; q <= KSZ9897S::kPorts; ++q) CHECK(count(q, 203) == (q == 1 ? 1 : 0));
        CHECK(dut.lookup(mac(2), 1) == 1);

        // e. FID隔离：端口4发VID 20给mac(2)，mac(2)在FID 2上未学到（FID 1上学到），按VID 20端口映射泛洪到端口5–7
        const uint64_t fl0 = dut.stats().flooded;
        send(4, make_frame(mac(2), mac(4), 64, 204, 20));
        settle();
        for (unsigned q = 1; q <= KSZ9897S::kPorts; ++q) CHECK(count(q, 204) == (q >= 5 ? 1 : 0));
        CHECK(dut.stats().flooded == fl0 + 1);
        CHECK(dut.lookup(mac(4), 2) == 3);

        // f. 出口VLAN过滤：端口1发VID 30给mac(4)，mac(4)在FID 2上学到端口4，但VID 30端口映射只含端口1、2，交集为空，不转发
        const uint64_t f0 = dut.stats().filtered;
        send(1, make_frame(mac(4), mac(1), 64, 205, 30));
        settle();
        CHECK(total(205) == 0 && dut.stats().filtered == f0 + 1);

        // g. null VID（标签VID 0）按端口默认VID 1处理：VID 1全部端口，广播泛洪到其它6口，并学习mac(6)在FID 0上
        send(1, make_frame(kBcast, mac(6), 64, 206, 0));
        settle();
        for (unsigned q = 1; q <= KSZ9897S::kPorts; ++q) CHECK(count(q, 206) == (q == 1 ? 0 : 1));
        CHECK(dut.lookup(mac(6), 0) == 0);  // 该帧由端口1发出，学到端口1

        // h. FO位：mac(1)在FID 4上学到端口1（VID 50）；端口2以VID 51（FO＝1，端口映射2–4）发给mac(1)，
        //    忽略地址表端口，按映射转发到端口3、4，不到端口1
        send(1, make_frame(kBcast, mac(1), 64, 207, 50));
        settle();
        CHECK(total(207) == 0);  // 端口1在VID 50映射中，除入口外无可发送端口
        CHECK(dut.lookup(mac(1), 4) == 0);
        send(2, make_frame(mac(1), mac(2), 64, 208, 51));
        settle();
        for (unsigned q = 1; q <= KSZ9897S::kPorts; ++q) CHECK(count(q, 208) == (q == 3 || q == 4 ? 1 : 0));

        // i. 无标签帧使用VID 1（FID 0），全部端口成员，端口7广播泛洪到其它6口，学到mac(7)在FID 0上
        send(7, make_frame(kBcast, mac(7), 64, 209));
        settle();
        for (unsigned q = 1; q <= KSZ9897S::kPorts; ++q) CHECK(count(q, 209) == (q == 7 ? 0 : 1));
        CHECK(dut.lookup(mac(7), 0) == 6);

        // j. 端口7为100 Mb/s：端口1到端口7的64 B单播，576 ns接收＋5760 ns发送（72 B×8÷100 Mb/s）＝6336 ns
        t0_ = sc_time_stamp();
        send(1, make_frame(mac(7), mac(1), 64, 210));
        settle();
        CHECK(count(7, 210) == 1);
        if (g_timed) {
            CHECK(when(7, 210) - t0_ == sc_time(6336, SC_NS));
            std::printf("METRIC port7_100M_latency_ns %.0f\n", (when(7, 210) - t0_).to_seconds() * 1e9);
        }

        // k. 地址表直接寻址桶：低10位相同的6个MAC（FID 0）落入同一桶，桶满（4项）后覆盖最久未见的动态项（LRU）
        const uint64_t ev0 = dut.stats().alu_evictions;
        uint64_t x[7] = {};
        for (unsigned i = 1; i <= 6; ++i) x[i] = 0x020000000000ULL | (uint64_t(i) << 10) | 0x2AB;
        for (unsigned i = 1; i <= 4; ++i) {
            send(1, make_frame(kBcast, x[i], 64, 300 + i));
            settle(sc_time(10, SC_US));
        }
        for (unsigned i = 1; i <= 4; ++i) CHECK(dut.lookup(x[i], 0) == 0);
        CHECK(dut.stats().alu_evictions == ev0);
        send(1, make_frame(kBcast, x[5], 64, 305));  // 第5个：覆盖x[1]
        settle(sc_time(10, SC_US));
        CHECK(dut.lookup(x[1], 0) == -1);
        for (unsigned i = 2; i <= 5; ++i) CHECK(dut.lookup(x[i], 0) == 0);
        CHECK(dut.stats().alu_evictions == ev0 + 1);
        send(1, make_frame(kBcast, x[2], 64, 306));  // 刷新x[2]的时间戳，使x[3]成为最久未见
        settle(sc_time(10, SC_US));
        send(1, make_frame(kBcast, x[6], 64, 307));  // 第6个：覆盖x[3]
        settle(sc_time(10, SC_US));
        CHECK(dut.lookup(x[3], 0) == -1);
        for (unsigned i : {2u, 4u, 5u, 6u}) CHECK(dut.lookup(x[i], 0) == 0);
        CHECK(dut.stats().alu_evictions == ev0 + 2);
    }

    void qos_tests() {
        settle(sc_time(1, SC_US));
        learn_all(10);  // 序号11–17

        // 严格优先级：X（PCP0，队列0）占用出口3；Y（PCP0，队列0）与Z（PCP7，队列3）在X发送期间就绪，
        // X之后Z先于Y发出，尽管Y先到达
        const sc_time t = sc_time_stamp();
        send(1, make_frame(mac(3), mac(1), 1518, 300));
        until(t + sc_time(3, SC_US));
        send(2, make_frame(mac(3), mac(2), 1518, 301));
        until(t + sc_time(5, SC_US));
        send(4, make_frame(mac(3), mac(4), 1522, 302, 1, 7));
        settle(sc_time(100, SC_US));
        CHECK(count(3, 300) == 1 && count(3, 301) == 1 && count(3, 302) == 1);
        for (unsigned q = 1; q <= KSZ9897S::kPorts; ++q)
            if (q != 3) CHECK(count(q, 300) + count(q, 301) + count(q, 302) == 0);
        if (g_timed) {
            // X：1518 B，末位离开24416 ns；Z：1522 B，X之后一个帧间隔开始，末位在24416＋96＋12240＝36752 ns；
            // Y末位在36752＋96＋12208＝49056 ns
            CHECK(when(3, 300) - t == sc_time(24416, SC_NS));
            CHECK(when(3, 302) - t == sc_time(36752, SC_NS));
            CHECK(when(3, 301) - t == sc_time(49056, SC_NS));
        } else {
            CHECK(when(3, 300) < when(3, 301) && when(3, 301) < when(3, 302));
        }
        std::printf("METRIC qos_order %s\n", g_timed ? "X,Z(PCP7),Y" : "X,Y,Z(zero-time)");

        // 巨帧：开启后载荷上限9000 B，即无标签9018 B、带标签9022 B合法；9019 B与9023 B丢弃
        const uint64_t re0 = dut.stats().rx_errors;
        send(1, make_frame(mac(2), mac(1), 9018, 400));
        send(1, make_frame(mac(2), mac(1), 9019, 401));
        send(1, make_frame(mac(2), mac(1), 9022, 402, 1));
        send(1, make_frame(mac(2), mac(1), 9023, 403, 1));
        settle(sc_time(500, SC_US));
        CHECK(count(2, 400) == 1 && count(2, 402) == 1);
        CHECK(count(2, 401) == 0 && count(2, 403) == 0);
        CHECK(dut.stats().rx_errors == re0 + 2);
    }

    void drop_tests() {
        settle(sc_time(1, SC_US));
        learn_all(10);  // 序号11–17，100 Mb/s下学习

        // 突发：端口1与端口2各发6帧1518 B到端口3。100 Mb/s的出口每122.08 µs送出一帧，
        // 8 KB缓存只能容纳5帧（5×1518＝7590 B），其余在缓存不足时丢弃。
        const uint64_t d0 = dut.stats().buffer_drops;
        for (uint32_t k = 0; k < 6; ++k) send(1, make_frame(mac(3), mac(1), 1518, 400 + k));
        for (uint32_t k = 0; k < 6; ++k) send(2, make_frame(mac(3), mac(2), 1518, 410 + k));
        settle(sc_time(3, SC_MS));
        int delivered = 0;
        for (uint32_t k = 0; k < 6; ++k) delivered += count(3, 400 + k) + count(3, 410 + k);
        const int drops = int(dut.stats().buffer_drops - d0);
        std::printf("METRIC drop_burst delivered %d dropped %d buffer_peak_B %zu\n", delivered, drops, dut.buffer_peak());
        CHECK(delivered + drops == 12);
        CHECK(dut.buffer_used() == 0);  // 全部副本发完后缓存释放
        CHECK(dut.buffer_peak() <= 8192);
        // 定时与功能运行的丢弃数见下方
        if (g_timed) {
            CHECK(drops == 2 && delivered == 10 && dut.buffer_peak() == 7590);
            // 第5、第6对帧各有两帧同时到达，缓存只剩一个位置，每对各丢一帧；同一时刻先入缓存的是哪一口由仿真调度决定，
            // 因此只检查各对丢弃数，不检查具体端口（序号404或414，405或415）
            CHECK(count(3, 404) + count(3, 414) == 1);
            CHECK(count(3, 405) + count(3, 415) == 1);
            for (uint32_t k = 0; k < 4; ++k) CHECK(count(3, 400 + k) == 1);
            for (uint32_t k = 0; k < 4; ++k) CHECK(count(3, 410 + k) == 1);
        } else {
            // 功能运行：两台主机在零时间内连续发送，出口线程在突发全部入缓存之前不运行，只有前5帧入缓存
            CHECK(drops == 7 && delivered == 5 && dut.buffer_peak() == 7590);
        }

        // 端口6为RMII（100 Mb/s）：端口1到端口6的64 B单播，576 ns接收＋5760 ns发送，共 6336 ns；
        // 此处速率全部为100 Mb/s，因此为 1 frame 的 72 B×8÷100 Mb/s×2 ＝ 11520 ns
        settle(sc_time(3, SC_MS));
        t0_ = sc_time_stamp();
        send(1, make_frame(mac(6), mac(1), 64, 500));
        settle(sc_time(100, SC_US));
        CHECK(count(6, 500) == 1);
        if (g_timed) {
            CHECK(when(6, 500) - t0_ == sc_time(11520, SC_NS));
            std::printf("METRIC rmii_100M_latency_ns %.0f\n", (when(6, 500) - t0_).to_seconds() * 1e9);
        }
    }

    sc_time t0_;  // 延迟测量的起点
};

// 生成配置副本：在src的基础上应用edit，timing_enabled按运行模式设定，写入工作目录
static std::string make_config(const std::string& src, const char* tag, const char* mode,
                               const std::function<void(nlohmann::json&)>& edit) {
    std::ifstream in(src);
    nlohmann::json cfg = nlohmann::json::parse(in);
    edit(cfg);
    if (std::strcmp(mode, "untimed") == 0) cfg["timing_enabled"]["value"] = false;
    const std::string out = std::string("ksz9897s_") + tag + "_" + mode + ".json";
    std::ofstream(out) << cfg.dump(4);
    return out;
}

int sc_main(int argc, char* argv[]) {
    std::string config_file = "../../json/ksz9897s.json";
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) g_timed = false;
        else config_file = argv[i];
    }
    const char* mode = g_timed ? "timed" : "untimed";
    const std::string cfg_main = make_config(config_file, "main", mode, [](nlohmann::json&) {});
    const std::string cfg_vlan = make_config(config_file, "vlan", mode, [](nlohmann::json& c) {
        c["vlan_enable"]["value"] = true;
        c["ingress_vlan_filter"]["value"] = true;
        c["egress_vlan_filter"]["value"] = true;
        c["hash_option"]["value"] = "direct";
        c["port_speed_7"]["value"] = "100";
    });
    const std::string cfg_qos = make_config(config_file, "qos", mode, [](nlohmann::json& c) {
        c["queues"]["value"] = "4";
        c["jumbo_enable"]["value"] = true;
    });
    const std::string cfg_drop = make_config(config_file, "drop", mode, [](nlohmann::json& c) {
        for (unsigned p = 1; p <= 7; ++p) c["port_speed_" + std::to_string(p)]["value"] = "100";
        c["port6_interface"]["value"] = "RMII";
        c["buffer_size"]["value"] = 8192;
    });

    Bench bench_main("bench_main", cfg_main, Kind::Main);
    Bench bench_vlan("bench_vlan", cfg_vlan, Kind::Vlan);
    Bench bench_qos("bench_qos", cfg_qos, Kind::Qos);
    Bench bench_drop("bench_drop", cfg_drop, Kind::Drop);
    wave::SignalObserver wave_pins("wave_pins"); sc_start();

    CHECK(bench_main.done && bench_vlan.done && bench_qos.done && bench_drop.done);
    std::printf("%s (%s): %d checks, %d failures\n", failures ? "FAILED" : "PASSED", mode, checks, failures);
    return failures ? 1 : 0;
}
