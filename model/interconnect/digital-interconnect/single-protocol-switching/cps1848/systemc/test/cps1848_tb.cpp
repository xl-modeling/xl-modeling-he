#include "wave_observer.h"
// CPS-1848 模型测试平台（简化版）
// 用法：cps1848_tb [config.json] [--untimed]
//   --untimed：所有实例的 timing_enabled 改为 false，只检查功能（时间相关检查跳过）。
// 同一仿真内的实例，各带对端主机（Host）：
//   main：json默认配置（4x/2x/1x 混合，6.25 Gbaud，存储转发）；cut：同配置直通；
//   sw_a、sw_b：直通，经4x链路级联；lat2、lat1：2x@3.125、1x@1.25 直通；pwl：QCFG 全为00；pwr5：5.0 Gbaud。
// 配置副本写入当前工作目录（ctest 中即构建目录）。
#include "cps1848.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fstream>
#include <functional>
#include <map>
#include <nlohmann/json.hpp>
#include <string>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>
#include <utility>
#include <vector>

using namespace sc_core;
using namespace tlm;
using Packet = CPS1848::Packet;
using json = nlohmann::json;

static int failures = 0, checks = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failures; \
    std::printf("FAIL %s:%d %s @%s\n", __FILE__, __LINE__, #cond, sc_time_stamp().to_string().c_str()); } } while (0)

static bool g_timed = true;  // false时为功能运行，时间相关检查跳过

// 线路时间（与模型一致）：（字节数＋4）×10 bit ÷（通道数×速率）；重试响应为 8 个字符，即 bytes＝4
static sc_time wire_t(unsigned lanes, double baud, std::size_t bytes) {
    if (!g_timed) return SC_ZERO_TIME;
    return sc_time(double((bytes + 4) * 10) / (lanes * baud), SC_NS);
}
static std::size_t bytes_of(const Packet& p) { return Packet::encode(p).size(); }

// 包构造
static Packet mk(unsigned tt, unsigned ftype, unsigned dest, unsigned src, unsigned prio, std::vector<uint8_t> logical) {
    Packet p;
    p.tt = tt;
    p.ftype = ftype;
    p.dest = uint16_t(dest);
    p.src = uint16_t(src);
    p.prio = prio;
    p.logical = std::move(logical);
    return p;
}
// NWRITE（ftype 5）：逻辑层 transaction/wrsize、srcTID、32位地址、载荷
static Packet nwrite(unsigned tt, unsigned dest, unsigned src, unsigned prio, uint32_t addr, std::size_t payload, uint8_t fill) {
    std::vector<uint8_t> l = {0x48, 0x00, uint8_t(addr >> 24), uint8_t(addr >> 16), uint8_t(addr >> 8), uint8_t(addr)};
    for (std::size_t i = 0; i < payload; ++i) l.push_back(uint8_t(fill + i));
    return mk(tt, 5, dest, src, prio, l);
}
// NREAD（ftype 2）：逻辑层 transaction/rdsize、srcTID、32位地址
static Packet nread(unsigned tt, unsigned dest, unsigned src, unsigned prio, uint8_t tid, uint32_t addr) {
    return mk(tt, 2, dest, src, prio, {0x48, tid, uint8_t(addr >> 24), uint8_t(addr >> 16), uint8_t(addr >> 8), uint8_t(addr)});
}
// 维护请求（ftype 8）：逻辑层前两字节为 transaction/rdsize、TID；hop_count 由 Packet::hop 给出
static Packet maint_req(unsigned dest, unsigned src, unsigned hop, bool write, uint32_t addr, uint32_t data, unsigned rdsize = 0x8) {
    std::vector<uint8_t> l = {uint8_t((write ? 1 : 0) << 4 | rdsize), 0x5A, uint8_t(addr >> 16), uint8_t(addr >> 8), uint8_t(addr)};
    if (write)
        for (int s = 24; s >= 0; s -= 8) l.push_back(uint8_t(data >> s));
    Packet p = mk(0, 8, dest, src, 0, l);
    p.hop = hop;
    return p;
}
// 维护响应的4字节数据（读响应）
static uint32_t val_of(const Packet& q) {
    return q.logical.size() < 9 ? 0 : uint32_t(q.logical[5]) << 24 | uint32_t(q.logical[6]) << 16 | uint32_t(q.logical[7]) << 8 | q.logical[8];
}

// 对端主机：tx 逐包发送（遇到重试则等待后重发），rx 接收并记录到达时刻。
// 与交换器的约定一致：rx 在包的首位时被调用，在 b_transport 内等待线路时间，于末位返回。
class Host : public sc_module {
public:
    struct Got { Packet p; sc_time start, end; };  // 收到的包、首位与末位时刻
    tlm_utils::simple_initiator_socket<Host> tx;   // 发往交换器入口
    tlm_utils::simple_target_socket<Host> rx;      // 接收交换器出口
    unsigned lanes = 4;
    double baud = 6.25;
    std::vector<Got> got;                          // 收到的包（按到达顺序）
    bool block = false;                            // true：rx 返回 INCOMPLETE（阻塞的对端）
    bool echo_nread = false;                       // true：收到 NREAD 后自动返回8字节响应
    std::deque<std::vector<uint8_t>> txq;          // 待发送的包（线上字节）
    std::vector<int> txres;                        // 已完成包的结果：1＝OK，2＝GENERIC_ERROR
    int first_retry = -1;                          // 第一次收到 INCOMPLETE 时已完成的包数，-1为未发生
    uint64_t retries = 0;                          // 收到 INCOMPLETE 的总次数
    bool busy = false;
    sc_event kick;

    SC_HAS_PROCESS(Host);
    explicit Host(sc_module_name n) : sc_module(n), tx("tx"), rx("rx") {
        rx.register_b_transport(this, &Host::on_rx);
        SC_THREAD(sender);
    }
    void send(const Packet& p) { send_raw(Packet::encode(p)); }
    void send_raw(const std::vector<uint8_t>& raw) {
        txq.push_back(raw);
        kick.notify();
    }
    bool idle() const { return txq.empty() && !busy; }

    void sender() {
        while (true) {
            while (txq.empty()) wait(kick);
            busy = true;
            std::vector<uint8_t> raw = txq.front();
            while (true) {
                tlm_generic_payload t;
                t.set_command(TLM_WRITE_COMMAND);
                t.set_data_ptr(raw.data());
                t.set_data_length(raw.size());
                t.set_response_status(TLM_INCOMPLETE_RESPONSE);
                sc_time d = SC_ZERO_TIME;
                wave::transport(std::string(this->name()) + ".tx", tx, t, d);
                if (t.get_response_status() != TLM_INCOMPLETE_RESPONSE) {
                    txres.push_back(t.get_response_status() == TLM_OK_RESPONSE ? 1 : 2);
                    break;
                }
                if (first_retry < 0) first_retry = int(txres.size());
                ++retries;
                wait(sc_time(100, SC_NS));  // 重发前的等待（主机假设）
            }
            txq.pop_front();
            busy = false;
        }
    }

    void on_rx(tlm_generic_payload& t, sc_time&) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", t);
        const sc_time start = sc_time_stamp();
        if (block) {
            wait(wire_t(lanes, baud, 4));
            t.set_response_status(TLM_INCOMPLETE_RESPONSE);
            return;
        }
        const std::vector<uint8_t> raw(t.get_data_ptr(), t.get_data_ptr() + t.get_data_length());
        wait(wire_t(lanes, baud, raw.size()));
        Got g;
        Packet::decode(raw, g.p);
        g.start = start;
        g.end = sc_time_stamp();
        got.push_back(g);
        t.set_response_status(TLM_OK_RESPONSE);
        if (echo_nread && g.p.ftype == 2)  // 8字节响应，发回请求方
            send(mk(0, 13, g.p.src, g.p.dest, g.p.prio, {0x80, g.p.logical[1], 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18}));
    }
};

// 写配置副本：基于 base 修改若干字段，写入 cwd 下的 tag 文件
static std::string write_cfg(const std::string& base, const std::string& tag, const std::function<void(json&)>& edit) {
    std::ifstream f(base);
    json j = json::parse(f);
    j["timing_enabled"]["value"] = g_timed;
    if (edit) edit(j);
    const std::string path = "cps1848_" + tag + ".json";
    std::ofstream o(path);
    o << j.dump(4);
    return path;
}
static void set_cut(json& j) { j["cut_through"]["value"] = true; }

// 测试平台主体：实例、连接与各场景
SC_MODULE(Lab) {
    std::string base;
    CPS1848 *m, *ct, *a, *b, *l2, *l1, *pl, *p5;
    std::map<std::pair<CPS1848*, unsigned>, Host*> hosts;  // (交换器, 端口) → 主机

    SC_HAS_PROCESS(Lab);
    Lab(sc_module_name n, const std::string& base_cfg) : sc_module(n), base(base_cfg) {
        m = new CPS1848("main", write_cfg(base, "main", nullptr));
        ct = new CPS1848("cut", write_cfg(base, "cut", set_cut));
        a = new CPS1848("sw_a", write_cfg(base, "a", set_cut));
        b = new CPS1848("sw_b", write_cfg(base, "b", set_cut));
        l2 = new CPS1848("lat2", write_cfg(base, "lat2", [](json& j) {
            j["qcfg_quad0"]["value"] = 1;
            j["lane_rate"]["value"] = "3.125";
            set_cut(j);
        }));
        l1 = new CPS1848("lat1", write_cfg(base, "lat1", [](json& j) {
            j["qcfg_quad0"]["value"] = 3;
            j["lane_rate"]["value"] = "1.25";
            set_cut(j);
        }));
        pl = new CPS1848("pwl", write_cfg(base, "pwl", [](json& j) {
            for (const char* q : {"qcfg_quad0", "qcfg_quad1", "qcfg_quad2", "qcfg_quad3"}) j[q]["value"] = 0;
        }));
        p5 = new CPS1848("pwr5", write_cfg(base, "pwr5", [](json& j) { j["lane_rate"]["value"] = "5.0"; }));

        // 默认配置的端口宽度（UM Table 20，QCFG 配置 11/11/01/01）
        static const unsigned kW[18] = {2, 2, 2, 2, 4, 4, 4, 4, 4, 4, 4, 4, 1, 1, 2, 2, 1, 1};
        for (unsigned p = 0; p < 18; ++p) attach(m, p, kW[p], 6.25);
        attach(ct, 4, 4, 6.25);
        attach(ct, 8, 4, 6.25);
        attach(a, 8, 4, 6.25);
        attach(b, 8, 4, 6.25);
        a->egress[4].bind(b->ingress[4]);  // 近端与远端的4x链路，双向
        b->egress[4].bind(a->ingress[4]);
        attach(l2, 0, 2, 3.125);
        attach(l2, 12, 2, 3.125);
        attach(l1, 12, 1, 1.25);
        attach(l1, 16, 1, 1.25);
        attach(pl, 4, 4, 6.25);
        attach(pl, 8, 4, 6.25);
        SC_THREAD(run);
    }

    // 为交换器 sw 的端口 p 创建主机并连接
    void attach(CPS1848* sw, unsigned p, unsigned lanes, double baud) {
        Host* h = new Host(("host" + std::to_string(hosts.size())).c_str());
        h->lanes = lanes;
        h->baud = baud;
        h->tx.bind(sw->ingress[p]);
        sw->egress[p].bind(h->rx);
        hosts[{sw, p}] = h;
    }
    Host* hst(CPS1848* sw, unsigned p) { return hosts.at({sw, p}); }

    // 等待主机收到至少 n 个包（超时 us 微秒）
    bool wait_rx(Host* h, std::size_t n, unsigned us) {
        const sc_time limit = sc_time_stamp() + sc_time(us, SC_US);
        while (h->got.size() < n && sc_time_stamp() < limit) wait(sc_time(10, SC_NS));
        return h->got.size() >= n;
    }
    void drain(Host* h) {  // 等待主机发完所有待发包
        const sc_time limit = sc_time_stamp() + sc_time(200, SC_US);
        while (!h->idle() && sc_time_stamp() < limit) wait(sc_time(10, SC_NS));
    }
    void settle(CPS1848* sw) {  // 等待交换器内部队列清空
        const sc_time limit = sc_time_stamp() + sc_time(200, SC_US);
        auto busy = [sw] {
            for (unsigned p = 0; p < 18; ++p)
                if (sw->input_used(p) || sw->output_used(p)) return true;
            return false;
        };
        while (busy() && sc_time_stamp() < limit) wait(sc_time(10, SC_NS));
    }
    // 发送一个包并等待到达 dst：返回发送方首位到接收方首位的时间（交换器延迟＋线路时间，见各场景）
    sc_time deliver(Host* src, Host* dst, const Packet& p) {
        const std::size_t k = dst->got.size();
        const sc_time t0 = sc_time_stamp();
        src->send(p);
        CHECK(wait_rx(dst, k + 1, 200));
        return dst->got.size() > k ? dst->got.back().start - t0 : SC_ZERO_TIME;
    }

    // 维护事务：发出请求并等待响应（同一主机只允许一个在途请求）
    struct MR { bool got = false; unsigned status = 0xFF; uint32_t val = 0; };
    MR maint(Host* h, unsigned dest, unsigned src, unsigned hop, bool write, uint32_t addr, uint32_t data, unsigned rdsize = 0x8) {
        const std::size_t k = h->got.size();
        h->send(maint_req(dest, src, hop, write, addr, data, rdsize));
        MR r;
        if (!wait_rx(h, k + 1, 50)) return r;
        r.got = true;
        r.status = h->got.back().p.logical[0] & 0xF;
        r.val = val_of(h->got.back().p);
        return r;
    }
    uint32_t rd(Host* h, uint32_t addr) { return maint(h, 0, 0x20, 0, false, addr, 0).val; }  // 本地（hop 0）读
    MR wr(Host* h, uint32_t addr, uint32_t v) { return maint(h, 0, 0x20, 0, true, addr, v); }  // 本地写
    // 间接编程：RTE_DESTID 选 8 位 destID，RTE_PORT 写入端口号（或 0xDE／0xDF／组播表值）
    void set_route(Host* h, unsigned dest8, unsigned value) {
        wr(h, 0x70, dest8);
        wr(h, 0x74, value);
    }

    void run() {
        Host *h4 = hst(m, 4), *h8 = hst(m, 8), *h5 = hst(m, 5), *h0 = hst(m, 0), *h9 = hst(m, 9);

        // ---- 0. 基本信息、线路、功耗 ----
        std::printf("== CPS-1848 model: name=%s version=%.1f latency=%.1f ns power=%.0f mW area=%.0f mm2\n",
                    m->get_name().c_str(), m->get_version(), m->get_latency(), m->get_power(), m->get_area());
        CHECK(m->get_name() == "cps1848" && m->get_version() == 0.1 && m->get_latency() == 106.0);
        CHECK(m->get_power() == 9720.0 && m->get_area() == 841.0);
        unsigned lanes_total = 0, pl_lanes = 0;
        for (unsigned p = 0; p < 18; ++p) {
            lanes_total += m->lanes(p);
            pl_lanes += pl->lanes(p);
        }
        CHECK(lanes_total == 48 && pl_lanes == 48);  // 任何配置都用满48通道
        CHECK(m->lanes(0) == 2 && m->lanes(4) == 4 && m->lanes(12) == 1 && m->lanes(14) == 2);
        CHECK(l2->lanes(12) == 2 && l1->lanes(16) == 1 && pl->lanes(12) == 0 && pl->lanes(16) == 0);
        CHECK(std::fabs(m->model_power_mw() - 9720.0) < 1e-9);   // DS Table 6 典型行（6.25 Gbaud）
        CHECK(std::fabs(p5->model_power_mw() - 9330.0) < 1e-9);  // 5.0 Gbaud 行
        CHECK(std::fabs(pl->model_power_mw() - 9720.0) < 1e-9);  // 同为48通道、12 PLL
        CHECK(!m->cut_through() && ct->cut_through() && a->cut_through());
        CHECK(m->energy_nj() == 0.0 || !g_timed);

        // ---- 1. 枚举、寄存器、间接路由编程（hop 0 本地维护） ----
        CHECK(rd(h4, 0x000) == 0x03740038 && rd(h4, 0x004) == 0x00020002 && rd(h4, 0x010) == 0x18000779);
        CHECK(rd(h4, 0x014) == ((18u << 8) | 4u) && rd(h9, 0x014) == ((18u << 8) | 9u));  // TOTAL 18，PORT＝请求入口
        CHECK(rd(h4, 0x070) == 0 && rd(h4, 0x074) == 0xDE && rd(h4, 0x078) == 0);       // 复位值
        const uint64_t um0 = m->stats().unmodelled;
        CHECK(rd(h4, 0x084) == 0);   // 未建模寄存器：读0
        wr(h4, 0x000, 0x1234);       // 只读寄存器：写被忽略
        CHECK(rd(h4, 0x000) == 0x03740038 && m->stats().unmodelled == um0 + 2);
        const uint64_t e0 = m->stats().maint_error;
        const MR bad = maint(h4, 0, 0x20, 0, false, 0x000, 0, 0xB);  // rdsize 0b1011＝8字节：非4字节
        CHECK(bad.got && bad.status == 0x7 && m->stats().maint_error == e0 + 1);  // ERROR 响应，不执行
        set_route(h4, 0x28, 8);
        set_route(h4, 0x24, 4);
        set_route(h4, 0x25, 5);
        set_route(h4, 0x2C, 12);
        set_route(h4, 0x2D, 13);
        set_route(h4, 0x30, 16);
        set_route(h4, 0x31, 17);
        set_route(h4, 0x20, 8);
        wr(h4, 0x070, 0x28);
        CHECK(rd(h4, 0x074) == 8);
        wr(h4, 0x070, 0x41);
        wr(h4, 0x074, 0xDD);  // 0xDD 写入后表项为 0xDF（UM p.224）
        CHECK(rd(h4, 0x074) == 0xDF);
        set_route(h4, 0x33, 0xDE);  // 默认端口
        set_route(h4, 0x34, 0xDF);  // 丢弃
        set_route(h4, 0x35, 0x12);  // 保留值：丢弃
        set_route(h4, 0x36, 0x77);  // 保留值（0x68–0xDC）：丢弃
        set_route(h4, 0x3A, 0x45);  // 组播掩码5（表值 0x40＋5）
        set_route(hst(pl, 4), 0x2C, 12);  // pl 的12号口无线路
        set_route(hst(pl, 4), 0x28, 8);

        // ---- 2. 延迟与往返（UM Table 30） ----
        const Packet probe = nwrite(0, 0x28, 0x24, 0, 0x1000, 48, 0x40);
        const sc_time sf = deliver(h4, h8, probe);  // 存储转发：包时间＋106.0 ns
        if (g_timed) CHECK(sf == wire_t(4, 6.25, bytes_of(probe)) + sc_time(106.0, SC_NS));
        set_route(hst(ct, 4), 0x28, 8);
        const sc_time ct_lat = deliver(hst(ct, 4), hst(ct, 8), probe);  // 直通：106.0 ns
        if (g_timed) CHECK(ct_lat == sc_time(106.0, SC_NS));
        set_route(hst(l2, 0), 0x2C, 12);
        set_route(hst(l1, 12), 0x30, 16);
        const sc_time d2 = deliver(hst(l2, 0), hst(l2, 12), nwrite(0, 0x2C, 0x20, 0, 0x3000, 64, 1));
        const sc_time d1 = deliver(hst(l1, 12), hst(l1, 16), nwrite(0, 0x30, 0x20, 0, 0x3000, 64, 1));
        if (g_timed) CHECK(d2 == sc_time(134.8, SC_NS) && d1 == sc_time(243.6, SC_NS));  // 2x@3.125、1x@1.25
        // NREAD 往返：主机8 自动返回8字节响应，TID 与数据正确
        h8->echo_nread = true;
        const std::size_t kr = h4->got.size();
        h4->send(nread(0, 0x28, 0x24, 0, 0x42, 0x2000));
        const bool got_r = wait_rx(h4, kr + 1, 20);
        CHECK(got_r && h4->got.back().p.ftype == 13 && h4->got.back().p.logical.size() == 10 &&
              h4->got.back().p.logical[1] == 0x42 && h4->got.back().p.logical[9] == 0x18);
        h8->echo_nread = false;

        // ---- 3. 线速：一对一与多对一 ----
        settle(m);
        {  // 一对一：20个256 B 包背靠背，接收端无间隙、无重试；超过80字节的包（含中间CRC）解析正确
            const std::size_t k8 = h8->got.size();
            const uint64_t rr0 = m->stats().rx_retry;
            for (unsigned i = 0; i < 20; ++i) h4->send(nwrite(0, 0x28, 0x24, 0, 0x2000, 256, uint8_t(i)));
            const bool ok = wait_rx(h8, k8 + 20, 200);
            drain(h4);
            CHECK(ok && m->stats().rx_retry == rr0 && h8->got[k8 + 19].p.logical.size() == 6 + 256);
            if (g_timed && ok)
                for (std::size_t i = k8 + 1; i < k8 + 20; ++i) CHECK(h8->got[i].start == h8->got[i - 1].end);
        }
        {  // 多对一：两个4x入（4、8）到一个4x出（5）：出口保持线速，入口发生重试
            const std::size_t k5 = h5->got.size();
            const uint64_t rr0 = m->stats().rx_retry;
            for (unsigned i = 0; i < 200; ++i) {  // 突发超过缓存容量，才会产生入口重试
                h4->send(nwrite(0, 0x25, 0x24, 0, 0, 256, uint8_t(i)));
                h8->send(nwrite(0, 0x25, 0x28, 0, 0, 256, uint8_t(i)));
            }
            const bool ok = wait_rx(h5, k5 + 400, 20000);
            drain(h4);
            drain(h8);
            CHECK(ok && m->stats().rx_retry > rr0);
            if (g_timed && ok)
                for (std::size_t i = k5 + 1; i < k5 + 400; ++i) CHECK(h5->got[i].start == h5->got[i - 1].end);
        }

        // ---- 4. 争用与优先级：优先级覆盖、阻塞出口的准入数 ----
        settle(m);
        {  // h4 送出20个优先级0的包，1.5 µs 时 h8 送出优先级3的包，它应早于大多数优先级0的包到达
            const std::size_t k5 = h5->got.size();
            for (unsigned i = 0; i < 20; ++i) h4->send(nwrite(0, 0x25, 0x24, 0, 0, 256, uint8_t(i)));
            wait(sc_time(1500, SC_NS));
            h8->send(nwrite(0, 0x25, 0x28, 3, 3, 16, 0x77));
            const bool ok = wait_rx(h5, k5 + 21, 2000);
            drain(h4);
            std::size_t pos3 = 99;
            for (std::size_t i = k5; ok && i < h5->got.size(); ++i)
                if (h5->got[i].p.prio == 3) {
                    pos3 = i - k5;
                    break;
                }
            CHECK(ok);
            if (g_timed) CHECK(pos3 < 15);
        }
        settle(m);
        {  // 阻塞出口（主机5）：优先级0 的包在输出队列（34包，阈值9）接受25个，在输入队列（12包，阈值6）再接受6个，
           // 共31个被接受后第一次重试（UM Table 26、Table 28）。
            h5->block = true;
            h5->got.clear();
            h4->first_retry = -1;
            const std::size_t base = h4->txres.size();
            const uint64_t r8 = h8->retries;
            for (unsigned i = 0; i < 40; ++i) h4->send(nwrite(0, 0x25, 0x24, 0, 0, 64, uint8_t(i)));
            wait(sc_time(20, SC_US));
            CHECK(h4->first_retry == int(base) + 31);
            CHECK(m->output_used(5) == 25 && m->input_used(4) == 6);
            // 优先级3 在阻塞时仍被接受（输入、输出队列对优先级3的阈值均为0）
            const std::size_t b8 = h8->txres.size();
            h8->send(nwrite(0, 0x25, 0x28, 3, 3, 16, 0x66));
            h8->send(nwrite(0, 0x25, 0x28, 3, 3, 16, 0x67));
            wait(sc_time(5, SC_US));
            CHECK(h8->txres.size() == b8 + 2 && h8->txres[b8] == 1 && h8->txres[b8 + 1] == 1 && h8->retries == r8);
            CHECK(m->output_used(5) == 27);
            h5->block = false;
            const bool ok = wait_rx(h5, 42, 2000);
            drain(h4);
            drain(h8);
            settle(m);
            const auto first = h4->txres.begin() + std::ptrdiff_t(base);
            CHECK(ok && h4->txres.size() - base == 40 && std::count(first, h4->txres.end(), 1) == 40);  // 解除后全部送达
        }

        // ---- 5. 组播：掩码5＝{端口5、8、9}，不回送入口 ----
        wr(h4, 0x080, (5u << 16) | (5u << 8) | (1u << 4));  // 添加端口5
        wr(h4, 0x080, (5u << 16) | (8u << 8) | (1u << 4));  // 添加端口8
        wr(h4, 0x080, (5u << 16) | (9u << 8) | (1u << 4));  // 添加端口9
        wr(h4, 0x080, (5u << 16) | (8u << 8));              // Write_to_Verify 端口8：在掩码内
        CHECK((rd(h4, 0x080) & 1) == 1);
        wr(h4, 0x080, (5u << 16) | (7u << 8));              // Write_to_Verify 端口7：不在掩码内
        CHECK((rd(h4, 0x080) & 1) == 0);
        {
            const std::size_t k5 = h5->got.size(), k8 = h8->got.size(), k9 = h9->got.size(), k4 = h4->got.size();
            const Packet mc = nwrite(0, 0x3A, 0x24, 0, 0x6000, 32, 9);
            const sc_time t0 = sc_time_stamp();
            h4->send(mc);
            const bool ok = wait_rx(h5, k5 + 1, 20) && wait_rx(h8, k8 + 1, 20) && wait_rx(h9, k9 + 1, 20);
            wait(sc_time(2, SC_US));
            CHECK(ok && h5->got.size() == k5 + 1 && h8->got.size() == k8 + 1 && h9->got.size() == k9 + 1);
            CHECK(h4->got.size() == k4);  // 不回送入口
            if (g_timed) {                 // 三个副本延迟相同：存储转发，包时间＋106.0 ns
                const sc_time e = wire_t(4, 6.25, bytes_of(mc)) + sc_time(106.0, SC_NS);
                CHECK(ok && h5->got.back().start - t0 == e && h8->got.back().start - t0 == e && h9->got.back().start - t0 == e);
            }
        }
        wr(h4, 0x080, (5u << 16) | (4u << 8) | (1u << 4));  // 入口口4加入掩码5：仍不回送（SELF_MCAST_EN 未建模）
        {
            const std::size_t k4 = h4->got.size(), k5 = h5->got.size();
            h4->send(nwrite(0, 0x3A, 0x24, 0, 0x6100, 32, 9));
            CHECK(wait_rx(h5, k5 + 1, 20));
            wait(sc_time(2, SC_US));
            CHECK(h4->got.size() == k4);
        }
        wr(h4, 0x080, (5u << 16) | (4u << 8) | (2u << 4));  // 删除端口4（MASK_CMD＝0b010）

        // ---- 6. 路由表值、默认端口、destID 位数、无线路口 ----
        settle(m);
        {  // 0xDE → 默认端口0；0xDF、保留值0x12、0x77 丢弃
            const std::size_t k0 = h0->got.size(), nd = m->stats().dropped;
            h4->send(nwrite(0, 0x33, 0x24, 0, 0, 16, 1));
            h4->send(nwrite(0, 0x34, 0x24, 0, 0, 16, 2));
            h4->send(nwrite(0, 0x35, 0x24, 0, 0, 16, 3));
            h4->send(nwrite(0, 0x36, 0x24, 0, 0, 16, 4));
            const bool ok = wait_rx(h0, k0 + 1, 200);
            drain(h4);
            wait(sc_time(5, SC_US));
            CHECK(ok && h0->got.size() == k0 + 1 && h0->got.back().p.dest == 0x33 && m->stats().dropped == nd + 3);
        }
        wr(h4, 0x078, 8);  // 默认端口改为8：0xDE 随之改道；改回0
        {
            const std::size_t k8 = h8->got.size();
            h4->send(nwrite(0, 0x33, 0x24, 0, 0, 16, 5));
            CHECK(wait_rx(h8, k8 + 1, 200));
        }
        wr(h4, 0x078, 0);
        {  // 16位 destID：高字节非0 查域表，域表未编程（复位0xDE）→ 默认端口0；高字节为0 查设备表
            const std::size_t k0 = h0->got.size(), k8 = h8->got.size(), nd = m->stats().dropped;
            h4->send(nwrite(1, 0x6628, 0x24, 0, 0, 16, 6));
            h4->send(nwrite(1, 0x5528, 0x24, 0, 0, 16, 7));
            h4->send(nwrite(1, 0x0028, 0x24, 0, 0, 16, 8));
            const bool ok = wait_rx(h0, k0 + 2, 200) && wait_rx(h8, k8 + 1, 200);
            drain(h4);
            wait(sc_time(5, SC_US));
            CHECK(ok && h0->got[k0].p.dest == 0x6628 && h8->got[k8].p.dest == 0x0028 && m->stats().dropped == nd);
        }
        {  // 16位 destID 的域表写入被忽略并计数，读回0xDE
            const uint64_t um = m->stats().unmodelled;
            wr(h4, 0x070, 0x5528);
            wr(h4, 0x074, 0x11);
            CHECK(rd(h4, 0x074) == 0xDE && m->stats().unmodelled == um + 1);
            wr(h4, 0x070, 0x28);
        }
        {  // pl 的12号口无线路：路由到该口即丢弃
            const std::size_t k8 = hst(pl, 8)->got.size(), nd = pl->stats().dropped;
            hst(pl, 4)->send(nwrite(0, 0x2C, 0x24, 0, 0, 16, 1));
            hst(pl, 4)->send(nwrite(0, 0x28, 0x24, 0, 0, 16, 2));
            const bool ok = wait_rx(hst(pl, 8), k8 + 1, 200);
            drain(hst(pl, 4));
            wait(sc_time(5, SC_US));
            CHECK(ok && hst(pl, 8)->got.size() == k8 + 1 && pl->stats().dropped == nd + 1);
        }

        // ---- 7. 两台级联：远端 b 以 hop＝1 编程，端到端直通 212.0 ns ----
        Host *near = hst(a, 8), *far = hst(b, 8);
        const unsigned near_id = 0x28, far_id = 0x48;
        set_route(near, near_id, 8);  // a：0x28 → 端口8（本地）
        set_route(near, far_id, 4);   // a：0x48 → 端口4（去往 b）
        CHECK(maint(near, far_id, near_id, 1, true, 0x70, far_id).status == 0);  // b：0x48 → 端口8
        CHECK(maint(near, far_id, near_id, 1, true, 0x74, 8).status == 0);
        CHECK(maint(near, far_id, near_id, 1, true, 0x70, near_id).status == 0);  // b：0x28 → 端口4（回 a）
        CHECK(maint(near, far_id, near_id, 1, true, 0x74, 4).status == 0);
        CHECK(maint(near, far_id, near_id, 1, false, 0x000, 0).val == 0x03740038);  // hop 1 读 b 的 DEV_IDENT
        const sc_time cas = deliver(near, far, nwrite(0, far_id, near_id, 0, 0x7000, 48, 0x31));
        if (g_timed) CHECK(cas == sc_time(212.0, SC_NS));  // 两跳直通：2×106.0 ns

        // ---- 8. CRC 错误：GENERIC_ERROR，不转发，随后的正常包送达 ----
        {
            const std::size_t k8 = h8->got.size(), t0 = h4->txres.size(), e0 = m->stats().rx_error;
            std::vector<uint8_t> raw = Packet::encode(nwrite(0, 0x28, 0x24, 0, 0x8000, 32, 0x55));
            raw[raw.size() - 3] ^= 0x10;  // 破坏载荷，使CRC失败
            h4->send_raw(raw);
            drain(h4);
            wait(sc_time(2, SC_US));
            CHECK(h4->txres.size() == t0 + 1 && h4->txres.back() == 2 && h8->got.size() == k8 && m->stats().rx_error == e0 + 1);
            h4->send(nwrite(0, 0x28, 0x24, 0, 0, 32, 0x56));
            CHECK(wait_rx(h8, k8 + 1, 100));
        }

        // ---- 9. 功耗与能耗（E＝P×t） ----
        {
            const double e0 = p5->energy_nj();
            wait(sc_time(2000, SC_NS));
            const double e1 = p5->energy_nj();
            if (g_timed) CHECK(std::fabs((e1 - e0) - 9330.0 * 2000.0 * 1e-3) < 1e-6);  // 9330 mW × 2000 ns
            else CHECK(e1 == 0.0);
            const double f0 = m->energy_nj();
            wait(sc_time(1000, SC_NS));
            const double f1 = m->energy_nj();
            if (g_timed) CHECK(std::fabs((f1 - f0) - 9720.0 * 1000.0 * 1e-3) < 1e-6);  // 9720 mW × 1000 ns
            else CHECK(f1 == 0.0);
        }

        drain(h4);
        wait(sc_time(1, SC_US));
        sc_stop();
    }
};

int sc_main(int argc, char* argv[]) {
    std::string cfg = "../json/cps1848.json";
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) g_timed = false;
        else cfg = argv[i];
    }
    Lab lab("lab", cfg);
    wave::SignalObserver wave_pins("wave_pins"); sc_start();
    std::printf("CPS-1848 testbench (%s): %d checks, %d failures\n", g_timed ? "timed" : "untimed", checks, failures);
    return failures ? 1 : 0;
}
