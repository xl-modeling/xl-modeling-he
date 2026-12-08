#include "wave_observer.h"
// TFP410模型测试平台：I2C寄存器、掉电与TDIS、24位与12位输入映射、TMDS编码（手算向量、解码往返、直流平衡）、
// 控制期字符、锁存沿与流水线时刻、DE发生器与H_RES/V_RES、接收端检测与MSEN、ISEL复位、功耗
// 用法：tfp410 [config.json] [--untimed] [--pinmode]
//   --untimed：timing_enabled改为false，流水线延迟与能耗为0
//   --pinmode：配置引脚改为12位、下降沿、DKEN＝1、DK＝6（ISEL=0一节按此配置检查；其余内容不变）
// TMDS编码在测试里另写一份按DVI 1.0算法逐位展开的参考实现，并用手算向量核对模型。
#include "tfp410.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <nlohmann/json.hpp>
#include <vector>

using namespace sc_core;
using namespace tlm;
typedef TFP410::TmdsExtension TmdsExt;

static int failures = 0, checks = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failures; \
    std::printf("FAIL %s:%d %s @%s\n", __FILE__, __LINE__, #cond, sc_time_stamp().to_string().c_str()); } } while (0)

typedef std::vector<uint8_t> Bytes;

// 对端：记录每一组TMDS字符，可拒收接下来的若干组
class Partner : public sc_module {
public:
    tlm_utils::simple_target_socket<Partner> in;
    struct Rec { sc_time t; Bytes data; TmdsExt ext; };
    std::vector<Rec> rec;       // 全部收到的组
    unsigned reject_next = 0;   // 接下来拒收的组数

    Partner(sc_module_name n) : sc_module(n), in("in") { in.register_b_transport(this, &Partner::b_transport); }

    void b_transport(tlm_generic_payload& t, sc_time&) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", t);
        TmdsExt* ext = nullptr;
        t.get_extension(ext);
        Rec r;
        r.t = sc_time_stamp();
        r.data.assign(t.get_data_ptr(), t.get_data_ptr() + t.get_data_length());
        r.ext = *ext;
        rec.push_back(r);
        if (reject_next > 0) { --reject_next; t.set_response_status(TLM_GENERIC_ERROR_RESPONSE); }
        else t.set_response_status(TLM_OK_RESPONSE);
    }
};

// ---- 参考编码：按DVI 1.0算法逐位展开，与模型的写法不同 ----
static unsigned bit(unsigned v, unsigned i) { return (v >> i) & 1u; }
static uint16_t ref_encode(unsigned d, int& cnt) {
    unsigned n1 = 0;
    for (unsigned i = 0; i < 8; ++i) n1 += bit(d, i);
    unsigned qm[9];
    qm[0] = bit(d, 0);
    if (n1 > 4 || (n1 == 4 && bit(d, 0) == 0)) {
        for (unsigned i = 1; i < 8; ++i) qm[i] = 1u - (qm[i - 1] ^ bit(d, i));  // XNOR
        qm[8] = 0;
    } else {
        for (unsigned i = 1; i < 8; ++i) qm[i] = qm[i - 1] ^ bit(d, i);
        qm[8] = 1;
    }
    int ones = 0, zeros = 0;
    for (unsigned i = 0; i < 8; ++i) (qm[i] ? ones : zeros)++;
    unsigned q[10];
    if (cnt == 0 || ones == zeros) {
        q[9] = 1u - qm[8];
        q[8] = qm[8];
        for (unsigned i = 0; i < 8; ++i) q[i] = qm[8] ? qm[i] : 1u - qm[i];
        cnt += qm[8] ? ones - zeros : zeros - ones;
    } else if ((cnt > 0 && ones > zeros) || (cnt < 0 && zeros > ones)) {
        q[9] = 1;
        q[8] = qm[8];
        for (unsigned i = 0; i < 8; ++i) q[i] = 1u - qm[i];
        cnt += 2 * int(qm[8]) + zeros - ones;
    } else {
        q[9] = 0;
        q[8] = qm[8];
        for (unsigned i = 0; i < 8; ++i) q[i] = qm[i];
        cnt += -2 * int(1u - qm[8]) + ones - zeros;
    }
    unsigned v = 0;
    for (unsigned i = 0; i < 10; ++i) v |= q[i] << i;
    return uint16_t(v);
}
static const uint16_t kTok[4] = {0x354, 0x0AB, 0x154, 0x2AB};  // (C1,C0)＝00、01、10、11，DVI 1.0
static unsigned popc10(unsigned v) { unsigned n = 0; for (unsigned i = 0; i < 10; ++i) n += bit(v, i); return n; }

// 把像素按表6-2拼成12位模式的两个半像素：低半＝G[3:0]·B[7:0]，高半＝R[7:0]·G[7:4]（D11在高位）
static uint32_t pack12(unsigned r, unsigned g, unsigned b) {
    uint32_t lo = 0, hi = 0;
    for (unsigned i = 0; i < 8; ++i) lo |= bit(b, i) << i;              // D7..D0 = B0[7..0]
    for (unsigned i = 0; i < 4; ++i) lo |= bit(g, i) << (8 + i);        // D11..D8 = G0[3..0]
    for (unsigned i = 0; i < 8; ++i) hi |= bit(r, i) << (4 + i);        // D11..D4 = R0[7..0]
    for (unsigned i = 0; i < 4; ++i) hi |= bit(g, 4 + i) << i;          // D3..D0 = G0[7..4]
    return lo | hi << 12;
}
// 元素：24位模式 d＝R<<16|G<<8|B；标志位 DE、HSYNC、VSYNC、CTL1、CTL2 在bit24..28
static uint32_t flags(bool de, bool hs, bool vs, bool c1 = false, bool c2 = false) {
    return uint32_t(de) << 24 | uint32_t(hs) << 25 | uint32_t(vs) << 26 | uint32_t(c1) << 27 | uint32_t(c2) << 28;
}
static uint32_t elem24(unsigned r, unsigned g, unsigned b, uint32_t fl) { return (r << 16 | g << 8 | b) | fl; }

class Bench : public sc_module {
public:
    sc_signal<bool> pd_n{"pd_n"}, isel{"isel"}, htplg{"htplg"}, rx_detect{"rx_detect"}, msen{"msen"};
    sc_signal<sc_dt::sc_uint<8>> cfg;
    TFP410 dut;
    Partner partner;
    tlm_utils::simple_initiator_socket<Bench> pix_i, i2c_i;
    bool timed, pinmode;
    uint8_t addr;                  // I2C器件地址
    sc_time T;                     // IDCK周期
    sc_time pipe;                  // 流水线延迟：定时3个周期，功能0
    bool pin_12bit, pin_rising;    // ISEL=0时的配置引脚（取自run json）

    struct PdCmd { sc_time at; bool v; };
    std::vector<PdCmd> pd_cmds;    // 掉电引脚的写入请求；pd_n只由aux线程驱动
    sc_event pd_ev;

    SC_HAS_PROCESS(Bench);
    Bench(sc_module_name n, const std::string& cfgfile, bool timed_, bool pinmode_, bool pin12, bool pinrise)
        : sc_module(n), dut("dut", cfgfile), partner("partner"), pix_i("pix_i"), i2c_i("i2c_i"), timed(timed_), pinmode(pinmode_),
          addr(0x38), pin_12bit(pin12), pin_rising(pinrise) {
        dut.pd_n(pd_n);
        dut.isel(isel);
        dut.htplg(htplg);
        dut.rx_detect(rx_detect);
        dut.cfg(cfg);
        dut.msen(msen);
        dut.tmds.bind(partner.in);
        pix_i.bind(dut.pixel);
        i2c_i.bind(dut.i2c);
        T = dut.pixel_period();
        pipe = dut.pipeline_delay();
        SC_THREAD(run);
        SC_THREAD(pd_thread);
    }

    // PD引脚驱动线程：按请求在指定时刻写pd_n
    void pd_thread() {
        while (true) {
            while (pd_cmds.empty()) wait(pd_ev);
            const PdCmd c = pd_cmds.front();
            pd_cmds.erase(pd_cmds.begin());
            until(c.at);
            pd_n.write(c.v);
        }
    }
    void pd_at(sc_time t, bool v) { pd_cmds.push_back({t, v}); if (sc_is_running()) pd_ev.notify(); }

    void until(sc_time t) { if (t > sc_time_stamp()) wait(t - sc_time_stamp()); }

    // ---- I2C ----
    tlm_response_status i2c(uint8_t a, bool write, Bytes& buf) {
        tlm_generic_payload t;
        sc_time delay = SC_ZERO_TIME;
        t.set_command(write ? TLM_WRITE_COMMAND : TLM_READ_COMMAND);
        t.set_address(a);
        t.set_data_ptr(buf.data());
        t.set_data_length(unsigned(buf.size()));
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        wave::transport(std::string(this->name()) + ".i2c", i2c_i, t, delay);
        return t.get_response_status();
    }
    void wr(uint8_t reg, std::initializer_list<uint8_t> v) {
        Bytes b;
        b.push_back(reg);
        for (uint8_t x : v) b.push_back(x);
        CHECK(i2c(addr, true, b) == TLM_OK_RESPONSE);
    }
    Bytes rd(uint8_t reg, unsigned n) {
        Bytes b(1, reg);
        CHECK(i2c(addr, true, b) == TLM_OK_RESPONSE);
        Bytes r(n, 0);
        CHECK(i2c(addr, false, r) == TLM_OK_RESPONSE);
        return r;
    }
    unsigned rd1(uint8_t reg) { return rd(reg, 1)[0]; }

    // ---- 像素突发 ----
    struct Burst { sc_time call, ret, s0; tlm_response_status st; };
    sc_time edge0() const { return dut.latch_rising() ? SC_ZERO_TIME : T * 0.5; }
    sc_time first_sample(sc_time call) const {  // 严格晚于call的第一个锁存沿
        const sc_time e0 = edge0();
        if (call < e0) return e0;
        return e0 + T * double((call - e0).value() / T.value() + 1);
    }
    Burst burst(const std::vector<uint32_t>& v) {
        Bytes b;
        for (uint32_t w : v) { b.push_back(uint8_t(w)); b.push_back(uint8_t(w >> 8)); b.push_back(uint8_t(w >> 16)); b.push_back(uint8_t(w >> 24)); }
        tlm_generic_payload t;
        sc_time delay = SC_ZERO_TIME;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_address(0);
        t.set_data_ptr(b.data());
        t.set_data_length(unsigned(b.size()));
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        Burst r;
        r.call = sc_time_stamp();
        r.s0 = first_sample(r.call);
        wave::transport(std::string(this->name()) + ".pixel", pix_i, t, delay);
        r.ret = sc_time_stamp();
        r.st = t.get_response_status();
        return r;
    }
    void drain() { wait(T * double(40) + pipe); }  // 等队列中的组送出

    unsigned chr(const Partner::Rec& r, unsigned k, unsigned ch) const {  // 第k个像素、通道ch的10位字符
        return r.data[6 * k + 2 * ch] | unsigned(r.data[6 * k + 2 * ch + 1]) << 8;
    }

    // 主流程用的配置：I2C模式，使能，24位，上升沿
    static const uint8_t kEnable = 0xBF;  // RSVD=1、TDIS=0、VEN=1、HEN=1、DSEL=1、BSEL=1、EDGE=1、PD=1
    void run() {
        wait(1, SC_US);   // pd_n由pd_thread在时刻0写入初值（I2C模式下PD引脚接地）

        // ===== 0. 外部可读信息 =====
        CHECK(dut.get_name() == "tfp410" && dut.get_version() == 0.1);
        CHECK(dut.get_latency() == 20.202 && dut.get_area() == 144.0 && std::fabs(dut.get_power() - 660.0) < 1e-9);
        std::printf("INFO name=%s version=%.1f latency=%.3f ns area=%.1f mm2 power=%.4f mW\n", dut.get_name().c_str(), dut.get_version(),
                    dut.get_latency(), dut.get_area(), dut.get_power());
        CHECK(dut.i2c_address() == addr);
        CHECK(T == sc_time(6734, SC_PS));                       // 1/148.5 MHz取整到1 ps
        CHECK(pipe == (timed ? T * 3.0 : SC_ZERO_TIME));

        // ===== 1. 复位状态与寄存器 =====
        CHECK(dut.i2c_enabled() && dut.powered_down() && !dut.tmds_on());   // PD复位值0：上电后掉电，p.4
        CHECK(std::fabs(dut.power_now_mw() - 3.3 * 0.2) < 1e-9);          // IPD，p.7
        CHECK(msen.read());                                                // MSEL=000：禁用，输出高
        {
            uint8_t ex[256] = {};
            ex[0x00] = 0x4C; ex[0x01] = 0x01; ex[0x02] = 0x10; ex[0x03] = 0x04;   // VEN_ID＝0x014C、DEV_ID＝0x0410
            ex[0x04] = 0x00; ex[0x05] = 0x00; ex[0x06] = 0x14; ex[0x07] = 0x64;    // REV_ID、保留0x641400
            ex[0x08] = 0xBE; ex[0x0A] = 0x80; ex[0x0B] = 0xA5;                     // CTL_1、CTL_3、CFG＝D[23:16]引脚
            ex[0x0C] = 0xA9; ex[0x0D] = 0xD0; ex[0x0E] = 0x97;                     // 保留0x97D0A9
            const Bytes all = rd(0x00, 255);
            for (unsigned a = 0; a < 255; ++a) CHECK(all[a] == ex[a]);
        }
        // 只读：写ID、CFG、H_RES、V_RES无效；CTL_2只有MSEL、TSEL可写
        wr(0x00, {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF});
        CHECK(rd(0x00, 8) == Bytes({0x4C, 0x01, 0x10, 0x04, 0x00, 0x00, 0x14, 0x64}));
        wr(0x0B, {0xFF});
        CHECK(rd1(0x0B) == 0xA5);
        wr(0x3A, {0xFF, 0xFF, 0xFF, 0xFF});
        CHECK(rd(0x3A, 4) == Bytes({0, 0, 0, 0}));
        wr(0x09, {0xFF});
        CHECK(rd1(0x09) == 0x78);               // MSEL=111、TSEL=1可写；VLOW、RSEN、HTPLG只读，MDI写1清除
        wr(0x09, {0x00});
        // 写自增与位宽屏蔽：0x36..0x39 = FF FF FF FF → 高字节只有低3位
        wr(0x36, {0xFF, 0xFF, 0xFF, 0xFF});
        CHECK(rd(0x36, 4) == Bytes({0xFF, 0x07, 0xFF, 0x07}));
        wr(0x36, {0, 0, 0, 0});
        // 读自增并跨寄存器，子地址在报文间保持
        {
            Bytes r1 = rd(0x08, 1);
            Bytes r2(2);
            CHECK(i2c(addr, false, r2) == TLM_OK_RESPONSE);   // 继续读0x09、0x0A
            CHECK(r1[0] == 0xBE && r2[0] == 0x00 && r2[1] == 0x80);
        }
        // 未定义地址写忽略读0
        wr(0x40, {0x55});
        CHECK(rd1(0x40) == 0 && rd1(0x35) == 0);
        // 地址：0x38＋A[3:1]，不符不应答；ISEL低时不应答（见后）
        {
            Bytes x{0x00};
            CHECK(i2c(0x39, true, x) == TLM_ADDRESS_ERROR_RESPONSE && i2c(0x20, true, x) == TLM_ADDRESS_ERROR_RESPONSE);
        }
        // I2C时间：3字节写27个SCL，100 kHz下270 us
        {
            const sc_time t = sc_time_stamp();
            wr(0x35, {0x00});
            CHECK(sc_time_stamp() - t == (timed ? sc_time(27 / 100e3, SC_SEC) : SC_ZERO_TIME));
        }

        // ===== 2. 掉电（PD＝0）：像素被丢弃 =====
        {
            const unsigned long d0 = dut.pixels_dropped();
            const size_t rec0 = partner.rec.size();
            std::vector<uint32_t> v;
            for (unsigned i = 0; i < 6; ++i) v.push_back(elem24(i, i, i, flags(true, false, false)));
            const Burst b = burst(v);
            CHECK(b.st == TLM_GENERIC_ERROR_RESPONSE);
            CHECK(b.ret == b.s0 + T * 5.0);                // 时间照常：最后一个元素被采样时返回
            CHECK(dut.pixels_dropped() - d0 == 6);
            drain();
            CHECK(partner.rec.size() == rec0);
        }

        // ===== 3. 使能：24位单沿，手算向量 =====
        wr(0x08, {kEnable});
        wait(1, SC_NS);
        CHECK(!dut.powered_down() && dut.tmds_on() && dut.is_12bit() == false && dut.latch_rising());
        CHECK(std::fabs(dut.power_now_mw() - 3.3 * 200.0) < 1e-9);      // IIDD，p.7
        std::printf("METRIC power_powerdown_mw %.4f\nMETRIC power_active_mw %.4f\n", 3.3 * 0.2, dut.power_now_mw());
        wait(1, SC_US);
        {
            // 每通道从运行差值0开始：先发一个控制期像素（差值清零），再发数据
            // 蓝（通道0）：0x0F,0x0F；绿（通道1）：0x00×4；红（通道2）：0xFF,0xFF；DVI 1.0算法手算
            //   0x0F: N1＝4、D0＝1 → XOR → q_m＝1_0000_0101，N1q＝2：cnt＝0 → 0x105，cnt＝-4；再来一个：cnt<0且N0q>N1q → 0x3FA，cnt＝+2
            //   0x00: 全XOR得q_m＝1_0000_0000：0x100(cnt-8) → 0x3FF(cnt+2) → 0x100(cnt-6) → 0x3FF(cnt+4)
            //   0xFF: XNOR → q_m＝0_1111_1111：0x200(cnt-8) → 取else分支 0x0FF(cnt-2)
            std::vector<uint32_t> v;
            v.push_back(elem24(0, 0, 0, flags(false, false, false)));
            v.push_back(elem24(0xFF, 0x00, 0x0F, flags(true, false, false)));
            v.push_back(elem24(0xFF, 0x00, 0x0F, flags(true, false, false)));
            v.push_back(elem24(0x00, 0x00, 0x00, flags(true, false, false)));
            v.push_back(elem24(0x00, 0x00, 0x00, flags(true, false, false)));
            const size_t rec0 = partner.rec.size();
            const Burst b = burst(v);
            drain();
            CHECK(b.st == TLM_OK_RESPONSE && partner.rec.size() == rec0 + 1);
            const Partner::Rec& r = partner.rec[rec0];
            CHECK(r.ext.pixels == 5 && r.data.size() == 30);
            CHECK(chr(r, 1, 0) == 0x105 && chr(r, 2, 0) == 0x3FA);
            CHECK(chr(r, 1, 1) == 0x100 && chr(r, 2, 1) == 0x3FF && chr(r, 3, 1) == 0x100 && chr(r, 4, 1) == 0x3FF);
            CHECK(chr(r, 1, 2) == 0x200 && chr(r, 2, 2) == 0x0FF);
            // 其余向量：每个值从差值0（控制期之后）开始
            const unsigned vec_d[] = {0x00, 0xFF, 0x01, 0x80, 0xAA, 0x55, 0x0F};
            const unsigned vec_q[] = {0x100, 0x200, 0x1FF, 0x180, 0x233, 0x133, 0x105};
            std::vector<uint32_t> w;
            for (unsigned k = 0; k < 7; ++k) {
                w.push_back(elem24(0, 0, 0, flags(false, false, false)));
                w.push_back(elem24(vec_d[k], vec_d[k], vec_d[k], flags(true, false, false)));
            }
            const size_t rec1 = partner.rec.size();
            burst(w);
            drain();
            CHECK(partner.rec.size() == rec1 + 1);
            for (unsigned k = 0; k < 7 && partner.rec.size() > rec1; ++k)
                CHECK(chr(partner.rec[rec1], 2 * k + 1, 0) == vec_q[k] && chr(partner.rec[rec1], 2 * k + 1, 1) == vec_q[k] &&
                      chr(partner.rec[rec1], 2 * k + 1, 2) == vec_q[k]);
        }

        // ===== 4. 编码：256个值×随机差值状态，解码往返、参考实现逐字符一致、位数统计 =====
        {
            // 数据序列：每个通道遍历0..255，R、G、B错开，保证各种运行差值；先一个控制期清零
            std::vector<uint32_t> v;
            v.push_back(elem24(0, 0, 0, flags(false, false, false)));
            unsigned lcg = 12345;
            for (unsigned i = 0; i < 1024; ++i) {
                lcg = lcg * 1664525u + 1013904223u;
                const unsigned r = i < 256 ? i : (lcg >> 8 & 0xFF), g = i < 256 ? (255 - i) : (lcg >> 16 & 0xFF), b = i < 256 ? ((i * 7) & 0xFF) : (lcg >> 24);
                v.push_back(elem24(r, g, b, flags(true, false, false)));
            }
            const size_t rec0 = partner.rec.size();
            burst(v);
            drain();
            CHECK(partner.rec.size() == rec0 + 1);
            const Partner::Rec& rr = partner.rec[rec0];
            int cnt[3] = {0, 0, 0}, ones_minus_zeros[3] = {0, 0, 0}, worst = 0;
            unsigned bad_ref = 0, bad_dec = 0, bad_trans = 0;
            for (unsigned i = 1; i < v.size() && rr.data.size() >= 6u * (i + 1); ++i) {
                const unsigned d[3] = {v[i] & 0xFF, v[i] >> 8 & 0xFF, v[i] >> 16 & 0xFF};   // 通道0＝蓝、1＝绿、2＝红
                for (unsigned c = 0; c < 3; ++c) {
                    const unsigned q = chr(rr, i, c);
                    if (q != ref_encode(d[c], cnt[c])) ++bad_ref;
                    if (TFP410::decode_data(uint16_t(q)) != d[c]) ++bad_dec;
                    ones_minus_zeros[c] += int(popc10(q)) - int(10 - popc10(q));
                    // 实际发出的1比0多的个数应等于编码器记录的差值（9→10位算法保证直流平衡），且有界
                    if (ones_minus_zeros[c] != cnt[c]) ++bad_trans;
                    worst = std::max(worst, std::abs(ones_minus_zeros[c]));
                    // 编码后8位部分的跳变数不超过5（跳变最小化）
                    unsigned trans = 0;
                    for (unsigned k = 1; k < 8; ++k) trans += bit(q, k) ^ bit(q, k - 1);
                    if (trans > 4) ++bad_trans;
                }
            }
            CHECK(bad_ref == 0);
            CHECK(bad_dec == 0);
            CHECK(bad_trans == 0);
            CHECK(worst <= 10);
            std::printf("METRIC max_running_disparity %d\n", worst);
        }
        // 静态编码函数与参考实现全组合一致（256个值×差值-8..8）
        {
            unsigned bad = 0;
            for (int c0 = -8; c0 <= 8; ++c0)
                for (unsigned d = 0; d < 256; ++d) {
                    int a = c0, b = c0;
                    if (TFP410::encode_data(uint8_t(d), a) != ref_encode(d, b) || a != b) ++bad;
                }
            CHECK(bad == 0);
        }
        // 控制字符与解码：四个令牌互不相同，且不与任何数据字符相同
        for (unsigned k = 0; k < 4; ++k) CHECK(TFP410::encode_control(k) == kTok[k]);
        {
            bool clash = false;
            for (int c0 = -8; c0 <= 8; ++c0)
                for (unsigned d = 0; d < 256; ++d) {
                    int a = c0;
                    const uint16_t q = TFP410::encode_data(uint8_t(d), a);
                    for (unsigned k = 0; k < 4; ++k) if (q == kTok[k]) clash = true;
                }
            CHECK(!clash);
        }

        // ===== 5. 控制期字符：HSYNC/VSYNC在通道0，CTL1在通道1，CTL2在通道2；HEN、VEN、CTL寄存器 =====
        {
            std::vector<uint32_t> v;
            for (unsigned hv = 0; hv < 4; ++hv) v.push_back(elem24(0x12, 0x34, 0x56, flags(false, hv & 1, hv >> 1)));
            const size_t rec0 = partner.rec.size();
            burst(v);
            drain();
            CHECK(partner.rec.size() == rec0 + 1);
            for (unsigned hv = 0; hv < 4 && partner.rec.size() > rec0; ++hv) {
                // (C1,C0)＝(VSYNC,HSYNC)；CTL寄存器为0：通道1、2为(0,0)＝0x354
                CHECK(chr(partner.rec[rec0], hv, 0) == kTok[hv]);
                CHECK(chr(partner.rec[rec0], hv, 1) == 0x354 && chr(partner.rec[rec0], hv, 2) == 0x354);
            }
            // CTL_3_MODE的CTL[2:1]：通道1(C1,C0)＝(CTL1,0)，通道2(C1,C0)＝(0,CTL2)
            wr(0x0A, {uint8_t(0x80 | 0x02)});               // CTL1＝1
            std::vector<uint32_t> u(1, elem24(0, 0, 0, flags(false, true, false)));
            const size_t rec1 = partner.rec.size();
            burst(u);
            wr(0x0A, {uint8_t(0x80 | 0x04)});               // CTL2＝1
            burst(u);
            wr(0x0A, {uint8_t(0x80 | 0x06)});               // 两者
            burst(u);
            drain();
            CHECK(partner.rec.size() == rec1 + 3);
            if (partner.rec.size() == rec1 + 3) {
                CHECK(chr(partner.rec[rec1], 0, 1) == 0x154 && chr(partner.rec[rec1], 0, 2) == 0x354);
                CHECK(chr(partner.rec[rec1 + 1], 0, 1) == 0x354 && chr(partner.rec[rec1 + 1], 0, 2) == 0x0AB);
                CHECK(chr(partner.rec[rec1 + 2], 0, 1) == 0x154 && chr(partner.rec[rec1 + 2], 0, 2) == 0x0AB);
                CHECK(chr(partner.rec[rec1], 0, 0) == 0x0AB);   // HSYNC＝1
            }
            wr(0x0A, {0x80});
            // I2C模式下元素里的CTL位被忽略（引脚是I2C地址位）
            std::vector<uint32_t> x(1, elem24(0, 0, 0, flags(false, false, false, true, true)));
            const size_t rec2 = partner.rec.size();
            burst(x);
            drain();
            CHECK(partner.rec.size() == rec2 + 1 && chr(partner.rec[rec2], 0, 1) == 0x354 && chr(partner.rec[rec2], 0, 2) == 0x354);
            // HEN＝0、VEN＝0：同步作为固定低发送
            wr(0x08, {uint8_t(kEnable & ~0x30)});
            std::vector<uint32_t> y(1, elem24(0, 0, 0, flags(false, true, true)));
            const size_t rec3 = partner.rec.size();
            burst(y);
            drain();
            CHECK(partner.rec.size() == rec3 + 1 && chr(partner.rec[rec3], 0, 0) == 0x354);
            wr(0x08, {uint8_t(kEnable & ~0x10)});            // 只关HEN，VSYNC仍发
            burst(y);
            drain();
            CHECK(partner.rec.size() == rec3 + 2 && chr(partner.rec[rec3 + 1], 0, 0) == 0x154);
            wr(0x08, {kEnable});
        }

        // ===== 6. 时刻：锁存沿、突发占用时间、字符起点与送出时刻 =====
        {
            // 在锁存沿之间任意时刻调用：第一个元素取其后第一个上升沿；调用恰在沿上则取下一个沿
            for (unsigned trial = 0; trial < 3; ++trial) {
                if (trial == 1) until(sc_time(((sc_time_stamp().value() / T.value()) + 3) * T.value(), false));   // 恰在锁存沿
                if (trial == 2) wait(T * 0.37);
                std::vector<uint32_t> v(8, elem24(0x10, 0x20, 0x30, flags(true, false, false)));
                const size_t rec0 = partner.rec.size();
                const Burst b = burst(v);
                CHECK(b.s0 > b.call);
                CHECK(b.ret == b.s0 + T * 7.0);                                  // 最后一个元素被采样时返回
                drain();
                CHECK(partner.rec.size() == rec0 + 1);
                if (partner.rec.size() == rec0 + 1) {
                    const Partner::Rec& r = partner.rec[rec0];
                    CHECK(r.ext.start == b.s0 + pipe);                             // 锁存沿＋流水线（24位模式无半周期）
                    CHECK(r.ext.pixel_period == T && r.ext.pixels == 8);
                    CHECK(r.t == b.s0 + pipe + T * 8.0);                           // 最后一个字符发完
                }
            }
            std::printf("METRIC pipeline_delay_ns %.3f\n", pipe.to_seconds() * 1e9);
            // 连续两个突发：第二个突发的第一个元素紧接第一个突发最后一个元素之后的锁存沿，运行差值跨突发保持
            const size_t rec0 = partner.rec.size();
            std::vector<uint32_t> a(1, elem24(0, 0, 0, flags(false, false, false)));
            a.push_back(elem24(0x00, 0x00, 0x00, flags(true, false, false)));
            const Burst b1 = burst(a);
            std::vector<uint32_t> c(1, elem24(0x00, 0x00, 0x00, flags(true, false, false)));
            const Burst b2 = burst(c);
            drain();
            CHECK(b2.s0 == b1.ret + T);
            CHECK(partner.rec.size() == rec0 + 2);
            if (partner.rec.size() == rec0 + 2)
                CHECK(chr(partner.rec[rec0], 1, 0) == 0x100 && chr(partner.rec[rec0 + 1], 0, 0) == 0x3FF);   // 差值-8保持，下一个0x00取0x3FF
        }

        // ===== 7. 12位双沿模式（BSEL＝0）与下降沿（EDGE＝0）=====
        for (unsigned mode = 0; mode < 3; ++mode) {
            // mode0：12位上升沿；mode1：12位下降沿；mode2：24位下降沿
            const bool b12 = mode < 2, rise = mode == 0;
            uint8_t c1 = kEnable;
            if (b12) c1 = uint8_t(c1 & ~0x04);
            if (!rise) c1 = uint8_t(c1 & ~0x02);
            wr(0x08, {c1});
            CHECK(dut.is_12bit() == b12 && dut.latch_rising() == rise);
            std::vector<uint32_t> v;
            v.push_back(elem24(0, 0, 0, flags(false, false, false)));
            const unsigned px[][3] = {{0x00, 0x00, 0x00}, {0xFF, 0xFF, 0xFF}, {0xA5, 0x3C, 0x5A}, {0x12, 0x34, 0x56}, {0xF0, 0x0F, 0x81}, {0x80, 0x01, 0xFE}};
            for (auto& p : px)
                v.push_back((b12 ? pack12(p[0], p[1], p[2]) : (p[0] << 16 | p[1] << 8 | p[2])) | flags(true, false, false));
            const size_t rec0 = partner.rec.size();
            const Burst b = burst(v);
            drain();
            CHECK(b.ret == b.s0 + T * 6.0);                  // 7个元素
            CHECK(rise ? (b.s0.value() % T.value() == 0) : (b.s0.value() % T.value() == T.value() / 2));   // 上升沿在周期起点，下降沿在中点
            CHECK(partner.rec.size() == rec0 + 1);
            if (partner.rec.size() == rec0 + 1) {
                const Partner::Rec& r = partner.rec[rec0];
                CHECK(r.ext.start == b.s0 + (b12 ? T * 0.5 : SC_ZERO_TIME) + pipe);   // 12位：第二个锁存沿后像素才完整
                int cnt[3] = {0, 0, 0};
                bool ok = true;
                for (unsigned k = 0; k < 6; ++k) {
                    const unsigned c[3] = {px[k][2], px[k][1], px[k][0]};   // 通道0＝蓝、1＝绿、2＝红
                    for (unsigned ch = 0; ch < 3; ++ch) if (chr(r, k + 1, ch) != ref_encode(c[ch], cnt[ch])) ok = false;
                }
                CHECK(ok);
            }
        }
        wr(0x08, {kEnable});

        // ===== 8. TDIS与掉电寄存器：TMDS禁用时丢弃，功耗仍为IIDD（TDIS）或IPD（PD）=====
        {
            wr(0x08, {uint8_t(kEnable | 0x40)});             // TDIS＝1
            CHECK(!dut.tmds_on() && !dut.powered_down());
            CHECK(std::fabs(dut.power_now_mw() - 3.3 * 200.0) < 1e-9);
            const size_t rec0 = partner.rec.size();
            const Burst b = burst(std::vector<uint32_t>(4, elem24(1, 2, 3, flags(true, false, false))));
            drain();
            CHECK(b.st == TLM_GENERIC_ERROR_RESPONSE && partner.rec.size() == rec0);
            wr(0x08, {kEnable});
            CHECK(dut.tmds_on());
        }
        // 能耗：掉电与工作各100 us
        {
            wr(0x08, {uint8_t(kEnable & ~0x01)});
            const double e0 = dut.energy_nj();
            wait(100, SC_US);
            const double ed = dut.energy_nj() - e0;
            CHECK(timed ? std::fabs(ed - 3.3 * 0.2 * 100e-6 * 1e6) <= 1e-6 * ed : ed == 0.0);
            wr(0x08, {kEnable});
            const double e1 = dut.energy_nj();
            wait(100, SC_US);
            const double ea = dut.energy_nj() - e1;
            CHECK(timed ? std::fabs(ea - 3.3 * 200.0 * 100e-6 * 1e6) <= 1e-6 * ea : ea == 0.0);
            std::printf("METRIC energy_100us_active_nj %.3f\n", ea);
        }

        // ===== 9. DE发生器、H_RES、V_RES =====
        {
            // 帧：每行20个像素，HSYNC在每行第0个像素（宽2，低有效），VSYNC在第0行（宽2行，低有效，与HSYNC同像素）
            // 共8行。DE输入始终为0，DE发生器：DE_DLY＝3、DE_CNT＝5、DE_TOP＝2、DE_LIN＝3
            wr(0x32, {0x03, 0x00, 0x02});                    // DE_DLY[7:0]、DE_CTL(DE_GEN 先不开)、DE_TOP
            wr(0x36, {0x05, 0x00, 0x03, 0x00});              // DE_CNT、DE_LIN
            wr(0x33, {0x40});                                // DE_GEN＝1，HS_POL＝VS_POL＝0（低有效）
            std::vector<uint32_t> v;
            for (unsigned line = 0; line < 8; ++line)
                for (unsigned x = 0; x < 20; ++x) {
                    const bool hs = !(x < 2);                // 低有效：x<2时为低
                    const bool vs = !(line < 2 && true);     // 前2行为低（有效）
                    v.push_back(elem24(0x40 + x, 0x50 + line, 0x60, flags(false, hs, vs)));
                }
            // 第二帧再来一遍，使V_RES有两次VSYNC有效沿可测
            std::vector<uint32_t> two = v;
            two.insert(two.end(), v.begin(), v.end());
            const size_t rec0 = partner.rec.size();
            burst(two);
            drain();
            CHECK(dut.h_res() == 20 && dut.v_res() == 8);
            CHECK(rd(0x3A, 4) == Bytes({20, 0, 8, 0}));
            CHECK(partner.rec.size() == rec0 + 1);
            if (partner.rec.size() == rec0 + 1) {
                const Partner::Rec& r = partner.rec[rec0];
                // 第二帧（第160个像素起）里：行计数＝line（VSYNC有效沿所在行为0），像素计数＝x；DE在line∈[2,5)且x∈[3,8)
                unsigned n_de = 0, bad = 0;
                for (unsigned k = 160; k < 320 && r.data.size() >= 6u * (k + 1); ++k) {
                    const unsigned line = (k - 160) / 20, x = (k - 160) % 20;
                    const bool expect_de = line >= 2 && line < 5 && x >= 3 && x < 8;
                    const unsigned q = chr(r, k, 0);
                    const bool is_ctl = q == kTok[0] || q == kTok[1] || q == kTok[2] || q == kTok[3];
                    if (expect_de) ++n_de;
                    if (is_ctl == expect_de) ++bad;
                }
                CHECK(n_de == 15 && bad == 0);
            }
            // 关闭DE发生器后DE输入起作用：DE输入为1的像素为数据
            wr(0x33, {0x00});
            const size_t rec1 = partner.rec.size();
            std::vector<uint32_t> u;
            u.push_back(elem24(1, 1, 1, flags(true, true, true)));
            u.push_back(elem24(1, 1, 1, flags(false, true, true)));
            burst(u);
            drain();
            CHECK(partner.rec.size() == rec1 + 1 && chr(partner.rec[rec1], 0, 0) != 0x354 && chr(partner.rec[rec1], 1, 0) == kTok[3]);
            // HS_POL、VS_POL＝1（高有效）：H_RES、V_RES按高电平有效沿计
            wr(0x33, {0x30});
            std::vector<uint32_t> w;
            for (unsigned line = 0; line < 4; ++line)
                for (unsigned x = 0; x < 10; ++x) w.push_back(elem24(0, 0, 0, flags(false, x < 2, line < 1)));
            for (unsigned line = 0; line < 4; ++line)
                for (unsigned x = 0; x < 10; ++x) w.push_back(elem24(0, 0, 0, flags(false, x < 2, line < 1)));
            burst(w);
            drain();
            CHECK(dut.h_res() == 10 && dut.v_res() == 4);
            wr(0x33, {0x00});
            wr(0x32, {0x00, 0x00, 0x00});
            wr(0x36, {0, 0, 0, 0});
        }

        // ===== 10. 接收端检测、热插拔与MSEN =====
        {
            // 掉电时RSEN读0（模拟检测需要TMDS输出工作，模型假设）；使能后跟随rx_detect
            rx_detect.write(true);
            wait(1, SC_US);
            CHECK((rd1(0x09) & 0x04) != 0);                  // TMDS使能，RSEN＝1
            wr(0x09, {0x20});                                // MSEL＝010：MSEN输出RSEN
            wait(1, SC_US);
            CHECK(msen.read());
            rx_detect.write(false);
            wait(1, SC_US);
            CHECK(!msen.read() && (rd1(0x09) & 0x04) == 0);
            rx_detect.write(true);
            wait(1, SC_US);
            CHECK(msen.read());
            // MSEL＝011：HTPLG；寄存器HTPLG位跟随引脚
            wr(0x09, {0x30});
            htplg.write(false);
            wait(1, SC_US);
            CHECK(!msen.read() && (rd1(0x09) & 0x02) == 0);
            htplg.write(true);
            wait(1, SC_US);
            CHECK(msen.read() && (rd1(0x09) & 0x02) != 0);
            // MSEL＝001：MDI中断，TSEL＝0监测RSEN：RSEN变化置MDI，写1清除，写0无效
            wr(0x09, {0x11});                                // MSEL＝001并清除此前RSEN变化留下的MDI
            wait(1, SC_US);
            CHECK(!msen.read());                             // 切换MSEL本身不产生中断，MDI＝0
            rx_detect.write(false);
            wait(1, SC_US);
            CHECK(msen.read() && (rd1(0x09) & 0x01));        // MDI＝1，MSEN输出MDI
            wr(0x09, {0x10});                                // 写0无效（MDI位为0）
            CHECK(msen.read());
            wr(0x09, {0x11});                                // 写1清除
            wait(1, SC_US);
            CHECK(!msen.read() && (rd1(0x09) & 0x01) == 0);
            // TSEL＝1监测HTPLG
            wr(0x09, {0x18});
            htplg.write(false);
            wait(1, SC_US);
            CHECK(msen.read());
            wr(0x09, {0x19});
            wait(1, SC_US);
            CHECK(!msen.read());
            // 保留的MSEL值按禁用（高）
            wr(0x09, {0x40});
            wait(1, SC_US);
            CHECK(msen.read());
            wr(0x09, {0x00});
            wait(1, SC_US);
            CHECK(msen.read());
            // VLOW与CFG
            CHECK((rd1(0x09) & 0x80) == 0);                  // VREF接DVDD：高摆幅
            cfg.write(0x5A);
            wait(1, SC_NS);
            CHECK(rd1(0x0B) == 0x5A);
            // 掉电后RSEN读0（接收端仍在）
            rx_detect.write(true);
            wait(1, SC_US);
            CHECK((rd1(0x09) & 0x04) != 0);
            wr(0x08, {uint8_t(kEnable & ~0x01)});
            CHECK((rd1(0x09) & 0x04) == 0);
            wr(0x08, {kEnable});
            rx_detect.write(false);
            htplg.write(false);
        }

        // ===== 11. 去偏斜（DK、DKEN）=====
        {
            wr(0x0A, {0x80});
            CHECK(dut.deskew_ps() == 0);                     // DKEN＝0：默认设置
            wr(0x0A, {0x10 | (0 << 5)});
            CHECK(dut.deskew_ps() == -1400);                 // DK＝0：(0-4)×350
            wr(0x0A, {0x10 | (7 << 5)});
            CHECK(dut.deskew_ps() == 1050);                  // DK＝7：(7-4)×350
            wr(0x0A, {0x10 | (4 << 5)});
            CHECK(dut.deskew_ps() == 0);
            wr(0x0A, {0x80});
        }

        // ===== 12. TMDS接收方拒收：计为丢组 =====
        {
            partner.reject_next = 1;
            const unsigned long l0 = dut.groups_lost(), s0 = dut.groups_sent();
            burst(std::vector<uint32_t>(3, elem24(7, 8, 9, flags(true, false, false))));
            burst(std::vector<uint32_t>(3, elem24(7, 8, 9, flags(true, false, false))));
            drain();
            CHECK(dut.groups_lost() - l0 == 1 && dut.groups_sent() - s0 == 1);
        }

        // ===== 13. ISEL复位：低→高使寄存器回到默认值 =====
        {
            wr(0x32, {0x55});
            wr(0x0A, {0xFE});
            isel.write(false);
            wait(1, SC_US);
            CHECK(!dut.i2c_enabled());
            Bytes x{0x00};
            CHECK(i2c(addr, true, x) == TLM_ADDRESS_ERROR_RESPONSE);            // ISEL低：I2C禁用，不应答
            // ===== 14. ISEL＝0：配置取自json引脚，PD取自pd_n引脚 =====
            // 配置引脚：pin_bsel/pin_edge由run json给出（默认24位上升沿，--pinmode为12位下降沿）；DKEN、DK同
            CHECK(dut.is_12bit() == pin_12bit && dut.latch_rising() == pin_rising);
            CHECK(dut.deskew_ps() == (pinmode ? 700 : 0));    // pinmode：DKEN＝1、DK＝6 → (6-4)×350
            CHECK(dut.powered_down());                        // pd_n为低
            CHECK(std::fabs(dut.power_now_mw() - 3.3 * 0.2) < 1e-9);
            {
                const unsigned long d0 = dut.pixels_dropped();
                burst(std::vector<uint32_t>(3, elem24(1, 2, 3, flags(true, false, false))));
                CHECK(dut.pixels_dropped() - d0 == 3);
            }
            pd_at(sc_time_stamp() + sc_time(1, SC_US), true);
            wait(2, SC_US);
            CHECK(!dut.powered_down() && dut.tmds_on());
            CHECK(std::fabs(dut.power_now_mw() - 3.3 * 200.0) < 1e-9);
            // ISEL＝0：HEN/VEN总发送；CTL取自元素；MSEN＝RSEN（TMDS使能且接收端在）
            rx_detect.write(true);
            wait(1, SC_US);
            CHECK(msen.read());
            rx_detect.write(false);
            wait(1, SC_US);
            CHECK(!msen.read());
            {
                const size_t rec0 = partner.rec.size();
                std::vector<uint32_t> v;
                v.push_back(pin_12bit ? flags(false, true, false, true, true) : flags(false, true, false, true, true));
                v.push_back(elem24(0, 0, 0, flags(false, false, true, false, false)));
                const Burst b = burst(v);
                drain();
                CHECK(partner.rec.size() == rec0 + 1);
                if (partner.rec.size() == rec0 + 1) {
                    const Partner::Rec& r = partner.rec[rec0];
                    CHECK(chr(r, 0, 0) == kTok[1] && chr(r, 0, 1) == kTok[2] && chr(r, 0, 2) == kTok[1]);   // HSYNC、CTL1、CTL2
                    CHECK(chr(r, 1, 0) == kTok[2] && chr(r, 1, 1) == kTok[0] && chr(r, 1, 2) == kTok[0]);   // VSYNC
                    CHECK(b.s0 == first_sample(b.call) && r.ext.start == b.s0 + (pin_12bit ? T * 0.5 : SC_ZERO_TIME) + pipe);
                }
                // 数据：按引脚配置的位宽编码一个像素
                std::vector<uint32_t> w;
                w.push_back(elem24(0, 0, 0, flags(false, false, false)));
                const unsigned R = 0xC3, G = 0x5E, B = 0x91;
                w.push_back((pin_12bit ? pack12(R, G, B) : (R << 16 | G << 8 | B)) | flags(true, false, false));
                const size_t rec1 = partner.rec.size();
                burst(w);
                drain();
                CHECK(partner.rec.size() == rec1 + 1);
                if (partner.rec.size() == rec1 + 1) {
                    int c[3] = {0, 0, 0};
                    CHECK(chr(partner.rec[rec1], 1, 0) == ref_encode(B, c[0]) && chr(partner.rec[rec1], 1, 1) == ref_encode(G, c[1]) &&
                          chr(partner.rec[rec1], 1, 2) == ref_encode(R, c[2]));
                }
            }
            // 突发中途掉电：pd_n在突发第5个与第6个元素之间拉低，已发完的字符保留，其余丢弃
            {
                const size_t rec0 = partner.rec.size();
                const unsigned long dr0 = dut.pixels_dropped(), sn0 = dut.pixels_sent();
                std::vector<uint32_t> v(12, elem24(0x11, 0x22, 0x33, flags(true, false, false)));
                const sc_time call = sc_time_stamp();
                const sc_time s0 = first_sample(call);
                const sc_time t_pd = s0 + T * 5.0 + T * 0.25;          // 元素0..5已采样，之后掉电
                pd_at(t_pd, false);
                const Burst b = burst(v);
                drain();
                CHECK(b.st == TLM_GENERIC_ERROR_RESPONSE);
                CHECK(b.ret == s0 + T * 11.0);
                // 元素0..5编码（6个），掉电在t_pd；起点＝s0＋半周期(12位)＋流水线，已发完的字符数＝floor((t_pd-start)/T)
                const sc_time start = s0 + (pin_12bit ? T * 0.5 : SC_ZERO_TIME) + pipe;
                const unsigned complete = unsigned(std::min<sc_dt::uint64>(6, (t_pd - start).value() / T.value()));
                CHECK(partner.rec.size() == rec0 + (complete > 0 ? 1 : 0));
                if (complete > 0 && partner.rec.size() == rec0 + 1) {
                    CHECK(partner.rec[rec0].ext.pixels == complete && partner.rec[rec0].data.size() == 6u * complete);
                    CHECK(partner.rec[rec0].ext.start == start);
                }
                CHECK(complete == (pinmode ? (timed ? 1u : 4u) : (timed ? 2u : 5u)));   // 手算：见上，12位多半个周期
                CHECK(dut.pixels_sent() - sn0 == complete);
                CHECK(dut.pixels_dropped() - dr0 == 12 - complete);
                CHECK(dut.powered_down());
                std::printf("METRIC midburst_complete_chars %u of 12 (pipeline %s)\n", complete, timed ? "on" : "off");
            }
            pd_at(sc_time_stamp() + sc_time(1, SC_US), true);
            wait(2, SC_US);
            // ISEL回到高：寄存器已复位
            isel.write(true);
            wait(1, SC_US);
            CHECK(dut.i2c_enabled());
            CHECK(rd1(0x08) == 0xBE && rd1(0x32) == 0x00 && rd1(0x0A) == 0x80);
            CHECK(dut.powered_down());                        // PD复位值0：回到掉电（pd_n引脚被忽略）
            CHECK(std::fabs(dut.power_now_mw() - 3.3 * 0.2) < 1e-9);
        }
        std::printf("METRIC groups_sent %lu pixels_sent %lu\n", dut.groups_sent(), dut.pixels_sent());
        sc_stop();
    }
};

int sc_main(int argc, char* argv[]) {
    std::string config_file = "../../json/tfp410.json";
    bool timed = true, pinmode = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) timed = false;
        else if (std::strcmp(argv[i], "--pinmode") == 0) pinmode = true;
        else config_file = argv[i];
    }
    // 在配置副本上改参数；副本写入当前目录（ctest中即构建目录），不改动源码树中的json
    nlohmann::json cfg;
    {
        std::ifstream in(config_file);
        cfg = nlohmann::json::parse(in);
    }
    cfg["timing_enabled"]["value"] = timed;
    if (pinmode) {
        cfg["pin_bsel"]["value"] = false;
        cfg["pin_edge"]["value"] = false;
        cfg["pin_dken"]["value"] = true;
        cfg["pin_dk"]["value"] = 6;
    }
    const std::string run_file = std::string("tfp410_run") + (timed ? "" : "_untimed") + (pinmode ? "_pinmode" : "") + ".json";
    std::ofstream(run_file) << cfg.dump(4);

    Bench bench("bench", run_file, timed, pinmode, !cfg["pin_bsel"]["value"].get<bool>(), cfg["pin_edge"]["value"].get<bool>());
    bench.isel.write(true);    // I2C使能
    bench.htplg.write(false);
    bench.rx_detect.write(false);
    bench.cfg.write(0xA5);
    // pd_n在I2C模式下应接地；由pd_thread在仿真开始时写入初值
    bench.pd_at(SC_ZERO_TIME, false);
    wave::SignalObserver wave_pins("wave_pins"); sc_start();
    std::printf("%s (%s): %d checks, %d failures%s\n", failures ? "FAILED" : "PASSED", timed ? "timed" : "untimed", checks, failures,
                pinmode ? " [pinmode: ISEL=0 pins 12-bit, falling edge, DKEN=1, DK=6]" : "");
    return failures ? 1 : 0;
}
