#include "wave_observer.h"
// SN65DSI83模型测试平台：CSR复位值与读写、PLL锁定与时钟、DSI包ECC/CRC与错误上报、
// 像素包解码与LVDS位映射（24bpp格式1/2、18bpp、24→18、极性、引脚重排）、行时序、同步与VS、欠载、ULPS、EN复位、功耗
// 用法：sn65dsi83 [config.json] [--untimed] [--addr1]
//   --untimed：timing_enabled改为false，器件延迟、I2C总线时间、能耗为0
//   --addr1：ADDR引脚为1，器件地址0x2D（默认0x2C）
// LVDS的位映射用手册图7-4..7-7的符号表（字符串）独立展开，不复用模型代码。
#include "sn65dsi83.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <nlohmann/json.hpp>
#include <vector>

using namespace sc_core;
using namespace tlm;
typedef SN65DSI83::LvdsLineExtension LineExt;

static int failures = 0, checks = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failures; \
    std::printf("FAIL %s:%d %s @%s\n", __FILE__, __LINE__, #cond, sc_time_stamp().to_string().c_str()); } } while (0)

typedef std::vector<uint8_t> Bytes;

// 对端：记录每一条LVDS行（数据、扩展、到达时刻），可拒收接下来的若干行
class Partner : public sc_module {
public:
    tlm_utils::simple_target_socket<Partner> in;
    struct Rec { sc_time t; Bytes data; LineExt ext; };
    std::vector<Rec> rec;       // 全部收到的行
    unsigned reject_next = 0;   // 接下来拒收的行数

    Partner(sc_module_name n) : sc_module(n), in("in") { in.register_b_transport(this, &Partner::b_transport); }

    void b_transport(tlm_generic_payload& t, sc_time&) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", t);
        LineExt* ext = nullptr;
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

// ---- 手册图7-4..7-7的符号表：每条通道7个位置，从左到右＝bit0..bit6 ----
struct Fmt { const char* y[4]; bool six; };  // six：分量按6位给出（18bpp）
static const Fmt kFmt2 = {{"G0 R5 R4 R3 R2 R1 R0", "B1 B0 G5 G4 G3 G2 G1", "DE VS HS B5 B4 B3 B2", "0 B7 B6 G7 G6 R7 R6"}, false};  // 图7-5
static const Fmt kFmt1 = {{"G2 R7 R6 R5 R4 R3 R2", "B3 B2 G7 G6 G5 G4 G3", "DE VS HS B7 B6 B5 B4", "0 B1 B0 G1 G0 R1 R0"}, false};  // 图7-6
static const Fmt k18 = {{"G0 R5 R4 R3 R2 R1 R0", "B1 B0 G5 G4 G3 G2 G1", "DE VS HS B5 B4 B3 B2", "0 0 0 0 0 0 0"}, true};          // 图7-4，A_Y3输出低
static const Fmt k2418 = {{"G2 R7 R6 R5 R4 R3 R2", "B3 B2 G7 G6 G5 G4 G3", "DE VS HS B7 B6 B5 B4", "0 0 0 0 0 0 0"}, false};        // 图7-7

// 把一行符号表按像素值展开成7位符号；de/vs/hs为引脚电平（已含极性）
static uint8_t expand(const char* tab, unsigned r, unsigned g, unsigned b, unsigned de, unsigned vs, unsigned hs) {
    uint8_t v = 0;
    unsigned pos = 0;
    for (const char* p = tab; *p;) {
        while (*p == ' ') ++p;
        unsigned bit = 0;
        if (p[0] == 'D' && p[1] == 'E') { bit = de; p += 2; }
        else if (p[0] == 'V' && p[1] == 'S') { bit = vs; p += 2; }
        else if (p[0] == 'H' && p[1] == 'S') { bit = hs; p += 2; }
        else if (p[0] == '0') { bit = 0; p += 1; }
        else {
            const unsigned c = p[0] == 'R' ? r : (p[0] == 'G' ? g : b);
            bit = (c >> (p[1] - '0')) & 1u;
            p += 2;
        }
        v = uint8_t(v | bit << pos);
        ++pos;
    }
    return v;
}

// 一个像素时钟的5个引脚字节（A_Y0..A_Y3、A_CLK），reverse为CHA_REVERSE_LVDS（p.26）
static void expect_clock(const Fmt& f, uint32_t px, unsigned de, unsigned vs, unsigned hs, bool reverse, uint8_t o[5]) {
    unsigned r = px >> 16 & 0xFF, g = px >> 8 & 0xFF, b = px & 0xFF;
    if (f.six) { r >>= 2; g >>= 2; b >>= 2; }
    uint8_t s[4];
    for (int i = 0; i < 4; ++i) s[i] = expand(f.y[i], r, g, b, de, vs, hs);
    const uint8_t clk = 0x0F;
    if (!reverse) { o[0] = s[0]; o[1] = s[1]; o[2] = s[2]; o[3] = s[3]; o[4] = clk; }
    else { o[0] = s[3]; o[1] = clk; o[2] = s[2]; o[3] = s[0]; o[4] = s[1]; }
}

// 一行主机侧的发送记录，用来推算期望的LVDS行
struct HostLine {
    bool vss = false;            // 同步包类型：VSS或HSS
    sc_time ts;                  // 同步包末尾时刻
    bool has_pix = false;        // 是否发了像素包
    sc_time tp;                  // 第一个像素包末尾时刻
    std::vector<uint32_t> pix;   // 像素，R<<16|G<<8|B
};

class Bench : public sc_module {
public:
    sc_signal<bool> en{"en"}, irq{"irq"};
    SN65DSI83 dut;
    Partner partner;
    tlm_utils::simple_initiator_socket<Bench> dsi_i, i2c_i;
    bool timed;
    uint8_t addr;                  // I2C器件地址
    unsigned cap = 512;            // json中的max_line_clocks（run json里设定）
    sc_time T;                     // 像素时钟周期
    unsigned pipe;                 // 流水线延迟（像素时钟）：定时10，功能0
    sc_time t_pll, t_en;           // 锁定时间、ULPS退出锁定时间

    SC_HAS_PROCESS(Bench);
    Bench(sc_module_name n, const std::string& cfg, bool timed_, uint8_t a)
        : sc_module(n), dut("dut", cfg), partner("partner"), dsi_i("dsi_i"), i2c_i("i2c_i"), timed(timed_), addr(a) {
        dut.en(en);
        dut.irq(irq);
        dut.lvds.bind(partner.in);
        dsi_i.bind(dut.dsi);
        i2c_i.bind(dut.i2c);
        pipe = timed ? 10 : 0;
        t_pll = timed ? sc_time(3, SC_MS) : SC_ZERO_TIME;
        t_en = timed ? sc_time(1, SC_MS) : SC_ZERO_TIME;
        SC_THREAD(run);
    }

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
    void wr(uint8_t reg, std::initializer_list<uint8_t> v) {  // 从reg起连续写
        Bytes b;
        b.push_back(reg);
        for (uint8_t x : v) b.push_back(x);
        CHECK(i2c(addr, true, b) == TLM_OK_RESPONSE);
    }
    Bytes rd(uint8_t reg, unsigned n) {  // 设子地址后连续读n字节
        Bytes b(1, reg);
        CHECK(i2c(addr, true, b) == TLM_OK_RESPONSE);
        Bytes r(n, 0);
        CHECK(i2c(addr, false, r) == TLM_OK_RESPONSE);
        return r;
    }
    unsigned rd1(uint8_t reg) { return rd(reg, 1)[0]; }

    // ---- DSI ----
    tlm_response_status dsi(const Bytes& pkt, unsigned long long address = 0) {
        tlm_generic_payload t;
        sc_time delay = SC_ZERO_TIME;
        Bytes b = pkt;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_address(address);
        t.set_data_ptr(b.data());
        t.set_data_length(unsigned(b.size()));
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        wave::transport(std::string(this->name()) + ".dsi", dsi_i, t, delay);
        return t.get_response_status();
    }
    static Bytes short_pkt(unsigned dt, unsigned vc = 0, unsigned data16 = 0) {
        const uint32_t h = (vc << 6 | dt) | data16 << 8;
        return Bytes{uint8_t(h), uint8_t(h >> 8), uint8_t(h >> 16), SN65DSI83::dsi_ecc(h)};
    }
    static Bytes long_pkt(unsigned dt, const Bytes& payload, unsigned vc = 0) {
        const uint32_t h = (vc << 6 | dt) | uint32_t(payload.size()) << 8;
        Bytes b{uint8_t(h), uint8_t(h >> 8), uint8_t(h >> 16), SN65DSI83::dsi_ecc(h)};
        b.insert(b.end(), payload.begin(), payload.end());
        const uint16_t c = SN65DSI83::dsi_crc(payload.data(), unsigned(payload.size()));
        b.push_back(uint8_t(c));
        b.push_back(uint8_t(c >> 8));
        return b;
    }
    // 像素打包：24bpp R,G,B；18bpp松散（6位分量在bit7:2）；18bpp紧凑（逐位低位先行）。px为8位分量，18bpp取高6位
    static Bytes pack24(const std::vector<uint32_t>& px) {
        Bytes b;
        for (uint32_t p : px) { b.push_back(uint8_t(p >> 16)); b.push_back(uint8_t(p >> 8)); b.push_back(uint8_t(p)); }
        return b;
    }
    static Bytes pack18_loose(const std::vector<uint32_t>& px) {
        Bytes b;
        for (uint32_t p : px) { b.push_back(uint8_t((p >> 16) & 0xFC)); b.push_back(uint8_t((p >> 8) & 0xFC)); b.push_back(uint8_t(p & 0xFC)); }
        return b;
    }
    static Bytes pack18_tight(const std::vector<uint32_t>& px) {
        Bytes b((px.size() * 18 + 7) / 8, 0);
        unsigned pos = 0;
        for (uint32_t p : px) {
            const unsigned c[3] = {(p >> 18) & 0x3F, (p >> 10) & 0x3F, (p >> 2) & 0x3F};  // R、G、B高6位
            for (int k = 0; k < 3; ++k)
                for (unsigned i = 0; i < 6; ++i, ++pos) b[pos >> 3] = uint8_t(b[pos >> 3] | ((c[k] >> i) & 1u) << (pos & 7));
        }
        return b;
    }
    Bytes pix_pkt(unsigned dt, const std::vector<uint32_t>& px, unsigned vc = 0) {
        return long_pkt(dt, dt == 0x3E ? pack24(px) : (dt == 0x2E ? pack18_loose(px) : pack18_tight(px)), vc);
    }

    // ---- 初始化与锁定 ----
    // 手册p.16 Table 7-2与p.34示例：DSI时钟500 MHz÷6＝83.33 MHz，LVDS范围62.5–87.5，4条通道
    void csr_setup(uint8_t fmt, unsigned len, unsigned hsw, unsigned vsw, unsigned sd) {
        wr(0x0A, {0x05, 0x28});            // 0x0A: LVDS_CLK_RANGE=010、HS_CLK_SRC=1；0x0B: 分频=6
        wr(0x10, {0x20});                  // 4条DSI通道
        wr(0x12, {0x64});                  // 500 MHz
        wr(0x18, {fmt});
        wr(0x20, {uint8_t(len), uint8_t(len >> 8)});
        wr(0x28, {uint8_t(sd), uint8_t(sd >> 8)});
        wr(0x2C, {uint8_t(hsw), uint8_t(hsw >> 8)});
        wr(0x30, {uint8_t(vsw), uint8_t(vsw >> 8)});
    }
    // PLL_EN置位并等待锁定；返回写入完成（ACK）时刻
    sc_time lock_pll() {
        wr(0x0D, {0x01});
        const sc_time t = sc_time_stamp();
        until(t + t_pll + sc_time(2, SC_PS));
        CHECK(dut.locked());
        return t;
    }

    // ---- 视频帧：主机发送与期望 ----
    // 一帧：第0行VSS，其余HSS；pix[i]非空则该行在同步包后gap发像素包（类型dt）；最后一行必须无像素，作为收尾（超长截断为cap）
    std::vector<HostLine> send_frame(const std::vector<std::vector<uint32_t>>& pix, unsigned period_clocks, unsigned dt, sc_time gap) {
        std::vector<HostLine> hl;
        const sc_time t0 = sc_time_stamp() + sc_time(1, SC_US);
        for (size_t i = 0; i < pix.size(); ++i) {
            until(t0 + T * double(period_clocks) * double(i));
            HostLine h;
            h.vss = (i == 0);
            CHECK(dsi(short_pkt(i == 0 ? 0x01 : 0x21)) == TLM_OK_RESPONSE);
            h.ts = sc_time_stamp();
            if (!pix[i].empty()) {
                until(h.ts + gap);
                CHECK(dsi(pix_pkt(dt, pix[i])) == TLM_OK_RESPONSE);
                h.has_pix = true;
                h.tp = sc_time_stamp();
                h.pix = pix[i];
            }
            hl.push_back(h);
        }
        flush();  // 等收尾行被截断送出
        return hl;
    }

    // 核对一帧的LVDS输出。rec0为本帧第一条记录在partner.rec中的下标。
    // 期望的起点、行长、DE位置按手册p.27（同步延迟）与模型假设（行边界落在像素时钟栅格上）推算。
    void check_frame(const std::vector<HostLine>& hl, size_t rec0, const Fmt& f, uint8_t fmt_reg, bool reverse, unsigned len,
                     unsigned hsw, unsigned vsw, unsigned sd, unsigned frame_no) {
        CHECK(partner.rec.size() - rec0 == hl.size());
        const bool de_neg = fmt_reg & 0x80, hs_neg = fmt_reg & 0x40, vs_neg = fmt_reg & 0x20;
        sc_time start = hl[0].ts + T * double(sd + pipe);
        for (size_t i = 0; i < hl.size() && rec0 + i < partner.rec.size(); ++i) {
            const Partner::Rec& r = partner.rec[rec0 + i];
            const sc_time raw_next = i + 1 < hl.size() ? hl[i + 1].ts + T * double(sd + pipe) : SC_ZERO_TIME;
            unsigned n = cap;
            if (i + 1 < hl.size()) n = unsigned((raw_next - start + T * 0.5).value() / T.value());
            const sc_time due = start + T * double(n);
            CHECK(r.ext.start == start);
            CHECK(r.ext.clocks == n && r.data.size() == 5u * n);
            CHECK(r.t == due);                                    // 行末送出
            CHECK(r.ext.pixel_period == T);
            CHECK(r.ext.frame_index == frame_no && r.ext.line_index == i);
            const bool vs = i < vsw;
            CHECK(r.ext.vs == vs);
            CHECK(r.ext.hs_clocks == std::min(hsw, n));
            unsigned de0 = 0, den = 0;
            if (hl[i].has_pix) {
                const sc_dt::uint64 avail = (hl[i].tp + T * double(pipe)).value();
                de0 = avail > start.value() ? unsigned((avail - start.value() + T.value() - 1) / T.value()) : 0u;
                den = std::min(len, n - de0);
            }
            CHECK(r.ext.de_start == (den ? de0 : 0) && r.ext.de_clocks == den);
            CHECK(r.ext.underrun == 0);
            // 逐时钟符号
            bool all = true;
            for (unsigned k = 0; k < n; ++k) {
                const bool de = den > 0 && k >= de0 && k < de0 + den;
                const uint32_t px = de ? hl[i].pix[k - de0] : 0u;
                uint8_t o[5];
                expect_clock(f, px, unsigned(de) ^ unsigned(de_neg), unsigned(vs) ^ unsigned(vs_neg), unsigned(k < r.ext.hs_clocks) ^ unsigned(hs_neg),
                             reverse, o);
                if (std::memcmp(o, &r.data[5 * k], 5) != 0) all = false;
            }
            CHECK(all);
            start = due;
        }
    }

    static std::vector<uint32_t> ramp(unsigned n, unsigned mul = 1) {  // 覆盖各分量全部取值的像素序列
        std::vector<uint32_t> v;
        for (unsigned i = 0; i < n; ++i) {
            const unsigned r = (i * mul) & 0xFF, g = (255 - i * mul) & 0xFF, b = ((i * mul) ^ 0xA5) & 0xFF;
            v.push_back(r << 16 | g << 8 | b);
        }
        return v;
    }
    static std::vector<uint32_t> six_bit(const std::vector<uint32_t>& v) {  // 取高6位，低2位清零（18bpp数据的8位表示）
        std::vector<uint32_t> o;
        for (uint32_t p : v) o.push_back(p & 0xFCFCFC);
        return o;
    }

    // 一个变体：发一帧、核对
    //   格式寄存器fmt、引脚重排rev、DSI数据类型dt、期望符号表f；像素由px给出（行长L）
    void variant(uint8_t fmt, bool rev, unsigned dt, const Fmt& f, const std::vector<uint32_t>& px, unsigned period) {
        const unsigned L = unsigned(px.size());
        wr(0x18, {fmt});
        wr(0x1A, {uint8_t(rev ? 0x22 : 0x02)});
        wr(0x20, {uint8_t(L), uint8_t(L >> 8)});
        const size_t rec0 = partner.rec.size();
        std::vector<std::vector<uint32_t>> lines = {{}, px, {}};
        const std::vector<HostLine> hl = send_frame(lines, period, dt, sc_time(400, SC_NS));
        check_frame(hl, rec0, f, fmt, rev, L, 4, 2, 32, dut.frames());
    }

    // 等当前行被截断送出：同步延迟＋流水线＋max_line_clocks个像素时钟再加余量
    void flush() { wait(T * double(cap + 32 + pipe + 8)); }

    // 发一个包，返回完成后的0xE5状态位；发送前先用W1C清零状态
    unsigned inject(Bytes pkt) {
        wr(0xE5, {0xFF});
        CHECK(dsi(pkt) == TLM_OK_RESPONSE);
        return rd1(0xE5);
    }

    void run() {
        // ===== 0. 关断状态（EN低）=====
        wait(1, SC_US);
        CHECK(dut.get_name() == "sn65dsi83" && dut.get_version() == 0.1);
        CHECK(dut.get_latency() == 504.0 && dut.get_area() == 25.0 && std::fabs(dut.get_power() - 138.6) < 1e-9);
        std::printf("INFO name=%s version=%.1f latency=%.3f ns area=%.1f mm2 power=%.4f mW\n", dut.get_name().c_str(), dut.get_version(),
                    dut.get_latency(), dut.get_area(), dut.get_power());
        CHECK(dut.i2c_address() == addr);
        CHECK(!dut.running() && !dut.locked() && !irq.read());
        CHECK(std::fabs(dut.power_now_mw() - 1.8 * 0.04) < 1e-12);  // IRST，p.7
        Bytes b{0x00};
        CHECK(i2c(addr, true, b) == TLM_ADDRESS_ERROR_RESPONSE);     // EN低不应答，p.15
        CHECK(dsi(short_pkt(0x21)) == TLM_GENERIC_ERROR_RESPONSE);  // DSI输入被禁用
        CHECK(dsi(Bytes(), 1) == TLM_GENERIC_ERROR_RESPONSE);
        const double p_shut = dut.power_now_mw();
        // 关断期间100 us的能耗
        const double e0 = dut.energy_nj();
        wait(100, SC_US);
        const double e_shut = dut.energy_nj() - e0;
        CHECK(timed ? std::fabs(e_shut - p_shut * 100e-6 * 1e6) <= 1e-6 * e_shut : e_shut == 0.0);

        en.write(true);
        wait(1, SC_US);
        CHECK(std::fabs(dut.power_now_mw() - 1.8 * 77.0) < 1e-9);   // ICC，p.7
        std::printf("METRIC power_shutdown_mw %.4f\nMETRIC power_active_mw %.4f\n", p_shut, dut.power_now_mw());

        // ===== 1. CSR复位值与读写 =====
        // 复位值表：ID、PLL/时钟、DSI、LVDS、视频、IRQ（p.24–29）
        uint8_t expect[256] = {};
        const uint8_t id[9] = {0x35, 0x38, 0x49, 0x53, 0x44, 0x20, 0x20, 0x20, 0x01};  // 地址0x08..0x00＝01 20 20 20 44 53 49 38 35
        for (int i = 0; i < 9; ++i) expect[i] = id[i];
        expect[0x0A] = 0x0A; expect[0x10] = 0x38; expect[0x18] = 0x70; expect[0x19] = 0x04; expect[0x1A] = 0x02; expect[0xE5] = 0x01;
        {
            Bytes all = rd(0x00, 256);
            for (unsigned a = 0; a < 256; ++a) CHECK(all[a] == expect[a]);
        }
        // 只读与W/O：写ID无效，0x09读回0，PLL状态位不可写
        wr(0x00, {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF});
        CHECK(rd(0x00, 9) == Bytes(id, id + 9));
        CHECK(rd1(0x09) == 0);
        wr(0x0A, {0xFF});
        CHECK(rd1(0x0A) == 0x0F);                // bit7只读为0，bits6:4无寄存器位
        wr(0x0A, {0x0A});
        // 写自增、位宽屏蔽：0x20..0x21 = AA, FF -> 0x21只有低4位
        wr(0x20, {0xAA, 0xFF});
        CHECK(rd(0x20, 2) == Bytes({0xAA, 0x0F}));
        wr(0x20, {0x00, 0x00});
        wr(0x2C, {0x55, 0xFF});
        CHECK(rd(0x2C, 2) == Bytes({0x55, 0x03}));  // 脉宽高位只有2位
        wr(0x2C, {0x00, 0x00});
        wr(0x3C, {0x00});
        // 读自增并跨寄存器；子地址在报文间保持
        {
            Bytes r1 = rd(0x10, 1);
            Bytes r2(2);
            CHECK(i2c(addr, false, r2) == TLM_OK_RESPONSE);  // 继续读0x11、0x12
            CHECK(r1[0] == 0x38 && r2[0] == 0x00 && r2[1] == 0x00);
        }
        // 未定义地址：写忽略、读0
        wr(0x0C, {0x55});
        CHECK(rd1(0x0C) == 0);
        wr(0x07, {0x55});
        CHECK(rd1(0x07) == 0x20);
        // W1C：0xE5写1清零，写0不变；bit1无定义
        wr(0xE5, {0x00});
        CHECK(rd1(0xE5) == 0x01);
        wr(0xE5, {0x02});
        CHECK(rd1(0xE5) == 0x01);
        wr(0xE5, {0x01});
        CHECK(rd1(0xE5) == 0x00);
        // 地址不匹配（0x2C/0x2D互换）不应答
        {
            Bytes x{0x00};
            CHECK(i2c(uint8_t(addr ^ 1), true, x) == TLM_ADDRESS_ERROR_RESPONSE);
            CHECK(i2c(0x20, true, x) == TLM_ADDRESS_ERROR_RESPONSE);
        }
        // I2C时间：3字节写＝27个SCL，400 kHz下67.5 us（p.8、p.23）
        {
            const sc_time t = sc_time_stamp();
            wr(0x20, {0x00});
            CHECK(sc_time_stamp() - t == (timed ? sc_time(27 / 400e3, SC_SEC) : SC_ZERO_TIME));
        }

        // ===== 2. ECC、CRC向量 =====
        // 公开已知包头：VSS 01 00 00 07、HSS 21 00 00 12、HSE 31 00 00 01、VSE 11 00 00 14、DCS 05 11 00 36、05 29 00 1C
        CHECK(SN65DSI83::dsi_ecc(0x000001) == 0x07 && SN65DSI83::dsi_ecc(0x000021) == 0x12);
        CHECK(SN65DSI83::dsi_ecc(0x000031) == 0x01 && SN65DSI83::dsi_ecc(0x000011) == 0x14);
        CHECK(SN65DSI83::dsi_ecc(0x001105) == 0x36 && SN65DSI83::dsi_ecc(0x002905) == 0x1C);
        // CRC-16/MCRF4XX检验值与空负载
        const uint8_t chk[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
        CHECK(SN65DSI83::dsi_crc(chk, 9) == 0x6F91);
        CHECK(SN65DSI83::dsi_crc(chk, 0) == 0xFFFF);
        // 24个包头位的校验子互不相同、非0、非单比特（Hamming码单纠错双检错的前提）；单比特错的位置可逆
        {
            bool distinct = true;
            for (unsigned i = 0; i < 24; ++i) {
                const uint8_t s = uint8_t(SN65DSI83::dsi_ecc(1u << i));
                if (s == 0 || (s & (s - 1)) == 0) distinct = false;
                if (SN65DSI83::dsi_ecc_error_bit(s) != int(i)) distinct = false;
            }
            CHECK(distinct);
        }
        // 包的构造与手册同步包格式一致
        CHECK(short_pkt(0x01) == Bytes({0x01, 0x00, 0x00, 0x07}));
        CHECK(short_pkt(0x21) == Bytes({0x21, 0x00, 0x00, 0x12}));

        // ===== 3. PLL：配置检查、锁定时间、时钟周期 =====
        // 3a. 锁定前DSI同步包为意外包：SYNCH_ERR，包被丢弃（p.30注）
        csr_setup(0x78, 16, 4, 2, 32);
        CHECK(dut.dsi_lanes() == 4);
        CHECK(dut.packet_time(4) == sc_time(8, SC_NS));        // 4字节/4通道＝1字节×8 ns
        CHECK(dsi(short_pkt(0x21)) == TLM_OK_RESPONSE);
        CHECK(dut.packets_dropped() == 1 && (rd1(0xE5) & 0x80));
        wr(0xE5, {0xFF});
        // 3b. LVDS_CLK_RANGE与时钟不符：不锁定（模型假设），PLL_EN状态仍为1
        wr(0x0A, {0x0B});                       // range=101（137.5–154），实际83.3 MHz
        wr(0x0D, {0x01});
        wait(10, SC_MS);
        CHECK(dut.pll_enabled() && !dut.locked() && (rd1(0x0A) & 0x80) == 0);
        wr(0x0D, {0x00});
        // 3c. DSI_CLK_RANGE与DSI时钟不符：不锁定
        wr(0x0A, {0x05});
        wr(0x12, {0x63});
        wr(0x0D, {0x01});
        wait(10, SC_MS);
        CHECK(dut.pll_enabled() && !dut.locked());
        wr(0x0D, {0x00});
        // 3d. DSI分频保留值（25）：不锁定
        wr(0x12, {0x64});
        wr(0x0B, {0xC8});
        wr(0x0D, {0x01});
        wait(10, SC_MS);
        CHECK(!dut.locked());
        wr(0x0D, {0x00});
        wr(0x0B, {0x28});
        // 3e. 正确配置：锁定时间恰为3 ms（功能运行为0），像素周期＝1/83.33 MHz＝12000 ps
        wr(0xE5, {0xFF});
        wr(0x0D, {0x01});
        const sc_time t_en_w = sc_time_stamp();
        CHECK(dut.pll_enabled() && !dut.running());
        if (timed) {
            until(t_en_w + t_pll - sc_time(1, SC_PS));
            CHECK(!dut.locked() && (dut.reg(0x0A) & 0x80) == 0);   // 锁定前状态位为0
        }
        until(t_en_w + t_pll + sc_time(2, SC_PS));
        CHECK(dut.locked() && (dut.reg(0x0A) & 0x80) != 0 && (rd1(0x0A) & 0x80) != 0);
        CHECK(dut.pixel_period() == sc_time(12000, SC_PS));
        T = dut.pixel_period();
        std::printf("METRIC pixel_period_ps %llu\n", (unsigned long long)T.value());
        // 3f. 精确的锁定时刻：断开再使能，在t±1 ps核对
        wr(0x0D, {0x00});
        CHECK(!dut.locked() && (rd1(0xE5) & 0x01));  // 锁定→失锁置PLL_UNLOCK（p.29）
        wr(0xE5, {0xFF});
        wr(0x0D, {0x01});
        {
            const sc_time t = sc_time_stamp();
            if (timed) {
                until(t + t_pll - sc_time(1, SC_PS));
                CHECK(!dut.locked());
            }
            until(t + t_pll + sc_time(1, SC_PS));
            CHECK(dut.locked());
        }
        // 3g. PLL使能时改0x0A：警告，时钟不变
        sc_report_handler::set_actions("sn65dsi83/pll_csr", SC_WARNING, SC_DO_NOTHING);
        const int w0 = sc_report_handler::get_count("sn65dsi83/pll_csr");
        wr(0x0A, {0x0B});
        CHECK(sc_report_handler::get_count("sn65dsi83/pll_csr") == w0 + 1);
        CHECK(dut.pixel_period() == sc_time(12000, SC_PS) && dut.locked());
        wr(0x0A, {0x05});

        // ===== 4. IRQ引脚 =====
        // 复位时PLL_UNLOCK状态位为1（上面已清），重新置位后：IRQ_EN与PLL_UNLOCK_EN都为1才有IRQ
        wr(0xE5, {0xFF});
        wait(1, SC_NS);
        CHECK(!irq.read());
        wr(0x0D, {0x00});                       // 失锁→PLL_UNLOCK置位
        wait(1, SC_NS);
        CHECK(rd1(0xE5) == 0x01 && !irq.read());  // 未使能
        wr(0xE1, {0x01});
        wait(1, SC_NS);
        CHECK(!irq.read());                     // IRQ_EN仍为0
        wr(0xE0, {0x01});
        wait(1, SC_NS);
        CHECK(irq.read());                      // 状态与使能都为1
        wr(0xE5, {0x01});
        wait(1, SC_NS);
        CHECK(!irq.read());                     // W1C清除后撤销
        wr(0xE0, {0x00});
        wr(0xE1, {0x00});
        // 重新使能并锁定
        const sc_time t_lock = lock_pll();
        (void)t_lock;

        // ===== 5. 视频通路：同步包、VS、行时序 =====
        // SOFT_RESET前通路不运行（p.16 Init seq 7）；之后运行
        CHECK(!dut.running());
        sc_report_handler::set_actions("sn65dsi83/sync_delay", SC_WARNING, SC_DO_NOTHING);
        const int wsd = sc_report_handler::get_count("sn65dsi83/sync_delay");
        wr(0x28, {0x10, 0x00});                 // 同步延迟16 < 32
        wr(0x09, {0x01});
        CHECK(sc_report_handler::get_count("sn65dsi83/sync_delay") == wsd + 1);
        CHECK(dut.running() && rd1(0x09) == 0);
        wr(0x28, {0x20, 0x00});                 // 恢复32
        wr(0x09, {0x01});
        CHECK(sc_report_handler::get_count("sn65dsi83/sync_delay") == wsd + 1);

        // 5a. 第一帧：6行，VSS行和第1行VS有效，第2..4行带16像素
        {
            const size_t rec0 = partner.rec.size();
            const std::vector<uint32_t> px = ramp(16, 16);
            std::vector<std::vector<uint32_t>> lines = {{}, {}, px, px, px, {}};
            const unsigned frames0 = unsigned(dut.frames());
            const std::vector<HostLine> hl = send_frame(lines, 60, 0x3E, sc_time(400, SC_NS));
            CHECK(dut.frames() == frames0 + 1);
            check_frame(hl, rec0, kFmt2, 0x78, false, 16, 4, 2, 32, dut.frames());
            // 与手册公式独立的硬编码核对：HS起点＝同步包末尾＋(32＋流水线)×12 ns；行长60；DE起点11（定时与功能运行相同）
            if (partner.rec.size() >= rec0 + 5) {
                const Partner::Rec& r = partner.rec[rec0 + 2];
                CHECK(r.ext.start == hl[2].ts + sc_time((32 + pipe) * 12, SC_NS));
                CHECK(r.ext.clocks == 60 && r.ext.hs_clocks == 4 && r.ext.de_start == 11 && r.ext.de_clocks == 16);
                CHECK(r.t == r.ext.start + sc_time(720, SC_NS));
                CHECK(partner.rec[rec0].ext.vs && partner.rec[rec0 + 1].ext.vs && !partner.rec[rec0 + 2].ext.vs);
                CHECK(partner.rec[rec0 + 5].ext.clocks == cap);
                std::printf("METRIC line_latency_ns %.3f\n", (r.ext.start - hl[2].ts).to_seconds() * 1e9);
            }
            CHECK(dut.lines_overlong() == 1 && dut.lines_sent() == partner.rec.size());
        }
        // 5b. 像素在HS起点之前就绪：DE起点钳到0（像素在行缓冲中等待）
        {
            const size_t rec0 = partner.rec.size();
            const std::vector<uint32_t> px = ramp(16, 16);
            std::vector<std::vector<uint32_t>> lines = {{}, px, {}};
            const std::vector<HostLine> hl = send_frame(lines, 60, 0x3E, sc_time(100, SC_NS));
            check_frame(hl, rec0, kFmt2, 0x78, false, 16, 4, 2, 32, dut.frames());
            CHECK(partner.rec.size() - rec0 == 3 && partner.rec[rec0 + 1].ext.de_start == 0);
        }

        // 5c. 行边界落在像素时钟栅格上：行间隔730 ns＝60.83个时钟，四舍五入为61；随后725 ns接栅格，剩723 ns＝60.25个时钟，取60
        {
            flush();
            const size_t rec0 = partner.rec.size();
            const sc_time t0 = sc_time_stamp() + sc_time(1, SC_US);
            until(t0);
            CHECK(dsi(short_pkt(0x01)) == TLM_OK_RESPONSE);
            until(t0 + sc_time(730, SC_NS));
            CHECK(dsi(short_pkt(0x21)) == TLM_OK_RESPONSE);
            until(t0 + sc_time(1455, SC_NS));
            CHECK(dsi(short_pkt(0x21)) == TLM_OK_RESPONSE);
            flush();
            CHECK(partner.rec.size() - rec0 == 3);
            if (partner.rec.size() - rec0 == 3) {
                const Partner::Rec& a0 = partner.rec[rec0];
                const Partner::Rec& a1 = partner.rec[rec0 + 1];
                CHECK(a0.ext.clocks == 61 && a1.ext.clocks == 60);
                CHECK(a1.ext.start == a0.ext.start + T * 61.0 && a0.t == a1.ext.start);   // 栅格：起点相差整数个时钟
            }
        }

        // ===== 6. LVDS位映射（逐项，覆盖各分量全部取值）=====
        // 每个变体：帧内第1行256像素（24bpp）或64像素（18bpp），行长400个时钟
        wr(0x2C, {0x04, 0x00});
        {
            const std::vector<uint32_t> full = ramp(256);                // R递增，G递减，B=R^0xA5：每个分量取遍0..255
            const std::vector<uint32_t> six = six_bit(ramp(64, 4));      // 6位分量取遍0..63
            variant(0x78, false, 0x3E, kFmt2, full, 400);                // 24bpp格式2（VESA/SPWG，默认），图7-5
            variant(0x7A, false, 0x3E, kFmt1, full, 400);                // 24bpp格式1（JEIDA），图7-6
            variant(0x70, false, 0x3E, k18, full, 400);                  // 24bpp数据→18bpp，FORMAT1=0
            variant(0x72, false, 0x3E, k2418, full, 400);                // 24bpp数据→18bpp，FORMAT1=1，图7-7
            variant(0x70, false, 0x1E, k18, six, 400);                   // 18bpp紧凑包，图7-4、7-10
            variant(0x70, false, 0x2E, k18, six, 400);                   // 18bpp松散包，图7-9
            variant(0x78, false, 0x1E, kFmt2, six, 400);                 // 18bpp数据按24bpp格式2输出（低2位为0）
            variant(0x98, false, 0x3E, kFmt2, full, 400);                // 极性：DE负、HS正、VS正，p.25
            variant(0x78, true, 0x3E, kFmt2, full, 400);                 // CHA_REVERSE_LVDS，p.26
            variant(0x7A, true, 0x3E, kFmt1, full, 400);
            variant(0x5A, false, 0x3E, kFmt1, full, 400);                // DE正、HS负、VS正
        }
        wr(0x1A, {0x02});
        wr(0x18, {0x78});

        // ===== 7. 像素包：虚拟通道忽略、多包行、欠载、溢出 =====
        {
            // 7a. 虚拟通道2的同步包与像素包照常处理（p.22）
            wr(0x20, {0x10, 0x00});
            const size_t rec0 = partner.rec.size();
            const unsigned f0 = unsigned(dut.frames());
            CHECK(dsi(short_pkt(0x01, 2)) == TLM_OK_RESPONSE);
            CHECK(dut.frames() == f0 + 1);
            CHECK(dsi(short_pkt(0x21, 3)) == TLM_OK_RESPONSE);
            const sc_time ts = sc_time_stamp();
            wait(300, SC_NS);
            CHECK(dsi(pix_pkt(0x3E, ramp(16), 1)) == TLM_OK_RESPONSE);
            flush();
            CHECK(partner.rec.size() - rec0 == 2 && partner.rec[rec0 + 1].ext.de_clocks == 16);
            (void)ts;
        }
        {
            // 7b. 两个像素包拼一行（4条通道，每包8像素），第二包及时到达：不欠载；晚到：欠载像素输出零
            for (int late = 0; late < 2; ++late) {
                const size_t rec0 = partner.rec.size();
                CHECK(dsi(short_pkt(0x01)) == TLM_OK_RESPONSE);
                const sc_time ts = sc_time_stamp();
                wait(400, SC_NS);
                const std::vector<uint32_t> p1 = ramp(8, 7), p2 = ramp(8, 11);
                CHECK(dsi(pix_pkt(0x3E, p1)) == TLM_OK_RESPONSE);
                const sc_time tp1 = sc_time_stamp();
                if (late) wait(300, SC_NS);
                CHECK(dsi(pix_pkt(0x3E, p2)) == TLM_OK_RESPONSE);
                const sc_time tp2 = sc_time_stamp();
                flush();
                CHECK(partner.rec.size() - rec0 == 1);
                const Partner::Rec& r = partner.rec[rec0];
                const sc_dt::uint64 start = (ts + T * double(32 + pipe)).value();
                const unsigned de0 = unsigned(((tp1 + T * double(pipe)).value() - start + T.value() - 1) / T.value());
                CHECK(r.ext.de_start == de0 && r.ext.de_clocks == 16);
                // 期望：第j个像素在时钟de0+j输出，若其包末尾＋流水线晚于该时钟起点则为零
                unsigned under = 0;
                bool all = true;
                for (unsigned j = 0; j < 16; ++j) {
                    const bool second = j >= 8;
                    const sc_dt::uint64 avail = ((second ? tp2 : tp1) + T * double(pipe)).value();
                    const bool ok = avail <= start + T.value() * (de0 + j);
                    if (!ok) ++under;
                    const uint32_t px = ok ? (second ? p2[j - 8] : p1[j]) : 0u;
                    uint8_t o[5];
                    expect_clock(kFmt2, px, 1, 0, 1, false, o);  // 引脚电平：DE高；本行是VSS行，VS有效（负极性为0）；DE期间HS无效（负极性为1）
                    if (std::memcmp(o, &r.data[5 * (de0 + j)], 5) != 0) all = false;
                }
                CHECK(all);
                CHECK(r.ext.underrun == under);
                CHECK(late ? under > 0 : under == 0);
                std::printf("METRIC underrun_pixels_%s %u\n", late ? "late" : "ontime", under);
            }
        }
        {
            // 7c. 溢出：24个像素进16像素的行，多出的8个被丢弃；行长为0时全部丢弃
            const size_t rec0 = partner.rec.size();
            const unsigned long d0 = dut.pixels_discarded();
            wr(0x20, {0x00, 0x00});             // 行长0：DE一直无效（I2C写在发包之前，否则行已被截断）
            CHECK(dsi(short_pkt(0x01)) == TLM_OK_RESPONSE);
            wait(400, SC_NS);
            CHECK(dsi(pix_pkt(0x3E, ramp(24))) == TLM_OK_RESPONSE);
            flush();
            CHECK(partner.rec.size() - rec0 == 1 && partner.rec[rec0].ext.de_clocks == 0);
            CHECK(dut.pixels_discarded() - d0 == 24);
            wr(0x20, {0x10, 0x00});
            const size_t rec1 = partner.rec.size();
            const unsigned long d1 = dut.pixels_discarded();
            CHECK(dsi(short_pkt(0x01)) == TLM_OK_RESPONSE);
            wait(400, SC_NS);
            CHECK(dsi(pix_pkt(0x3E, ramp(24))) == TLM_OK_RESPONSE);
            flush();
            CHECK(partner.rec.size() - rec1 == 1 && partner.rec[rec1].ext.de_clocks == 16);
            CHECK(dut.pixels_discarded() - d1 == 8);
            // 7d. 同步包之前的像素：无所属行，丢弃（上一行已被截断关闭）
            const unsigned long d2 = dut.pixels_discarded();
            CHECK(dsi(pix_pkt(0x3E, ramp(5))) == TLM_OK_RESPONSE);
            CHECK(dut.pixels_discarded() - d2 == 5);
        }
        {
            // 7e. VS行数：VSYNC_PULSE_WIDTH=0 时VS不出现；=3 时VSS行起共3行（p.21）
            for (unsigned vsw : {0u, 3u}) {
                wr(0x30, {uint8_t(vsw), 0x00});
                const size_t rec0 = partner.rec.size();
                std::vector<std::vector<uint32_t>> lines = {{}, {}, {}, {}, {}, {}};
                const std::vector<HostLine> hl = send_frame(lines, 60, 0x3E, sc_time(400, SC_NS));
                CHECK(partner.rec.size() - rec0 == 6);
                for (unsigned i = 0; i < 6 && rec0 + i < partner.rec.size(); ++i) CHECK(partner.rec[rec0 + i].ext.vs == (i < vsw));
            }
            wr(0x30, {0x02, 0x00});
        }
        {
            // 7f. 行长超过max_line_clocks：按cap截断，之后不再有记录，直到下一同步包
            const size_t rec0 = partner.rec.size();
            const unsigned long ov0 = dut.lines_overlong();
            const sc_time t0 = sc_time_stamp();
            CHECK(dsi(short_pkt(0x21)) == TLM_OK_RESPONSE);
            const sc_time ts = sc_time_stamp();
            until(t0 + T * double(cap + 300));
            CHECK(dut.lines_overlong() == ov0 + 1 && partner.rec.size() - rec0 == 1);
            CHECK(partner.rec[rec0].ext.clocks == cap && partner.rec[rec0].t == ts + T * double(32 + pipe + cap));
            until(sc_time_stamp() + T * double(cap));
            CHECK(partner.rec.size() - rec0 == 1);   // 空闲期间没有记录
        }

        // ===== 8. DSI包错误与IRQ =====
        wr(0xE1, {0xFD});
        wr(0xE0, {0x01});
        wr(0x20, {0x10, 0x00});
        {
            // 8a. 包头单比特错：24个包头位和6个ECC位，逐个翻转，均被纠正并按原包处理（VSS使frames加1），COR_ECC置位
            unsigned ok = 0;
            for (unsigned bit = 0; bit < 30; ++bit) {
                Bytes p = short_pkt(0x01);
                if (bit < 24) p[bit / 8] = uint8_t(p[bit / 8] ^ (1u << (bit % 8)));
                else p[3] = uint8_t(p[3] ^ (1u << (bit - 24)));
                const unsigned long f0 = dut.frames();
                const unsigned st = inject(p);
                if (dut.frames() == f0 + 1 && (st & 0x10) && !(st & 0x20)) ++ok;
            }
            CHECK(ok == 30);
            wait(1, SC_NS);
            CHECK(irq.read());                  // COR_ECC使能，IRQ_EN为1
            wr(0xE5, {0xFF});
            wait(1, SC_NS);
            CHECK(!irq.read());
        }
        {
            // 8b. 包头双比特错：不可纠正，UNC_ECC置位，包被丢弃（frames不变）
            unsigned ok = 0;
            for (unsigned a = 0; a < 24; a += 5) {
                Bytes p = short_pkt(0x01);
                p[a / 8] = uint8_t(p[a / 8] ^ (1u << (a % 8)));
                const unsigned b2 = (a + 7) % 24;
                p[b2 / 8] = uint8_t(p[b2 / 8] ^ (1u << (b2 % 8)));
                const unsigned long f0 = dut.frames();
                const unsigned st = inject(p);
                if (dut.frames() == f0 && (st & 0x20)) ++ok;
            }
            CHECK(ok == 5);
        }
        {
            // 8c. CRC错：CRC_ERR置位，像素照常使用（模型假设）
            flush();  // 功能运行中I2C不占时间，8a留下的行还开着
            const size_t rec0 = partner.rec.size();
            wr(0xE5, {0xFF});
            CHECK(dsi(short_pkt(0x01)) == TLM_OK_RESPONSE);
            wait(400, SC_NS);
            Bytes p = pix_pkt(0x3E, ramp(16));
            p[p.size() - 1] = uint8_t(p[p.size() - 1] ^ 0x80);
            CHECK(dsi(p) == TLM_OK_RESPONSE);
            flush();
            const unsigned st = rd1(0xE5);
            CHECK((st & 0x40) && !(st & 0x30));
            CHECK(partner.rec.size() - rec0 == 1 && partner.rec[rec0].ext.de_clocks == 16);
            wait(1, SC_NS);
            CHECK(irq.read());
            wr(0xE5, {0xFF});
        }
        {
            // 8d. 长包不完整（数据不足WC＋6）：LLP_ERR，丢弃；空包与消隐包被接受并忽略；EoTp、HSE忽略；16bpp类型警告
            Bytes p = pix_pkt(0x3E, ramp(16));
            p.resize(p.size() - 10);
            CHECK((inject(p) & 0x08) != 0);
            const unsigned long rx0 = dut.packets_received();
            CHECK(inject(long_pkt(0x09, Bytes(8, 0))) == 0);
            CHECK(inject(long_pkt(0x19, Bytes(8, 0))) == 0);
            CHECK(inject(short_pkt(0x08, 0, 0x0F0F)) == 0);
            CHECK(inject(short_pkt(0x31)) == 0);
            CHECK(dut.packets_received() - rx0 == 4);
            sc_report_handler::set_actions("sn65dsi83/dsi_type", SC_WARNING, SC_DO_NOTHING);
            const int wd = sc_report_handler::get_count("sn65dsi83/dsi_type");
            CHECK(inject(long_pkt(0x0E, Bytes(8, 0))) == 0);
            CHECK(sc_report_handler::get_count("sn65dsi83/dsi_type") == wd + 1);
            wr(0xE1, {0x00});
            wr(0xE0, {0x00});
            wr(0xE5, {0xFF});
        }

        // ===== 9. DSI通道数与包时间 =====
        {
            const unsigned f[4] = {0x38, 0x30, 0x28, 0x20};   // 1、2、3、4条通道
            const unsigned lanes[4] = {1, 2, 3, 4};
            for (int i = 0; i < 4; ++i) {
                wr(0x10, {uint8_t(f[i])});
                CHECK(dut.dsi_lanes() == lanes[i]);
                const Bytes sp = short_pkt(0x21), lp = pix_pkt(0x3E, ramp(16));
                const unsigned ns = ((4 + lanes[i] - 1) / lanes[i]) * 8, nl = ((unsigned(lp.size()) + lanes[i] - 1) / lanes[i]) * 8;
                sc_time t = sc_time_stamp();
                CHECK(dsi(sp) == TLM_OK_RESPONSE);
                CHECK(sc_time_stamp() - t == sc_time(ns, SC_NS) && dut.packet_time(4) == sc_time(ns, SC_NS));
                t = sc_time_stamp();
                CHECK(dsi(lp) == TLM_OK_RESPONSE);
                CHECK(sc_time_stamp() - t == sc_time(nl, SC_NS));
                std::printf("METRIC dsi_packet_ns_%ulane_54B %u\n", lanes[i], nl);
            }
            wr(0x10, {0x20});
            flush();
        }

        // ===== 10. 测试图样（未建模）、LVDS接收方拒收 =====
        {
            sc_report_handler::set_actions("sn65dsi83/test_pattern", SC_WARNING, SC_DO_NOTHING);
            const int wt = sc_report_handler::get_count("sn65dsi83/test_pattern");
            wr(0x3C, {0x10});
            CHECK(sc_report_handler::get_count("sn65dsi83/test_pattern") == wt + 1 && !dut.running());
            const unsigned long dr0 = dut.packets_dropped();
            CHECK(dsi(short_pkt(0x21)) == TLM_OK_RESPONSE && dut.packets_dropped() == dr0 + 1);
            wr(0x3C, {0x00});
            CHECK(dut.running());
        }
        {
            // 接收方拒收两行：计为丢行，LVDS不重发
            const size_t rec0 = partner.rec.size();
            const unsigned long l0 = dut.lines_lost(), s0 = dut.lines_sent();
            partner.reject_next = 2;
            std::vector<std::vector<uint32_t>> lines = {{}, ramp(16), {}};
            send_frame(lines, 60, 0x3E, sc_time(400, SC_NS));
            CHECK(partner.rec.size() - rec0 == 3);
            CHECK(dut.lines_lost() - l0 == 2 && dut.lines_sent() - s0 == 1);
        }

        // ===== 11. SOFT_RESET：清空视频通路但保留CSR =====
        {
            CHECK(dsi(short_pkt(0x21)) == TLM_OK_RESPONSE);   // 打开一行
            const unsigned long d0 = dut.pixels_discarded();
            wr(0x09, {0x01});                                  // 复位：当前行关闭丢弃
            CHECK(dsi(pix_pkt(0x3E, ramp(5))) == TLM_OK_RESPONSE);
            CHECK(dut.pixels_discarded() - d0 == 5);           // 无所属行
            CHECK(rd1(0x18) == 0x78 && rd1(0x20) == 0x10 && dut.running());  // CSR保留，通路仍可运行
        }

        // ===== 12. ULPS =====
        {
            wr(0xE5, {0xFF});
            CHECK(dut.locked() && dut.running());
            CHECK(dsi(Bytes(), 1) == TLM_OK_RESPONSE);       // 进入ULPS
            CHECK(dut.ulps() && !dut.locked() && !dut.running());
            CHECK(std::fabs(dut.power_now_mw() - 1.8 * 7.7) < 1e-9);   // IULPS，p.7
            CHECK((rd1(0xE5) & 0x01) != 0);                  // 锁定→失锁置PLL_UNLOCK；ULPS中CSR仍可访问（p.14）
            CHECK(dsi(short_pkt(0x21)) == TLM_GENERIC_ERROR_RESPONSE);
            const double eu0 = dut.energy_nj();
            wait(100, SC_US);
            const double eu = dut.energy_nj() - eu0;
            CHECK(timed ? std::fabs(eu - 1.8 * 7.7 * 100e-6 * 1e6) <= 1e-6 * eu : eu == 0.0);
            std::printf("METRIC power_ulps_mw %.4f\n", 1.8 * 7.7);
            CHECK(dsi(Bytes(), 2) == TLM_OK_RESPONSE);       // 退出ULPS
            const sc_time t = sc_time_stamp();
            CHECK(!dut.ulps());
            if (timed) {
                until(t + t_en - sc_time(1, SC_PS));
                CHECK(!dut.locked());
            }
            until(t + t_en + sc_time(1, SC_PS));
            CHECK(dut.locked() && !dut.running());           // 须再SOFT_RESET（p.14）
            CHECK(std::fabs(dut.power_now_mw() - 1.8 * 77.0) < 1e-9);
            CHECK(dsi(short_pkt(0x21)) == TLM_OK_RESPONSE && (rd1(0xE5) & 0x80));  // 未复位时同步包意外
            wr(0x09, {0x01});
            CHECK(dut.running());
        }

        // ===== 13. REFCLK作时钟源 =====
        {
            wr(0x0D, {0x00});
            // 75 MHz = REFCLK 37.5 MHz × 2，范围010（62.5–87.5）；json已把refclk_frequency设为37.5 MHz
            wr(0x0A, {0x04, 0x01});
            lock_pll();
            CHECK(dut.pixel_period() == sc_time(13333, SC_PS));   // 1/75 MHz取整到1 ps
            // 倍频3：112.5 MHz，范围100（112.5–137.5）
            wr(0x0D, {0x00});
            wr(0x0A, {0x08, 0x02});
            lock_pll();
            CHECK(dut.pixel_period() == sc_time(8889, SC_PS));
            wr(0x0D, {0x00});
            // 恢复DSI时钟源
            wr(0x0A, {0x05, 0x28});
            lock_pll();
            wr(0x09, {0x01});
            CHECK(dut.pixel_period() == sc_time(12000, SC_PS) && dut.running());
            T = dut.pixel_period();
        }

        // ===== 14. 能耗（工作态）=====
        {
            const double e0b = dut.energy_nj();
            wait(1, SC_MS);
            const double de = dut.energy_nj() - e0b;
            if (timed) {
                CHECK(std::fabs(de - 1.8 * 77.0 * 1e-3 * 1e6) <= 1e-6 * de);
                std::printf("METRIC energy_1ms_active_nj %.3f\n", de);
            } else {
                CHECK(de == 0.0);
            }
        }

        // ===== 15. EN复位：CSR回复位值，进入关断，短于10 ms的低电平警告 =====
        {
            sc_report_handler::set_actions("sn65dsi83/treset", SC_WARNING, SC_DO_NOTHING);
            const int wr0 = sc_report_handler::get_count("sn65dsi83/treset");
            CHECK(dsi(short_pkt(0x21)) == TLM_OK_RESPONSE);
            CHECK(dsi(short_pkt(0x21)) == TLM_OK_RESPONSE);    // 第一行已关闭排队，第二行打开
            const unsigned long dr0 = dut.lines_dropped();
            en.write(false);
            wait(1, SC_MS);
            CHECK(!dut.running() && !dut.locked() && !dut.pll_enabled());
            CHECK(dut.lines_dropped() - dr0 == 1);             // 排队行被丢弃
            CHECK(std::fabs(dut.power_now_mw() - 1.8 * 0.04) < 1e-12);
            Bytes x{0x00};
            CHECK(i2c(addr, true, x) == TLM_ADDRESS_ERROR_RESPONSE);
            CHECK(dsi(short_pkt(0x21)) == TLM_GENERIC_ERROR_RESPONSE);
            en.write(true);
            wait(1, SC_US);
            CHECK(sc_report_handler::get_count("sn65dsi83/treset") == wr0 + (timed ? 1 : 0));  // 低电平1 ms < 10 ms
            CHECK(rd1(0x18) == 0x70 && rd1(0x20) == 0x00 && rd1(0x0A) == 0x0A && rd1(0x10) == 0x38 && rd1(0xE5) == 0x01);
            CHECK(rd(0x00, 9) == Bytes(id, id + 9));
            // 低电平不短于10 ms：无新警告
            en.write(false);
            wait(10, SC_MS);
            en.write(true);
            wait(1, SC_US);
            CHECK(sc_report_handler::get_count("sn65dsi83/treset") == wr0 + (timed ? 1 : 0));
        }
        std::printf("METRIC frames %lu lines_sent %lu\n", dut.frames(), dut.lines_sent());
        sc_stop();
    }
};

int sc_main(int argc, char* argv[]) {
    std::string config_file = "../../json/sn65dsi83.json";
    bool timed = true, addr1 = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) timed = false;
        else if (std::strcmp(argv[i], "--addr1") == 0) addr1 = true;
        else config_file = argv[i];
    }
    // 在配置副本上改参数；副本写入当前目录（ctest中即构建目录），不改动源码树中的json
    nlohmann::json cfg;
    {
        std::ifstream in(config_file);
        cfg = nlohmann::json::parse(in);
    }
    cfg["timing_enabled"]["value"] = timed;
    cfg["i2c_address_pin"]["value"] = addr1 ? 1 : 0;
    cfg["refclk_frequency"]["value"] = 37500000.0;
    cfg["max_line_clocks"]["value"] = 512;
    const std::string run_file = std::string("sn65dsi83_run") + (timed ? "" : "_untimed") + (addr1 ? "_addr1" : "") + ".json";
    std::ofstream(run_file) << cfg.dump(4);

    Bench bench("bench", run_file, timed, uint8_t(addr1 ? 0x2D : 0x2C));
    wave::SignalObserver wave_pins("wave_pins"); sc_start();
    std::printf("%s (%s): %d checks, %d failures%s\n", failures ? "FAILED" : "PASSED", timed ? "timed" : "untimed", checks,
                failures, addr1 ? " [ADDR=1, device address 0x2D]" : "");
    return failures ? 1 : 0;
}
