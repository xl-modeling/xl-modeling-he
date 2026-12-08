#include "wave_observer.h"
// DS2482-100模型测试平台
// 1-Wire侧是一个简单的总线模型（OwBus）：挂若干带64位ROM的从机，支持Search ROM(F0h)、Read ROM(33h)、Match ROM(55h)、
// Skip ROM(CCh)、Overdrive Skip ROM(3Ch)和几条功能命令（44h转换、BEh读暂存器），线与合成各从机的拉低，
// 并记录每次调用的时刻、位、速度、低电平时间，用来核对模型的时序。
// 覆盖：寄存器复位值与读写、地址与NACK规则（无效命令码、忙时命令、无效指针码、配置字节互补规则、多余字节）、
// 复位/存在检测（存在、无从机、短路）、单比特、写字节、读字节、三连与完整ROM搜索、overdrive、强上拉与PCTLZ、
// APU记录、1WB的时刻与轮询、Device Reset打断、功耗、第二个器件（地址、100 kHz）。
// 用法：ds2482 [config.json] [--untimed]
//   --untimed：在配置副本中把timing_enabled改为false后运行，只检查功能
// 测试器件地址0x1A（AD1:AD0=10，400 kHz），第二器件地址0x1B（AD1:AD0=11，100 kHz）。
#include "ds2482.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>
#include <set>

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

// Dallas CRC8（x^8+x^5+x^4+1，反射），ROM的第8字节是前7字节的CRC
static uint8_t crc8(const uint8_t* p, int n) {
    uint8_t c = 0;
    for (int i = 0; i < n; ++i) {
        c ^= p[i];
        for (int k = 0; k < 8; ++k) c = (c & 1) ? uint8_t((c >> 1) ^ 0x8C) : uint8_t(c >> 1);
    }
    return c;
}
// 由family和6字节序列号造一个带CRC的64位ROM（最低字节为family，最先发出）
static uint64_t make_rom(uint8_t family, uint64_t serial48) {
    uint8_t b[8];
    b[0] = family;
    for (int i = 0; i < 6; ++i) b[1 + i] = uint8_t(serial48 >> (8 * i));
    b[7] = crc8(b, 7);
    uint64_t r = 0;
    for (int i = 0; i < 8; ++i) r |= uint64_t(b[i]) << (8 * i);
    return r;
}
static bool rom_crc_ok(uint64_t r) {
    uint8_t b[8];
    for (int i = 0; i < 8; ++i) b[i] = uint8_t(r >> (8 * i));
    return crc8(b, 7) == b[7];
}

// 1-Wire总线：一个目标套接字，挂若干从机，线与合成
class OwBus : public sc_module {
public:
    struct Slave {
        uint64_t rom = 0;
        enum St { kCmd, kSearch, kReadRom, kMatch, kFunc, kRead, kOff } st = kCmd;  // 状态机
        bool od = false;               // 从机当前在overdrive速度
        unsigned bits = 0;             // 当前字节已收位数
        unsigned acc = 0;              // 当前字节累积值，最低位先到
        unsigned idx = 0;              // ROM位序号或暂存器位序号
        int phase = 0;                 // Search ROM中的阶段：0读位、1读补码、2收方向
        std::vector<uint8_t> func;     // 选中后收到的功能字节
        bool convert_strong = false;   // 收到44h的最后一位时带强上拉标志
    };
    struct Call { int op; bool bit; bool od; sc_time low; bool strong; sc_time t; };  // 一次对总线的调用记录

    tlm_utils::simple_target_socket<OwBus> socket;  // 连到DUT的ow
    std::vector<Slave> slaves;       // 总线上的从机
    std::vector<Call> log;           // 复位与时隙的调用记录
    bool short_mode = false;         // 线被短路到地：复位报告shorted，采样为低
    bool hold_low = false;           // 外部把线拉低（用于LL）
    unsigned samples = 0;            // 线电平采样次数（读状态寄存器时的LL采样），不进log
    unsigned speed_mismatch = 0;     // 主控速度与从机速度不一致的时隙数
    uint8_t scratch[9] = {0x50, 0x05, 0x4B, 0x46, 0x7F, 0xFF, 0x0C, 0x10, 0x1C};  // BEh读出的9字节暂存器

    OwBus(sc_module_name n) : sc_module(n), socket("socket") { socket.register_b_transport(this, &OwBus::b_transport); }

    void set_roms(const std::vector<uint64_t>& roms) {
        slaves.clear();
        for (uint64_t r : roms) { Slave s; s.rom = r; slaves.push_back(s); }
    }
    static bool rom_bit(const Slave& s, unsigned i) { return (s.rom >> i) & 1; }

private:
    void on_slot(Slave& s, bool b, bool strong, bool& level) {
        switch (s.st) {
        case Slave::kCmd:
        case Slave::kFunc:
            s.acc |= unsigned(b) << s.bits;
            if (++s.bits == 8) {
                const unsigned v = s.acc;
                s.bits = s.acc = 0;
                if (s.st == Slave::kCmd) {
                    if (v == 0xF0) { s.st = Slave::kSearch; s.idx = 0; s.phase = 0; }
                    else if (v == 0x33) { s.st = Slave::kReadRom; s.idx = 0; }
                    else if (v == 0x55) { s.st = Slave::kMatch; s.idx = 0; }
                    else if (v == 0xCC) s.st = Slave::kFunc;
                    else if (v == 0x3C) { s.st = Slave::kFunc; s.od = true; }  // 命令码收完后切到overdrive
                    else s.st = Slave::kOff;
                } else {
                    s.func.push_back(uint8_t(v));
                    if (v == 0x44) s.convert_strong = strong;
                    if (v == 0xBE) { s.st = Slave::kRead; s.idx = 0; }
                }
            }
            break;
        case Slave::kSearch:
            if (s.phase == 0) { if (b) { level = rom_bit(s, s.idx); s.phase = 1; } }
            else if (s.phase == 1) { level = !rom_bit(s, s.idx); s.phase = 2; }
            else {
                if (b != rom_bit(s, s.idx)) s.st = Slave::kOff;
                else { s.phase = 0; if (++s.idx == 64) s.st = Slave::kOff; }
            }
            break;
        case Slave::kReadRom:
            if (b) { level = rom_bit(s, s.idx); if (++s.idx == 64) s.st = Slave::kFunc; }
            break;
        case Slave::kMatch:
            if (b != rom_bit(s, s.idx)) s.st = Slave::kOff;
            else if (++s.idx == 64) s.st = Slave::kFunc;
            break;
        case Slave::kRead:
            if (b) { level = (scratch[s.idx / 8] >> (s.idx % 8)) & 1; if (++s.idx == 72) s.st = Slave::kFunc; }
            break;
        case Slave::kOff: break;
        }
    }

    void b_transport(tlm_generic_payload& t, sc_time&) {
        wave::Call wave_delivery(std::string(this->name()) + ".rx", t);
        auto* e = t.get_extension<DS2482::OwExtension>();
        // These are actual 1-Wire slot parameters and sampled responses.
        wave::value(std::string(name()) + ".rx.op", e->op, 2);
        wave::value(std::string(name()) + ".rx.tx_bit", e->bit, 1);
        wave::value(std::string(name()) + ".rx.overdrive", e->overdrive, 1);
        wave::value(std::string(name()) + ".rx.strong_pullup", e->strong_pullup, 1);
        if (e->op == DS2482::OwExtension::kSample) {
            ++samples;
            e->level = !short_mode && !hold_low;
            wave::value(std::string(name()) + ".rx.sampled_level", e->level, 1);
            t.set_response_status(TLM_OK_RESPONSE);
            return;
        }
        log.push_back({int(e->op), e->bit, e->overdrive, e->low_time, e->strong_pullup, sc_time_stamp()});
        if (e->op == DS2482::OwExtension::kReset) {
            // 标准复位让所有从机回到标准速度并应答；overdrive复位只有overdrive从机应答
            e->presence = false;
            for (Slave& s : slaves) {
                if (e->overdrive && !s.od) continue;
                if (!e->overdrive) s.od = false;
                s.st = Slave::kCmd;
                s.bits = s.acc = 0;
                s.func.clear();
                e->presence = true;
            }
            e->shorted = short_mode;
        } else {
            e->level = true;
            for (Slave& s : slaves) {
                if (s.od != e->overdrive) { if (s.st != Slave::kOff) ++speed_mismatch; continue; }
                bool lv = true;
                on_slot(s, e->bit, e->strong_pullup, lv);
                e->level = e->level && lv;
            }
        }
        wave::value(std::string(name()) + ".rx.sampled_level", e->level, 1);
        wave::value(std::string(name()) + ".rx.presence", e->presence, 1);
        t.set_response_status(TLM_OK_RESPONSE);
    }
};

class Host : public sc_module {
public:
    tlm_utils::simple_initiator_socket<Host> i2c;   // 第一个器件
    tlm_utils::simple_initiator_socket<Host> i2c2;  // 第二个器件
    DS2482& dut;
    DS2482& dut2;
    OwBus& bus;
    OwBus& bus2;
    sc_signal<bool>& pctlz;
    bool timed;
    bool done = false;  // run()结束时置位，main据此判断测试是否跑完
    const uint8_t A = 0x1A;   // 第一个器件地址，AD1:AD0=10
    const uint8_t A2 = 0x1B;  // 第二个器件地址，AD1:AD0=11
    // 手册典型时序（与json一致）
    sc_time T;                // 一个SCL，400 kHz
    sc_time ow_start, devrst; // 1-Wire活动开始延迟262.5 ns、Device Reset时长525 ns
    sc_time s_w1l, s_msr, s_slot, s_w0l, s_rstl, s_msp, s_si, s_rsth;  // 标准速度
    sc_time o_w1l, o_msr, o_slot, o_w0l, o_rstl, o_msp, o_si, o_rsth;  // overdrive

    struct Probe { sc_time t; uint8_t status; bool busy; };  // 在指定时刻采样器件状态，用于核对不能由主机线程精确落到的时刻
    std::vector<Probe> probes;  // 按时间升序
    sc_event probe_ev;          // run()填好probes后通知monitor

    SC_HAS_PROCESS(Host);
    Host(sc_module_name n, DS2482& d, DS2482& d2, OwBus& b, OwBus& b2, sc_signal<bool>& pc, bool t)
        : sc_module(n), i2c("i2c"), i2c2("i2c2"), dut(d), dut2(d2), bus(b), bus2(b2), pctlz(pc), timed(t) {
        auto z = [&](double v, sc_time_unit u) { return t ? sc_time(v, u) : SC_ZERO_TIME; };
        T = z(1.0 / 400e3 * 1e6, SC_US);
        ow_start = z(262.5, SC_NS);
        devrst = z(525, SC_NS);
        s_w1l = z(8, SC_US); s_msr = z(14, SC_US); s_slot = z(69.3, SC_US); s_w0l = z(64, SC_US);
        s_rstl = z(600, SC_US); s_msp = z(70, SC_US); s_si = z(8, SC_US); s_rsth = z(584, SC_US);
        o_w1l = z(1, SC_US); o_msr = z(1.5, SC_US); o_slot = z(10.5, SC_US); o_w0l = z(7.5, SC_US);
        o_rstl = z(72, SC_US); o_msp = z(7.5, SC_US); o_si = z(0.75, SC_US); o_rsth = z(74, SC_US);
        SC_THREAD(run);
        SC_THREAD(monitor);
    }

    void monitor() {
        while (true) {
            wait(probe_ev);
            for (Probe& p : probes) {
                at(p.t);
                p.status = dut.status();
                p.busy = dut.busy();
            }
        }
    }
    bool pc() { wait(SC_ZERO_TIME); return pctlz.read(); }  // 让引脚的SC_METHOD先跑一个delta再读PCTLZ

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
    tlm_response_status wr(std::vector<uint8_t> b, uint8_t a = 0) { return xfer(i2c, a ? a : A, TLM_WRITE_COMMAND, b); }
    tlm_response_status rd(std::vector<uint8_t>& out, unsigned n, uint8_t a = 0) {
        out.assign(n, 0);
        return xfer(i2c, a ? a : A, TLM_READ_COMMAND, out);
    }
    tlm_response_status wr2(std::vector<uint8_t> b) { return xfer(i2c2, A2, TLM_WRITE_COMMAND, b); }
    tlm_response_status rd2(std::vector<uint8_t>& out, unsigned n) {
        out.assign(n, 0);
        return xfer(i2c2, A2, TLM_READ_COMMAND, out);
    }
    static uint8_t cfg_byte(unsigned lo) { return uint8_t(((~lo & 0xF) << 4) | (lo & 0xF)); }  // 高半字节为低半字节的补码

    uint8_t rd1() {  // 读一字节（当前读指针处）
        std::vector<uint8_t> v;
        CHECK(rd(v, 1) == TLM_OK_RESPONSE);
        return v.empty() ? 0 : v[0];
    }
    void wait_idle() {  // 轮询状态寄存器直到1WB=0
        for (int i = 0; i < 100000; ++i) {
            std::vector<uint8_t> v;
            rd(v, 1);
            if (!(v[0] & 1)) return;
        }
        CHECK(false);  // 一直忙
    }
    uint8_t st() { return rd1(); }  // 读状态寄存器（读指针须指向状态）
    void dev_reset() {              // Device Reset，读指针回状态寄存器
        CHECK(wr({0xF0}) == TLM_OK_RESPONSE);
        wait(SC_ZERO_TIME);
    }
    uint8_t read_data_reg() {       // 设读指针为读数据寄存器并读一字节，再把读指针放回状态
        CHECK(wr({0xE1, 0xE1}) == TLM_OK_RESPONSE);
        const uint8_t v = rd1();
        CHECK(wr({0xE1, 0xF0}) == TLM_OK_RESPONSE);
        return v;
    }
    void at(sc_time t) { if (t > sc_time_stamp()) wait(t - sc_time_stamp()); }
    // 1-Wire命令：发送并等完成，返回完成后的状态
    uint8_t ow_reset() { CHECK(wr({0xB4}) == TLM_OK_RESPONSE); wait_idle(); return st(); }
    uint8_t ow_wb(uint8_t b) { CHECK(wr({0xA5, b}) == TLM_OK_RESPONSE); wait_idle(); return st(); }
    uint8_t ow_rb() { CHECK(wr({0x96}) == TLM_OK_RESPONSE); wait_idle(); return read_data_reg(); }
    uint8_t ow_sb(bool v) { CHECK(wr({0x87, uint8_t(v ? 0x80 : 0x00)}) == TLM_OK_RESPONSE); wait_idle(); return st(); }
    uint8_t ow_trip(bool v) { CHECK(wr({0x78, uint8_t(v ? 0x80 : 0x00)}) == TLM_OK_RESPONSE); wait_idle(); return st(); }
    void set_cfg(unsigned lo) { CHECK(wr({0xD2, cfg_byte(lo)}) == TLM_OK_RESPONSE); }

    // 平均意义上的能耗增量，nJ
    double e_now() { return dut.energy_nj(); }

    // 标准Search ROM（手册1-Wire搜索算法）：用三连命令逐位搜索，返回找到的ROM；last_disc为输入输出
    bool search(uint64_t& rom, int& last_disc, uint64_t prev) {
        if (!(ow_reset() & 0x02)) return false;  // 无存在脉冲
        ow_wb(0xF0);
        int last_zero = 0;
        uint64_t r = 0;
        for (int n = 1; n <= 64; ++n) {
            bool dir;
            if (n < last_disc) dir = (prev >> (n - 1)) & 1;
            else dir = (n == last_disc);
            const uint8_t s = ow_trip(dir);
            const bool sbr = s & 0x20, tsb = s & 0x40, d = s & 0x80;
            if (sbr && tsb) return false;  // 无从机应答
            if (!sbr && !tsb && !d) last_zero = n;
            r |= uint64_t(d) << (n - 1);
        }
        rom = r;
        last_disc = last_zero;
        return true;
    }

    void run() {
        std::vector<uint8_t> rx;
        wait(SC_ZERO_TIME);
        const uint64_t R1 = make_rom(0x28, 0x0000112233ULL), R2 = make_rom(0x10, 0x0000AABBCCULL),
                       R3 = make_rom(0x22, 0x000055667788ULL);
        CHECK(rom_crc_ok(R1) && rom_crc_ok(R2) && rom_crc_ok(R3));
        bus.set_roms({R1});

        // 0. 外部可读信息取自json；地址
        CHECK(dut.get_name() == "ds2482" && dut.get_version() == 0.1);
        CHECK(dut.get_latency() == 69562.5 && dut.get_area() == 29.4 && std::fabs(dut.get_power() - 3.75) < 1e-12);
        std::printf("INFO name=%s version=%.1f latency=%.3f ns area=%.1f mm2 power=%.4f mW\n", dut.get_name().c_str(),
                    dut.get_version(), dut.get_latency(), dut.get_area(), dut.get_power());
        CHECK_EQ(dut.address(), 0x1A);
        CHECK_EQ(dut2.address(), 0x1B);

        // 1. 上电状态：读指针指向状态寄存器；状态为RST=1、LL=1（线空闲为高）；配置为00h；PCTLZ为高
        CHECK_EQ(dut.pointer(), 0xF0);
        CHECK_EQ(st(), 0x18);
        CHECK_EQ(dut.status(), 0x18);
        CHECK(wr({0xE1, 0xC3}) == TLM_OK_RESPONSE);
        CHECK_EQ(dut.pointer(), 0xC3);
        CHECK_EQ(rd1(), 0x00);
        CHECK(wr({0xE1, 0xE1}) == TLM_OK_RESPONSE);
        CHECK_EQ(rd1(), 0x00);  // 读数据寄存器复位值：手册未规定，模型取0
        CHECK(wr({0xE1, 0xF0}) == TLM_OK_RESPONSE);
        CHECK(pctlz.read());

        // 2. 地址：AD1:AD0=10，只有0x1A应答，其余地址（含0x18、0x19、0x1B与无关地址）不应答，数据也不起作用
        for (unsigned ad = 0x18; ad <= 0x1B; ++ad)
            CHECK((rd(rx, 1, uint8_t(ad)) == TLM_OK_RESPONSE) == (ad == 0x1A));
        CHECK(rd(rx, 1, 0x20) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(rd(rx, 1, 0x4C) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(wr({0xD2, cfg_byte(1)}, 0x19) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK_EQ(dut.config(), 0x00);
        CHECK(wr({0xB4}, 0x1B) == TLM_ADDRESS_ERROR_RESPONSE);
        CHECK(!dut.busy());
        CHECK(bus.log.empty());

        // 3. 命令码与参数的应答规则（p.9–10、p.16–17）
        const unsigned char bad_codes[] = {0x00, 0x01, 0x78 ^ 0x01, 0xC3, 0xE0, 0xE2, 0xF1, 0xFF};
        for (unsigned char c : bad_codes) {
            CHECK(wr({c}) == TLM_GENERIC_ERROR_RESPONSE);  // 无效命令码不应答
            CHECK(wr({c, 0x00}) == TLM_GENERIC_ERROR_RESPONSE);
        }
        CHECK_EQ(dut.status(), 0x18);
        CHECK(bus.log.empty());
        CHECK(wr({0xE1, 0xE5}) == TLM_GENERIC_ERROR_RESPONSE);  // 无效指针码不应答，命令被忽略
        CHECK_EQ(dut.pointer(), 0xF0);
        CHECK(wr({0xE1, 0x00}) == TLM_GENERIC_ERROR_RESPONSE);
        CHECK(wr({0xE1, 0xF1}) == TLM_GENERIC_ERROR_RESPONSE);
        CHECK_EQ(dut.pointer(), 0xF0);
        // 三个有效指针码，读同一寄存器可连续读（不用重新寻址），读不改变读指针
        CHECK(wr({0xE1, 0xC3}) == TLM_OK_RESPONSE);
        CHECK(rd(rx, 4) == TLM_OK_RESPONSE);
        CHECK(rx == std::vector<uint8_t>({0, 0, 0, 0}));
        CHECK_EQ(dut.pointer(), 0xC3);
        CHECK(wr({0xE1, 0xF0}) == TLM_OK_RESPONSE);
        CHECK(rd(rx, 3) == TLM_OK_RESPONSE);
        CHECK(rx == std::vector<uint8_t>({0x18, 0x18, 0x18}));
        CHECK_EQ(dut.pointer(), 0xF0);
        // 只有命令码没有参数：已应答，但命令未完成，不起作用
        CHECK(wr({0xE1}) == TLM_OK_RESPONSE);
        CHECK(wr({0xD2}) == TLM_OK_RESPONSE);
        CHECK(wr({0x87}) == TLM_OK_RESPONSE);
        CHECK(wr({0xA5}) == TLM_OK_RESPONSE);
        CHECK(wr({0x78}) == TLM_OK_RESPONSE);
        CHECK(wr(std::vector<uint8_t>()) == TLM_OK_RESPONSE);  // 只有地址
        CHECK(bus.log.empty() && !dut.busy() && dut.config() == 0 && dut.pointer() == 0xF0);
        // 多余字节不应答，但前面的命令已生效
        CHECK(wr({0xE1, 0xC3, 0x00}) == TLM_GENERIC_ERROR_RESPONSE);
        CHECK_EQ(dut.pointer(), 0xC3);
        CHECK(wr({0xF0, 0x00}) == TLM_GENERIC_ERROR_RESPONSE);  // Device Reset照常执行
        CHECK_EQ(dut.pointer(), 0xF0);

        // 4. Write Configuration：高半字节必须是低半字节的补码，读回时高半字节恒为0，bit1恒为0；成功写入把RST清0
        CHECK(dut.status() & 0x10);
        for (unsigned lo = 0; lo < 16; ++lo) {
            CHECK(wr({0xD2, cfg_byte(lo)}) == TLM_OK_RESPONSE);
            CHECK_EQ(dut.pointer(), 0xC3);  // 读指针指向配置寄存器
            CHECK_EQ(rd1(), lo & 0x0D);     // 1WS(bit3) SPU(bit2) 0 APU(bit0)
            CHECK_EQ(dut.config(), lo & 0x0D);
        }
        CHECK(!(dut.status() & 0x10));      // RST已清0
        CHECK(pctlz.read());                // 只写SPU位不接通强上拉
        const unsigned char bad_cfg[] = {0x00, 0xFF, 0x55, 0x11, 0xF1, 0xA4, 0x3D};  // 均不是“高半字节=低半字节取反”
        CHECK(wr({0xD2, cfg_byte(0)}) == TLM_OK_RESPONSE);
        CHECK(wr({0xD2, cfg_byte(1)}) == TLM_OK_RESPONSE);  // APU=1
        CHECK_EQ(dut.config(), 0x01);
        for (unsigned char c : bad_cfg) {
            CHECK(wr({0xD2, c}) == TLM_GENERIC_ERROR_RESPONSE);
            CHECK_EQ(dut.config(), 0x01);  // 配置不变
        }
        CHECK_EQ(warnings, 1);  // APU只记录：只警告一次
        CHECK(wr({0xD2, cfg_byte(9)}) == TLM_OK_RESPONSE);
        CHECK_EQ(warnings, 1);
        // Device Reset：配置与状态复位，RST=1，读指针指向状态；不影响pctlz与LL
        CHECK(wr({0xD2, cfg_byte(0xD)}) == TLM_OK_RESPONSE);
        dev_reset();
        CHECK_EQ(dut.config(), 0x00);
        CHECK_EQ(dut.pointer(), 0xF0);
        CHECK_EQ(st(), 0x18);
        CHECK(!dut.busy());

        // 5. 1-Wire Reset（p.10–11）：存在脉冲 → PPD=1、SD=0
        bus.log.clear();
        sc_time t0 = sc_time_stamp();
        CHECK(wr({0xB4}) == TLM_OK_RESPONSE);
        CHECK_EQ(dut.pointer(), 0xF0);
        if (timed) {
            CHECK_TIME(sc_time_stamp() - t0, 18 * T);  // 地址字节+命令字节，各9个SCL
            CHECK(dut.busy());
            CHECK_EQ(dut.status() & 0x03, 0x01);  // 1WB=1，PPD尚未更新
            const sc_time tb = t0 + 17 * T;       // 命令码ACK下降沿：1WB置位、1-Wire时间起点
            const sc_time t_call = tb + ow_start + s_rstl;
            at(t_call + s_msp - sc_time(1, SC_PS));
            CHECK_EQ(bus.log.size(), 1);
            CHECK_TIME(bus.log[0].t, t_call);            // 在tRSTL结束时调用目标
            CHECK_EQ(bus.log[0].op, DS2482::OwExtension::kReset);
            CHECK(!bus.log[0].od);
            CHECK_TIME(bus.log[0].low, s_rstl);
            CHECK_EQ(dut.status() & 0x02, 0x00);          // PPD在tRSTL+tMSP更新（p.10）
            wait(sc_time(2, SC_PS));
            CHECK_EQ(dut.status() & 0x02, 0x02);
            const sc_time t_end = tb + ow_start + s_rstl + s_rsth;  // 命令时长 = tRSTL + tRSTH + 262.5 ns（p.10）
            at(t_end - sc_time(1, SC_PS));
            CHECK(dut.busy());
            wait(sc_time(2, SC_PS));
            CHECK(!dut.busy());
            CHECK_EQ(dut.status(), 0x1A);  // PPD=1，LL=1，RST=1（Device Reset之后尚未写过配置）
        }
        wait_idle();
        CHECK_EQ(st() & 0x07, 0x02);  // 1WB=0，PPD=1，SD=0
        CHECK_EQ(bus.log.size(), 1);

        // 无从机：PPD=0（SD也为0）
        bus.set_roms({});
        CHECK_EQ(ow_reset() & 0x07, 0x00);
        // 总线短路：SD=1、PPD=0；短路排除后下一次复位SD回到0
        bus.set_roms({R1});
        bus.short_mode = true;
        bus.log.clear();
        t0 = sc_time_stamp();
        CHECK(wr({0xB4}) == TLM_OK_RESPONSE);
        if (timed) {
            const sc_time t_call = t0 + 17 * T + ow_start + s_rstl;
            at(t_call + s_si - sc_time(1, SC_PS));
            CHECK_EQ(dut.status() & 0x04, 0x00);  // SD在tRSTL+tSI更新（p.10）
            wait(sc_time(2, SC_PS));
            CHECK_EQ(dut.status() & 0x04, 0x04);
        }
        wait_idle();
        CHECK_EQ(st() & 0x07, 0x04);  // SD=1时PPD=0（p.8）；短路时LL为0
        CHECK_EQ(dut.status() & 0x08, 0x00);
        bus.short_mode = false;
        CHECK_EQ(ow_reset() & 0x0F, 0x0A);  // SD回到0，PPD=1，LL=1
        // LL：只采样线电平，不发起通信
        bus.log.clear();
        bus.samples = 0;
        bus.hold_low = true;
        CHECK_EQ(st() & 0x08, 0x00);
        bus.hold_low = false;
        CHECK_EQ(st() & 0x08, 0x08);
        CHECK_EQ(bus.samples, 2);
        CHECK(bus.log.empty());

        // 6. 忙时的应答规则（p.9–14）：1WB=1时，除Device Reset和Set Read Pointer外的命令码不应答；定时运行才能观察到忙
        bus.log.clear();
        CHECK(wr({0xB4}) == TLM_OK_RESPONSE);
        if (timed) {
            CHECK(dut.busy());
            const unsigned n = unsigned(bus.log.size());
            const uint8_t cfg_before = dut.config();
            CHECK(wr({0xD2, cfg_byte(4)}) == TLM_GENERIC_ERROR_RESPONSE);  // Write Configuration
            CHECK(wr({0xB4}) == TLM_GENERIC_ERROR_RESPONSE);               // 1-Wire Reset
            CHECK(wr({0x87, 0x80}) == TLM_GENERIC_ERROR_RESPONSE);         // Single Bit
            CHECK(wr({0xA5, 0x55}) == TLM_GENERIC_ERROR_RESPONSE);         // Write Byte
            CHECK(wr({0x96}) == TLM_GENERIC_ERROR_RESPONSE);               // Read Byte
            CHECK(wr({0x78, 0x80}) == TLM_GENERIC_ERROR_RESPONSE);         // Triplet
            CHECK_EQ(dut.config(), cfg_before);
            CHECK(bus.log.size() == n);
            CHECK(dut.busy());
            CHECK(wr({0xE1, 0xC3}) == TLM_OK_RESPONSE);                    // Set Read Pointer忙时可执行
            CHECK_EQ(dut.pointer(), 0xC3);
            CHECK(wr({0xE1, 0xF0}) == TLM_OK_RESPONSE);
            CHECK(rd(rx, 1) == TLM_OK_RESPONSE && (rx[0] & 1));            // 忙时可读，1WB=1
            // 状态轮询：一条读报文连续读状态寄存器，每个字节在其起点取值；1WB=1当且仅当取值时刻早于命令结束时刻
            const sc_time t_rd0 = sc_time_stamp();
            CHECK(rd(rx, 150) == TLM_OK_RESPONSE);
            wait_idle();
            // 命令结束时刻 = 命令起点 + 262.5 ns + tRSTL + tRSTH；命令起点是上面第一条B4的ACK下降沿，取自bus.log[0]的调用时刻反推
            const sc_time t_end = bus.log[0].t + s_rsth;
            unsigned mism = 0, first_idle = 0;
            for (unsigned k = 0; k < rx.size(); ++k) {
                const sc_time ts = t_rd0 + 9 * T + k * 9 * T;  // 第k字节的取值时刻：地址字节之后第k个字节的起点
                if (((rx[k] & 1) != 0) != (ts < t_end)) ++mism;
                if (!first_idle && !(rx[k] & 1)) first_idle = k;
            }
            CHECK_EQ(mism, 0);
            CHECK(first_idle > 0 && first_idle < rx.size());  // 轮询确实跨过了1→0的变化
            // Device Reset忙时可执行：打断进行中的复位周期，1WB立即清除
            bus.log.clear();
            CHECK(wr({0xB4}) == TLM_OK_RESPONSE);
            CHECK(dut.busy());
            CHECK(wr({0xF0}) == TLM_OK_RESPONSE);
            CHECK(!dut.busy());
            wait(2 * s_rstl + 2 * s_rsth);
            CHECK(bus.log.empty());                // 被打断：目标没有被调用
            CHECK_EQ(dut.status() & 0x13, 0x10);   // RST=1，1WB=0，PPD=0
        } else {
            // 功能运行：命令在命令字节内同步完成，1WB不会被观察到为1，随后的命令都被接受
            CHECK(!dut.busy());
            CHECK(wr({0xB4}) == TLM_OK_RESPONSE);
            CHECK(wr({0x87, 0x80}) == TLM_OK_RESPONSE);
            CHECK(wr({0xA5, 0x55}) == TLM_OK_RESPONSE);
            CHECK(wr({0x96}) == TLM_OK_RESPONSE);
            CHECK(wr({0x78, 0x80}) == TLM_OK_RESPONSE);
        }
        dev_reset();

        // 7. 1-Wire Write Byte（p.13）：最低位先发，8个时隙；Read ROM后用Read Byte取回ROM，核对内容与CRC
        bus.set_roms({R1});
        CHECK(ow_reset() & 0x02);
        bus.log.clear();
        t0 = sc_time_stamp();
        CHECK(wr({0xA5, 0x33}) == TLM_OK_RESPONSE);
        if (timed) {
            CHECK_TIME(sc_time_stamp() - t0, 27 * T);   // 地址、命令、数据各9个SCL
            const sc_time tb = t0 + 25 * T;              // 数据字节LSB下降沿：1-Wire时间起点
            at(tb + ow_start + 8 * s_slot + sc_time(1, SC_US));
            CHECK_EQ(bus.log.size(), 8);
            for (unsigned k = 0; k < 8 && k < bus.log.size(); ++k) {
                const bool bit = (0x33 >> k) & 1;
                CHECK_TIME(bus.log[k].t, tb + ow_start + k * s_slot + s_msr);  // 每个时隙在tMSR处采样
                CHECK(bus.log[k].bit == bit);
                CHECK_TIME(bus.log[k].low, bit ? s_w1l : s_w0l);
                CHECK(!bus.log[k].od);
            }
            const sc_time t_end = tb + ow_start + 8 * s_slot;  // 8×tSLOT + 262.5 ns
            CHECK(dut.busy() == (sc_time_stamp() < t_end));
        }
        wait_idle();
        CHECK_EQ(bus.log.size(), 8);
        CHECK(bus.slaves[0].st == OwBus::Slave::kReadRom);  // 从机收到的命令是33h
        uint64_t got = 0;
        bus.log.clear();
        for (int i = 0; i < 8; ++i) {
            t0 = sc_time_stamp();
            const uint8_t b = ow_rb();
            got |= uint64_t(b) << (8 * i);
        }
        CHECK(got == R1);
        CHECK(rom_crc_ok(got));
        CHECK_EQ(bus.log.size(), 64);
        for (const auto& c : bus.log) CHECK(c.bit && c.op == DS2482::OwExtension::kSlot);  // 读时隙就是写1时隙
        CHECK_EQ(bus.speed_mismatch, 0);

        // Read Byte的时序与读数据寄存器（p.13）：读指针留在状态寄存器，需Set Read Pointer取数
        CHECK(ow_reset() & 0x02);
        ow_wb(0x33);
        bus.log.clear();
        t0 = sc_time_stamp();
        CHECK(wr({0x96}) == TLM_OK_RESPONSE);
        CHECK_EQ(dut.pointer(), 0xF0);
        CHECK_EQ(rd1() & 0x01, timed ? 1 : 0);  // 读字节刚开始
        if (timed) {
            const sc_time tb = t0 + 17 * T;      // 命令码ACK下降沿
            const unsigned char old = dut.read_data();
            at(tb + ow_start + 8 * s_slot - sc_time(1, SC_PS));
            CHECK(dut.busy());
            CHECK_EQ(dut.read_data(), old);      // 读数据寄存器在命令完成时写入（模型假设）
            wait(sc_time(2, SC_PS));
            CHECK(!dut.busy());
            CHECK_EQ(bus.log.size(), 8);
            for (unsigned k = 0; k < bus.log.size(); ++k) CHECK_TIME(bus.log[k].t, tb + ow_start + k * s_slot + s_msr);
        }
        wait_idle();
        CHECK_EQ(dut.read_data(), R1 & 0xFF);   // family byte，第一个读到的位在bit0
        CHECK_EQ(read_data_reg(), R1 & 0xFF);
        // 读数据寄存器可连续读，不变
        CHECK(wr({0xE1, 0xE1}) == TLM_OK_RESPONSE);
        CHECK(rd(rx, 3) == TLM_OK_RESPONSE);
        CHECK(rx == std::vector<uint8_t>({uint8_t(R1), uint8_t(R1), uint8_t(R1)}));
        CHECK(wr({0xE1, 0xF0}) == TLM_OK_RESPONSE);

        // 8. 1-Wire Single Bit（p.11）：bit byte的MSB为V；V=0写0时隙（SBR=0），V=1写1/读时隙，SBR=线上采样值
        CHECK(ow_reset() & 0x02);
        ow_wb(0x33);
        bus.log.clear();
        unsigned rom_lo = 0;
        for (int i = 0; i < 8; ++i) {
            if (i == 3) {  // ROM第3位为1：SBR在tMSR处由0变1，1WB到tSLOT+262.5 ns结束
                t0 = sc_time_stamp();
                const sc_time tb = t0 + 18 * T;  // bit byte的MSB下降沿
                if (timed) {  // 返回时(27个SCL=67.5 µs)tMSR已过，所以用monitor线程在tMSR与tSLOT两侧采样
                    probes = {{tb + ow_start + s_msr - sc_time(1, SC_PS), 0, false}, {tb + ow_start + s_msr + sc_time(1, SC_PS), 0, false},
                              {tb + ow_start + s_slot - sc_time(1, SC_PS), 0, false}, {tb + ow_start + s_slot + sc_time(1, SC_PS), 0, false}};
                    probe_ev.notify();
                }
                CHECK(wr({0x87, 0x80}) == TLM_OK_RESPONSE);
                if (timed) {
                    CHECK_TIME(sc_time_stamp() - t0, 27 * T);
                    CHECK(dut.busy());               // 69.5625 µs > 27个SCL(67.5 µs)，返回时还在忙
                    CHECK_EQ(bus.log.size(), 4);     // 前3个单比特加这一个
                    CHECK_TIME(bus.log[3].t, tb + ow_start + s_msr);
                    at(probes.back().t + sc_time(1, SC_PS));
                    CHECK_EQ(probes[0].status & 0x21, 0x01);  // tMSR之前：1WB=1，SBR=0
                    CHECK_EQ(probes[1].status & 0x21, 0x21);  // tMSR之后：SBR=1
                    CHECK(probes[2].busy && !probes[3].busy);  // 1WB在tSLOT+262.5 ns处清除
                }
                wait_idle();
                rom_lo |= ((st() >> 5) & 1) << i;
            } else {
                rom_lo |= ((ow_sb(true) >> 5) & 1) << i;
            }
        }
        CHECK_EQ(rom_lo, R1 & 0xFF);
        // V=0：写0时隙，线被主控拉低，SBR=0，从机收到0（对Read ROM状态的从机无效）
        bus.log.clear();
        CHECK_EQ(ow_sb(false) & 0x20, 0x00);
        CHECK(bus.log.size() == 1 && !bus.log[0].bit);
        CHECK_TIME(bus.log[0].low, s_w0l);
        // bit byte的低7位被忽略：0x7F等同V=0，0xFF等同V=1
        bus.log.clear();
        CHECK(wr({0x87, 0x7F}) == TLM_OK_RESPONSE); wait_idle();
        CHECK(wr({0x87, 0xFF}) == TLM_OK_RESPONSE); wait_idle();
        CHECK(bus.log.size() == 2 && !bus.log[0].bit && bus.log[1].bit);
        // 单比特不改变DIR与TSB（只有三连更新它们）
        CHECK_EQ(st() & 0xC0, 0x00);

        // 9. 1-Wire Triplet（p.14，表3）：两个读时隙+一个写时隙，方向规则
        // 9a. 两个从机第0位不同：读到(0,0)，写位=V；DIR=V，从机中ROM位与V不同的退出
        const uint64_t Rc = R1 & ~1ULL, Rd = R1 | 1ULL;  // 只有第0位不同的一对ROM（CRC不重要）
        bus.set_roms({Rc, Rd});
        for (int v = 0; v < 2; ++v) {
            CHECK(ow_reset() & 0x02);
            ow_wb(0xF0);
            bus.log.clear();
            const uint8_t s = ow_trip(v);
            CHECK_EQ((s >> 5) & 7, v << 2);  // SBR=0，TSB=0，DIR=V
            CHECK_EQ(bus.log.size(), 3);
            CHECK(bus.log[0].bit && bus.log[1].bit && bus.log[2].bit == bool(v));  // 前两个读，第三个按V写
            CHECK(bus.slaves[0].st == (v ? OwBus::Slave::kOff : OwBus::Slave::kSearch));  // 第0位为0的从机在V=1时退出
            CHECK(bus.slaves[1].st == (v ? OwBus::Slave::kSearch : OwBus::Slave::kOff));
            if (timed) {
                for (int k = 0; k < 3; ++k) CHECK_TIME(bus.log[k].t - bus.log[0].t, k * s_slot);  // 三个时隙等间隔tSLOT
            }
        }
        // 9b. 读到(0,1)：只有0的从机，写0，与V无关；(1,0)：写1，与V无关
        bus.set_roms({Rc});  // 第0位=0
        for (int v = 0; v < 2; ++v) {
            CHECK(ow_reset() & 0x02);
            ow_wb(0xF0);
            const uint8_t s = ow_trip(v);
            CHECK_EQ((s >> 5) & 7, 0x02);  // SBR=0，TSB=1，DIR=0
        }
        bus.set_roms({Rd});  // 第0位=1
        for (int v = 0; v < 2; ++v) {
            CHECK(ow_reset() & 0x02);
            ow_wb(0xF0);
            const uint8_t s = ow_trip(v);
            CHECK_EQ((s >> 5) & 7, 0x05);  // SBR=1，TSB=0，DIR=1
        }
        // 9c. 读到(1,1)（没有从机参与）：写位按写1处理（手册的“error case”），无论V
        bus.set_roms({});
        for (int v = 0; v < 2; ++v) {
            ow_reset();
            bus.log.clear();
            const uint8_t s = ow_trip(v);
            CHECK_EQ((s >> 5) & 7, 0x07);  // SBR=1，TSB=1，DIR=1
            CHECK(bus.log.size() == 3 && bus.log[2].bit);
        }
        // 9d. 完整ROM搜索：三个从机，用三连命令找全64位ROM；每次搜索64个三连
        bus.set_roms({R1, R2, R3});
        std::set<uint64_t> found;
        uint64_t prev = 0;
        int last = 0;
        int passes = 0;
        bus.log.clear();
        do {
            uint64_t r = 0;
            CHECK(search(r, last, prev));
            CHECK(rom_crc_ok(r));
            found.insert(r);
            prev = r;
            ++passes;
        } while (last != 0 && passes < 8);
        CHECK_EQ(passes, 3);
        CHECK(found == std::set<uint64_t>({R1, R2, R3}));
        // 一条Search ROM = 复位 + F0h的8个时隙 + 64个三连×3个时隙
        CHECK_EQ(bus.log.size(), 3u * 201);
        CHECK_EQ(bus.speed_mismatch, 0);
        // 单从机搜索：一遍就找完
        bus.set_roms({R2});
        found.clear();
        last = 0;
        uint64_t r1 = 0;
        CHECK(search(r1, last, 0));
        CHECK_EQ(last, 0);
        CHECK(r1 == R2);

        // 10. Overdrive（p.7）：Overdrive Skip ROM后把配置1WS置1，1-Wire命令改用overdrive时序
        bus.set_roms({R1, R2});
        CHECK(ow_reset() & 0x02);
        bus.log.clear();
        ow_wb(0x3C);  // Overdrive Skip ROM，标准速度发出；从机在命令码之后切到overdrive
        CHECK(bus.slaves[0].od && bus.slaves[1].od);
        CHECK(bus.log.size() == 8);
        for (const auto& c : bus.log) CHECK(!c.od);
        set_cfg(8);  // 1WS=1
        CHECK_EQ(dut.config(), 0x08);
        bus.log.clear();
        t0 = sc_time_stamp();
        CHECK(wr({0xB4}) == TLM_OK_RESPONSE);  // overdrive复位：tRSTL 72 µs、tRSTH 74 µs
        wait_idle();
        CHECK_EQ(st() & 0x03, 0x02);
        CHECK(bus.log.size() == 1 && bus.log[0].od);
        CHECK_TIME(bus.log[0].low, o_rstl);
        if (timed) CHECK_TIME(bus.log[0].t, t0 + 17 * T + ow_start + o_rstl);
        bus.log.clear();
        t0 = sc_time_stamp();
        CHECK(wr({0xA5, 0xA5}) == TLM_OK_RESPONSE);  // overdrive写字节：8个时隙，每个10.5 µs
        wait_idle();
        CHECK_EQ(bus.log.size(), 8);
        if (timed) {
            const sc_time tb = t0 + 25 * T;
            for (unsigned k = 0; k < 8; ++k) {
                const bool bit = (0xA5 >> k) & 1;
                CHECK(bus.log[k].od);
                CHECK_TIME(bus.log[k].t, tb + ow_start + k * o_slot + o_msr);
                CHECK_TIME(bus.log[k].low, bit ? o_w1l : o_w0l);
            }
        }
        CHECK_EQ(bus.speed_mismatch, 0);
        // 1WS=1时的Single Bit与Triplet都用overdrive
        bus.log.clear();
        ow_sb(true);
        ow_trip(true);
        CHECK(bus.log.size() == 4);
        for (const auto& c : bus.log) CHECK(c.od);
        // 切回标准：1WS=0，再1-Wire Reset（标准复位让从机回到标准速度），之后命令是标准时序
        set_cfg(0);
        bus.log.clear();
        CHECK_EQ(ow_reset() & 0x02, 0x02);
        CHECK(bus.log.size() == 1 && !bus.log[0].od);
        CHECK(!bus.slaves[0].od && !bus.slaves[1].od);
        ow_wb(0x55);
        CHECK(bus.log.back().od == false);
        CHECK_EQ(bus.speed_mismatch, 0);
        // 主控忘了切换：从机在overdrive、主控用标准时隙 → 不一致被记下（命令是否生效由从机决定）
        bus.set_roms({R1});
        CHECK(ow_reset() & 0x02);
        ow_wb(0x3C);
        const unsigned mm0 = bus.speed_mismatch;
        ow_sb(true);  // 主控1WS=0但从机已是overdrive
        CHECK(bus.speed_mismatch == mm0 + 1);
        dev_reset();

        // 11. 强上拉与PCTLZ（p.6–7）：SPU=1时，写字节的最后一位之后强上拉接通（PCTLZ低），一直保持到下一条产生1-Wire通信的命令、
        //     SPU写0或Device Reset；强上拉结束时SPU位自动清0
        bus.set_roms({R1});
        CHECK(ow_reset() & 0x02);
        ow_wb(0xCC);  // Skip ROM
        set_cfg(4);   // SPU=1
        CHECK(pc());  // SPU只是“预置”，强上拉还没有开始
        CHECK_EQ(dut.config(), 0x04);
        bus.log.clear();
        t0 = sc_time_stamp();
        CHECK(wr({0xA5, 0x44}) == TLM_OK_RESPONSE);  // 44h = 0100 0100，bit7=0：最后一位是写0时隙
        if (timed) {
            const sc_time tb = t0 + 25 * T;
            const sc_time last_start = tb + ow_start + 7 * s_slot;
            at(last_start + s_w0l - sc_time(1, SC_PS));  // 最后一位的拉低段还没结束
            CHECK(pc() && !dut.strong_pullup());
            wait(sc_time(2, SC_PS));
            wait(SC_ZERO_TIME);
            CHECK(!pc() && dut.strong_pullup());  // 拉低段结束时强上拉接通
        }
        wait_idle();
        wait(SC_ZERO_TIME);
        CHECK(!pc());
        CHECK_EQ(dut.config() & 0x04, 0x04);         // 强上拉保持期间，SPU位仍为1
        CHECK(bus.log.size() == 8);
        for (unsigned k = 0; k < 8; ++k) CHECK(bus.log[k].strong == (k == 7));  // 只有最后一位带强上拉标志
        CHECK(bus.slaves[0].convert_strong);         // 从机在44h的最后一位看到强上拉
        CHECK_EQ(bus.slaves[0].func.size(), 1);
        CHECK_EQ(bus.slaves[0].func[0], 0x44);
        // 保持期间读状态与配置照常；下一条产生1-Wire通信的命令使强上拉结束、SPU自动清0
        CHECK(wr({0xE1, 0xC3}) == TLM_OK_RESPONSE);
        CHECK_EQ(rd1(), 0x04);
        CHECK(!pc());
        CHECK(wr({0xE1, 0xF0}) == TLM_OK_RESPONSE);
        CHECK(wr({0xB4}) == TLM_OK_RESPONSE);        // 1-Wire Reset：结束强上拉，本命令不再用SPU
        wait(SC_ZERO_TIME);
        CHECK(pc() && !dut.strong_pullup());
        CHECK_EQ(dut.config() & 0x04, 0x00);
        wait_idle();
        CHECK_EQ(warnings, 1);                       // 复位时没有SPU，没有新警告
        // Single Bit带SPU：这个时隙之后接强上拉；写SPU=0结束它
        ow_wb(0xCC);
        set_cfg(4);
        bus.log.clear();
        ow_sb(false);
        CHECK(bus.log.size() == 1 && bus.log[0].strong);
        wait(SC_ZERO_TIME);
        CHECK(!pc());
        set_cfg(0);  // SPU写0：强上拉结束
        wait(SC_ZERO_TIME);
        CHECK(pc() && dut.config() == 0);
        // SPU写0之后写字节不再带强上拉标志；Read Byte与Triplet不使用SPU（保持预置）
        set_cfg(4);
        bus.log.clear();
        ow_rb();
        ow_trip(true);
        for (const auto& c : bus.log) CHECK(!c.strong);
        CHECK(pc());
        CHECK_EQ(dut.config(), 0x04);  // 预置的SPU没有被消耗
        // Device Reset结束强上拉
        ow_wb(0xBE);
        wait(SC_ZERO_TIME);
        CHECK(!pc());
        dev_reset();
        wait(SC_ZERO_TIME);
        CHECK(pc() && dut.config() == 0);
        // 复位周期带SPU：强上拉在复位低电平结束时接通，PPD无效（模型取0，并警告）
        bus.set_roms({R1});
        set_cfg(4);
        const int w0 = warnings;
        CHECK_EQ(ow_reset() & 0x03, 0x00);  // PPD=0，尽管从机存在
        CHECK_EQ(warnings, w0 + 1);
        wait(SC_ZERO_TIME);
        CHECK(!pc());
        ow_reset();
        wait(SC_ZERO_TIME);
        CHECK(pc());
        CHECK_EQ(ow_reset() & 0x02, 0x02);

        // 12. Device Reset打断进行中的写字节（p.9）：1-Wire活动终止，后续时隙不再发出
        dev_reset();
        bus.set_roms({R1});
        CHECK(ow_reset() & 0x02);
        bus.log.clear();
        CHECK(wr({0xA5, 0xFF}) == TLM_OK_RESPONSE);
        if (timed) {
            CHECK(dut.busy());
            wait(3 * s_slot);
            CHECK(bus.log.size() >= 2 && bus.log.size() < 8);
            CHECK(wr({0xF0}) == TLM_OK_RESPONSE);
            const unsigned seen = unsigned(bus.log.size());  // Device Reset报文期间引擎还会再发几个时隙，以其结束时为准
            CHECK(seen < 8);
            CHECK(!dut.busy());
            wait(10 * s_slot);
            CHECK(bus.log.size() == seen);  // 之后没有新时隙
            CHECK_EQ(dut.status() & 0x11, 0x10);
        }
        dev_reset();

        // 13. 功耗（p.2）：所有状态耗VCC×ICC=5.0 V×0.75 mA=3.75 mW；主控拉低1-Wire线时另加VCC²/RWPU；
        //     定时运行才计能量，功能运行恒为0
        if (!timed) CHECK_EQ(unsigned(dut.energy_nj()), 0);
        if (timed) {
            const double p_base = 5.0 * 750e-3;                  // mW
            const double p_low = 5.0 * 5.0 / 1337.5 * 1e3;        // mW，拉低时的附加功率
            wait(1, SC_US);
            double e0 = e_now();
            sc_time ta = sc_time_stamp();
            wait(1, SC_MS);
            CHECK_NEAR(e_now() - e0, p_base * 1e-3 * 1e6, 1e-6);  // 1 ms空闲 = 3750 nJ
            // 一次完整的1-Wire Reset：整个窗口按基础功率，再加tRSTL=600 µs的拉低附加功耗
            bus.set_roms({R1});
            e0 = e_now();
            ta = sc_time_stamp();
            CHECK(wr({0xB4}) == TLM_OK_RESPONSE);
            wait_idle();
            wait(10, SC_US);
            double span = (sc_time_stamp() - ta).to_seconds();
            CHECK_NEAR(e_now() - e0, p_base * span * 1e6 + p_low * 600e-6 * 1e6, 1e-3);
            // 一个写字节A5h 0x00：8个写0时隙，每个拉低tW0L=64 µs
            e0 = e_now();
            ta = sc_time_stamp();
            CHECK(wr({0xA5, 0x00}) == TLM_OK_RESPONSE);
            wait_idle();
            wait(10, SC_US);
            span = (sc_time_stamp() - ta).to_seconds();
            CHECK_NEAR(e_now() - e0, p_base * span * 1e6 + p_low * 8 * 64e-6 * 1e6, 1e-3);
            // 写1时隙只拉低tW1L=8 µs
            e0 = e_now();
            ta = sc_time_stamp();
            CHECK(wr({0xA5, 0xFF}) == TLM_OK_RESPONSE);
            wait_idle();
            wait(10, SC_US);
            span = (sc_time_stamp() - ta).to_seconds();
            CHECK_NEAR(e_now() - e0, p_base * span * 1e6 + p_low * 8 * 8e-6 * 1e6, 1e-3);
            // 空闲时线不低：功率回到基础值
            e0 = e_now();
            wait(1, SC_MS);
            CHECK_NEAR(e_now() - e0, p_base * 1e-3 * 1e6, 1e-6);
        }

        // 14. 第二个器件：地址0x1B（AD1:AD0=11），100 kHz；一条写命令的I2C时间按其自己的时钟
        bus2.set_roms({R3});
        t0 = sc_time_stamp();
        CHECK(wr2({0xB4}) == TLM_OK_RESPONSE);
        if (timed) CHECK_TIME(sc_time_stamp() - t0, sc_time(18.0 / 100e3, SC_SEC));  // 18个SCL @100 kHz = 180 µs
        if (timed) wait(2 * s_rstl + 2 * s_rsth);
        CHECK(wr2({0xE1, 0xF0}) == TLM_OK_RESPONSE);
        CHECK(rd2(rx, 1) == TLM_OK_RESPONSE);
        CHECK_EQ(rx[0] & 0x03, 0x02);  // 复位完成，存在脉冲
        t0 = sc_time_stamp();
        CHECK(rd2(rx, 2) == TLM_OK_RESPONSE);
        if (timed) CHECK_TIME(sc_time_stamp() - t0, sc_time(27.0 / 100e3, SC_SEC));
        std::vector<uint8_t> tmp = {0xB4};
        CHECK(xfer(i2c2, A, TLM_WRITE_COMMAND, tmp) == TLM_ADDRESS_ERROR_RESPONSE);  // 0x1A不是第二个器件的地址
        CHECK_EQ(bus2.log.size(), 1);

        done = true;
        sc_stop();
    }
};

int sc_main(int argc, char* argv[]) {
    std::string config_file = "../json/ds2482.json";
    bool timed = true;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--untimed") == 0) timed = false;
        else config_file = argv[i];
    }
    sc_report_handler::set_handler(count_warnings);
    // 在配置副本上改参数：第一个器件AD1:AD0=10（0x1A）、400 kHz；第二个器件AD1:AD0=11（0x1B）、100 kHz；功能运行时关闭timing_enabled
    const std::string file1 = timed ? "ds2482_test.json" : "ds2482_untimed.json";
    const std::string file2 = timed ? "ds2482_test2.json" : "ds2482_untimed2.json";
    const std::string file_bad = "ds2482_bad.json";
    {
        std::ifstream in(config_file);
        nlohmann::json cfg = nlohmann::json::parse(in);
        if (!timed) cfg["timing_enabled"]["value"] = false;
        nlohmann::json c1 = cfg, c2 = cfg, c3 = cfg;
        c1["i2c_address_pins"]["value"] = 2;
        c2["i2c_address_pins"]["value"] = 3;
        c2["i2c_clock"]["value"] = 100000.0;
        c3["ow_t_rstl_std"]["value"] = 1000.0;  // 超出valid_range [570, 630]
        std::ofstream(file1) << c1.dump(4);
        std::ofstream(file2) << c2.dump(4);
        std::ofstream(file_bad) << c3.dump(4);
    }
    // 构造时检查valid_range，越界抛异常；缺文件也抛异常
    bool thrown = false;
    try { DS2482 bad("bad", file_bad); } catch (const std::exception&) { thrown = true; }
    CHECK(thrown);
    thrown = false;
    try { DS2482 bad("bad2", "no_such_file.json"); } catch (const std::exception&) { thrown = true; }
    CHECK(thrown);

    sc_signal<bool> pctlz("pctlz"), pctlz2("pctlz2");
    DS2482 dut("ds2482", file1);
    DS2482 dut2("ds2482b", file2);
    OwBus bus("bus"), bus2("bus2");
    dut.pctlz(pctlz);
    dut2.pctlz(pctlz2);
    dut.ow.bind(bus.socket);
    dut2.ow.bind(bus2.socket);
    Host host("host", dut, dut2, bus, bus2, pctlz, timed);
    host.i2c.bind(dut.i2c);
    host.i2c2.bind(dut2.i2c);

    wave::SignalObserver wave_pins("wave_pins"); sc_start(sc_time(100, SC_SEC));  // 有限时间上限；run()结束时调用sc_stop
    if (!host.done) { ++failures; std::printf("FAIL host run did not finish\n"); }
    std::printf("%s (%s): %d checks, %d failures\n", failures ? "FAILED" : "PASSED",
                timed ? "timed" : "untimed", checks, failures);
    return failures ? 1 : 0;
}
