// MCP23S17 16位SPI GPIO扩展器 —— 实现
//
// 结构：
//   SPI目标侧    b_transport → spi_frame：逐字节计时（spi_wait），操作码匹配后按地址字节设指针，之后逐字节读写寄存器。
//                一次b_transport即一次片选期间的传输，传输时间只在spi_wait()中推进。
//   寄存器与引脚 write_slot改寄存器；pins_ev_/int_ev_延迟后由drive_pins/drive_int改引脚。
//   中断         on_inputs锁存引脚变化，refresh_interrupts重算中断并在中断出现时捕获INTCAP。
//   功耗         状态变化时set_power()重算当前功率，account()对时间积分得到能耗。
// 总线假设：主机与本器件一对一或经CS选通连接；SPI总线合成（多个从机共用SO）由总线模块负责，本模型只输出自己的miso。
// 手册页码均指 Microchip DS20001952C（doc/MCP23017_MCP23S17.pdf）中印刷的页码。
#include "mcp23s17.h"

#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

using json = nlohmann::json;
using namespace sc_core;
using namespace tlm;

namespace {
// IOCON各位（图3-6，p.21）
constexpr uint8_t kBank = 0x80;        // BANK：1=PORTA与PORTB寄存器分块（00h–0Ah，10h–1Ah）（p.20）
constexpr uint8_t kMirror = 0x40;      // MIRROR：1=INTA与INTB内部相连，任一组中断两个引脚都有效（p.20，表3-6 p.24）
constexpr uint8_t kSeqop = 0x20;       // SEQOP：1=字节模式，指针不自动递增（p.21）
constexpr uint8_t kHaen = 0x08;        // HAEN：1=使用A2:A0引脚匹配操作码，0=硬件地址为000，引脚被忽略（p.20–21）
constexpr uint8_t kOdr = 0x04;         // ODR：1=INT为开漏输出，覆盖INTPOL（p.21–22）
constexpr uint8_t kIntpol = 0x02;      // INTPOL：1=INT高有效，0=低有效（ODR=0时有效，p.21）
constexpr uint8_t kIocWritable = 0xFE; // IOCON bit0未实现，读为0（p.21）

// SPI操作码（图3-5、图3-7，p.15–16）：0100 A2 A1 A0 R/W
constexpr uint8_t kOpcodeBase = 0x40;  // 操作码高4位0100
constexpr uint8_t kReadBit = 0x01;     // R/W位：1=读，0=写（p.15）

// 读取一个参数；有valid_range时检查取值范围
// json格式说明要求数值型字段取值必须在valid_range内，越界即抛异常，不做修正
template <class T>
T param(const json& cfg, const char* key) {
    const json& p = cfg.at(key);
    const T v = p.at("value").get<T>();
    if (p.contains("valid_range") && p["valid_range"].is_array() && p["valid_range"].size() == 2 &&
        p["valid_range"][0].is_number()) {
        const double lo = p["valid_range"][0].get<double>(), hi = p["valid_range"][1].get<double>();
        if (double(v) < lo || double(v) > hi)
            throw std::runtime_error(std::string("parameter out of valid_range: ") + key);
    }
    return v;
}
}  // namespace

// 构造：读json → 注册TLM回调 → 注册进程
//   on_reset/on_inputs/drive_pins/drive_int只由事件触发（dont_initialize），避免在power_on之前用未初始化的状态驱动引脚；
//   power_on不加dont_initialize，仿真开始时执行一次，相当于器件上电（p.12）。
MCP23S17::MCP23S17(sc_module_name name, const std::string& config_file)
    : sc_module(name), spi("spi"), io_in("io_in"), io_out("io_out"), io_oe("io_oe"), int_a("int_a"),
      int_b("int_b"), reset_n("reset_n") {
    load_config(config_file);
    spi.register_b_transport(this, &MCP23S17::b_transport);
    SC_METHOD(on_reset);
    sensitive << reset_n;
    dont_initialize();
    SC_METHOD(on_inputs);
    sensitive << io_in;
    dont_initialize();
    SC_METHOD(drive_pins);
    sensitive << pins_ev_;
    dont_initialize();
    SC_METHOD(drive_int);
    sensitive << int_ev_;
    dont_initialize();
    SC_METHOD(power_on);
}

// 读json：基本信息直接取值，功能配置与性能参数经param()检查范围
// timing_enabled为false时两个器件延迟直接置0，后面的代码不再区分
void MCP23S17::load_config(const std::string& config_file) {
    std::ifstream f(config_file);
    if (!f) throw std::runtime_error("cannot open config file: " + config_file);
    const json cfg = json::parse(f);

    // 基本信息，供get_*接口读取
    name_ = cfg.at("name").at("value").get<std::string>();
    version_ = cfg.at("version").at("value").get<double>();
    latency_ns_ = cfg.at("latency").at("value").get<double>();
    power_mw_ = cfg.at("power").at("value").get<double>();
    area_mm2_ = cfg.at("area").at("value").get<double>();

    // 功能配置参数
    address_pins_ = param<int>(cfg, "spi_address_pins");
    timing_enabled_ = cfg.at("timing_enabled").at("value").get<bool>();
    spi_max_hz_ = param<double>(cfg, "spi_clock_max");
    // 性能参数：功耗相关
    vdd_ = param<double>(cfg, "supply_voltage");
    idd_active_ua_ = param<double>(cfg, "supply_current_active");
    istb_ua_ = param<double>(cfg, "standby_current");
    ipu_ua_ = param<double>(cfg, "pullup_current");
    // 性能参数：器件延迟（手册只给最大值，表1-5，p.10）
    t_out_ = timing_enabled_ ? sc_time(param<double>(cfg, "output_valid_time"), SC_NS) : SC_ZERO_TIME;
    t_int_ = timing_enabled_ ? sc_time(param<double>(cfg, "interrupt_valid_time"), SC_NS) : SC_ZERO_TIME;
}

// ---- 外部可读信息 ----
// 构造时已从json缓存，这里直接返回，不再重复读文件
std::string MCP23S17::get_name() const { return name_; }
double MCP23S17::get_version() const { return version_; }
double MCP23S17::get_latency() const { return latency_ns_; }
double MCP23S17::get_power() const { return power_mw_; }
double MCP23S17::get_area() const { return area_mm2_; }

// ---- 可测性接口 ----
// 地址 = 0x20 + 有效A2:A0；有效值在HAEN=1时取引脚，HAEN=0时为0（p.20，图3-5 p.15）
uint8_t MCP23S17::address() const { return uint8_t(0x20 | ((iocon_ & kHaen) ? address_pins_ : 0)); }
uint8_t MCP23S17::reg(unsigned a) const { return read_slot(decode(a)); }  // 无副作用读取，不清中断
unsigned MCP23S17::pointer() const { return pointer_; }

// ---- SPI目标侧 ----
// 一次调用 = 一次片选期间的传输（CS低→CS高）。传输结束时把响应写回payload，读出的字节写回扩展的miso。
// 不应答时（spi_frame返回false）：miso留空，响应为TLM_ADDRESS_ERROR_RESPONSE，总线按全1处理。
// 在SC_THREAD中先同步delay；帧首交付时按字节推进SCK，已完成的帧在当前时刻提交。
void MCP23S17::b_transport(tlm_generic_payload& trans, sc_time& delay) {
    auto* frame = interconnect::spi::receive(trans, delay);
    if (!frame) return;
    SpiExtension& ext = *frame;
    bus_active_ = true;
    set_power();
    const bool sel = spi_frame(trans.get_data_ptr(), trans.get_data_length(), ext);
    bus_active_ = false;
    set_power();
    trans.set_response_status(sel ? TLM_OK_RESPONSE : TLM_ADDRESS_ERROR_RESPONSE);
}

// 操作码匹配（图3-5、图3-7，p.15–16）：
//   高4位须为0100；A2:A0与IOCON.HAEN配合：HAEN=1时与引脚相同，HAEN=0时须为000，引脚被忽略（p.20）。
//   注：手册要求A2:A0引脚无论HAEN如何都必须外部偏置（p.15、p.20），模型不检查偏置，只是HAEN=0时不使用引脚值。
bool MCP23S17::opcode_selects(uint8_t op) const {
    const unsigned hw = (iocon_ & kHaen) ? address_pins_ : 0;
    return (op & 0xF0) == kOpcodeBase && ((op >> 1) & 7) == hw;
}

// 一次片选期间的传输（p.15–16，图1-5、图1-6 p.8）：
//   字节0：操作码。不符（或复位中、模式/位序不支持）则整次传输不应答，但仍消耗各字节的SCK时间（总线在动）。
//   字节1：寄存器地址，设置指针。SPI每次传输都带地址，没有单独的设指针报文（p.15）。
//   字节2起：写时为数据，每字节8个SCK，LSb结束时写入（图1-7，p.9）；输出在TGPOV后生效（表1-5，p.10）。
//            读时为读出的数据，在该字节时刻取值；读GPIO或INTCAP时在该字节结束后清除中断（p.25）。
//            顺序模式下指针每字节加1并回绕（p.13、p.15）。
// 模式：只支持模式0（0,0）与模式3（1,1），MSB先发（图1-5，p.8）。其余模式/位序不被解码（模型假设）。
// 模式1,1：上电后CS需先翻转一次才能通信（图1-5注1，p.8）；模型把上电后第一个模式3传输视为该次翻转，不解码。
bool MCP23S17::spi_frame(const unsigned char* data, unsigned len, SpiExtension& ext) {
    bool ignore = ext.lsb_first || (ext.mode != 0 && ext.mode != 3);
    if (ext.mode == 3) {
        ignore = ignore || cs_toggle_pending_;
        cs_toggle_pending_ = false;
    }
    ext.miso.assign(len, 0xFF);
    bool sel = false;
    for (unsigned i = 0; i < len; ++i) {
        if (!ext.wire_time_elapsed) spi_wait(8, ext.sclk_hz);  // 第i字节的8个SCK（p.9，表1-4 p.8）
        if (i == 0) {
            sel = !ignore && reset_n.read() && opcode_selects(data[0]);  // 复位中不应答（表1-2，p.5）
            continue;
        }
        if (!sel) continue;
        if (i == 1) {
            pointer_ = data[1];  // 寄存器地址（p.15–16）
            continue;
        }
        if (data[0] & kReadBit) ext.miso[i] = read_at_pointer();  // 读：返回字节，数据字节在miso中（p.15）
        else write_at_pointer(data[i]);                          // 写：数据字节（p.15）
    }
    if (!sel) ext.miso.clear();  // 不应答：留空，总线按全1处理（sc18is606同一约定）
    return sel;
}

// 按SCK推进时间：每个SCK周期为1/hz；只计字节本身（8个SCK），不计CS建立/保持与帧间间隔（表1-4，p.8–9）。
void MCP23S17::spi_wait(unsigned sck_cycles, double hz) {
    if (timing_enabled_) wait(sc_time(sck_cycles / hz, SC_SEC));
}

// ---- 寄存器与地址 ----
// 地址映射（表3-4、表3-5，p.17–18）。
//   BANK=0：A/B成对，地址=2*种类+端口（00h IODIRA、01h IODIRB、…、0Ah/0Bh IOCON、…、14h OLATA、15h OLATB）
//   BANK=1：PORTA为00h–0Ah，PORTB为10h–1Ah，IOCON在05h和15h
//   其余地址无对应寄存器（手册未规定读写结果，模型读为0、写被忽略，见说明文档“模型限制”）
MCP23S17::Slot MCP23S17::decode(unsigned a) const {
    static const Reg order[11] = {kIODIR, kIPOL, kGPINTEN, kDEFVAL, kINTCON, kIOCON,
                                  kGPPU,  kINTF, kINTCAP, kGPIO, kOLAT};
    if (!(iocon_ & kBank)) {
        if (a > 0x15) return {kNone, 0};
        return {order[a >> 1], a & 1};
    }
    if (a <= 0x0A) return {order[a], 0};
    if (a >= 0x10 && a <= 0x1A) return {order[a - 0x10], 1};
    return {kNone, 0};
}

// 读寄存器（p.17–25）：GPIO为引脚值，INTF为中断标志，INTCAP为捕获值，其余为寄存器内容
uint8_t MCP23S17::read_slot(Slot s) const {
    const Port& q = port_[s.port];
    switch (s.kind) {
    case kIODIR: return q.iodir;
    case kIPOL: return q.ipol;
    case kGPINTEN: return q.gpinten;
    case kDEFVAL: return q.defval;
    case kINTCON: return q.intcon;
    case kIOCON: return iocon_;
    case kGPPU: return q.gppu;
    case kINTF: return intf(s.port);
    case kINTCAP: return q.intcap;
    case kGPIO: return port_value(s.port, true);
    case kOLAT: return q.olat;
    default: return 0;  // 无效地址
    }
}

// 写寄存器（p.17–24）
//   IODIR改变：输出位随引脚延迟t_out_生效，且影响上拉功耗与中断屏蔽（p.18、p.25）；
//   GPINTEN写0时清除该位未处理的引脚变化标志（模型假设，手册未规定）；
//   INTF、INTCAP只读，写入被忽略（p.22、p.23）；
//   GPIO写入即写OLAT（p.23–24）。
void MCP23S17::write_slot(Slot s, uint8_t v) {
    Port& q = port_[s.port];
    switch (s.kind) {
    case kIODIR: q.iodir = v; pins_ev_.notify(t_out_); refresh_interrupts(); set_power(); break;
    case kIPOL: q.ipol = v; break;
    case kGPINTEN: q.gpinten = v; q.pending &= v; refresh_interrupts(); break;
    case kDEFVAL: q.defval = v; refresh_interrupts(); break;
    case kINTCON: q.intcon = v; refresh_interrupts(); break;
    case kIOCON: iocon_ = v & kIocWritable; refresh_interrupts(); break;
    case kGPPU: q.gppu = v; set_power(); break;
    case kGPIO:
    case kOLAT: q.olat = v; pins_ev_.notify(t_out_); break;
    default: break;  // INTF、INTCAP只读；无效地址写入被忽略
    }
}

// 读当前指针处的寄存器（p.13、p.25）。
//   读GPIO或INTCAP时，读出后清除本组锁存的引脚变化中断（先读值，再清除；手册为数据LSb送出后清除）。
uint8_t MCP23S17::read_at_pointer() {
    const Slot s = decode(pointer_);
    const uint8_t v = read_slot(s);
    if (s.kind == kGPIO || s.kind == kINTCAP) clear_pending(s.port);
    advance_pointer();
    return v;
}

// 写指针处的寄存器，然后推进指针（p.13）
void MCP23S17::write_at_pointer(uint8_t v) {
    write_slot(decode(pointer_), v);
    advance_pointer();
}

// 指针推进（p.13、p.20–21）：
//   SEQOP=0（顺序模式）：每字节后加1；越过最后一个寄存器（BANK=0为15h，BANK=1为1Ah）后回到00h；
//   SEQOP=1且BANK=0（字节模式）：在A/B寄存器对内翻转（xor 1），如IODIRA↔IODIRB；
//   SEQOP=1且BANK=1（字节模式）：指针保持不变。
void MCP23S17::advance_pointer() {
    const bool bank = iocon_ & kBank;
    const bool seqop = iocon_ & kSeqop;
    if (!seqop) pointer_ = uint8_t((pointer_ + 1) % (bank ? 0x1B : 0x16));
    else if (!bank) pointer_ ^= 1;
}

// ---- 引脚与中断 ----
// 本组输入引脚的外部电平（表2-1，p.11）
uint8_t MCP23S17::raw_in(unsigned p) const { return uint8_t((io_in.read().to_uint() >> (8 * p)) & 0xFF); }

// 本组引脚值（p.17、p.23）：输入位取外部电平，输出位取OLAT（读回器件自己驱动的值）。
//   polarity=true时（GPIO读出）输入位再与IPOL异或（p.18：IPOL只作用于输入位）；
//   polarity=false时为INTCAP捕获的“引脚上的逻辑电平”（p.23），不做极性反转。
uint8_t MCP23S17::port_value(unsigned p, bool polarity) const {
    const Port& q = port_[p];
    const uint8_t in = polarity ? uint8_t(raw_in(p) ^ q.ipol) : raw_in(p);
    return uint8_t((in & q.iodir) | (q.olat & uint8_t(~q.iodir)));
}

// INTF（p.22、p.25）：
//   引脚变化型（INTCON=0）：已使能、为输入、且已锁存的变化标志（读GPIO/INTCAP清除）；
//   DEFVAL比较型（INTCON=1）：已使能输入中，电平与DEFVAL不同的位（条件持续存在即持续有效，不因读取而清除）。
uint8_t MCP23S17::intf(unsigned p) const {
    const Port& q = port_[p];
    const uint8_t en = q.gpinten & q.iodir;  // 只有已使能的输入引脚产生中断（p.19、p.24）
    const uint8_t change = q.pending & en & uint8_t(~q.intcon);
    const uint8_t level = uint8_t((raw_in(p) ^ q.defval) & en & q.intcon);
    return uint8_t(change | level);
}

// 读GPIO或INTCAP后清除本组锁存的引脚变化（p.24，表3-6）
void MCP23S17::clear_pending(unsigned p) {
    port_[p].pending = 0;
    refresh_interrupts();
}

// 重算两组中断（p.25）：
//   中断刚出现（原来无中断、现在有）时捕获INTCAP，此后直到中断被清除前不再更新（p.25：第一个事件捕获）；
//   随后安排drive_int，延迟t_int_后更新INT引脚（TGPINT/TINTD，表1-5，p.10）。
void MCP23S17::refresh_interrupts() {
    for (unsigned p = 0; p < 2; ++p) {
        Port& q = port_[p];
        const bool act = intf(p) != 0;
        if (act && !q.active) q.intcap = port_value(p, false);
        q.active = act;
    }
    int_ev_.notify(t_int_);
}

// 上电（p.12）：引脚为输入，寄存器取复位值；采样当前引脚电平作为引脚变化的参照，INT初值为无效电平
void MCP23S17::power_on() {
    ext_prev_ = io_in.read().to_uint();
    pins_ev_.notify(SC_ZERO_TIME);
    int_ev_.notify(SC_ZERO_TIME);
    set_power();
}

// 复位（表1-2，p.5）：RESET为低时寄存器取复位值、引脚高阻、INT撤销、不应答；释放后按上电默认工作。
// 复位使IOCON.HAEN=0（p.17、p.20），之后操作码只匹配000。TIOZ（最大1 µs）与TRSTL不建模，复位立即生效。
void MCP23S17::on_reset() {
    if (!reset_n.read()) {
        for (Port& q : port_) q = Port();  // 复位值：IODIR=FF，其余为0（表3-4、表3-5，p.17–18）
        iocon_ = 0;
        pointer_ = 0;
    }
    pins_ev_.notify(SC_ZERO_TIME);
    int_ev_.notify(SC_ZERO_TIME);
    refresh_interrupts();
    set_power();
}

// 外部引脚变化（p.25）：对已使能输入位记录变化标志；输出位（IODIR=0）不参与（p.24）。
//   所有输入位的变化都按外部电平记录，IODIR改为输入时不会产生假中断（模型假设，手册未规定）。
void MCP23S17::on_inputs() {
    const unsigned now = io_in.read().to_uint();
    const unsigned edge = now ^ ext_prev_;
    ext_prev_ = now;
    for (unsigned p = 0; p < 2; ++p) {
        Port& q = port_[p];
        const uint8_t e = uint8_t(edge >> (8 * p));
        q.pending |= uint8_t(e & q.iodir & q.gpinten & uint8_t(~q.intcon));
    }
    refresh_interrupts();
    set_power();
}

// 驱动引脚（p.17、p.24）：
//   io_oe = IODIR取反（1=推挽输出）；io_out只保留输出位的OLAT；复位期间全部高阻。
void MCP23S17::drive_pins() {
    const bool rst = !reset_n.read();
    const unsigned dir = port_[0].iodir | (port_[1].iodir << 8);
    const unsigned olat = port_[0].olat | (port_[1].olat << 8);
    io_out.write(rst ? 0 : (olat & ~dir & 0xFFFF));
    io_oe.write(rst ? 0 : (~dir & 0xFFFF));
}

// 驱动INT（p.21–22、p.24）：
//   MIRROR=1：两组中断的或，两引脚同时有效（表3-6）；MIRROR=0：各自独立。
//   ODR=1：开漏，只能拉低，有效时为低、无效时释放（外部上拉为高），INTPOL不起作用；
//   ODR=0：推挽，有效电平由INTPOL决定（1=高有效，0=低有效）。
void MCP23S17::drive_int() {
    bool a = intf(0) != 0;
    bool b = intf(1) != 0;
    if (iocon_ & kMirror) a = b = a || b;
    const bool active_level = (iocon_ & kOdr) ? false : ((iocon_ & kIntpol) != 0);
    int_a.write(a ? active_level : !active_level);
    int_b.write(b ? active_level : !active_level);
}

// ---- 功耗 ----
// 传输期间（CS低）取工作电流，CS高取待机电流（表1-1，p.4）；
// 每个已使能上拉（GPPU=1）且为输入（IODIR=1）且被外部拉低的引脚，另耗IPU（D070，p.4）。
// 先account()按旧功率结算到当前时刻，再算新功率。
void MCP23S17::set_power() {
    account();
    unsigned pulled = 0;
    const unsigned ext = io_in.read().to_uint();
    for (unsigned p = 0; p < 2; ++p)
        for (unsigned i = 0; i < 8; ++i) {
            const unsigned bit = 8 * p + i;
            if ((port_[p].gppu >> i & 1) && (port_[p].iodir >> i & 1) && !(ext >> bit & 1)) ++pulled;
        }
    const double base = bus_active_ ? idd_active_ua_ : istb_ua_;
    power_now_mw_ = vdd_ * (base + ipu_ua_ * pulled) * 1e-3;  // V×uA×1e-3 = mW
}

// 能耗积分：从上次结算时刻到现在，按当前功率累加。mW×s×1e6 = nJ。
void MCP23S17::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += power_now_mw_ * (now - power_since_).to_seconds() * 1e6;
    power_since_ = now;
}

// 读累计能耗前先结算到当前时刻，保证读到的是最新值
double MCP23S17::energy_nj() {
    account();
    return energy_nj_;
}
