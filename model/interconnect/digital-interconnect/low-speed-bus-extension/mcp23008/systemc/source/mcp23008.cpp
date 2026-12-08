#include "../../../../protocols/i2c.h"
// MCP23008 8位I2C GPIO扩展器 —— 实现
//
// 结构：
//   I2C目标侧    b_transport → address_phase → do_write / do_read → end_access
//                一次b_transport即一条完整报文，总线时间只在bus_wait()中推进。
//   寄存器与引脚 write_slot改寄存器；pins_ev_/int_ev_延迟后由drive_pins/drive_int改引脚。
//   中断         on_inputs锁存引脚变化，refresh_interrupts重算中断并在中断出现时捕获INTCAP。
//   功耗         状态变化时set_power()重算当前功率，account()对时间积分得到能耗。
// 总线假设：主机与本器件一对一直连，总线时间由本器件按json中的i2c_clock计算。
//   多个器件共用一条总线时需另加总线模块做地址路由和统一时钟。
// 手册页码均指 Microchip DS20001919G（doc/MCP23008_MCP23S08.pdf）中印刷的页码。
// 与mcp23017的差别：只有一个8位端口、11个寄存器（00h–0Ah）、没有BANK与MIRROR、只有一个INT引脚；
//   IOCON只有SEQOP、DISSLW、HAEN（MCP23008不用）、ODR、INTPOL；GP7按手册为只出不进（gp7_output_only参数）。
#include "mcp23008.h"

#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

using json = nlohmann::json;
using namespace sc_core;
using namespace tlm;

namespace {
// IOCON各位（寄存器1-6，p.14）
constexpr uint8_t kSeqop = 0x20;   // SEQOP：1=字节模式，指针不自动递增（p.5、p.14）
constexpr uint8_t kOdr = 0x04;     // ODR：1=INT为开漏输出，覆盖INTPOL（p.14）
constexpr uint8_t kIntpol = 0x02;  // INTPOL：1=INT高有效，0=低有效（ODR=0时有效，p.14）
constexpr uint8_t kIocWritable = 0x3E;  // bit7:6、bit0未实现，读为0；DISSLW、HAEN只存不用（p.14）
constexpr unsigned kNumRegs = 11;  // 00h–0Ah（表1-2，p.5）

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
//   power_on不加dont_initialize，仿真开始时执行一次，相当于器件上电（p.5）。
MCP23008::MCP23008(sc_module_name name, const std::string& config_file)
    : sc_module(name), i2c("i2c"), io_in("io_in"), io_out("io_out"), io_oe("io_oe"), int_out("int_out"),
      reset_n("reset_n") {
    load_config(config_file);
    i2c.register_b_transport(this, &MCP23008::b_transport);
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
void MCP23008::load_config(const std::string& config_file) {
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
    address_pins_ = param<int>(cfg, "i2c_address_pins");
    gp7_output_only_ = cfg.at("gp7_output_only").at("value").get<bool>();
    timing_enabled_ = cfg.at("timing_enabled").at("value").get<bool>();
    i2c_hz_ = param<double>(cfg, "i2c_clock");
    // 性能参数：功耗相关
    vdd_ = param<double>(cfg, "supply_voltage");
    idd_active_ua_ = param<double>(cfg, "supply_current_active");
    istb_ua_ = param<double>(cfg, "standby_current");
    ipu_ua_ = param<double>(cfg, "pullup_current");
    // 性能参数：器件延迟（手册只给最大值，表2-3，p.29）
    t_out_ = timing_enabled_ ? sc_time(param<double>(cfg, "output_valid_time"), SC_NS) : SC_ZERO_TIME;
    t_int_ = timing_enabled_ ? sc_time(param<double>(cfg, "interrupt_valid_time"), SC_NS) : SC_ZERO_TIME;
}

// ---- 外部可读信息 ----
// 构造时已从json缓存，这里直接返回，不再重复读文件
std::string MCP23008::get_name() const { return name_; }
double MCP23008::get_version() const { return version_; }
double MCP23008::get_latency() const { return latency_ns_; }
double MCP23008::get_power() const { return power_mw_; }
double MCP23008::get_area() const { return area_mm2_; }

// ---- 可测性接口 ----
uint8_t MCP23008::address() const { return uint8_t(0x20 | address_pins_); }  // 0100 A2A1A0，图1-2，p.7
uint8_t MCP23008::reg(unsigned a) const { return read_slot(a); }              // 无副作用读取，不清中断
unsigned MCP23008::pointer() const { return pointer_; }

// ---- I2C目标侧 ----
// 一次调用 = 一条报文：START、地址字节、若干数据字节、STOP（图1-1，p.6）
//   TLM_IGNORE_COMMAND：不占总线，直接返回OK；
//   地址不符或复位中：只花地址字节的时间，返回TLM_ADDRESS_ERROR_RESPONSE，表示器件不应答；
//   地址相符：按读写分别处理，报文结束后功耗回到待机。
// 定时模式先消费到达延迟，再按SCL推进总线时间；调用方须在SC_THREAD中。
void MCP23008::b_transport(tlm_generic_payload& trans, sc_time& delay) {
    interconnect::i2c::consume_delay(delay);
    if (trans.get_command() == TLM_IGNORE_COMMAND) { trans.set_response_status(TLM_OK_RESPONSE); return; }
    if (!interconnect::i2c::valid(trans)) return;
    if (interconnect::i2c::split_write_read(trans, delay, [this](auto& phase, auto& time) {
        b_transport(phase, time);
    })) return;
    const double hz = interconnect::i2c::target_clock(trans, i2c_hz_, timing_enabled_);
    const tlm_command cmd = trans.get_command();
    if (!address_phase(uint8_t(trans.get_address()), hz)) { trans.set_response_status(TLM_ADDRESS_ERROR_RESPONSE); return; }
    trans.set_response_status(cmd == TLM_WRITE_COMMAND
                                  ? do_write(trans.get_data_ptr(), trans.get_data_length(), hz)
                                  : do_read(trans.get_data_ptr(), trans.get_data_length(), hz));
    end_access();
}

// 写报文（p.5）：第1个数据字节为寄存器地址，设置指针；
//   之后每个数据字节写入指针所指寄存器，并按SEQOP推进指针。
//   只有地址字节的写报文用于设置指针，供随后的读报文使用（图1-1，p.6）。
// 每个字节先等9个SCL（8位数据+ACK），在ACK时刻生效，与手册“每个字节传输后写入”一致（p.5）。
tlm_response_status MCP23008::do_write(const unsigned char* data, unsigned len, double hz) {
    for (unsigned i = 0; i < len; ++i) {
        bus_wait(9, hz);
        if (i == 0) { pointer_ = data[0]; continue; }  // 寄存器地址（p.5）
        write_at_pointer(data[i]);
    }
    return TLM_OK_RESPONSE;
}

// 读报文（p.5）：从当前指针开始连续读，指针按SEQOP推进，报文结束后保持不变。
tlm_response_status MCP23008::do_read(unsigned char* data, unsigned len, double hz) {
    for (unsigned i = 0; i < len; ++i) {
        bus_wait(9, hz);  // 器件发出8位数据，主机回ACK（图1-1，p.6）
        data[i] = read_at_pointer();
    }
    return TLM_OK_RESPONSE;
}

// 地址字节（p.7，图1-2）：总线一开始有报文就按工作电流计（IDD测试条件为SCL运行，D004，p.22），
// 所以地址不符的报文也计9个SCL的工作功耗，之后立即结束、回到待机。
// 复位为低时器件不应答（表2-1，p.24：RESET期间器件处于复位状态）。
bool MCP23008::address_phase(uint8_t addr7, double hz) {
    bus_active_ = true;
    set_power();
    bus_wait(9, hz);
    if (addr7 == address() && reset_n.read()) return true;
    end_access();
    return false;
}

// 报文结束（STOP）：功耗回到待机（p.5）
void MCP23008::end_access() {
    bus_active_ = false;
    set_power();
}

// 推进总线时间：每个SCL周期为1/i2c_hz_；只计字节本身，不计START/STOP和tBUF等间隔（p.25–26）。
void MCP23008::bus_wait(unsigned scl_cycles, double hz) {
    if (timing_enabled_) wait(sc_time(scl_cycles / hz, SC_SEC));
}

// ---- 寄存器 ----
// 读寄存器（p.8–19）：GPIO为引脚值，INTF为中断标志，INTCAP为捕获值，其余为寄存器内容。
//   地址>0Ah无对应寄存器（手册未规定读写结果，模型读为0、写被忽略，见说明文档“模型限制”）。
uint8_t MCP23008::read_slot(unsigned a) const {
    switch (a) {
    case kIODIR: return iodir_;
    case kIPOL: return ipol_;
    case kGPINTEN: return gpinten_;
    case kDEFVAL: return defval_;
    case kINTCON: return intcon_;
    case kIOCON: return iocon_;
    case kGPPU: return gppu_;
    case kINTF: return intf();
    case kINTCAP: return intcap_;
    case kGPIO: return port_value(true);
    case kOLAT: return olat_;
    default: return 0;
    }
}

// 写寄存器（p.8–19）
//   IODIR改变：输出位随引脚延迟t_out_生效，且影响上拉功耗与中断屏蔽（p.9、p.20）；
//   GPINTEN写0时清除该位未处理的引脚变化标志（模型假设，手册未规定）；
//   INTF、INTCAP只读，写入被忽略（p.16、p.17）；
//   GPIO写入即写OLAT（p.18–19）。
void MCP23008::write_slot(unsigned a, uint8_t v) {
    switch (a) {
    case kIODIR: iodir_ = v; pins_ev_.notify(t_out_); refresh_interrupts(); set_power(); break;
    case kIPOL: ipol_ = v; break;
    case kGPINTEN: gpinten_ = v; pending_ &= v; refresh_interrupts(); break;
    case kDEFVAL: defval_ = v; refresh_interrupts(); break;
    case kINTCON: intcon_ = v; refresh_interrupts(); break;
    case kIOCON: iocon_ = v & kIocWritable; refresh_interrupts(); break;
    case kGPPU: gppu_ = v; set_power(); break;
    case kGPIO:
    case kOLAT: olat_ = v; pins_ev_.notify(t_out_); break;
    default: break;  // INTF、INTCAP只读；无效地址写入被忽略
    }
}

// 读当前指针处的寄存器（p.5、p.20）。
//   读GPIO或INTCAP时，读出后清除锁存的引脚变化中断（先读值，再清除）。
uint8_t MCP23008::read_at_pointer() {
    const uint8_t v = read_slot(pointer_);
    if (pointer_ == kGPIO || pointer_ == kINTCAP) clear_pending();
    advance_pointer();
    return v;
}

// 写指针处的寄存器，然后推进指针（p.5）
void MCP23008::write_at_pointer(uint8_t v) {
    write_slot(pointer_, v);
    advance_pointer();
}

// 指针推进（p.5、p.14）：
//   SEQOP=0（顺序模式）：每字节后加1；越过最后一个寄存器0Ah后回到00h（p.5）；
//   SEQOP=1（字节模式）：指针保持不变，可反复读同一个寄存器（p.5）。
void MCP23008::advance_pointer() {
    if (!(iocon_ & kSeqop)) pointer_ = uint8_t((pointer_ + 1) % kNumRegs);
}

// ---- 引脚与中断 ----
// 有输入通路的引脚：手册称GP7只能作输出（p.1、p.4、p.9），gp7_output_only_时去掉bit7
uint8_t MCP23008::in_mask() const { return gp7_output_only_ ? uint8_t(0x7F) : uint8_t(0xFF); }

// 引脚的外部电平（表1-1，p.4）；无输入通路的位为0
uint8_t MCP23008::raw_in() const { return uint8_t(io_in.read().to_uint() & in_mask()); }

// 引脚值（p.18–19）：输入位取外部电平，输出位取OLAT（读回器件自己驱动的值）。
//   polarity=true时（GPIO读出）输入位再与IPOL异或（p.10：IPOL只作用于输入位）；
//   polarity=false时为INTCAP捕获的“引脚上的逻辑电平”（p.17），不做极性反转。
uint8_t MCP23008::port_value(bool polarity) const {
    const uint8_t in = polarity ? uint8_t(raw_in() ^ ipol_) : raw_in();
    const uint8_t is_in = iodir_ & in_mask();  // 真正作输入的位
    return uint8_t((in & is_in) | (olat_ & uint8_t(~is_in)));
}

// INTF（p.16、p.20）：
//   引脚变化型（INTCON=0）：已使能、为输入、且已锁存的变化标志（读GPIO/INTCAP清除）；
//   DEFVAL比较型（INTCON=1）：已使能输入中，电平与DEFVAL不同的位（条件持续存在即持续有效，不因读取而清除）。
uint8_t MCP23008::intf() const {
    const uint8_t en = gpinten_ & iodir_ & in_mask();  // 只有已使能的输入引脚产生中断（p.11、p.20）
    const uint8_t change = pending_ & en & uint8_t(~intcon_);
    const uint8_t level = uint8_t((raw_in() ^ defval_) & en & intcon_);
    return uint8_t(change | level);
}

// 读GPIO或INTCAP后清除锁存的引脚变化（p.20）
void MCP23008::clear_pending() {
    pending_ = 0;
    refresh_interrupts();
}

// 重算中断（p.20）：
//   中断刚出现（原来无中断、现在有）时捕获INTCAP，此后直到中断被清除前不再更新（p.20：第一个事件捕获）；
//   随后安排drive_int，延迟t_int_后更新INT引脚（TGPINT/TINTD，表2-3，p.29）。
void MCP23008::refresh_interrupts() {
    const bool act = intf() != 0;
    if (act && !active_) intcap_ = port_value(false);
    active_ = act;
    int_ev_.notify(t_int_);
}

// 上电（p.5）：引脚为输入，寄存器取复位值；采样当前引脚电平作为引脚变化的参照，INT初值为无效电平
void MCP23008::power_on() {
    ext_prev_ = io_in.read().to_uint();
    pins_ev_.notify(SC_ZERO_TIME);
    int_ev_.notify(SC_ZERO_TIME);
    set_power();
}

// 复位（表2-1，p.24）：RESET为低时寄存器取复位值、引脚高阻、INT撤销、不应答；释放后按上电默认工作。
// TIOZ（最大1 µs）与TRSTL不建模，复位立即生效。
void MCP23008::on_reset() {
    if (!reset_n.read()) {
        iodir_ = 0xFF;  // 复位值：IODIR=FF，其余为0（表1-3，p.8）
        ipol_ = gpinten_ = defval_ = intcon_ = iocon_ = gppu_ = olat_ = 0;
        pending_ = intcap_ = 0;
        active_ = false;
        pointer_ = 0;
    }
    pins_ev_.notify(SC_ZERO_TIME);
    int_ev_.notify(SC_ZERO_TIME);
    refresh_interrupts();
    set_power();
}

// 外部引脚变化（p.20）：对已使能输入位记录变化标志；输出位（IODIR=0）不参与（p.20）。
//   所有输入位的变化都按外部电平记录，IODIR改为输入时不会产生假中断（模型假设，手册未规定）。
void MCP23008::on_inputs() {
    const unsigned now = io_in.read().to_uint();
    const uint8_t edge = uint8_t((now ^ ext_prev_) & in_mask());
    ext_prev_ = now;
    pending_ |= uint8_t(edge & iodir_ & gpinten_ & uint8_t(~intcon_));
    refresh_interrupts();
    set_power();
}

// 驱动引脚（p.9、p.19）：
//   io_oe = IODIR取反（1=推挽输出）；io_out只保留输出位的OLAT；复位期间全部高阻。
void MCP23008::drive_pins() {
    const bool rst = !reset_n.read();
    io_out.write(rst ? 0 : (olat_ & ~iodir_ & 0xFF));
    io_oe.write(rst ? 0 : (~iodir_ & 0xFF));
}

// 驱动INT（p.14、p.20）：
//   ODR=1：开漏，只能拉低，有效时为低、无效时释放（外部上拉为高），INTPOL不起作用；
//   ODR=0：推挽，有效电平由INTPOL决定（1=高有效，0=低有效）。
void MCP23008::drive_int() {
    const bool a = intf() != 0;
    const bool active_level = (iocon_ & kOdr) ? false : ((iocon_ & kIntpol) != 0);
    int_out.write(a ? active_level : !active_level);
}

// ---- 功耗 ----
// 总线活动时取工作电流，空闲取待机电流（D004、D005，p.22）；
// 每个已使能上拉（GPPU=1）且为输入（IODIR=1）且被外部拉低的引脚，另耗IPU（D070，p.22）。
// 先account()按旧功率结算到当前时刻，再算新功率。
void MCP23008::set_power() {
    account();
    unsigned pulled = 0;
    const unsigned ext = io_in.read().to_uint();
    for (unsigned i = 0; i < 8; ++i)
        if ((gppu_ >> i & 1) && (((iodir_ & in_mask()) >> i) & 1) && !(ext >> i & 1)) ++pulled;
    const double base = bus_active_ ? idd_active_ua_ : istb_ua_;
    power_now_mw_ = vdd_ * (base + ipu_ua_ * pulled) * 1e-3;  // V×uA×1e-3 = mW
}

// 能耗积分：从上次结算时刻到现在，按当前功率累加。mW×s×1e6 = nJ。
void MCP23008::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += power_now_mw_ * (now - power_since_).to_seconds() * 1e6;
    power_since_ = now;
}

// 读累计能耗前先结算到当前时刻，保证读到的是最新值
double MCP23008::energy_nj() {
    account();
    return energy_nj_;
}
