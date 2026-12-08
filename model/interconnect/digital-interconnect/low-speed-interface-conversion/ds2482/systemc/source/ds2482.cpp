#include "../../../../protocols/i2c.h"
// DS2482-100 单通道I2C→1-Wire主控桥 —— 实现
//
// 结构：
//   I2C目标侧    b_transport → do_write（命令解释）/ do_read（寄存器读出）；总线时间只在bus_wait()中推进。
//   1-Wire引擎   命令在其“约定边沿”（命令字节的ACK下降沿、bit byte的MSB、写字节数据的LSB）处由start_op()置1WB并交给
//                ow_engine线程；引擎按json中的1-Wire时序逐个时隙执行，每个时隙/复位通过ow发起套接字调用一次目标。
//   状态更新     SBR、TSB、DIR、SD、PPD在手册规定的采样时刻更新，1WB在命令时长结束时清除（p.10–14）。
//   功耗         set_power()重算当前功率，account()对时间积分得到能耗。
// 总线假设：主机与本器件一对一直连，I2C时间由本器件按json中的i2c_clock计算；不计START、STOP、tBUF等间隔。
// 手册页码均指 DS2482-100 Rev 11（doc/DS2482-100.pdf）PDF页脚“Analog Devices | n”的页码。
#include "ds2482.h"

#include <fstream>
#include <nlohmann/json.hpp>
#include <sstream>
#include <stdexcept>

using json = nlohmann::json;
using namespace sc_core;
using namespace tlm;

namespace {
// 命令码（p.9–14，表Table 4的legend，p.17）
constexpr uint8_t kDrst = 0xF0;    // Device Reset
constexpr uint8_t kSrp = 0xE1;     // Set Read Pointer
constexpr uint8_t kWcfg = 0xD2;    // Write Configuration
constexpr uint8_t kOwRst = 0xB4;   // 1-Wire Reset
constexpr uint8_t kOwSb = 0x87;    // 1-Wire Single Bit
constexpr uint8_t kOwWb = 0xA5;    // 1-Wire Write Byte
constexpr uint8_t kOwRb = 0x96;    // 1-Wire Read Byte
constexpr uint8_t kOwTrip = 0x78;  // 1-Wire Triplet
// 读指针码（表1，p.9）
constexpr uint8_t kPtrStatus = 0xF0;
constexpr uint8_t kPtrData = 0xE1;
constexpr uint8_t kPtrConfig = 0xC3;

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
//   ow_engine线程平时停在start_ev_上；drive_pctlz不加dont_initialize，仿真开始时写出PCTLZ的初始电平（高，MOSFET关）。
DS2482::DS2482(sc_module_name name, const std::string& config_file)
    : sc_module(name), i2c("i2c"), ow("ow"), pctlz("pctlz") {
    load_config(config_file);
    i2c.register_b_transport(this, &DS2482::b_transport);
    SC_THREAD(ow_engine);
    SC_METHOD(drive_pctlz);
    sensitive << pins_ev_;
    set_power();
}

// 读json：基本信息直接取值，功能配置与性能参数经param()检查范围
// timing_enabled为false时所有器件延迟直接置0，后面的代码不再区分
void DS2482::load_config(const std::string& config_file) {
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
    timing_enabled_ = cfg.at("timing_enabled").at("value").get<bool>();
    i2c_hz_ = param<double>(cfg, "i2c_clock");
    // 性能参数：1-Wire时序，标准与overdrive各一组，单位µs，取典型值（p.2–3）
    auto us = [&](const std::string& key) {
        const double v = param<double>(cfg, key.c_str());
        return timing_enabled_ ? sc_time(v, SC_US) : SC_ZERO_TIME;
    };
    for (int od = 0; od < 2; ++od) {
        const std::string s = od ? "_od" : "_std";
        Timing& t = od ? od_ : std_;
        t.w1l = us("ow_t_w1l" + s);
        t.msr = us("ow_t_msr" + s);
        t.slot = us("ow_t_slot" + s);
        t.w0l = us("ow_t_w0l" + s);
        t.rstl = us("ow_t_rstl" + s);
        t.msp = us("ow_t_msp" + s);
        t.si = us("ow_t_si" + s);
        t.rsth = us("ow_t_rsth" + s);
    }
    t_ow_start_ = timing_enabled_ ? sc_time(param<double>(cfg, "ow_start_delay"), SC_NS) : SC_ZERO_TIME;
    t_devrst_ = timing_enabled_ ? sc_time(param<double>(cfg, "device_reset_time"), SC_NS) : SC_ZERO_TIME;
    // 性能参数：功耗相关
    vcc_ = param<double>(cfg, "supply_voltage");
    icc_ua_ = param<double>(cfg, "supply_current");
    rwpu_ohm_ = param<double>(cfg, "weak_pullup_resistance");
}

// ---- 外部可读信息 ----
// 构造时已从json缓存，这里直接返回，不再重复读文件
std::string DS2482::get_name() const { return name_; }
double DS2482::get_version() const { return version_; }
double DS2482::get_latency() const { return latency_ns_; }
double DS2482::get_power() const { return power_mw_; }
double DS2482::get_area() const { return area_mm2_; }

// ---- 可测性接口 ----
uint8_t DS2482::address() const { return uint8_t(0x18 | address_pins_); }  // 0011 0 AD1 AD0，Fig 8，p.15
uint8_t DS2482::pointer() const { return pointer_; }
uint8_t DS2482::status() const { return status_byte(); }
uint8_t DS2482::config() const { return config_byte(); }
uint8_t DS2482::read_data() const { return read_data_; }
bool DS2482::busy() const { return busy_; }
bool DS2482::strong_pullup() const { return spu_active_; }

// 状态寄存器（p.8）：bit7 DIR、6 TSB、5 SBR、4 RST、3 LL、2 SD、1 PPD、0 1WB
uint8_t DS2482::status_byte() const {
    return uint8_t(busy_ | ppd_ << 1 | sd_ << 2 | ll_ << 3 | rst_ << 4 | sbr_ << 5 | tsb_ << 6 | dir_ << 7);
}

// 配置寄存器读出值（p.6）：bit3 1WS、bit2 SPU、bit1 恒0、bit0 APU，高半字节恒为0
uint8_t DS2482::config_byte() const { return uint8_t(ows_ << 3 | spu_ << 2 | apu_); }

// ---- I2C目标侧 ----
// 一次调用 = 一条报文：地址字节（9个SCL）加若干数据字节（p.15–17）
//   TLM_IGNORE_COMMAND：不占总线，直接返回OK；
//   地址不符：只花地址字节的时间，返回TLM_ADDRESS_ERROR_RESPONSE，表示器件不应答；
//   地址相符：按读写分别处理。1-Wire忙时器件仍应答地址（p.16“acknowledges at least its slave address”）。
// 定时模式先消费到达延迟，再按SCL推进总线时间；调用方须在SC_THREAD中。
void DS2482::b_transport(tlm_generic_payload& trans, sc_time& delay) {
    interconnect::i2c::consume_delay(delay);
    if (trans.get_command() == TLM_IGNORE_COMMAND) { trans.set_response_status(TLM_OK_RESPONSE); return; }
    if (!interconnect::i2c::valid(trans)) return;
    if (interconnect::i2c::split_write_read(trans, delay, [this](auto& phase, auto& time) {
        b_transport(phase, time);
    })) return;
    const double hz = interconnect::i2c::target_clock(trans, i2c_hz_, timing_enabled_);
    const tlm_command cmd = trans.get_command();
    bus_wait(9, hz);
    if (trans.get_address() != address()) {
        trans.set_response_status(interconnect::i2c::nack(trans, 0, TLM_ADDRESS_ERROR_RESPONSE));
        return;
    }
    trans.set_response_status(cmd == TLM_WRITE_COMMAND ? do_write(trans, hz)
                                                       : do_read(trans.get_data_ptr(), trans.get_data_length(), hz));
}

// 推进I2C时间：每个SCL周期为1/i2c_hz_；只计字节本身，不计START/STOP和tBUF（p.4）。
void DS2482::bus_wait(double scl_cycles, double hz) {
    if (timing_enabled_ && scl_cycles > 0) wait(sc_time(scl_cycles / hz, SC_SEC));
}

// 写报文（p.9–14、p.17）：第1字节是命令码，需要参数的命令再收一个参数字节，多余的字节一律不应答。
//   每个字节的时间按9个SCL计，命令的约定边沿（ACK下降沿、MSB、LSB）按其在字节中的位置精确放置：
//     Device Reset、1-Wire Reset、Read Byte：命令码ACK下降沿（命令字节第8个SCL之后）
//     Single Bit、Triplet：参数字节的MSB下降沿（参数字节开始）
//     Write Byte：参数字节的LSB下降沿（参数字节第7个SCL之后）
//   忙（1WB=1）时，除Device Reset与Set Read Pointer外的命令码不应答、命令被忽略（p.9–14“Error Response”）。
tlm_response_status DS2482::do_write(tlm_generic_payload& tx, double hz) {
    const auto* d = tx.get_data_ptr();
    const unsigned len = tx.get_data_length();
    if (len == 0) return TLM_OK_RESPONSE;
    const uint8_t cmd = d[0];
    bus_wait(8, hz);  // 命令码8位，随后到达ACK位的下降沿
    const bool needs_idle = cmd == kWcfg || cmd == kOwRst || cmd == kOwSb || cmd == kOwWb || cmd == kOwRb || cmd == kOwTrip;
    if (!(needs_idle || cmd == kDrst || cmd == kSrp) || (needs_idle && busy_)) {
        bus_wait(1, hz);  // 命令码未应答，主控随即停止
        return interconnect::i2c::nack(tx, 1);
    }
    unsigned used = 1;  // 已被应答的字节数
    switch (cmd) {
    case kDrst:  // 命令时长最大525 ns，从命令码ACK下降沿算起，其后1-Wire活动终止（p.9）
        if (timing_enabled_) {
            wait(t_devrst_);
            device_reset();
            wait(sc_time(1.0 / i2c_hz_, SC_SEC) - t_devrst_);  // 补满ACK位的一个SCL；i2c_clock不超过400 kHz，一个SCL大于525 ns
        } else {
            device_reset();
        }
        break;
    case kOwRst:
    case kOwRb:  // 1-Wire活动在ACK下降沿起算（p.10、p.13）
        start_op(cmd == kOwRst ? Op::kReset : Op::kRead, 0);
        bus_wait(1, hz);
        break;
    case kSrp:
    case kWcfg: {  // 参数在参数字节的ACK上升沿生效（p.9–10）
        bus_wait(1, hz);
        if (len < 2) return TLM_OK_RESPONSE;  // 只有命令码：命令未完成，不执行
        used = 2;
        const uint8_t p = d[1];
        bus_wait(8, hz);
        // 无效指针码、高低半字节不互补的配置字节：参数不应答，命令被忽略（p.9–10）
        const bool ok = cmd == kSrp ? (p == kPtrStatus || p == kPtrData || p == kPtrConfig)
                                    : ((p >> 4) == uint8_t(~p & 0x0F));
        if (!ok) { bus_wait(1, hz); return interconnect::i2c::nack(tx, 2); }
        bus_wait(1, hz);
        if (cmd == kSrp) {
            pointer_ = p;
        } else {  // Write Configuration：1WS、SPU、APU更新，RST清0，读指针指向配置寄存器（p.10）
            apu_ = p & 1;
            ows_ = (p >> 3) & 1;
            spu_ = (p >> 2) & 1;
            if (!spu_ && spu_active_) end_strong_pullup();  // SPU写0结束强上拉（p.7）
            rst_ = false;
            pointer_ = kPtrConfig;
            if (apu_ && !warned_apu_) {
                warned_apu_ = true;
                SC_REPORT_WARNING(name(), "APU (active pullup) is only recorded in the Configuration Register, it does not change the 1-Wire timing");
            }
        }
        break;
    }
    case kOwSb:
    case kOwTrip:  // 1-Wire活动从参数字节的MSB起算（p.11、p.14）
        bus_wait(1, hz);
        if (len < 2) return TLM_OK_RESPONSE;
        used = 2;
        start_op(cmd == kOwSb ? Op::kSingle : Op::kTriplet, d[1]);
        bus_wait(9, hz);
        break;
    case kOwWb:  // 1-Wire活动从数据字节的LSB起算（p.13）
        bus_wait(1, hz);
        if (len < 2) return TLM_OK_RESPONSE;
        used = 2;
        bus_wait(7, hz);
        start_op(Op::kWrite, d[1]);
        bus_wait(2, hz);
        break;
    default: break;
    }
    if (len > used) {  // 多余字节不应答（p.16）
        bus_wait(9, hz);
        return interconnect::i2c::nack(tx, int(used + 1));
    }
    return TLM_OK_RESPONSE;
}

// 读报文（p.16–17）：连续读读指针所指的寄存器，读指针不变，主控可借此轮询1WB。
//   每个字节在其起点（地址ACK之后或上一字节的ACK之后）取值，再计9个SCL；
//   读状态寄存器时，LL在这一刻采样线电平（p.8“sampling … during the acknowledge cycle”）。
tlm_response_status DS2482::do_read(unsigned char* data, unsigned len, double hz) {
    for (unsigned i = 0; i < len; ++i) {
        uint8_t v;
        if (pointer_ == kPtrStatus) {
            ll_ = line_sample();
            v = status_byte();
        } else if (pointer_ == kPtrData) {
            v = read_data_;
        } else {
            v = config_byte();
        }
        bus_wait(9, hz);
        data[i] = v;
    }
    return TLM_OK_RESPONSE;
}

// ---- 命令效果 ----
// Device Reset（p.9）：状态RST=1，1WB、PPD、SD、SBR、TSB、DIR=0，配置1WS、APU、SPU=0，读指针指向状态寄存器，
// 终止进行中的1-Wire活动并结束强上拉。读数据寄存器不在手册列出的受影响位中，保持不变；LL不是存储位，不受影响。
void DS2482::device_reset() {
    ++epoch_;
    reset_ev_.notify();
    busy_ = line_low_ = strong_slot_ = false;
    apu_ = spu_ = ows_ = false;
    ppd_ = sd_ = sbr_ = tsb_ = dir_ = false;
    rst_ = true;
    pointer_ = kPtrStatus;
    if (spu_active_) { spu_active_ = false; pins_ev_.notify(SC_ZERO_TIME); }
    set_power();
}

// 产生1-Wire通信的命令开始（p.7、p.9–14）：
//   先结束旧的强上拉（同时SPU位清0），再按当前配置取本命令的SPU与1WS；读指针指向状态寄存器；置1WB。
//   定时运行交给引擎线程，功能运行直接同步执行完（1WB不会被观察到为1）。
void DS2482::start_op(Op::Kind kind, uint8_t arg) {
    if (spu_active_) end_strong_pullup();
    Op o;
    o.kind = kind;
    o.arg = arg;
    o.spu = spu_;
    o.od = ows_;
    pointer_ = kPtrStatus;
    busy_ = true;
    if (timing_enabled_) {
        op_ = o;
        start_ev_.notify();
    } else {
        run_op(o, epoch_);
    }
}

// 强上拉结束（p.7）：SPU位自动清0，PCTLZ恢复为高
void DS2482::end_strong_pullup() {
    spu_active_ = false;
    spu_ = false;
    pins_ev_.notify(SC_ZERO_TIME);
}

// ---- 1-Wire引擎 ----
void DS2482::ow_engine() {
    while (true) {
        wait(start_ev_);
        run_op(op_, epoch_);
    }
}

// 推进1-Wire时间；等待期间发生Device Reset则返回false，调用者放弃命令
bool DS2482::ow_wait(sc_time t, unsigned epoch) {
    if (timing_enabled_ && t > SC_ZERO_TIME) wait(t, reset_ev_);
    return epoch == epoch_;
}

// 执行一条1-Wire命令（p.10–14）：先等1-Wire活动开始的延迟（最大262.5 ns），再按命令种类执行；
//   完成时清1WB。总时长 = 延迟 + 各时隙，与手册“tSLOT + 262.5 ns”等一致。
bool DS2482::run_op(const Op& op, unsigned epoch) {
    const Timing& t = op.od ? od_ : std_;
    if (!ow_wait(t_ow_start_, epoch)) return false;
    bool ok = true;
    bool s = false;
    const std::function<void(bool)> none = [](bool) {};
    switch (op.kind) {
    case Op::kReset:
        ok = do_reset_cycle(op, t, epoch);
        break;
    case Op::kSingle:  // 单比特：bit byte的MSB为V，SBR在tMSR处更新（p.11）
        ok = do_slot(t, op.od, (op.arg >> 7) & 1, op.spu, s, [this](bool b) { sbr_ = b; }, epoch);
        break;
    case Op::kWrite:  // 写字节：8个时隙，最低位先发；强上拉从最后一位的上升沿开始（p.7、p.13）
        for (int i = 0; ok && i < 8; ++i)
            ok = do_slot(t, op.od, (op.arg >> i) & 1, op.spu && i == 7, s, none, epoch);
        break;
    case Op::kRead: {  // 读字节：8个写1/读时隙，最先读到的位放在bit0，完成时写入读数据寄存器（p.13）
        uint8_t v = 0;
        for (int i = 0; ok && i < 8; ++i) {
            ok = do_slot(t, op.od, true, false, s, none, epoch);
            v = uint8_t(v | (s ? 1 : 0) << i);
        }
        if (ok) read_data_ = v;
        break;
    }
    case Op::kTriplet: {  // 三连（p.14，表3）：两个读时隙，再写一位；两个读为00时方向取V，01写0，10与11写1
        const bool v = (op.arg >> 7) & 1;
        bool a = false, b = false, d = false;
        ok = do_slot(t, op.od, true, false, a, [this](bool x) { sbr_ = x; }, epoch);
        if (ok)
            ok = do_slot(t, op.od, true, false, b, [&](bool x) {
                tsb_ = x;  // 第2位的采样；方向在此时确定，DIR同时更新（p.14“TSB and DIR are updated at the second tMSR”）
                dir_ = (!a && !x) ? v : a;
            }, epoch);
        if (ok) {
            d = dir_;
            ok = do_slot(t, op.od, d, false, s, none, epoch);
        }
        break;
    }
    }
    if (!ok) return false;
    busy_ = false;
    return true;
}

// 复位/存在检测周期（p.10–11，Fig 4）：主控拉低tRSTL，释放后tSI处采样短路、tMSP处采样存在脉冲，总长tRSTL+tRSTH。
//   在tRSTL结束时调用目标一次；SD在tRSTL+tSI更新，PPD在tRSTL+tMSP更新；SD=1时PPD=0（p.8）。
//   SPU=1时强上拉随复位后的上升沿接通，手册称此时PPD可能无效（p.7、p.10），模型取PPD=0并给出警告。
bool DS2482::do_reset_cycle(const Op& op, const Timing& t, unsigned epoch) {
    slot_t0_ = sc_time_stamp();
    low_len_ = t.rstl;
    line_low_ = true;
    strong_slot_ = op.spu;
    set_power();
    if (op.spu) SC_REPORT_WARNING(name(), "strong pullup with 1-Wire Reset: presence pulse may be invalid, PPD modeled as 0");
    if (!slot_to(t.rstl, epoch)) return false;
    OwExtension ext;
    ext.op = OwExtension::kReset;
    ext.overdrive = op.od;
    ext.low_time = t.rstl;
    ext.strong_pullup = op.spu;
    tlm_generic_payload p;
    sc_time delay = SC_ZERO_TIME;
    p.set_command(TLM_WRITE_COMMAND);
    p.set_address(0);
    p.set_data_ptr(nullptr);
    p.set_data_length(0);
    p.set_response_status(TLM_INCOMPLETE_RESPONSE);
    p.set_extension(&ext);
    ow->b_transport(p, delay);
    p.clear_extension(&ext);  // 扩展在栈上，载荷析构前必须摘下
    if (timing_enabled_ && delay > SC_ZERO_TIME && !ow_wait(delay, epoch)) return false;
    if (!slot_to(t.rstl + t.si, epoch)) return false;
    sd_ = ext.shorted;
    if (!slot_to(t.rstl + t.msp, epoch)) return false;
    ppd_ = ext.presence && !ext.shorted && !op.spu;
    if (!slot_to(t.rstl + t.rsth, epoch)) return false;
    slot_end();
    return true;
}

// 一个时隙（p.11–12，Fig 5、6）：主控拉低tW0L（写0）或tW1L（写1/读），tMSR处采样线（主控写0时线为低，
//   否则取目标的电平），tSLOT处结束。采样点调用目标一次，并立即调用on_sample更新状态位。
bool DS2482::do_slot(const Timing& t, bool od, bool tx, bool strong, bool& sampled,
                     const std::function<void(bool)>& on_sample, unsigned epoch) {
    slot_t0_ = sc_time_stamp();
    low_len_ = tx ? t.w1l : t.w0l;
    line_low_ = true;
    strong_slot_ = strong;
    set_power();
    if (!slot_to(t.msr, epoch)) return false;
    OwExtension ext;
    ext.op = OwExtension::kSlot;
    ext.bit = tx;
    ext.overdrive = od;
    ext.low_time = low_len_;
    ext.strong_pullup = strong;
    tlm_generic_payload p;
    sc_time delay = SC_ZERO_TIME;
    p.set_command(TLM_WRITE_COMMAND);
    p.set_address(0);
    p.set_data_ptr(nullptr);
    p.set_data_length(0);
    p.set_response_status(TLM_INCOMPLETE_RESPONSE);
    p.set_extension(&ext);
    ow->b_transport(p, delay);
    p.clear_extension(&ext);
    if (timing_enabled_ && delay > SC_ZERO_TIME && !ow_wait(delay, epoch)) return false;
    sampled = tx && ext.level;
    on_sample(sampled);
    if (!slot_to(t.slot, epoch)) return false;
    slot_end();
    return true;
}

// 等到时隙内相对时刻rel。主控低电平段在low_len_处结束：此后线电平不再由主控拉低（功耗回落），
// 若本时隙要接强上拉，则此刻强上拉接通、PCTLZ变低（p.7，Fig 3）。
bool DS2482::slot_to(sc_time rel, unsigned epoch) {
    auto until = [&](sc_time target) {
        const sc_time now = sc_time_stamp();
        return ow_wait(target > now ? target - now : SC_ZERO_TIME, epoch);
    };
    if (line_low_ && rel >= low_len_) {
        if (!until(slot_t0_ + low_len_)) return false;
        slot_end();
    }
    return until(slot_t0_ + rel);
}

// 低电平段结束的处理；功能运行时各段时间都是0，在时隙末尾也要补做一次，因此可重复调用
void DS2482::slot_end() {
    if (!line_low_) return;
    line_low_ = false;
    if (strong_slot_) { spu_active_ = true; strong_slot_ = false; pins_ev_.notify(SC_ZERO_TIME); }
    set_power();
}

// 询问目标当前线电平，不发起通信（LL位，p.8）
bool DS2482::line_sample() {
    OwExtension ext;
    ext.op = OwExtension::kSample;
    tlm_generic_payload p;
    sc_time delay = SC_ZERO_TIME;
    p.set_command(TLM_READ_COMMAND);
    p.set_address(0);
    p.set_data_ptr(nullptr);
    p.set_data_length(0);
    p.set_response_status(TLM_INCOMPLETE_RESPONSE);
    p.set_extension(&ext);
    ow->b_transport(p, delay);
    p.clear_extension(&ext);
    return ext.level;
}

// ---- 引脚 ----
// PCTLZ为低有效的外部P-MOSFET控制，强上拉导通期间输出低电平（p.5、p.7）
void DS2482::drive_pctlz() { pctlz.write(!spu_active_); }

// ---- 功耗 ----
// 手册只给ICC最大值0.75 mA（Note 1，p.4），没有待机值，所以所有状态都耗VCC×ICC；
// 主控拉低1-Wire线（复位低电平段、时隙低电平段）时，VCC经弱上拉RWPU（1000–1675 Ω，p.2）对地，另耗VCC²/RWPU。
// 从机拉低线、强上拉的负载电流不建模。
void DS2482::set_power() {
    account();
    power_now_mw_ = vcc_ * icc_ua_ * 1e-3 + (line_low_ ? vcc_ * vcc_ / rwpu_ohm_ * 1e3 : 0.0);  // V×uA×1e-3 = mW；V²/Ω×1e3 = mW
}

// 能耗积分：从上次结算时刻到现在，按当前功率累加。mW×s×1e6 = nJ。
void DS2482::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += power_now_mw_ * (now - power_since_).to_seconds() * 1e6;
    power_since_ = now;
}

// 读累计能耗前先结算到当前时刻，保证读到的是最新值
double DS2482::energy_nj() {
    account();
    return energy_nj_;
}
