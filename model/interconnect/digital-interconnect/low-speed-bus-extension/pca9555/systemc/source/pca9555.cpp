#include "../../../../protocols/i2c.h"
// PCA9555 16位I2C GPIO扩展器 —— 实现
//
// 结构：
//   I2C目标侧    b_transport → address_phase → do_write / do_read → end_access
//                一次b_transport即一条完整报文，总线时间只在bus_wait()中推进。
//   寄存器与引脚 write_reg改寄存器，经pins_ev_/int_ev_延迟通知drive_pins/drive_int改引脚。
//   功耗         状态变化时set_power()重算当前功率，account()对时间积分得到能耗。
// 总线假设：主控与本器件一对一直连，总线时间由本器件按json中的i2c_clock计算。
//   多个器件共用一条总线时需另加总线模块做地址路由和统一时钟，见address_phase/bus_wait的说明。
// 手册页码均指NXP PCA9555 Rev.10（doc/PCA9555.pdf）。
#include "pca9555.h"

#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

using json = nlohmann::json;
using namespace sc_core;
using namespace tlm;

namespace {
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
//   drive_pins/drive_int只由事件触发（dont_initialize），避免在power_on之前用未初始化的状态驱动引脚；
//   on_inputs对io_in敏感，外部引脚每次变化都重新判断中断和功耗；
//   power_on不加dont_initialize，仿真开始时执行一次，相当于器件上电复位（p.8）。
PCA9555::PCA9555(sc_module_name name, const std::string& config_file)
    : sc_module(name), i2c("i2c"), io_in("io_in"), io_out("io_out"), io_oe("io_oe"), int_n("int_n") {
    load_config(config_file);
    i2c.register_b_transport(this, &PCA9555::b_transport);
    SC_METHOD(drive_pins);
    sensitive << pins_ev_;
    dont_initialize();
    SC_METHOD(drive_int);
    sensitive << int_ev_;
    dont_initialize();
    SC_METHOD(on_inputs);
    sensitive << io_in;
    dont_initialize();
    SC_METHOD(power_on);
}

// 读json：基本信息直接取值，功能配置与性能参数经param()检查范围
// timing_enabled为false时两个器件延迟直接置0，后面的代码不再区分
void PCA9555::load_config(const std::string& config_file) {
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
    // 性能参数：功耗相关
    vdd_ = param<double>(cfg, "supply_voltage");
    idd_active_ua_ = param<double>(cfg, "supply_current_active");
    istb_high_ua_ = param<double>(cfg, "standby_current_inputs_high");
    istb_low_ua_ = param<double>(cfg, "standby_current_inputs_low");
    // 性能参数：器件延迟（手册只给最大值，p.20）
    t_out_ = timing_enabled_ ? sc_time(param<double>(cfg, "output_valid_time"), SC_NS) : SC_ZERO_TIME;
    t_int_ = timing_enabled_ ? sc_time(param<double>(cfg, "interrupt_valid_time"), SC_NS) : SC_ZERO_TIME;
}

// ---- 外部可读信息 ----
// 构造时已从json缓存，这里直接返回，不再重复读文件
std::string PCA9555::get_name() const { return name_; }
double PCA9555::get_version() const { return version_; }
double PCA9555::get_latency() const { return latency_ns_; }
double PCA9555::get_power() const { return power_mw_; }
double PCA9555::get_area() const { return area_mm2_; }

// ---- I2C目标侧 ----
// 一次调用 = 一条报文：START、地址字节、若干数据字节、STOP
//   TLM_IGNORE_COMMAND：不占总线，直接返回OK；
//   地址不符：只花地址字节的时间，返回TLM_ADDRESS_ERROR_RESPONSE，表示器件不应答（NACK）；
//   地址相符：按读写分别处理，报文结束后功耗回到待机。
// 定时模式先消费到达延迟，再按SCL推进总线时间；调用方须在SC_THREAD中。
void PCA9555::b_transport(tlm_generic_payload& trans, sc_time& delay) {
    interconnect::i2c::consume_delay(delay);
    if (trans.get_command() == TLM_IGNORE_COMMAND) { trans.set_response_status(TLM_OK_RESPONSE); return; }
    if (!interconnect::i2c::valid(trans)) return;
    if (interconnect::i2c::split_write_read(trans, delay, [this](auto& phase, auto& time) {
        b_transport(phase, time);
    })) return;
    const double hz = interconnect::i2c::target_clock(trans, i2c_hz_, timing_enabled_);
    const tlm_command cmd = trans.get_command();
    const unsigned addr7 = unsigned(trans.get_address());
    if (!address_phase(uint8_t(addr7), hz)) { trans.set_response_status(TLM_ADDRESS_ERROR_RESPONSE); return; }
    trans.set_response_status(cmd == TLM_WRITE_COMMAND
                                  ? do_write(trans.get_data_ptr(), trans.get_data_length(), hz)
                                  : do_read(trans.get_data_ptr(), trans.get_data_length(), hz));
    end_access();
}

// 写报文（p.9）：
//   第1字节是命令字节，低3位为寄存器号，作为指针；
//   之后每个数据字节写入指针所指寄存器，指针在同一寄存器对内交替（2↔3、4↔5、6↔7）。
//   只有命令字节的写报文用于设置指针，供随后的读报文使用（p.11）。
// 每个字节先等9个SCL（8位数据+ACK），在ACK时刻生效，与真实器件一致。
tlm_response_status PCA9555::do_write(const unsigned char* data, unsigned len, double hz) {
    for (unsigned i = 0; i < len; ++i) {
        bus_wait(9, hz);  // 每字节在其ACK时刻生效
        if (i == 0) { pointer_ = data[0] & 7; continue; }  // 命令字节，表4，p.6；高位忽略
        write_reg(pointer_, data[i]);
        pointer_ ^= 1;  // 同一寄存器对内交替，p.9
    }
    return TLM_OK_RESPONSE;
}

// 读报文（p.11）：从当前指针开始连续读，指针同样在寄存器对内交替，报文结束后保持不变。
// 读输入寄存器（0/1）时，该组的中断基准更新为当前引脚值，于是中断撤销（p.14）；
// 两组基准各自独立，读端口0不会清除端口1引起的中断。
tlm_response_status PCA9555::do_read(unsigned char* data, unsigned len, double hz) {
    for (unsigned i = 0; i < len; ++i) {
        bus_wait(9, hz);  // 器件发出8位数据，主控回ACK
        data[i] = reg(pointer_);
        if (pointer_ < 2) {  // 读输入寄存器：该组的中断基准更新为当前值，p.14
            int_ref_[pointer_] = pin_levels(pointer_);
            int_ev_.notify(t_int_);  // 中断引脚经trst(INT_N)后撤销
        }
        pointer_ ^= 1;
    }
    return TLM_OK_RESPONSE;
}

// 地址字节阶段：总线一开始有报文就按工作电流计（IDD的测试条件是SCL持续运行，p.18），
// 所以地址不符的报文也计9个SCL的工作功耗，之后立即结束、回到待机。
// 器件地址固定为0100 A2A1A0（Fig 7，p.6）。
// 一对一直连时这就是完整的总线行为；多器件共用总线时，地址匹配和总线时间应移到总线模块。
bool PCA9555::address_phase(uint8_t addr7, double hz) {
    bus_active_ = true;
    set_power();
    bus_wait(9, hz);
    if (addr7 == address()) return true;
    end_access();
    return false;
}

// 报文结束（STOP）：功耗回到待机
void PCA9555::end_access() {
    bus_active_ = false;
    set_power();
}

// 推进总线时间：每个SCL周期为1/i2c_hz_；只计字节本身，不计START/STOP和tBUF等间隔。
// 本模型中只有这里推进总线时间，改为由外部总线模块计时时只需改这一处。
void PCA9555::bus_wait(unsigned scl_cycles, double hz) {
    if (timing_enabled_) wait(sc_time(scl_cycles / hz, SC_SEC));
}

// ---- 寄存器与引脚 ----
// 引脚实际电平（p.8）：方向寄存器位为1是输入，取外部电平；为0是输出，取输出寄存器。
// 输出位读回的是器件自己驱动的值，外部若强行拉成相反电平，模型不体现。
uint8_t PCA9555::pin_levels(unsigned bank) const {
    const uint8_t ext = uint8_t(io_in.read().to_uint() >> (8 * bank));
    const uint8_t dir = regs_[6 + bank];
    return uint8_t((ext & dir) | (regs_[2 + bank] & ~dir));
}

// 写寄存器（p.7–8）：
//   0/1 输入寄存器只读，写入被忽略；
//   2/3 输出、6/7 方向改变后，引脚经tv(Q)才变化；
//   4/5 极性反转只影响读出的值，不改引脚，也不影响中断（中断比较的是引脚电平本身，模型假设）。
// 每次写都通知一次中断更新：多数情况下结果不变，统一处理更简单。
void PCA9555::write_reg(unsigned r, uint8_t v) {
    if (r < 2) return;  // 输入寄存器只读，写入被忽略
    regs_[r] = v;
    if (r != 4 && r != 5) pins_ev_.notify(t_out_);  // 输出或方向变化，tv(Q)后生效
    int_ev_.notify(t_int_);
}

// 上电复位（p.8）：寄存器已取复位值（见头文件regs_初值），全部引脚为输入。
// 中断基准取上电时的引脚值，否则引脚为低时一上电就会误报中断。
void PCA9555::power_on() {
    for (unsigned b = 0; b < 2; ++b) int_ref_[b] = pin_levels(b);  // 上电时输入寄存器反映当前引脚
    pins_ev_.notify(SC_ZERO_TIME);
    int_ev_.notify(SC_ZERO_TIME);
    set_power();
}

// 把输出锁存和方向寄存器写到引脚：
//   io_oe = 方向寄存器取反（1=推挽输出）；io_out只保留输出位，输入位清0。
void PCA9555::drive_pins() {
    const unsigned dir = regs_[6] | (regs_[7] << 8);
    io_out.write((regs_[2] | (regs_[3] << 8)) & ~dir & 0xFFFF);
    io_oe.write(~dir & 0xFFFF);
    int_ev_.notify(t_int_);  // 输出变为输入时，若引脚电平与基准不同会触发中断，p.14
}

// 外部引脚变化：重新判断中断，并更新待机电流（被拉低的输入数变了）
void PCA9555::on_inputs() {
    int_ev_.notify(t_int_);
    set_power();
}

// 中断判断（p.14）：输入位当前电平与该组基准不同即拉低int_n，变回基准值则自动撤销；
// 输出位（方向位为0）不参与判断。置位和撤销都按tv(INT_N)/trst(INT_N)固定延迟后执行，
// 延迟期间引脚又变回去时，到期判断结果为无中断，即短脉冲被吸收。
void PCA9555::drive_int() {
    bool active = false;
    for (unsigned b = 0; b < 2; ++b)
        if ((pin_levels(b) ^ int_ref_[b]) & regs_[6 + b]) active = true;
    int_n.write(!active);
}

// ---- 功耗 ----
// 总线活动时取IDD；空闲取Istb，并按被拉低的输入引脚数在全高与全低两点间线性插值（依据Fig 21，p.19）
// 被拉低的输入经内部约100kΩ上拉耗电，这是待机电流随输入电平变化的原因；
// 总线活动时同样叠加这部分电流。输出引脚的负载电流不计（手册测试条件为no load）。
// 先account()按旧功率结算到当前时刻，再算新功率。
void PCA9555::set_power() {
    account();
    unsigned low = 0;
    const unsigned dir = regs_[6] | (regs_[7] << 8);
    const unsigned ext = io_in.read().to_uint();
    for (unsigned i = 0; i < 16; ++i)
        if ((dir >> i & 1) && !(ext >> i & 1)) ++low;  // 只统计方向为输入且外部为低的引脚
    const double pull_ua = (istb_low_ua_ - istb_high_ua_) * low / 16.0;
    power_now_mw_ = vdd_ * ((bus_active_ ? idd_active_ua_ : istb_high_ua_) + pull_ua) * 1e-3;  // V×uA×1e-3 = mW
}

// 能耗积分：从上次结算时刻到现在，按当前功率累加。mW×s×1e6 = nJ。
void PCA9555::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += power_now_mw_ * (now - power_since_).to_seconds() * 1e6;
    power_since_ = now;
}

// 读累计能耗前先结算到当前时刻，保证读到的是最新值
double PCA9555::energy_nj() {
    account();
    return energy_nj_;
}
