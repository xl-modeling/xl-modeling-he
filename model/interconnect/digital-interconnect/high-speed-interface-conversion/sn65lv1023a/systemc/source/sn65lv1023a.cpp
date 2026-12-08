// SN65LV1023A 10:1 LVDS串行器 —— 实现
//
// 结构：
//   采样线程   clock_thread每个TCLK采样沿调用on_edge：计PLL锁定、判断SYNC、取出突发中的字、生成帧。
//   并行侧     b_transport把N个字放入din_fifo_，等待它们被采样后返回。
//   串行侧     line_thread在帧末位离开DO±的时刻调用dout，接收方返回错误即计为丢帧。
//   控制       on_control响应PWRDN_n与DEN的变化：掉电复位锁定与SYNC计数，并切断线路。
//   功耗       状态变化时set_power()重算当前功率，account()对时间积分得到能耗。
// 手册页码均指TI SLLS621E（doc/SN65LV1023A.pdf）。
#include "sn65lv1023a.h"

#include <algorithm>
#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

using json = nlohmann::json;
using namespace sc_core;
using namespace tlm;

namespace {
// SYNC图样的12位：先发6个1，后发6个0（p.3）
const uint16_t kSyncBits = 0x03F;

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

// 构造：读json → 注册TLM回调 → 注册线程与方法
//   clock_thread在仿真开始时启动，第一个采样沿在时刻0（上升沿）或tTCP/2（下降沿）。
//   on_control不加dont_initialize，仿真开始时执行一次，取PWRDN_n与DEN的初始值。
//   line_thread只由帧入队事件和切断事件唤醒。
SN65LV1023A::SN65LV1023A(sc_module_name name, const std::string& config_file)
    : sc_module(name), din("din"), dout("dout"), den("den"), pwrdn_n("pwrdn_n"), sync1("sync1"), sync2("sync2") {
    load_config(config_file);
    din.register_b_transport(this, &SN65LV1023A::b_transport);
    SC_THREAD(clock_thread);
    SC_THREAD(line_thread);
    SC_METHOD(on_control);
    sensitive << pwrdn_n << den;
}

// 读json：基本信息直接取值，功能配置与性能参数经param()检查范围
// timing_enabled为false时，frame_latency_置0，account()也不积分能耗
void SN65LV1023A::load_config(const std::string& config_file) {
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
    timing_enabled_ = cfg.at("timing_enabled").at("value").get<bool>();
    tclk_hz_ = param<double>(cfg, "tclk_frequency");
    tclk_rf_ = cfg.at("tclk_rf").at("value").get<bool>();
    // 性能参数：时序
    const double td_offset_ns = param<double>(cfg, "td_s_offset");
    lock_cycles_ = unsigned(param<int>(cfg, "lock_cycles"));
    sync_min_pulse_ = unsigned(param<int>(cfg, "sync_min_pulse"));
    sync_patterns_ = unsigned(param<int>(cfg, "sync_patterns"));
    // 性能参数：供电与电流
    vcc_ = param<double>(cfg, "supply_voltage");
    iccd_10_ma_ = param<double>(cfg, "supply_current_10mhz");
    iccd_66_ma_ = param<double>(cfg, "supply_current_66mhz");
    iccxd_ma_ = param<double>(cfg, "supply_current_pwrdn");

    tclk_period_ = sc_time(1e12 / tclk_hz_, SC_PS);
    first_edge_ = tclk_rf_ ? SC_ZERO_TIME : tclk_period_ * 0.5;
    // 采样沿到帧末位 = td(S) + 一个串行帧 = (tTCP + 偏置) + tTCP（p.10、p.4）；功能运行时为0
    frame_latency_ = timing_enabled_ ? 2 * tclk_period_ + sc_time(td_offset_ns, SC_NS) : SC_ZERO_TIME;
}

// ---- 外部可读信息 ----
// 构造时已从json缓存，这里直接返回，不再重复读文件
std::string SN65LV1023A::get_name() const { return name_; }
double SN65LV1023A::get_version() const { return version_; }
double SN65LV1023A::get_latency() const { return latency_ns_; }
double SN65LV1023A::get_power() const { return power_mw_; }
double SN65LV1023A::get_area() const { return area_mm2_; }

// ---- 并行侧 ----
// 一次调用 = 一个突发：N个10位字，每字2字节小端（DIN0..9在bit0..9）。
// 字在调用之后的采样沿被采样（严格晚于调用时刻，见on_edge），最后一个字采样时返回，所以
// 若调用时刻为采样沿，突发占用N·tTCP。
// 返回状态：所有字都被锁存为OK；有字因未锁定、掉电或SYNC被忽略则返回TLM_GENERIC_ERROR_RESPONSE。
// 数据参数只取10位，高位忽略。delay参数不使用，时间由clock_thread体现，所以调用方必须在SC_THREAD中。
// 突发不可重入：上一个突发结束前不应再次调用。
void SN65LV1023A::b_transport(tlm_generic_payload& trans, sc_time&) {
    const unsigned char* p = trans.get_data_ptr();
    const unsigned n = trans.get_data_length() / 2;
    const unsigned long ignored_before = words_ignored_;
    const sc_time t = sc_time_stamp();
    words_pending_ = n;
    for (unsigned i = 0; i < n; ++i)
        din_fifo_.push_back({t, uint16_t((p[2 * i] | (p[2 * i + 1] << 8)) & 0x3FF)});
    while (words_pending_ > 0) wait(din_done_ev_);
    trans.set_response_status(words_ignored_ == ignored_before ? TLM_OK_RESPONSE : TLM_GENERIC_ERROR_RESPONSE);
}

// ---- 采样线程 ----
// 每个采样沿执行一次on_edge，相邻采样沿间隔tTCP。TCLK为外部时钟，模型按它推进内部状态。
// 开始时先等一个delta周期，让仿真开始前写入的PWRDN_n、DEN、SYNC初值生效后再采样。
void SN65LV1023A::clock_thread() {
    wait(SC_ZERO_TIME);
    if (first_edge_ > SC_ZERO_TIME) wait(first_edge_);
    while (true) {
        on_edge();
        wait(tclk_period_);
    }
}

// 一个采样沿（p.3–4）：
//   1. 取字：突发中的下一个字，且调用时刻早于本采样沿才被采样。
//   2. 掉电：不做任何事，字被忽略。
//   3. 锁定：PLL在1026个TCLK周期后锁定（p.3、p.10）；锁定前输出高阻，字被忽略。
//   4. SYNC：SYNC1或SYNC2为高时DIN被忽略（p.4）。第6个连续高电平采样沿起送1026个SYNC图样，
//      即从这一拍起计数（模型解释，见json的sync_patterns）；引脚释放后剩余的图样继续送完。
//   5. 帧：有字或有SYNC图样时生成帧，否则线上不送帧（模型假设：无突发、无SYNC时不送空闲帧）。
//   6. 高阻：DEN低时帧不送出，计入frames_hiz（p.4–5）；器件内部状态照常前进。
// 帧入队，送出时刻为采样沿加frame_latency_（timing_enabled为false时即本拍）。
void SN65LV1023A::on_edge() {
    const sc_time now = sc_time_stamp();
    bool have_word = false;
    uint16_t word = 0;
    if (!din_fifo_.empty() && din_fifo_.front().when < now) {
        word = din_fifo_.front().bits;
        din_fifo_.pop_front();
        have_word = true;
    }

    if (!powered_) {
        if (have_word) consume_word(false);
        return;
    }
    if (!locked_) {
        if (++lock_count_ >= lock_cycles_) locked_ = true;
        if (have_word) consume_word(false);
        return;
    }

    const bool sync_pin = sync1.read() || sync2.read();
    if (sync_pin) {
        if (++sync_high_ == sync_min_pulse_) sync_left_ = sync_patterns_;
    } else {
        sync_high_ = 0;
    }
    const bool sync_frame = sync_pin || sync_left_ > 0;
    if (sync_left_ > 0) --sync_left_;
    if (have_word) consume_word(!sync_frame);
    if (!sync_frame && !have_word) return;  // 无突发也无SYNC时线上不送帧（模型假设）

    Frame f;
    f.sync = sync_frame;
    f.bits = sync_frame ? kSyncBits : uint16_t(1u | (word << 1));  // 起始1 + DIN0..9 + 停止0
    if (!den.read()) {  // 高阻：内部照常，线上无帧
        ++frames_hiz_;
        return;
    }
    line_.push_back({now + frame_latency_, f});
    line_ev_.notify();
}

// 一个字被采样：锁存或忽略计数；突发的最后一个字采样后唤醒b_transport
void SN65LV1023A::consume_word(bool latched) {
    if (latched) ++words_latched_;
    else ++words_ignored_;
    if (--words_pending_ == 0) din_done_ev_.notify();
}

// ---- 串行侧 ----
// 按送出时刻依次处理线路上的帧。每帧在其末位离开DO±的时刻调用一次dout->b_transport，
// 接收方返回OK即计为送出，返回错误即计为丢帧。串行线不能反压，所以接收方的错误不会让发送方重发。
void SN65LV1023A::line_thread() {
    while (true) {
        while (line_.empty()) wait(line_ev_);
        const sc_time now = sc_time_stamp();
        const sc_time due = line_.front().first;
        if (due > now) {  // 未到送出时刻；期间若线路被切断或有新帧，重新判断
            wait(due - now, line_ev_);
            continue;
        }
        const Frame f = line_.front().second;
        line_.pop_front();

        unsigned char buf[2] = {uint8_t(f.bits & 0xFF), uint8_t(f.bits >> 8)};
        FrameExtension ext;
        ext.sync = f.sync;
        tlm_generic_payload t;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_address(0);
        t.set_data_ptr(buf);
        t.set_data_length(2);
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        t.set_extension(&ext);
        sc_time delay = SC_ZERO_TIME;
        dout->b_transport(t, delay);
        t.clear_extension(&ext);  // ext为栈对象，清除后payload析构时不再释放
        if (t.get_response_status() == TLM_OK_RESPONSE) ++frames_sent_;
        else ++frames_lost_;
    }
}

// 掉电或DEN变化（p.5）：
//   掉电（PWRDN_n低）：PLL停止，锁定计数和SYNC计数清零，输出高阻；退出后需重新锁定1026个周期。
//   DEN低：输出高阻，正在送出和排队中的帧都被切断。DEN变高后恢复，PLL状态不变。
// 切断的帧不再送出，计入frames_hiz。
void SN65LV1023A::on_control() {
    account();
    powered_ = pwrdn_n.read();
    if (!powered_) {
        locked_ = false;
        lock_count_ = 0;
        sync_high_ = 0;
        sync_left_ = 0;
    }
    if (!powered_ || !den.read()) cut_line();
    set_power();
}

// 切断线路：排队中的帧（包括正在发送的帧）全部计入frames_hiz并丢弃
void SN65LV1023A::cut_line() {
    frames_hiz_ += line_.size();
    line_.clear();
    line_ev_.notify();
}

// ---- 功耗 ----
// 掉电取ICCXD；其余状态（包括未锁定和DEN低）取ICCD。ICCD在10 MHz与66 MHz两点之间线性插值（模型假设）。
// 手册只给出最坏图样的ICCD，DEN低时输出负载电流消失，但手册没有给出该状态的电流，所以按ICCD计（偏保守）。
// 先account()按旧功率结算到当前时刻，再算新功率。
void SN65LV1023A::set_power() {
    account();
    if (!powered_) {
        power_now_mw_ = vcc_ * iccxd_ma_;  // V×mA = mW
        return;
    }
    const double mhz = tclk_hz_ / 1e6;
    const double ma = iccd_10_ma_ + (iccd_66_ma_ - iccd_10_ma_) * (mhz - 10.0) / (66.0 - 10.0);
    power_now_mw_ = vcc_ * ma;
}

// 能耗积分：从上次结算时刻到现在，按当前功率累加。mW×s×1e6 = nJ。timing_enabled为false时不积分。
void SN65LV1023A::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += power_now_mw_ * (now - power_since_).to_seconds() * 1e6;
    power_since_ = now;
}

// 读累计能耗前先结算到当前时刻，保证读到的是最新值
double SN65LV1023A::energy_nj() {
    account();
    return energy_nj_;
}
