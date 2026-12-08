#include "../../../../protocols/i2c.h"
#include <sysc/kernel/sc_join.h>
#include <sysc/kernel/sc_spawn.h>
// PCA9548A 8通道I2C总线开关 —— 实现
//
// 结构：
//   上游I2C    b_transport：地址字节 → device_access（器件地址）或 forward（转发到使能通道）→ 结束报文
//   复位       on_reset：RESET#为低时清控制寄存器
//   功耗       报文开始置总线活动，结束回到待机；set_power()重算功率，account()积分得能耗
// 总线假设：主控与本器件一对一直连，总线时间由本器件按json中的i2c_clock计算。
//   下游通道的器件不计时（或按其annotated delay计入），穿通延迟按json的tPD计。
// 手册页码均指NXP PCA9548A Rev.5.1（doc/PCA9548A.pdf）。
#include "pca9548a.h"

#include <algorithm>
#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <vector>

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

// 构造：读json → 注册上游TLM回调 → 注册复位进程
//   下游通道是ch[0..7]发起套接字，由外部绑定到下游目标；本模块只在使能时调用它们。
//   on_reset对reset_n敏感且不dont_initialize，仿真开始时执行一次，作为上电时的复位状态。
PCA9548A::PCA9548A(sc_module_name name, const std::string& config_file)
    : sc_module(name), i2c("i2c"), ch("ch", 8), reset_n("reset_n") {
    load_config(config_file);
    i2c.register_b_transport(this, &PCA9548A::b_transport);
    SC_METHOD(on_reset);
    sensitive << reset_n;
    set_power();  // 上电即处于待机电流，能耗从仿真开始计
}

// 读json：基本信息直接取值，功能配置与性能参数经param()检查范围（i2c_clock/i2c_address_pins等见json的source，页码p.5、p.6、p.16）
// timing_enabled为false时穿通延迟直接置0，后面的代码不再区分
void PCA9548A::load_config(const std::string& config_file) {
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
    // 性能参数：功耗相关（Table 8，p.15）
    vdd_ = param<double>(cfg, "supply_voltage");
    idd_ua_ = param<double>(cfg, "supply_current_active");
    istb_ua_ = param<double>(cfg, "standby_current");
    // 性能参数：穿通延迟（Table 9，p.16，手册只给最大值）
    t_pd_ = timing_enabled_ ? sc_time(param<double>(cfg, "propagation_delay"), SC_NS) : SC_ZERO_TIME;
}

// ---- 外部可读信息 ----
// 构造时已从json缓存，这里直接返回，不再重复读文件
// 名称和版本是模型自身信息，不对应手册内容，无页码
std::string PCA9548A::get_name() const { return name_; }
double PCA9548A::get_version() const { return version_; }
// 延迟为tPD最大值，表9，p.16
double PCA9548A::get_latency() const { return latency_ns_; }
// 功耗为5.5 V下总线活动时的IDD典型值×VDD，表8，p.15
double PCA9548A::get_power() const { return power_mw_; }
// 封装占板面积，表1，p.2
double PCA9548A::get_area() const { return area_mm2_; }

// ---- 可测性接口 ----
// 器件地址为0x70+A2:A0，p.6，图5
uint8_t PCA9548A::address() const { return uint8_t(0x70 | address_pins_); }
// 控制寄存器内容，p.7，图6、表4
uint8_t PCA9548A::ctrl() const { return ctrl_; }

// ---- 复位 ----
// RESET#为低（p.7，6.3）：控制寄存器清零，所有通道取消选择。
// 模型中立即生效，不计tw(rst)L（最小4 ns，Table 9 p.16）和trst（SDA释放，最大500 ns）。
// 释放复位不改变寄存器；寄存器在释放后保持为0，直到主控重新写入。
void PCA9548A::on_reset() {
    if (!reset_n.read()) {
        ++reset_generation_;
        ctrl_ = 0;
    }
}

// ---- 上游I2C ----
// 一次调用 = 一条报文：START、地址字节、若干数据字节、STOP（p.9–11，图12、13）
//   地址字节：总线计9个SCL（8位地址+R/W，之后的ACK在第9个SCL），p.10，图11；
//   RESET#为低：器件保持复位，不应答（模型假设，手册未规定，见doc）；
//   器件地址：device_access()；其他地址：forward()，无应答则返回TLM_ADDRESS_ERROR_RESPONSE（不应答）。
// 报文结束（STOP）后功耗回到待机（p.9）。
// 定时模式先消费到达延迟，再按SCL推进总线时间；调用方须在SC_THREAD中。
void PCA9548A::b_transport(tlm_generic_payload& trans, sc_time& delay) {
    // A host may reuse the same generic payload and extension for another device.
    if (auto* frame = trans.get_extension<interconnect::i2c::Extension>()) {
        frame->combined_handled = false;
        frame->rx.clear();
        frame->target_clocked = false;
        frame->stretch_s = 0;
        frame->nack_at = -1;
    }
    interconnect::i2c::consume_delay(delay);
    if (!interconnect::i2c::valid(trans)) return;
    const double hz = interconnect::i2c::target_clock(trans, i2c_hz_, timing_enabled_);
    const bool local = trans.get_address() == address();
    const auto* frame = trans.get_extension<interconnect::i2c::Extension>();
    const unsigned generation = reset_generation_;
    bus_active_ = true;
    set_power();
    if (local || !reset_n.read()) {
        bus_wait(9, hz);
        if (generation != reset_generation_ || !reset_n.read() || !local) {
            trans.set_response_status(interconnect::i2c::nack(trans, 0, TLM_ADDRESS_ERROR_RESPONSE));
        } else if (trans.is_write() && frame && (!frame->stop || frame->read_len)) {
            // Refuse unsupported control framing at the end of the address phase.
            trans.set_response_status(interconnect::i2c::nack(trans, 0, TLM_COMMAND_ERROR_RESPONSE));
        } else {
            trans.set_response_status(device_access(trans.get_command(), trans.get_data_ptr(), trans.get_data_length(), hz));
        }
    } else {
        const auto result = forward(trans, hz);
        trans.set_response_status(generation == reset_generation_ && reset_n.read() ? result : TLM_GENERIC_ERROR_RESPONSE);
    }
    bus_active_ = false;
    set_power();
}

// 器件地址（p.6–7，6.1、6.2）：
//   写：每个数据字节都被器件ACK，每字节占9个SCL（p.10，图11）；
//       最后一个收到的字节保存在控制寄存器中（p.6，6.2）。最后一个字节在STOP时写入ctrl_；
//       通道在STOP后生效（p.7，6.2.1），不带STOP的控制寄存器写返回命令错误。
//   读：返回控制寄存器（表4“Read—channel status”，p.7），每字节9个SCL，主控对最后一个字节NACK（p.11，图13）。
//       多字节读时每个字节返回同一个控制寄存器值（手册只给出单字节读，见doc模型假设）。
tlm_response_status PCA9548A::device_access(tlm_command cmd, unsigned char* data, unsigned len, double hz) {
    const unsigned generation = reset_generation_;
    if (cmd == TLM_WRITE_COMMAND) {
        for (unsigned i = 0; i < len; ++i) {
            bus_wait(9, hz);     // 数据字节8位+ACK
            if (!reset_n.read() || generation != reset_generation_) return TLM_GENERIC_ERROR_RESPONSE;
        }
        if (len) ctrl_ = data[len - 1]; // Latch the last byte at STOP.
    } else {
        for (unsigned i = 0; i < len; ++i) {
            bus_wait(9, hz);     // 数据字节8位+主控ACK/NACK
            if (!reset_n.read() || generation != reset_generation_) return TLM_GENERIC_ERROR_RESPONSE;
            data[i] = ctrl_; // 通道状态（p.7，表4）
        }
    }
    return TLM_OK_RESPONSE;
}

// 非器件地址（p.6–7，6.1、6.2.1）：
//   报文（地址、读写、数据）原样转发给控制寄存器中每一个已使能的通道（表4，p.7）；未使能的通道不收到报文。
//   应答：任一已使能通道应答即器件应答（OR）；全部不应答或无通道使能，返回TLM_ADDRESS_ERROR_RESPONSE，
//         此时数据字节不被clock，总线时间只计地址字节（模型假设）。
//   读：多个通道应答时，数据字节按位与，对应开漏SDA线“任一拉低即为低”的特性（模型假设，手册未规定）。
//   穿通延迟：每个使能通道的tPD（Table 9，p.16）与下游标注的延迟取最大值，报文只计一次。
//   数据字节：应答后，每字节9个SCL（p.10，图11）。
tlm_response_status PCA9548A::forward(tlm_generic_payload& upstream, double hz) {
    const unsigned mask = ctrl_;
    if (!mask) {
        if (auto* ext = upstream.get_extension<interconnect::i2c::Extension>()) ext->nack_at = 0;
        bus_wait(9, hz);
        return TLM_ADDRESS_ERROR_RESPONSE;
    }
    const unsigned len = upstream.get_data_length();
    auto* request = upstream.get_extension<interconnect::i2c::Extension>();
    const unsigned read_len = request && upstream.is_write() ? request->read_len : 0;
    std::vector<unsigned char> merged(upstream.is_read() ? len : read_len, 0xFF);
    tlm_response_status status = TLM_ADDRESS_ERROR_RESPONSE;
    int nack_at = 0;

    // All enabled branches see the same wire in parallel. Wired-AND combines responders.
    auto deliver = [&](unsigned c) {
        tlm_generic_payload child;
        std::vector<unsigned char> buf(len);
        child.set_data_ptr(buf.data());
        child.deep_copy_from(upstream); // preserve device-specific extensions as well
        child.set_response_status(TLM_INCOMPLETE_RESPONSE);
        auto* ext = child.get_extension<interconnect::i2c::Extension>();
        if (!ext) {
            ext = new interconnect::i2c::Extension;
            child.set_extension(ext); // owned by the local payload
        }
        // Legacy consumers may write rx[i] directly for a requested combined read.
        ext->rx.assign(read_len, 0);
        ext->combined_handled = false;
        ext->clock_hz = hz;
        ext->target_clocked = false;
        ext->nack_at = -1;
        ext->stretch_s = 0;
        sc_time annotation = SC_ZERO_TIME;
        ch[c]->b_transport(child, annotation);
        if (request && ext->target_clocked) request->target_clocked = true;
        const auto response = child.get_response_status();
        if (!ext->target_clocked) {
            unsigned bytes = 1 + len + (read_len ? 1 + read_len : 0);
            if (ext->nack_at >= 0) bytes = unsigned(ext->nack_at) + 1;
            else if (response == TLM_ADDRESS_ERROR_RESPONSE) bytes = 1;
            bus_wait(9 * bytes, hz);
        }
        if (timing_enabled_) {
            annotation += sc_time(ext->stretch_s, SC_SEC);
            if (annotation != SC_ZERO_TIME) wait(annotation);
        }
        if (response == TLM_OK_RESPONSE) {
            if (read_len && (!ext->combined_handled || ext->rx.size() != read_len)) {
                if (status != TLM_OK_RESPONSE) status = TLM_COMMAND_ERROR_RESPONSE;
                return;
            }
            status = TLM_OK_RESPONSE;
            if (upstream.is_read() || read_len) {
                const auto& received = upstream.is_read() ? buf : ext->rx;
                for (unsigned i = 0; i < merged.size(); ++i) merged[i] &= received[i];
            }
        } else if (status == TLM_ADDRESS_ERROR_RESPONSE && response == TLM_ADDRESS_ERROR_RESPONSE) {
            // The wired bus ACKed as long as any branch did. A repeated-start
            // address NACK therefore takes precedence over an initial address NACK.
            nack_at = std::max(nack_at, ext->nack_at);
        } else if (status != TLM_OK_RESPONSE && response != TLM_ADDRESS_ERROR_RESPONSE) {
            status = response == TLM_INCOMPLETE_RESPONSE ? TLM_GENERIC_ERROR_RESPONSE : response;
            nack_at = ext->nack_at;
        }
    };
    if ((mask & (mask - 1)) == 0) {
        for (unsigned c = 0; c < 8; ++c) if (mask & (1u << c)) deliver(c);
    } else {
        sc_join branches;
        for (unsigned c = 0; c < 8; ++c) {
            if (mask & (1u << c)) branches.add_process(sc_spawn([&, c]() { deliver(c); }));
        }
        branches.wait();
    }
    if (t_pd_ != SC_ZERO_TIME) wait(t_pd_);
    if (request) request->nack_at = status == TLM_OK_RESPONSE ? -1 : nack_at;
    if (status == TLM_OK_RESPONSE) {
        if (upstream.is_read()) std::copy(merged.begin(), merged.end(), upstream.get_data_ptr());
        else if (read_len) {
            request->rx = std::move(merged);
            request->combined_handled = true;
        }
    }
    return status;
}

// 推进总线时间：每个SCL周期为1/i2c_hz_；只计字节本身，不计START/STOP和tBUF等间隔（Table 9，p.16，未建模）。
// timing_enabled为false时不推进。
void PCA9548A::bus_wait(unsigned scl_cycles, double hz) {
    if (timing_enabled_) wait(sc_time(scl_cycles / hz, SC_SEC));
}

// ---- 功耗 ----
// 总线有报文时取IDD（Table 8，p.15，fSCL=100 kHz，VDD=5.5 V），无报文时取Istb（同表）。
// 手册中IDD/Istb随VDD、fSCL的变化只给了两个测试点（Table 7、8，p.14–15），这里只用5.5 V的值（模型假设）。
// 输出负载电流不计（测试条件为no load）。先account()按旧功率结算到当前时刻，再算新功率。
void PCA9548A::set_power() {
    account();
    power_now_mw_ = vdd_ * (bus_active_ ? idd_ua_ : istb_ua_) * 1e-3;  // V×uA×1e-3 = mW
}

// 能耗积分：从上次结算时刻到现在，按当前功率累加。mW×s×1e6 = nJ。功率取值依据表8，p.15。
void PCA9548A::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += power_now_mw_ * (now - power_since_).to_seconds() * 1e6;
    power_since_ = now;
}

// 读累计能耗前先结算到当前时刻，保证读到的是最新值（功耗依据表8，p.15）
double PCA9548A::energy_nj() {
    account();
    return energy_nj_;
}
