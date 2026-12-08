#include "../../../../protocols/i2c.h"
#include "sc18is606.h"

#include <algorithm>
#include <fstream>
#include <nlohmann/json.hpp>
#include <sstream>
#include <stdexcept>

using json = nlohmann::json;
using namespace sc_core;
using namespace tlm;

namespace {
// 读取一个参数；有valid_range时检查取值范围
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

SC18IS606::SC18IS606(sc_module_name name, const std::string& config_file)
    : sc_module(name), i2c("i2c"), spi("spi"), int_n("int_n"), reset_n("reset_n"),
      cs_in("cs_in"), cs_out("cs_out"), cs_oe("cs_oe") {
    load_config(config_file);
    i2c.register_b_transport(this, &SC18IS606::b_transport);
    SC_THREAD(spi_engine);
    SC_METHOD(on_reset);
    sensitive << reset_n.neg();
    dont_initialize();
    SC_METHOD(drive_pins);  // 不加dont_initialize：仿真开始时写出CS引脚的初始状态
    sensitive << pins_ev_;
    SC_METHOD(drive_int);
    sensitive << int_ev_;
    set_power();
}

void SC18IS606::load_config(const std::string& config_file) {
    std::ifstream f(config_file);
    if (!f) throw std::runtime_error("cannot open config file: " + config_file);
    const json cfg = json::parse(f);

    name_ = cfg.at("name").at("value").get<std::string>();
    version_ = cfg.at("version").at("value").get<double>();
    latency_ns_ = cfg.at("latency").at("value").get<double>();
    power_mw_ = cfg.at("power").at("value").get<double>();
    area_mm2_ = cfg.at("area").at("value").get<double>();

    address_pins_ = param<int>(cfg, "i2c_address_pins");
    timing_enabled_ = cfg.at("timing_enabled").at("value").get<bool>();
    buffer_.assign(param<int>(cfg, "buffer_size"), 0);
    i2c_hz_ = param<double>(cfg, "i2c_clock");
    const char* rate_keys[4] = {"spi_clock_rate_0", "spi_clock_rate_1", "spi_clock_rate_2", "spi_clock_rate_3"};
    for (unsigned i = 0; i < 4; ++i) spi_hz_[i] = param<double>(cfg, rate_keys[i]);
    vdd_ = param<double>(cfg, "supply_voltage");
    idd_oper_ma_ = param<double>(cfg, "supply_current_operating");
    idd_idle_ma_ = param<double>(cfg, "supply_current_idle");
}

// ---- I2C从机侧 ----
void SC18IS606::b_transport(tlm_generic_payload& trans, sc_time& delay) {
    interconnect::i2c::consume_delay(delay);
    if (trans.get_command() == TLM_IGNORE_COMMAND) { trans.set_response_status(TLM_OK_RESPONSE); return; }
    if (!interconnect::i2c::valid(trans)) return;
    const double hz = interconnect::i2c::target_clock(trans, i2c_hz_, timing_enabled_);
    auto* frame = trans.get_extension<interconnect::i2c::Extension>();
    const tlm_command cmd = trans.get_command();
    const unsigned epoch = epoch_;
    if (!address_phase(uint8_t(trans.get_address()), hz)) {
        trans.set_response_status(interconnect::i2c::nack(trans, 0, TLM_ADDRESS_ERROR_RESPONSE));
        return;
    }
    // Commands are committed on STOP. Do not execute a command on a repeated START.
    if (frame && trans.is_write() && (!frame->stop || frame->read_len)) {
        trans.set_response_status(interconnect::i2c::nack(trans, 0, TLM_COMMAND_ERROR_RESPONSE));
        return;
    }
    trans.set_response_status(cmd == TLM_WRITE_COMMAND
                                  ? do_write(trans.get_data_ptr(), trans.get_data_length(), epoch, hz)
                                  : do_read(trans.get_data_ptr(), trans.get_data_length(), epoch, hz));
}

// 地址字节：复位中或SPI未完成时不应答，p.8；Idle下识别到本器件地址即退出Idle，p.10
bool SC18IS606::address_phase(uint8_t addr7, double hz) {
    const unsigned epoch = epoch_;
    if (!bus_wait(9, hz, epoch)) return false;
    if (addr7 != address() || !reset_n.read() || busy_) return false;
    if (idle_) { idle_ = false; set_power(); }
    return true;
}

// 写报文：Function ID加0–1024个数据字节，STOP后执行，p.8；超出缓冲的字节不应答，整条报文不执行（模型假设）
tlm_response_status SC18IS606::do_write(const unsigned char* data, unsigned len, unsigned epoch, double hz) {
    if (len == 0) return TLM_OK_RESPONSE;  // 只有地址的报文
    const unsigned accepted = std::min<unsigned>(len, 1 + unsigned(buffer_.size()));
    if (!bus_wait(9.0 * accepted, hz, epoch)) return TLM_GENERIC_ERROR_RESPONSE;  // 报文中途被复位
    if (len > accepted) {
        bus_wait(9, hz, epoch);  // 第1025个数据字节：器件不应答，主控随即停止
        return TLM_GENERIC_ERROR_RESPONSE;
    }
    execute(data[0], data + 1, len - 1);  // STOP
    return TLM_OK_RESPONSE;
}

// 读报文：从缓冲起始处读出，不改变缓冲内容，读后清中断，p.9；超过缓冲长度时回绕（模型假设）
tlm_response_status SC18IS606::do_read(unsigned char* data, unsigned len, unsigned epoch, double hz) {
    if (!bus_wait(9.0 * len, hz, epoch)) return TLM_GENERIC_ERROR_RESPONSE;
    for (unsigned i = 0; i < len; ++i) data[i] = buffer_[i % buffer_.size()];
    int_active_ = false;
    int_ev_.notify(SC_ZERO_TIME);
    return TLM_OK_RESPONSE;
}

void SC18IS606::execute(uint8_t id, const unsigned char* arg, unsigned n) {
    if (id >= 0x01 && id <= 0x07) {  // SPI读写：Function ID即CS掩码，可多选，p.8
        std::copy(arg, arg + n, buffer_.begin());  // 写入的数据先放在缓冲里，SPI结束后被CITO字节覆盖
        pending_.assign(arg, arg + n);
        pending_cs_ = id & ~gpio_enable_ & 7;   // 已改作GPIO的引脚不再作片选，p.10
        busy_ = true;
        start_ev_.notify();
        return;
    }
    const bool has_arg = n >= 1;
    switch (id) {
    case 0xF0:  // 配置SPI：ORDER、MODE、速率，p.9–10
        if (has_arg) spi_config_ = arg[0] & 0x2F;
        break;
    case 0xF1:  // 清中断，p.10
        int_active_ = false;
        int_ev_.notify(SC_ZERO_TIME);
        return;
    case 0xF2:  // 进入Idle，p.10
        idle_ = true;
        set_power();
        return;
    case 0xF4:  // GPIO写：设置输出锁存，p.10
        if (has_arg) { gpio_latch_ = arg[0] & 7; pins_ev_.notify(SC_ZERO_TIME); }
        break;
    case 0xF5:  // GPIO读：引脚电平放到缓冲第0字节，需再读缓冲取回，p.10–11；非GPIO位手册称未定义，模型取0
        buffer_[0] = gpio_pin_levels() & gpio_enable_;
        return;
    case 0xF6:  // GPIO使能：bit=1的引脚改作GPIO，并被配置为仅输入，p.11
        if (has_arg) {
            gpio_enable_ = arg[0] & 7;
            for (unsigned p = 0; p < 3; ++p)
                if (gpio_enable_ >> p & 1) gpio_config_ &= uint8_t(~(3u << (2 * p)));
            pins_ev_.notify(SC_ZERO_TIME);
        }
        break;
    case 0xF7:  // GPIO配置：每引脚2位，00/10输入，01推挽，11开漏，p.12
        if (has_arg) { gpio_config_ = arg[0] & 0x3F; pins_ev_.notify(SC_ZERO_TIME); }
        break;
    case 0xFE: {  // 读版本：16字节字符串放入缓冲，其后内容不变，p.13
        const char version[16] = "SC18IS606 1.0.0";
        std::copy(version, version + 16, buffer_.begin());
        return;
    }
    default: {
        std::ostringstream s;
        s << "undefined Function ID 0x" << std::hex << unsigned(id) << " ignored";
        SC_REPORT_WARNING(name(), s.str().c_str());
        return;
    }
    }
    if (!has_arg) {
        std::ostringstream s;
        s << "Function ID 0x" << std::hex << unsigned(id) << " without data byte ignored";
        SC_REPORT_WARNING(name(), s.str().c_str());
    }
}

bool SC18IS606::bus_wait(double cycles, double hz, unsigned epoch) {
    if (timing_enabled_ && cycles > 0) wait(sc_time(cycles / hz, SC_SEC), reset_ev_);
    return epoch == epoch_;
}

// ---- SPI主控侧 ----
void SC18IS606::spi_engine() {
    while (true) {
        // A new request can arrive while an obsolete downstream call unwinds.
        while (!busy_) wait(start_ev_);
        const unsigned epoch = epoch_;
        std::vector<uint8_t> data = pending_;  // 发给目标的副本，目标改动它不影响模型
        const unsigned cs = pending_cs_;
        const double hz = spi_hz_[spi_config_ & 3];

        active_cs_ = cs;  // 片选拉低，开始发SPICLK
        pins_ev_.notify(SC_ZERO_TIME);
        if (!bus_wait(8.0 * data.size(), hz, epoch)) continue;  // 传输中被复位：不调用目标，不产生结果

        // 片选撤销时刻与目标交换数据
        SpiExtension ext;
        ext.mode = (spi_config_ >> 2) & 3;
        ext.lsb_first = (spi_config_ & 0x20) != 0;
        ext.sclk_hz = hz;
        ext.wire_time_elapsed = true;
        tlm_generic_payload t;
        sc_time delay = SC_ZERO_TIME;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_address(cs);
        t.set_data_ptr(data.data());
        t.set_data_length(unsigned(data.size()));
        t.set_streaming_width(unsigned(data.size()));
        t.set_byte_enable_ptr(nullptr);
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        interconnect::spi::BorrowedExtension attachment(t, ext);
        spi->b_transport(t, delay);
        if (epoch != epoch_ || !reset_n.read()) continue;
        if (timing_enabled_ && delay > SC_ZERO_TIME) {
            wait(delay, reset_ev_);
            if (epoch != epoch_ || !reset_n.read()) continue;
        }

        // CITO字节写回缓冲；没有目标应答时CITO无驱动，按全1处理（模型假设）
        const bool ok = t.is_response_ok() && ext.miso.size() == data.size();
        for (std::size_t i = 0; i < data.size(); ++i) buffer_[i] = ok ? ext.miso[i] : 0xFF;

        active_cs_ = 0;
        pins_ev_.notify(SC_ZERO_TIME);
        busy_ = false;
        int_active_ = true;  // 每次SPI传输完成都产生中断，p.10
        int_ev_.notify(SC_ZERO_TIME);
    }
}

// ---- 复位、引脚与中断 ----
void SC18IS606::on_reset() {
    ++epoch_;
    reset_ev_.notify();
    spi_config_ = gpio_enable_ = gpio_config_ = gpio_latch_ = 0;  // 寄存器复位值，表5、7、9，p.9–11
    pending_.clear();
    pending_cs_ = active_cs_ = 0;
    busy_ = idle_ = int_active_ = false;
    pins_ev_.notify(SC_ZERO_TIME);
    int_ev_.notify(SC_ZERO_TIME);
    set_power();
}

void SC18IS606::pin_state(unsigned& out, unsigned& oe) const {
    out = oe = 0;
    for (unsigned p = 0; p < 3; ++p) {
        const unsigned bit = 1u << p;
        if (!(gpio_enable_ & bit)) {  // 片选：低有效，传输期间被选中的引脚为0
            oe |= bit;
            if (!(active_cs_ & bit)) out |= bit;
            continue;
        }
        const unsigned type = (gpio_config_ >> (2 * p)) & 3;
        const bool latch = gpio_latch_ & bit;
        if (type == 1) { oe |= bit; if (latch) out |= bit; }  // 推挽
        else if (type == 3 && !latch) oe |= bit;              // 开漏：锁存为0时拉低，为1时释放
    }
}

uint8_t SC18IS606::gpio_pin_levels() const {
    unsigned out, oe;
    pin_state(out, oe);
    return uint8_t(((out & oe) | (cs_in.read().to_uint() & ~oe)) & 7);
}

void SC18IS606::drive_pins() {
    unsigned out, oe;
    pin_state(out, oe);
    cs_out.write(out);
    cs_oe.write(oe);
}

void SC18IS606::drive_int() { int_n.write(!int_active_); }

// ---- 功耗 ----
void SC18IS606::set_power() {
    account();
    power_now_mw_ = vdd_ * (idle_ ? idd_idle_ma_ : idd_oper_ma_);
}

void SC18IS606::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += power_now_mw_ * (now - power_since_).to_seconds() * 1e6;
    power_since_ = now;
}

double SC18IS606::energy_nj() {
    account();
    return energy_nj_;
}
