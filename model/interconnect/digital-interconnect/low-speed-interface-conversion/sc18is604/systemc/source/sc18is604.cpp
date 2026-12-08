#include "sc18is604.h"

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
// 读取一个json参数（模型实现，无手册页码）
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

// 8位按位反转：主机与器件位序不同时，字节在线上的位序被颠倒，p.11
uint8_t rev8(uint8_t b) {
    uint8_t r = 0;
    for (int i = 0; i < 8; ++i) {
        r = uint8_t((r << 1) | (b & 1));
        b = uint8_t(b >> 1);
    }
    return r;
}
}  // namespace

SC18IS604::SC18IS604(sc_module_name name, const std::string& config_file)
    : sc_module(name), spi("spi"), i2c("i2c"), int_n("int_n"), reset_n("reset_n"), cs_n("cs_n"),
      gpio_in("gpio_in"), gpio_out("gpio_out"), gpio_oe("gpio_oe") {
    load_config(config_file);
    rx_buffer_.assign(rx_buffer_size_, 0);  // 上电时缓冲内容未定义，模型取0（模型假设）
    reset_registers();
    spi.register_b_transport(this, &SC18IS604::spi_b_transport);
    SC_THREAD(i2c_engine);
    SC_METHOD(on_reset);
    sensitive << reset_n.neg();
    dont_initialize();
    SC_METHOD(on_cs);
    sensitive << cs_n.neg();
    dont_initialize();
    SC_METHOD(drive_gpio);  // 不加dont_initialize：仿真开始时写出GPIO的初始状态
    sensitive << gpio_ev_;
    SC_METHOD(drive_int);   // 同上：仿真开始时INT为高
    sensitive << int_ev_;
    set_power();
}

// 读json，参数来源与页码见json各条source（p.4–18）
void SC18IS604::load_config(const std::string& config_file) {
    std::ifstream f(config_file);
    if (!f) throw std::runtime_error("cannot open config file: " + config_file);
    const json cfg = json::parse(f);

    name_ = cfg.at("name").at("value").get<std::string>();
    version_ = cfg.at("version").at("value").get<double>();
    latency_ns_ = cfg.at("latency").at("value").get<double>();
    power_mw_ = cfg.at("power").at("value").get<double>();
    area_mm2_ = cfg.at("area").at("value").get<double>();

    timing_enabled_ = cfg.at("timing_enabled").at("value").get<bool>();
    osc_hz_ = param<double>(cfg, "internal_osc_hz");
    i2c_clk_default_ = uint8_t(param<int>(cfg, "i2c_clk_default"));
    tx_buffer_size_ = unsigned(param<int>(cfg, "tx_buffer_size"));
    rx_buffer_size_ = unsigned(param<int>(cfg, "rx_buffer_size"));
    spi_gap_s_ = param<double>(cfg, "spi_byte_gap") * 1e-9;
    td_s_ = param<double>(cfg, "spi_to_i2c_delay") * 1e-9;
    vdd_ = param<double>(cfg, "supply_voltage");
    idd_oper_ma_ = param<double>(cfg, "supply_current_operating");
    idd_idle_ma_ = param<double>(cfg, "supply_current_idle");
    idd_pd_ma_ = param<double>(cfg, "supply_current_powerdown");
}

// ---- 外部可读信息 ----
// 外部可读信息：取自json，页码见json各参数的source（表4、p.14、p.16、p.18）
std::string SC18IS604::get_name() const { return name_; }
double SC18IS604::get_version() const { return version_; }
double SC18IS604::get_latency() const { return latency_ns_; }
double SC18IS604::get_power() const { return power_mw_; }
double SC18IS604::get_area() const { return area_mm2_; }

// ---- 可测性接口 ----
// 可测性接口：只读内部状态，页码见头文件对应声明（p.3–14）
bool SC18IS604::busy() const { return busy_; }
// I2CStat当前值，p.7
uint8_t SC18IS604::i2c_stat() const { return reg(0x04); }
bool SC18IS604::power_down() const { return power_down_; }
bool SC18IS604::lsb_first() const { return spi_lsb_; }
uint8_t SC18IS604::buffer_byte(unsigned i) const { return rx_buffer_[i % rx_buffer_.size()]; }

// 式1：I2C时钟 = 15 MHz / (8 × I2CClk)，p.6；I2CClk为0时手册未定义，模型不处理
double SC18IS604::i2c_clock_hz() const { return osc_hz_ / (8.0 * i2c_clk_); }

// 超时式：timeout = ((I2CClk+1)/15 MHz) × ((1 + TO[7:1]) × 512)，p.7；手册注明为近似值
double SC18IS604::i2c_timeout_s() const {
    return (i2c_clk_ + 1.0) / osc_hz_ * ((1.0 + (i2c_to_ >> 1)) * 512.0);
}

// 只读取寄存器，不产生副作用（不清INT）；寄存器地址取表4 p.4
uint8_t SC18IS604::reg(unsigned r) const {
    switch (r) {
    case 0x00: return io_cfg_;                 // IOConfig，p.4
    case 0x01: return pin_levels();            // IOState：读回所有引脚的实际状态，p.5
    case 0x02: return i2c_clk_;                // I2CClk，p.6
    case 0x03: return i2c_to_;                 // I2CTO，p.6–7（表4地址0x03，表8标题写0x04，见说明）
    case 0x04: return i2c_stat_;               // I2CStat，p.7
    case 0x05: return i2c_adr_;                // I2CAdr，p.6
    default:
        SC_REPORT_WARNING(name(), "read of undefined register ignored, returns 0");
        return 0;
    }
}

// 累计能耗，p.14（功耗积分见account）
double SC18IS604::energy_nj() {
    account();
    return energy_nj_;
}

// ---- SPI从机侧 ----
// 一次b_transport = 一帧（CS低到高）。帧时间在此内用wait()计算，命令在帧结束时执行，p.8–9
void SC18IS604::spi_b_transport(tlm_generic_payload& trans, sc_time& delay) {
    auto* frame = interconnect::spi::receive(trans, delay);
    if (!frame) return;
    SpiExtension& ext = *frame;
    const unsigned n = trans.get_data_length();
    const uint8_t* data = trans.get_data_ptr();
    const bool flip = ext.lsb_first != spi_lsb_;  // 位序不同：器件收到的每个字节按位反转，p.11
    std::vector<uint8_t> m(n);
    for (unsigned i = 0; i < n; ++i) m[i] = flip ? rev8(data[i]) : data[i];

    ext.miso.assign(n, 0xFF);  // 器件不应答（复位或掉电）时MISO为全1（模型假设）
    trans.set_response_status(TLM_OK_RESPONSE);
    if (!reset_n.read() || power_down_) {  // 复位为低或深度掉电：SPI帧不响应，p.3、p.13
        trans.set_response_status(TLM_GENERIC_ERROR_RESPONSE);
        return;
    }

    const unsigned epoch = epoch_;
    spi_active_ = true;
    set_power();
    if (!ext.wire_time_elapsed && !bus_wait(frame_time_s(n, ext.sclk_hz), epoch)) {  // 帧内被复位：命令不执行，SPI硬件复位，p.3
        trans.set_response_status(TLM_GENERIC_ERROR_RESPONSE);
        return;
    }

    std::vector<uint8_t> out(n, 0x00);  // 命令字节对应的MISO手册未定义，取0（模型假设）
    if (!m.empty()) spi_frame(m, out);
    spi_active_ = false;
    set_power();
    for (unsigned i = 0; i < n; ++i) ext.miso[i] = flip ? rev8(out[i]) : out[i];
}

// SPI帧时间，p.9、p.16
double SC18IS604::frame_time_s(unsigned n, double sclk_hz) const {
    if (n == 0) return 0;
    return 8.0 * n / sclk_hz + (n - 1) * spi_gap_s_;  // 每字节8个SCLK，字节间隔按最小值，p.9、p.16
}

// 按Function ID解析一帧，p.8–13；m为器件看到的字节，miso为对应的输出字节
void SC18IS604::spi_frame(const std::vector<uint8_t>& m, std::vector<uint8_t>& miso) {
    const uint8_t cmd = m[0];
    switch (cmd) {
    case 0x00:  // 写N字节到I2C目标，p.9
    case 0x01:  // 读N字节，p.10
    case 0x02:  // 写后读，p.10
    case 0x03:  // 写后写，p.11
        i2c_command(m);
        break;
    case 0x06:  // 读缓冲：命令字节之后的时隙依次返回接收缓冲，p.10–11（图11）；超过255字节回绕（模型假设）
        for (std::size_t i = 1; i < m.size(); ++i) miso[i] = rx_buffer_[(i - 1) % rx_buffer_.size()];
        break;
    case 0x18:  // SPI配置：0x81为LSB先发，0x42为MSB先发，其他值不改变设置，p.11 表10
        if (m.size() >= 2) {
            if (m[1] == 0x81) spi_lsb_ = true;
            else if (m[1] == 0x42) spi_lsb_ = false;
            else SC_REPORT_WARNING(name(), "SPI configuration value other than 0x81/0x42 ignored");
        }
        break;
    case 0x20:  // 写内部寄存器：寄存器地址、数据字节，p.12
        if (m.size() >= 3) write_reg(m[1], m[2]);
        break;
    case 0x21:  // 读内部寄存器：数据在第3个时隙（哑字节位置）返回，p.12（图15）
        if (m.size() >= 3) miso[2] = read_reg(m[1]);
        break;
    case 0x30:  // 深度掉电：0x30之后必须恰好是0x5A、0xA5，p.13
        if (m.size() == 3 && m[1] == 0x5A && m[2] == 0xA5) enter_power_down();
        break;
    case 0xFE:  // 读版本串，p.13
        version_string();
        break;
    default: {
        std::ostringstream s;
        s << "undefined command 0x" << std::hex << unsigned(cmd) << " ignored";
        SC_REPORT_WARNING(name(), s.str().c_str());
        break;
    }
    }
}

// 0x00–0x03：解析I2C命令的字节。字节数少于命令声明的数量时给出F9h，不执行I2C（p.7 F9h，模型假设）
void SC18IS604::i2c_command(const std::vector<uint8_t>& m) {
    if (busy_) return;  // 忙时不接受新的I2C命令，I2CStat保持F3h（p.7，模型假设）
    const uint8_t cmd = m[0];
    const std::size_t n = m.size();
    std::vector<I2cMsg> msgs;
    bool ok = false;

    if (cmd == 0x00) {  // 写：0x00，N，地址+W，N个数据字节，p.9
        ok = n >= 2 && n >= 3 + std::size_t(m[1]);
        if (ok) {
            const unsigned N = m[1];
            msgs.push_back({uint8_t(m[2] >> 1), std::vector<uint8_t>(m.begin() + 3, m.begin() + 3 + N), 0, true, false});
        }
    } else if (cmd == 0x01) {  // 读：0x01，N，地址+R，p.10
        ok = n >= 3;
        if (ok) msgs.push_back({uint8_t(m[2] >> 1), {}, m[1], false, true});
    } else if (cmd == 0x02) {  // 写后读：0x02，写数N，读数M，地址+W，N个写字节，地址+R，p.10
        ok = n >= 3 && n >= 5 + std::size_t(m[1]);
        if (ok) {
            const unsigned N = m[1];
            msgs.push_back({uint8_t(m[3] >> 1), std::vector<uint8_t>(m.begin() + 4, m.begin() + 4 + N), m[2], true, true});
        }
    } else {  // 0x03 写后写：0x03，N，M，地址1+W，N个字节，地址2+W，M个字节，p.11
        ok = n >= 3 && n >= 5 + std::size_t(m[1]) + m[2] && unsigned(m[1]) + m[2] <= tx_buffer_size_;
        if (ok) {
            const unsigned N = m[1], M = m[2];
            msgs.push_back({uint8_t(m[3] >> 1), std::vector<uint8_t>(m.begin() + 4, m.begin() + 4 + N), 0, true, false});
            msgs.push_back({uint8_t(m[4 + N] >> 1), std::vector<uint8_t>(m.begin() + 5 + N, m.begin() + 5 + N + M), 0, true, false});
        }
    }

    if (!ok) {  // 字节数与命令声明不符，或两段数据超过发送缓冲：F9h
        i2c_stat_ = 0xF9;
        int_active_ = true;
        int_ev_.notify(SC_ZERO_TIME);
        return;
    }
    start_i2c(msgs);
}

// 接受I2C命令：置忙、I2CStat=F3h，唤醒I2C引擎，p.7
void SC18IS604::start_i2c(std::vector<I2cMsg> msgs) {
    busy_ = true;
    i2c_stat_ = 0xF3;  // I2C忙，p.7
    pending_ = std::move(msgs);
    start_ev_.notify(SC_ZERO_TIME);
    set_power();
}

// 深度掉电：I2C进行中忽略（模型假设，手册未说明）；否则在帧结束时进入掉电，p.13
void SC18IS604::enter_power_down() {
    if (busy_) {
        SC_REPORT_WARNING(name(), "deep power-down command ignored while I2C transaction is in progress");
        return;
    }
    power_down_ = true;
    set_power();
}

// 版本串：16字节（含00h结束符）写入接收缓冲，并置位INT，p.13
void SC18IS604::version_string() {
    const char version[] = "SC18IS604 1.0.0";
    std::copy(version, version + 16, rx_buffer_.begin());
    int_active_ = true;
    int_ev_.notify(SC_ZERO_TIME);
}

// 写内部寄存器，p.4–7
void SC18IS604::write_reg(unsigned r, uint8_t v) {
    switch (r) {
    case 0x00:  // IOConfig，p.4–5
        io_cfg_ = v;
        gpio_ev_.notify(SC_ZERO_TIME);
        break;
    case 0x01:  // IOState：bit3–0为GPIO0–3的输出锁存；bit4（GPIO4）只读，写无效；bit7–5保留，p.5–6
        io_latch_ = v & 0x0F;
        gpio_ev_.notify(SC_ZERO_TIME);
        break;
    case 0x02:  // I2CClk，p.6
        i2c_clk_ = v;
        break;
    case 0x03:  // I2CTO，p.6–7
        i2c_to_ = v;
        break;
    case 0x05:  // I2CAdr，只保存，p.6
        i2c_adr_ = v;
        break;
    case 0x04:  // I2CStat为只读，写无效，p.7
        SC_REPORT_WARNING(name(), "write to read-only register I2CStat ignored");
        break;
    default:
        SC_REPORT_WARNING(name(), "write to undefined register ignored");
        break;
    }
}

// 读寄存器：读I2CStat清除INT（p.3、p.7）；其余寄存器不改变中断
uint8_t SC18IS604::read_reg(unsigned r) {
    if (r == 0x04) {
        int_active_ = false;
        int_ev_.notify(SC_ZERO_TIME);
    }
    return reg(r);
}

// ---- I2C主控侧 ----
// 一次b_transport = 一条完整报文。目标在报文开始时即被调用（模型选择），由目标给出应答与时延，
// 然后主控按字节数计算占用的SCL时间，期间复位则放弃。
// 报文时间与应答：每字节9个SCL（p.6、p.17），应答状态与超时见p.7–8，读结果进入接收缓冲见p.10
uint8_t SC18IS604::run_message(const I2cMsg& m, unsigned epoch) {
    const unsigned N = unsigned(m.wdata.size());
    std::vector<uint8_t> data = m.has_write ? m.wdata : std::vector<uint8_t>(m.rlen, 0);

    I2cExtension ext;
    ext.read_len = m.has_write ? m.rlen : 0;
    ext.clock_hz = i2c_clock_hz();
    ext.rx.assign(m.rlen, 0);  // 目标填写的读字节位置，写后读用
    tlm_generic_payload t;
    sc_time delay = SC_ZERO_TIME;
    t.set_command(m.has_write ? TLM_WRITE_COMMAND : TLM_READ_COMMAND);
    t.set_address(m.addr7);
    t.set_data_ptr(data.data());
    t.set_data_length(unsigned(data.size()));
    t.set_streaming_width(unsigned(data.size()));
    t.set_response_status(TLM_INCOMPLETE_RESPONSE);
    t.set_extension(&ext);
    i2c->b_transport(t, delay);
    t.clear_extension(&ext);
    if (epoch != epoch_) return 0xF2; // A timed target may have yielded during reset.
    if (t.is_response_ok() && m.has_write && m.has_read &&
        (!ext.combined_handled || ext.rx.size() != m.rlen)) return 0xF2;

    // 报文字节：0为第一个地址；1..N为写数据；写后读时N+1为读地址，之后为M个读字节
    const unsigned total = 1 + (m.has_write ? N : 0) + (m.has_write && m.has_read ? 1 : 0) + (m.has_read ? m.rlen : 0);
    if (t.get_response_status() == TLM_ADDRESS_ERROR_RESPONSE && ext.nack_at < 0) ext.nack_at = 0;
    const unsigned bytes = ext.nack_at >= 0 ? unsigned(ext.nack_at) + 1 : total;  // 未应答字节也占用其SCL，p.7
    const uint8_t status = t.get_response_status() == TLM_ADDRESS_ERROR_RESPONSE   ? 0xF1
                           : t.get_response_status() != TLM_OK_RESPONSE            ? 0xF2
                                                                                   : 0xF0;
    const double dur = timing_enabled_ ? 9.0 * bytes / i2c_clock_hz() + ext.stretch_s : 0.0;  // 每字节9个SCL，p.6、p.17
    const double elapsed_wire = ext.target_clocked ? 9.0 * bytes / i2c_clock_hz() : 0.0;
    const double extra = timing_enabled_ ? std::max(0.0, dur - elapsed_wire) + delay.to_seconds() : 0.0;
    if (timing_enabled_ && (i2c_to_ & 1) && dur > i2c_timeout_s()) {  // TE=1且超过超时时间：F8h，p.7–8
        bus_wait(std::max(0.0, i2c_timeout_s() - elapsed_wire), epoch);
        return 0xF8;
    }
    if (!bus_wait(extra, epoch)) return status;  // 报文中被复位：不写读结果
    if (status == 0xF0 && m.has_read) {  // 读结果进入接收缓冲，读缓冲才能取回，p.10
        const std::vector<uint8_t>& src = m.has_write ? ext.rx : data;
        for (unsigned i = 0; i < m.rlen; ++i) rx_buffer_[i] = src[i];
    }
    return status;
}

// I2C引擎：命令接受后等待td，依次执行报文序列，完成或失败后写I2CStat并产生INT，p.7、p.16
void SC18IS604::i2c_engine() {
    while (true) {
        while (!busy_) wait(start_ev_); // A new command can arrive while an old callback is unwinding.
        const unsigned epoch = epoch_;
        const std::vector<I2cMsg> msgs = pending_;
        if (!bus_wait(td_s_, epoch)) continue;  // td内被复位：I2C不发起，寄存器已由复位处理

        uint8_t status = 0xF0;
        for (const I2cMsg& m : msgs) {
            status = run_message(m, epoch);
            if (epoch != epoch_ || status != 0xF0) break;  // 复位打断，或失败后不再执行后续报文（模型假设）
        }
        if (epoch != epoch_) continue;  // 被复位打断：状态与中断已回复位值，不写入
        i2c_stat_ = status;
        busy_ = false;
        int_active_ = true;  // 完成或失败都产生INT，p.7
        int_ev_.notify(SC_ZERO_TIME);
        set_power();
    }
}

// 推进时间并监听复位，p.3；帧时间与报文时间由调用方给出（p.6–16）
bool SC18IS604::bus_wait(double seconds, unsigned epoch) {
    if (timing_enabled_ && seconds > 0) wait(sc_time(seconds, SC_SEC), reset_ev_);
    return epoch == epoch_;
}

// ---- 复位、引脚、中断与深度掉电唤醒 ----
// 寄存器复位值，p.4–7
void SC18IS604::reset_registers() {
    io_cfg_ = 0;                  // p.4 表4
    io_latch_ = 0;                // IOState复位值表4为0xXX，模型取0（模型假设）
    i2c_clk_ = i2c_clk_default_;  // 0x19，p.4
    i2c_to_ = 0;                  // p.4
    i2c_adr_ = 0;                 // p.4
    i2c_stat_ = 0xF0;             // 复位后为F0h，p.7 表9（表4写0x00，两者冲突，见说明）
    spi_lsb_ = false;             // MSB先发为复位值，p.11
    pending_.clear();
    busy_ = spi_active_ = int_active_ = power_down_ = false;
}

// 复位（RESET低有效），p.3
void SC18IS604::on_reset() {
    ++epoch_;
    reset_ev_.notify(SC_ZERO_TIME);  // 打断进行中的等待，p.3
    reset_registers();
    gpio_ev_.notify(SC_ZERO_TIME);
    int_ev_.notify(SC_ZERO_TIME);
    set_power();
}

// CS下降沿唤醒深度掉电，之后CS恢复为片选，p.13
void SC18IS604::on_cs() {
    if (!power_down_) return;
    power_down_ = false;
    set_power();
}

// 五个GPIO的驱动状态。GPIO0–3由IOConfig决定：00/01输入，10推挽，11开漏；GPIO4只读输入，p.4–5
void SC18IS604::pin_state(unsigned& out, unsigned& oe) const {
    out = oe = 0;
    for (unsigned p = 0; p < 4; ++p) {
        const unsigned bit = 1u << p;
        const unsigned type = (io_cfg_ >> (2 * p)) & 3;  // 表5：IOx.1、IOx.0
        const bool latch = io_latch_ & bit;
        if (type == 2) {  // 推挽：锁存为1时拉高，为0时拉低，p.5
            oe |= bit;
            if (latch) out |= bit;
        } else if (type == 3 && !latch) {  // 开漏：锁存为0时拉低，为1时释放，p.4
            oe |= bit;
        }
    }
}

// GPIO实际电平，p.5
uint8_t SC18IS604::pin_levels() const {
    unsigned out, oe;
    pin_state(out, oe);
    return uint8_t(((out & oe) | (gpio_in.read().to_uint() & ~oe)) & 0x1F);  // 驱动的位取驱动电平，其余取外部电平，p.5
}

// 驱动GPIO输出与输出使能，p.4–5
void SC18IS604::drive_gpio() {
    unsigned out, oe;
    pin_state(out, oe);
    gpio_out.write(out);
    gpio_oe.write(oe);
}

void SC18IS604::drive_int() { int_n.write(!int_active_); }  // 低有效，p.3

// ---- 功耗 ----
// 深度掉电优先；SPI帧或I2C报文进行中为工作电流；其余为空闲电流（进入条件为模型假设）
// 功耗状态：深度掉电p.13，工作与空闲电流p.14（进入条件为模型假设）
void SC18IS604::set_power() {
    account();
    const double ma = power_down_ ? idd_pd_ma_ : (busy_ || spi_active_) ? idd_oper_ma_ : idd_idle_ma_;
    power_now_mw_ = vdd_ * ma;
}

// 功耗积分（模型实现，无手册页码）
void SC18IS604::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += power_now_mw_ * (now - power_since_).to_seconds() * 1e6;
    power_since_ = now;
}
