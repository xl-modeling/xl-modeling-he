#include "../../../../protocols/i2c.h"
#include "sc16is750.h"

#include <algorithm>
#include <fstream>
#include <nlohmann/json.hpp>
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

SC16IS750::SC16IS750(sc_module_name name, const std::string& config_file)
    : sc_module(name), i2c("i2c"), spi("spi"), uart_tx("uart_tx"), uart_rx("uart_rx"), reset_n("reset_n"),
      cts_n("cts_n"), rts_n("rts_n"), irq_n("irq_n"), gpio_in("gpio_in"), gpio_out("gpio_out"), gpio_oe("gpio_oe") {
    load_config(config_file);
    i2c.register_b_transport(this, &SC16IS750::i2c_transport);
    spi.register_b_transport(this, &SC16IS750::spi_transport);
    uart_rx.register_b_transport(this, &SC16IS750::uart_rx_transport);
    power_on();
    SC_THREAD(tx_thread);
    SC_THREAD(rx_timeout_thread);
    SC_METHOD(on_reset);
    sensitive << reset_n;
    dont_initialize();
    SC_METHOD(pins_changed);  // 不加dont_initialize：仿真开始时采样引脚
    sensitive << cts_n << gpio_in;
    SC_METHOD(drive_outputs);  // 输出端口的唯一驱动者，仿真开始时写出初始电平
    sensitive << out_ev_;
    set_power();
}

// 读取json并检查valid_range；参数页码见json各字段的source
void SC16IS750::load_config(const std::string& config_file) {
    std::ifstream f(config_file);
    if (!f) throw std::runtime_error("cannot open config file: " + config_file);
    const json cfg = json::parse(f);

    name_ = cfg.at("name").at("value").get<std::string>();
    version_ = cfg.at("version").at("value").get<double>();
    latency_ns_ = cfg.at("latency").at("value").get<double>();
    power_mw_ = cfg.at("power").at("value").get<double>();
    area_mm2_ = cfg.at("area").at("value").get<double>();

    address_index_ = param<unsigned>(cfg, "i2c_address_pins");
    spi_mode_ = cfg.at("spi_mode").at("value").get<bool>();
    timing_enabled_ = cfg.at("timing_enabled").at("value").get<bool>();
    xtal_hz_ = param<double>(cfg, "xtal_clock");
    i2c_hz_ = param<double>(cfg, "i2c_clock");
    fifo_size_ = param<unsigned>(cfg, "fifo_size");
    vdd_ = param<double>(cfg, "supply_voltage");
    idd_oper_ma_ = param<double>(cfg, "supply_current_operating");
    idd_sleep_ma_ = param<double>(cfg, "supply_current_sleep");
}

// ---- 外部可读信息 ----
std::string SC16IS750::get_name() const { return name_; }      // 器件名称
double SC16IS750::get_version() const { return version_; }     // 模型版本
double SC16IS750::get_latency() const { return latency_ns_; }  // 典型延迟，ns
double SC16IS750::get_power() const { return power_mw_; }      // 最大工作功耗，mW
double SC16IS750::get_area() const { return area_mm2_; }       // 封装占板面积，mm²

// ---- 上电与复位 ----
// 上电：POR后3 µs才可通信，p.15；DLL、DLH、SPR、XON/XOFF不被复位，上电取0（手册未规定）
void SC16IS750::power_on() {
    dll_ = dlh_ = spr_ = xon1_ = xon2_ = xoff1_ = xoff2_ = 0;
    reset_regs();
    ready_at_ = sc_time(3, SC_US);
}

// 表4、表5的复位值；DLL、DLH、SPR、XON1/2、XOFF1/2不复位（表4脚注1）。IOLATCH不在表4中，不复位，p.14–15
void SC16IS750::reset_regs() {
    i2c_subaddress_ = -1;
    ier_ = 0;
    fifo_en_ = false;
    fcr_rx_sel_ = fcr_tx_sel_ = 0;
    lcr_ = 0x1D;
    mcr_ = 0;
    efr_ = 0;
    tcr_ = tlr_ = 0;
    efcr_ = 0;
    iodir_ = ioien_ = ioctl_ = 0;
    rx_fifo_.clear();
    tx_fifo_.clear();
    flow_q_.clear();
    rx_err_count_ = 0;
    overrun_ = rx_timeout_ = false;
    thr_pending_ = thr_above_ = tsr_busy_ = brk_pending_ = false;
    tx_halted_ = sw_xoff_sent_ = xoff_int_ = xoff_spec_ = cts_rise_ = rts_rise_ = false;
    rts_auto_ = false;
    msr_dl_ = 0;
    sleep_ = false;
    io_sticky_ = io_latch_val_ = 0;
}

// 复位后以当前引脚电平为基准，避免复位本身产生虚假的变化中断，p.25–26、p.30
void SC16IS750::resync_pins() {
    msr_prev_ = msr_status();
    msr_dl_ = 0;
    rts_prev_ = rts_active();
    gpio_prev_ = pin_levels();
    io_ref_ = gpio_prev_;
    synced_ = true;
}

// 硬件复位下降沿或IOControl[3]软件复位：递增epoch，打断等待，复位寄存器，p.14–15、p.31
void SC16IS750::apply_reset() {
    ++epoch_;
    reset_ev_.notify();
    reset_regs();
    resync_pins();
    set_power();
    refresh();
}

// reset_n下降沿复位；上升沿后td15（2个XTAL时钟与3 µs中较小者）才应答，p.15、表37脚注4
void SC16IS750::on_reset() {
    if (!reset_n.read()) {
        apply_reset();
        return;
    }
    ready_at_ = sc_time_stamp() + sc_time(std::min(2.0 / xtal_hz_, 3e-6), SC_SEC);
}

// 引脚（CTS、GPIO）变化：刷新状态；首次运行时先采样引脚，p.10、p.30
void SC16IS750::pins_changed() {
    if (!synced_) resync_pins();
    refresh();
}

// ---- 状态刷新：所有寄存器、引脚与中断在每次状态变化后统一更新 ----
// 参照：GPIO p.30–31；MSR p.26；自动RTS p.11；软件流控 p.13；THR中断 p.16、p.27；睡眠 p.17–18
void SC16IS750::refresh() {
    // GPIO输入变化：锁存模式下，只有新产生中断的位才记录变化瞬间的电平（之后回到原电平也不改变），p.31
    const uint8_t cur = pin_levels();
    const uint8_t ch = uint8_t((cur ^ gpio_prev_) & in_mask());
    if (ch && (ioctl_ & 0x01)) {
        const uint8_t newly = uint8_t(ch & ioien_ & ~io_sticky_);
        io_latch_val_ = uint8_t((io_latch_val_ & ~newly) | (cur & newly));
        io_sticky_ = uint8_t(io_sticky_ | newly);
    }
    gpio_prev_ = cur;

    // 调制解调器状态与变化位，p.26
    const uint8_t prev = msr_prev_;
    const uint8_t now = msr_status();
    const uint8_t chg = uint8_t(prev ^ now);
    if (chg & 0x80) msr_dl_ = uint8_t(msr_dl_ | 0x08);                           // ΔCD
    if ((prev & 0x40) && !(now & 0x40)) msr_dl_ = uint8_t(msr_dl_ | 0x04);       // ΔRI：RI由有效变无效（引脚由低变高）
    if (chg & 0x20) msr_dl_ = uint8_t(msr_dl_ | 0x02);                           // ΔDSR
    if (chg & 0x10) msr_dl_ = uint8_t(msr_dl_ | 0x01);                           // ΔCTS
    if ((prev & 0x10) && !(now & 0x10)) cts_rise_ = true;                        // CTS由有效变无效，p.16、p.28
    msr_prev_ = now;

    // 自动RTS：RX达到halt级别撤销RTS，降到resume级别恢复，p.11
    if (efr_ & 0x40) {
        const int sz = int(rx_fifo_.size());
        if (sz >= int(halt_level())) rts_auto_ = false;
        else if (sz <= int(resume_level())) rts_auto_ = true;
    }
    const bool rts_now = rts_active();
    if (rts_prev_ && !rts_now) rts_rise_ = true;  // RTS由有效变无效，p.16、p.28
    rts_prev_ = rts_now;

    // 软件流控（RX侧）：超过halt级别发Xoff，降到resume级别发Xon；EFR[3]选Xon1/Xoff1，EFR[2]选Xon2/Xoff2，p.12–13
    if (efr_ & 0x0C) {
        const int sz = int(rx_fifo_.size());
        if (!sw_xoff_sent_ && sz >= int(halt_level())) {
            if (efr_ & 0x08) flow_q_.push_back(xoff1_);
            if (efr_ & 0x04) flow_q_.push_back(xoff2_);
            sw_xoff_sent_ = true;
        } else if (sw_xoff_sent_ && sz <= int(resume_level())) {
            if (efr_ & 0x08) flow_q_.push_back(xon1_);
            if (efr_ & 0x04) flow_q_.push_back(xon2_);
            sw_xoff_sent_ = false;
        }
    }

    // THR中断：TX空位达到触发级别的上升沿产生，p.16、p.27
    const bool thr_cond = int(tx_cap()) - int(tx_fifo_.size()) >= int(tx_trig());
    if (thr_cond && !thr_above_) thr_pending_ = true;
    thr_above_ = thr_cond;

    // 睡眠：EFR[4]与IER[4]使能，收发空闲，中断只剩THR或没有，p.17–18
    const uint8_t code = iir_code();
    const bool sl = (efr_ & 0x10) && (ier_ & 0x10) && rx_fifo_.empty() && tx_fifo_.empty() && !tsr_busy_ &&
                    flow_q_.empty() && (code == 0x01 || code == 0x02);
    if (sl != sleep_) {
        sleep_ = sl;
        set_power();
    }

    // 输出引脚在drive_outputs中写出（由out_ev_通知）
    tx_wake_ev_.notify(SC_ZERO_TIME);
    out_ev_.notify(SC_ZERO_TIME);  // 输出端口由drive_outputs统一写出（单一驱动者）
}

// 输出端口的唯一驱动者：refresh()可能在总线线程的进程上下文中运行，不能直接写端口，p.30、p.26
void SC16IS750::drive_outputs() {
    uint8_t out = 0, oe = 0;
    gpio_drive(out, oe);
    gpio_out.write(sc_dt::sc_uint<8>(out));
    gpio_oe.write(sc_dt::sc_uint<8>(oe));
    rts_n.write(!rts_active());
    irq_n.write(iir_code() == 0x01);  // IIR[0]=1表示无中断，p.27
}

// ---- 中断与状态计算 ----
// 中断优先级与IIR编码，表21、p.16。返回IIR[5:0]，0x01表示无中断
uint8_t SC16IS750::iir_code() const {
    if ((ier_ & 0x04) && (rx_err_count_ || overrun_)) return 0x06;                 // 1 接收线路状态
    if ((ier_ & 0x01) && rx_timeout_) return 0x0C;                                  // 2 RX超时
    if ((ier_ & 0x01) && rx_fifo_.size() >= rx_trig()) return 0x04;                 // 2 RHR
    if ((ier_ & 0x02) && thr_pending_) return 0x02;                                 // 3 THR
    if ((ier_ & 0x08) && msr_dl_) return 0x00;                                      // 4 调制解调器
    if (io_pending()) return 0x30;                                                  // 5 GPIO输入变化
    if ((ier_ & 0x20) && (xoff_int_ || xoff_spec_)) return 0x10;                    // 6 Xoff/特殊字符
    if (((ier_ & 0x80) && cts_rise_) || ((ier_ & 0x40) && rts_rise_)) return 0x20;  // 7 CTS/RTS变化
    return 0x01;
}

// 线路状态寄存器读出值，不含清除副作用，p.25
uint8_t SC16IS750::lsr_value() const {
    uint8_t v = 0;
    if (rx_err_count_) v |= 0x80;                          // LSR[7]：FIFO中有错误字符
    if (tx_fifo_.empty() && !tsr_busy_) v |= 0x40;         // LSR[6]：THR与TSR都空
    if (tx_fifo_.empty()) v |= 0x20;                       // LSR[5]：THR空
    if (!rx_fifo_.empty()) {
        const RxEntry& h = rx_fifo_.front();
        if (h.bi) v |= 0x10;                               // LSR[4]：队首字符间断
        if (h.fe) v |= 0x08;                               // LSR[3]：队首字符帧错误
        if (h.pe) v |= 0x04;                               // LSR[2]：队首字符校验错误
        v |= 0x01;                                         // LSR[0]：RX FIFO有数据
    }
    if (overrun_) v |= 0x02;                               // LSR[1]：溢出
    return v;
}

// 调制解调器状态：CD、RI、DSR、CTS（有效=1）放在MSR[7:4]。回环时CTS=MCR[1]、DSR=MCR[0]，p.25–26
uint8_t SC16IS750::msr_status() const {
    uint8_t s = 0;
    if (mcr_ & 0x10) {
        if (mcr_ & 0x02) s = uint8_t(s | 0x10);
        if (mcr_ & 0x01) s = uint8_t(s | 0x20);
        return s;
    }
    if (!cts_n.read()) s = uint8_t(s | 0x10);  // CTS低有效，MSR[4]为其取反，p.26
    if (ioctl_ & 0x02) {                       // GPIO4–7作调制解调器引脚：DSR、CD、RI低有效，MSR位取反，p.26、p.31
        const uint8_t in = uint8_t(gpio_in.read().to_uint());
        if (!(in & 0x40)) s = uint8_t(s | 0x80);  // CD
        if (!(in & 0x80)) s = uint8_t(s | 0x40);  // RI
        if (!(in & 0x10)) s = uint8_t(s | 0x20);  // DSR
    }
    return s;
}

// 有GPIO输入变化中断：锁存模式看置位的变化位；非锁存模式看与上次读取时的电平是否不同，p.31
bool SC16IS750::io_pending() const {
    const uint8_t m = uint8_t(in_mask() & ioien_);
    if (ioctl_ & 0x01) return (io_sticky_ & m) != 0;
    return ((pin_levels() ^ io_ref_) & m) != 0;
}

// 可作输入并可产生变化中断的GPIO位：调制解调器模式下GPIO4–7不是I/O，p.30–31
uint8_t SC16IS750::in_mask() const {
    uint8_t m = uint8_t(~iodir_);
    if (ioctl_ & 0x02) m = uint8_t(m & 0x0F);  // 调制解调器模式下GPIO4–7不是I/O，p.31
    return m;
}

// 输出驱动：IODir=1的位驱动IOState的值；调制解调器模式下GPIO5为DTR，低有效，由MCR[0]控制，p.26、p.30–31
void SC16IS750::gpio_drive(uint8_t& out, uint8_t& oe) const {
    oe = iodir_;
    out = uint8_t(iolatch_ & iodir_);
    if (ioctl_ & 0x02) {
        oe = uint8_t((iodir_ & 0x0F) | 0x20);
        out = uint8_t((iolatch_ & iodir_ & 0x0F) | ((mcr_ & 0x01) ? 0 : 0x20));
    }
}

// GPIO引脚实际电平：输出位取驱动值，输入位取外部电平，p.30
uint8_t SC16IS750::pin_levels() const {
    uint8_t out = 0, oe = 0;
    gpio_drive(out, oe);
    const uint8_t in = uint8_t(gpio_in.read().to_uint());
    return uint8_t((out & oe) | (in & ~oe));
}

// ---- 波特率、帧时间与触发级别 ----
// 波特率=XTAL÷(预分频×除数×16)，MCR[7]=1时预分频为4，式(1)，p.18
double SC16IS750::baud_rate() const {
    if (divisor() == 0) return 0;
    return xtal_hz_ / ((mcr_ & 0x80) ? 4.0 : 1.0) / (16.0 * divisor());
}

// 字符帧位数：起始+数据+校验+停止，停止位表14，p.23–24
double SC16IS750::frame_bits() const {
    const unsigned wl = 5 + (lcr_ & 0x03);
    const double stop = (lcr_ & 0x04) ? (wl == 5 ? 1.5 : 2.0) : 1.0;
    return 1.0 + wl + ((lcr_ & 0x08) ? 1.0 : 0.0) + stop;
}

// 一个字符帧的时间 = 帧位数 ÷ 波特率，p.18、p.23；timing_enabled为false或除数为0时为0
sc_time SC16IS750::frame_time() const {
    if (!timing_enabled_ || divisor() == 0) return SC_ZERO_TIME;
    return sc_time(frame_bits() / baud_rate(), SC_SEC);
}

// RX中断级别（字符）：TLR[7:4]非零时用TLR，否则用FCR；FIFO禁用时为1，p.16、p.22、p.29
unsigned SC16IS750::rx_trig() const {
    if (!fifo_en_) return 1;
    if (tlr_ >> 4) return unsigned(tlr_ >> 4) * 4;
    static const unsigned lv[4] = {8, 16, 56, 60};  // FCR[7:6]，表11
    return lv[fcr_rx_sel_];
}

// TX中断级别（空位）：TLR[3:0]非零时用TLR，否则用FCR；FIFO禁用时为1，p.16、p.22、p.29
unsigned SC16IS750::tx_trig() const {
    if (!fifo_en_) return 1;
    if (tlr_ & 0x0F) return unsigned(tlr_ & 0x0F) * 4;
    static const unsigned lv[4] = {8, 16, 32, 56};  // FCR[5:4]，表11
    return lv[fcr_tx_sel_];
}

// 停止发送的RX级别：TCR[3:0]×4，TCR为0时用FCR，p.11、p.29
unsigned SC16IS750::halt_level() const {
    if (tcr_ & 0x0F) return unsigned(tcr_ & 0x0F) * 4;
    static const unsigned lv[4] = {8, 16, 56, 60};
    return lv[fcr_rx_sel_];
}

// 恢复发送的RX级别：TCR[7:4]×4，TCR为0时用FCR，p.11、p.29
unsigned SC16IS750::resume_level() const {
    if (tcr_ >> 4) return unsigned(tcr_ >> 4) * 4;
    static const unsigned lv[4] = {8, 16, 56, 60};
    return lv[fcr_rx_sel_];
}

// ---- 发送与接收线程 ----
bool SC16IS750::tx_enabled() const { return reset_n.read() && divisor() != 0 && !(efcr_ & 0x04); }  // 未复位、波特率非零、TXDISABLE=0，p.18、p.32

bool SC16IS750::tx_can_send() const {
    if (!tx_enabled() || tx_halted_) return false;
    return !(efr_ & 0x80) || cts_line();  // 自动CTS：CTS无效时不开始新字符，p.11
}

bool SC16IS750::rx_can_accept() const { return reset_n.read() && divisor() != 0 && !(efcr_ & 0x02); }  // 未复位、波特率非零、RXDISABLE=0，p.18、p.32

bool SC16IS750::cts_line() const { return (mcr_ & 0x10) ? (mcr_ & 0x02) != 0 : !cts_n.read(); }  // 回环时为MCR[1]，p.11、p.25

bool SC16IS750::rts_active() const { return (efr_ & 0x40) ? rts_auto_ : (mcr_ & 0x02) != 0; }  // 自动RTS时由硬件控制，p.11、p.25

// 逐帧发送：流控字符优先，其次间断，最后THR；每帧在帧时间内TSR忙，帧结束后经uart_tx发出，p.13、p.18、p.23
void SC16IS750::tx_thread() {
    while (true) {
        if (!flow_q_.empty() && tx_enabled()) {
            const uint8_t c = flow_q_.front();
            flow_q_.pop_front();
            send_frame(c, false);
        } else if (brk_pending_ && tx_can_send()) {
            brk_pending_ = false;
            send_frame(0x00, true);
        } else if (!tx_fifo_.empty() && tx_can_send()) {
            const uint8_t c = tx_fifo_.front();
            tx_fifo_.pop_front();
            send_frame(c, false);
        } else {
            wait(tx_wake_ev_);
        }
    }
}

// 发送一个字符帧：帧时间内TSR忙（LSR[6]=0），帧结束后发出事务；回环时直接入RX，TX引脚不驱动，p.18、p.25
void SC16IS750::send_frame(uint8_t c, bool brk) {
    c = uint8_t(c & word_mask());  // 只发送字长以内的低位，p.13、表15
    const sc_time ft = frame_time();
    const unsigned ep = epoch_;
    tsr_busy_ = true;
    refresh();
    if (ft > SC_ZERO_TIME) wait(ft, reset_ev_);
    if (ep != epoch_) return;  // 帧中复位：字符丢失
    tsr_busy_ = false;
    if (mcr_ & 0x10) {
        rx_accept(c, false, false, brk);
    } else {
        // 扩展由载荷持有：堆上分配，载荷析构时调用free()释放（栈对象不能交给载荷，见说明文档）
        UartExtension* ext = new UartExtension;
        ext->break_condition = brk;
        ext->frame_bits = frame_bits();
        ext->baud_hz = baud_rate();
        tlm_generic_payload t;
        sc_time d = SC_ZERO_TIME;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_address(0);
        t.set_data_ptr(&c);
        t.set_data_length(1);
        t.set_streaming_width(1);
        t.set_byte_enable_ptr(nullptr);
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        t.set_extension(ext);
        uart_tx->b_transport(t, d);
    }
    refresh();
}

// RX超时：队列有数据但未达触发级别，且4字符时间内无新活动，p.18；timing_enabled为false时不计时
void SC16IS750::rx_timeout_thread() {
    while (true) {
        wait(rx_act_ev_);
        while (timing_enabled_ && !rx_fifo_.empty() && rx_fifo_.size() < rx_trig() && divisor() != 0) {
            const sc_time tmo(4.0 * frame_time().to_seconds(), SC_SEC);
            const sc_time t0 = sc_time_stamp();
            wait(tmo, rx_act_ev_);
            if (sc_time_stamp() - t0 >= tmo) {
                rx_timeout_ = true;
                refresh();
                break;
            }
        }
    }
}

// UART接收入口：收到即入FIFO，不计帧时间；接收方不可用时返回GENERIC_ERROR，p.18、p.24
void SC16IS750::uart_rx_transport(tlm_generic_payload& t, sc_time&) {
    UartExtension* ext = t.get_extension<UartExtension>();
    if (!rx_can_accept()) {
        t.set_response_status(TLM_GENERIC_ERROR_RESPONSE);
        return;
    }
    rx_accept(*t.get_data_ptr(), ext->parity_error, ext->framing_error, ext->break_condition);
    t.set_response_status(TLM_OK_RESPONSE);
}

// 字符进入接收路径：Xon/Xoff比较、Xon Any、特殊字符、溢出、入FIFO，p.12–13、p.16、p.24–25
void SC16IS750::rx_accept(uint8_t b, bool pe, bool fe, bool bi) {
    b = uint8_t(b & word_mask());  // 字长以外的位为0，p.13、表15
    // 软件流控比较：Xoff停止发送，Xon恢复；这些字符不进入FIFO（假设），p.13、p.16
    const bool cmp1 = (efr_ & 0x02) != 0, cmp2 = (efr_ & 0x01) != 0;
    if (cmp1 || cmp2) {
        if ((cmp1 && b == xoff1_) || (cmp2 && b == xoff2_)) {
            tx_halted_ = true;
            xoff_int_ = true;
            refresh();
            return;
        }
        if ((cmp1 && b == xon1_) || (cmp2 && b == xon2_)) {
            tx_halted_ = false;
            xoff_int_ = false;
            refresh();
            return;
        }
    }
    // Xon Any（MCR[5]）：Xoff停止后收到任意字符即恢复，该字符仍入FIFO，p.13、p.25
    if ((mcr_ & 0x20) && tx_halted_) {
        tx_halted_ = false;
        xoff_int_ = false;
    }
    // 特殊字符（EFR[5]）：等于XOFF2的字符照常入FIFO并置中断，p.13、p.28
    if ((efr_ & 0x20) && b == xoff2_) xoff_spec_ = true;
    rx_timeout_ = false;  // 新字符开始新的4字符超时计时，p.18
    if (rx_fifo_.size() >= rx_cap()) {
        overrun_ = true;  // FIFO满：新字符丢失并置溢出，p.25
    } else {
        const bool pe_eff = pe && (lcr_ & 0x08);  // 校验错误只在LCR[3]=1时有效，p.24
        rx_fifo_.push_back(RxEntry{b, pe_eff, fe, bi});
        if (pe_eff || fe || bi) ++rx_err_count_;
    }
    rx_act_ev_.notify();
    refresh();
}

// ---- 总线侧 ----
// 等待clocks个时钟（I2C时钟，p.37、表37）；期间复位则返回false，p.14
bool SC16IS750::bus_wait(double clocks, double hz, unsigned epoch) {
    if (timing_enabled_ && clocks > 0) wait(sc_time(clocks / hz, SC_SEC), reset_ev_);
    return epoch == epoch_;
}

// I2C从机入口：地址字节9个SCL，地址不符、复位中或td15内不应答，p.15、p.33–36
void SC16IS750::i2c_transport(tlm_generic_payload& t, sc_time& delay) {
    interconnect::i2c::consume_delay(delay);
    if (!interconnect::i2c::valid(t)) return;
    if (interconnect::i2c::split_write_read(t, delay, [this](auto& phase, auto& time) {
        i2c_transport(phase, time);
    })) return;
    if (spi_mode_) {
        t.set_response_status(interconnect::i2c::nack(t, 0, TLM_ADDRESS_ERROR_RESPONSE));
        return;
    }
    const unsigned ep = epoch_;
    const double hz = interconnect::i2c::target_clock(t, i2c_hz_, timing_enabled_);
    const bool ready = reset_n.read() && sc_time_stamp() >= ready_at_ && uint8_t(t.get_address()) == address();
    if (!bus_wait(9, hz, ep)) {
        t.set_response_status(interconnect::i2c::nack(t, 0));
        return;
    }
    if (!ready) {
        t.set_response_status(interconnect::i2c::nack(t, 0, TLM_ADDRESS_ERROR_RESPONSE));
        return;
    }
    if (t.get_command() == TLM_WRITE_COMMAND)
        t.set_response_status(i2c_write(t, ep, hz));
    else
        t.set_response_status(i2c_read(t, ep, hz));
}

// 写报文：data[0]为子地址（位6:3），其后各字节依次写入同一寄存器，每字节9个SCL，p.37
tlm_response_status SC16IS750::i2c_write(tlm_generic_payload& tx, unsigned epoch, double hz) {
    const auto* d = tx.get_data_ptr();
    const unsigned n = tx.get_data_length();
    unsigned reg = 0;
    for (unsigned i = 0; i < n; ++i) {
        if (!bus_wait(9, hz, epoch)) return interconnect::i2c::nack(tx, int(i + 1));  // 报文中途复位
        if (i == 0) {
            i2c_subaddress_ = d[0];
            reg = (d[0] >> 3) & 0x0F;  // 子地址：位6:3为寄存器号，位2:1为通道，p.37–38
        } else {
            reg_write(reg, d[i]);
            if (epoch != epoch_) return interconnect::i2c::nack(tx, int(i + 1));  // 写IOControl[3]软件复位：器件回NACK，表30注8，p.22
        }
    }
    return TLM_OK_RESPONSE;
}

// 读报文：写子地址阶段加重复START的地址字节共18个SCL（地址字节已在入口计算），之后每字节9个SCL，p.37–38
tlm_response_status SC16IS750::i2c_read(tlm_generic_payload& t, unsigned epoch, double hz) {
    const I2cReadExtension* ext = t.get_extension<I2cReadExtension>();
    if (!ext && i2c_subaddress_ < 0) return interconnect::i2c::nack(t, 0, TLM_COMMAND_ERROR_RESPONSE);
    const unsigned reg = ((ext ? ext->subaddress : i2c_subaddress_) >> 3) & 0x0F;  // p.38
    unsigned char* d = t.get_data_ptr();
    if (ext && !bus_wait(9, hz, epoch)) return interconnect::i2c::nack(t, 1);
    if (ext && !bus_wait(9, hz, epoch)) return interconnect::i2c::nack(t, 2);
    for (unsigned i = 0; i < t.get_data_length(); ++i) {
        if (!bus_wait(9, hz, epoch)) return interconnect::i2c::nack(t, int(i + (ext ? 3 : 1)));
        d[i] = reg_read(reg);
    }
    return TLM_OK_RESPONSE;
}

// SPI从机入口：一次CS帧，命令字节（位7读写、位6:3寄存器）后每字节8个SCLK，p.39、表34
void SC16IS750::spi_transport(tlm_generic_payload& t, sc_time& delay) {
    SpiExtension* ext = interconnect::spi::receive(t, delay);
    if (!ext) return;
    if (!spi_mode_ || !reset_n.read() || sc_time_stamp() < ready_at_) {  // I2C模式或复位中不响应，p.9、p.15
        t.set_response_status(TLM_GENERIC_ERROR_RESPONSE);
        return;
    }
    if (!t.get_data_length()) {
        t.set_response_status(TLM_BURST_ERROR_RESPONSE);
        return;
    }
    const unsigned ep = epoch_;
    unsigned char* d = t.get_data_ptr();
    const unsigned n = t.get_data_length();
    ext->miso.assign(n, 0);
    const bool rd = (d[0] & 0x80) != 0;  // 位7：1=读，p.39
    const unsigned reg = (d[0] >> 3) & 0x0F;
    for (unsigned i = 0; i < n; ++i) {
        if (!ext->wire_time_elapsed && !bus_wait(8, ext->sclk_hz, ep)) {
            t.set_response_status(TLM_GENERIC_ERROR_RESPONSE);
            return;
        }
        if (i == 0) continue;  // 命令字节：SO无效
        if (rd) {
            ext->miso[i] = reg_read(reg);
        } else {
            reg_write(reg, d[i]);
            // IOControl.SRESET terminates the current CS frame in both delivery modes.
            if (ep != epoch_) {
                t.set_response_status(TLM_GENERIC_ERROR_RESPONSE);
                return;
            }
        }
    }
    t.set_response_status(TLM_OK_RESPONSE);
}

// ---- 寄存器访问 ----
// 寄存器译码：LCR=0xBF时0x02、0x04–0x07为EFR、XON、XOFF；LCR[7]=1时0x00/0x01为DLL/DLH；
// MCR[2]与EFR[4]同时为1且LCR[7]=0时0x06/0x07为TCR/TLR，p.20–22、表9–10
uint8_t SC16IS750::reg_read(unsigned a) {
    const bool bf = lcr_ == 0xBF;
    const bool tcr_en = !(lcr_ & 0x80) && (mcr_ & 0x04) && (efr_ & 0x10);
    switch (a) {
    case 0x00:
        if (lcr_ & 0x80) return bf ? 0 : dll_;
        return rhr_pop();
    case 0x01:
        if (lcr_ & 0x80) return bf ? 0 : dlh_;
        return ier_;
    case 0x02: return bf ? efr_ : iir_read();
    case 0x03: return lcr_;
    case 0x04: return bf ? xon1_ : mcr_;
    case 0x05: return bf ? xon2_ : lsr_read();
    case 0x06:
        if (bf) return xoff1_;
        return tcr_en ? tcr_ : msr_read();
    case 0x07:
        if (bf) return xoff2_;
        return tcr_en ? tlr_ : spr_;
    case 0x08: return uint8_t(fifo_size_ - tx_fifo_.size());  // TXLVL：空位数，复位0x40，p.30
    case 0x09: return uint8_t(rx_fifo_.size());               // RXLVL：字符数，p.30
    case 0x0A: return iodir_;
    case 0x0B: return io_read();
    case 0x0C: return ioien_;
    case 0x0E: return ioctl_;
    case 0x0F: return efcr_;
    default: return 0;  // 0x0D保留，p.22
    }
}

// 按寄存器号写，表9–10、p.20–31；只读与保留地址忽略，p.20–22
void SC16IS750::reg_write(unsigned a, uint8_t v) {
    const bool bf = lcr_ == 0xBF;
    const bool tcr_en = !(lcr_ & 0x80) && (mcr_ & 0x04) && (efr_ & 0x10);
    switch (a) {
    case 0x00:
        if (lcr_ & 0x80) {
            if (!bf) dll_ = v;
        } else {
            thr_push(v);
        }
        break;
    case 0x01:
        if (lcr_ & 0x80) {
            if (!bf) dlh_ = v;
        } else {
            ier_write(v);
        }
        break;
    case 0x02:
        if (bf) efr_ = v;
        else fcr_write(v);
        break;
    case 0x03: lcr_write(v); break;
    case 0x04:
        if (bf) xon1_ = v;
        else mcr_write(v);
        break;
    case 0x05:
        if (bf) xon2_ = v;
        break;
    case 0x06:
        if (bf) xoff1_ = v;
        else if (tcr_en) tcr_ = v;
        break;
    case 0x07:
        if (bf) xoff2_ = v;
        else if (tcr_en) tlr_ = v;
        else spr_ = v;
        break;
    case 0x0A: iodir_write(v); break;
    case 0x0B: iolatch_ = v; break;
    case 0x0C: ioien_ = v; break;
    case 0x0E: ioctl_write(v); break;
    case 0x0F: efcr_ = v; break;
    default: break;  // 只读寄存器与保留地址，p.20–22
    }
    refresh();
}

// 读RHR：弹出队首字符，清超时，p.18、p.22
uint8_t SC16IS750::rhr_pop() {
    uint8_t v = 0;
    if (!rx_fifo_.empty()) {
        const RxEntry e = rx_fifo_.front();
        rx_fifo_.pop_front();
        v = e.data;
        if (e.pe || e.fe || e.bi) --rx_err_count_;
    }
    rx_timeout_ = false;  // 读RHR清除超时，p.18、p.22
    rx_act_ev_.notify();
    refresh();
    return v;
}

// 读IIR：返回IIR，清除特殊字符中断，p.16、p.27–28
uint8_t SC16IS750::iir_read() {
    const uint8_t code = iir_code();
    xoff_spec_ = false;  // 特殊字符中断由读IIR清除，p.16
    refresh();
    return uint8_t((fifo_en_ ? 0xC0 : 0x00) | code);  // IIR[7:6]镜像FCR[0]，p.27
}

uint8_t SC16IS750::msr_read() {
    const uint8_t v = uint8_t(msr_status() | msr_dl_);
    msr_dl_ = 0;  // 读MSR清除变化位，p.26
    cts_rise_ = false;  // 假设：读MSR同时清除CTS/RTS中断
    rts_rise_ = false;
    refresh();
    return v;
}

// 读LSR：返回并清除溢出位，p.25
uint8_t SC16IS750::lsr_read() {
    const uint8_t v = lsr_value();
    overrun_ = false;  // 读LSR清除溢出，p.25
    refresh();
    return v;
}

// 读IOState：返回引脚状态；锁存模式下有变化的位返回变化瞬间的电平；清除GPIO中断，p.30–31
uint8_t SC16IS750::io_read() {
    const uint8_t cur = pin_levels();
    const uint8_t v = (ioctl_ & 0x01) ? uint8_t((cur & ~io_sticky_) | (io_latch_val_ & io_sticky_)) : cur;
    io_sticky_ = 0;
    io_ref_ = cur;
    refresh();
    return v;
}

// 写THR：入TX FIFO（满则丢失），清除THR中断，p.22、p.27、图33
void SC16IS750::thr_push(uint8_t v) {
    if (tx_fifo_.size() < tx_cap()) tx_fifo_.push_back(v);
    thr_pending_ = false;
    refresh();
}

// 写LCR：LCR[6]上升沿置间断待发标志，p.18、p.23
void SC16IS750::lcr_write(uint8_t v) {
    if ((v & 0x40) && !(lcr_ & 0x40)) brk_pending_ = true;  // LCR[6]上升沿：发出间断，p.18、p.23
    lcr_ = v;
}

// MCR[7:5]与MCR[2]仅EFR[4]=1时可写；bit3保留，p.25–26
void SC16IS750::mcr_write(uint8_t v) {
    const uint8_t mask = (efr_ & 0x10) ? 0xF7 : 0x13;
    mcr_ = uint8_t((mcr_ & ~mask) | (v & mask));
}

// IER[7:4]仅EFR[4]=1时可写，p.27
void SC16IS750::ier_write(uint8_t v) {
    const uint8_t mask = (efr_ & 0x10) ? 0xFF : 0x0F;
    ier_ = uint8_t((ier_ & ~mask) | (v & mask));
}

// FCR：FIFO使能、清FIFO、触发级别；FCR[5:4]仅EFR[4]=1时可写，p.22–23
void SC16IS750::fcr_write(uint8_t v) {
    fifo_en_ = (v & 0x01) != 0;
    if (v & 0x02) {
        rx_fifo_.clear();
        rx_err_count_ = 0;
        rx_timeout_ = false;
    }
    if (v & 0x04) tx_fifo_.clear();
    fcr_rx_sel_ = (v >> 6) & 0x03;
    if (efr_ & 0x10) fcr_tx_sel_ = (v >> 4) & 0x03;
}

// 写IODir：清除挂起的GPIO中断，并以当前电平为参考，p.30
void SC16IS750::iodir_write(uint8_t v) {
    iodir_ = v;
    io_sticky_ = 0;
    gpio_prev_ = pin_levels();
    io_ref_ = gpio_prev_;
}

// IOControl：位1选择调制解调器模式，位0为IOLATCH，位3写1软件复位（复位后自动为0），p.31
void SC16IS750::ioctl_write(uint8_t v) {
    if (v & 0x08) {
        apply_reset();
        return;
    }
    ioctl_ = uint8_t(v & 0x03);
    gpio_prev_ = pin_levels();  // 模式切换改变引脚的含义，不算输入变化，p.31
    msr_prev_ = msr_status();
}

// ---- 功耗 ----
// 按睡眠状态重新计算功率，p.41、表36
void SC16IS750::set_power() {
    account();
    power_now_mw_ = vdd_ * (sleep_ ? idd_sleep_ma_ : idd_oper_ma_);
}

// 把当前功率对经过时间积分进energy_nj_，功耗状态见p.41、表36
void SC16IS750::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += power_now_mw_ * (now - power_since_).to_seconds() * 1e6;
    power_since_ = now;
}

// 累计能耗，nJ（同步到当前时刻），p.41、表36
double SC16IS750::energy_nj() {
    account();
    return energy_nj_;
}
