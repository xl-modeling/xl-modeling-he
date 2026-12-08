#include "../../../../protocols/i2c.h"
// TFP410 PanelBus DVI发送器 —— 实现
//
// 结构：
//   像素侧    pixel_transport 逐元素在锁存沿采样：track_sync（DE发生器、H_RES/V_RES）→ encode_pixel（TMDS编码）；
//             连续发送的像素攒成一组，close_group放入out_q_。
//   TMDS侧    tmds_thread 在组末送出，接收方返回错误计为丢组。
//   控制      on_state 响应pd_n、isel、rx_detect、htplg和寄存器写入：复位寄存器、掉电／禁用时切断输出、
//             更新MSEN与MDI中断、重算功耗。
//   寄存器    i2c_transport → write_reg / reg（表6-8..6-19）。
//   功耗      状态变化时set_power()重算当前功率，account()对时间积分得到能耗。
// 手册页码均指TI TFP410 SLDS145D（doc/TFP410.pdf）的印刷页码。
#include "tfp410.h"

#include <algorithm>
#include <cmath>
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

// 寄存器地址（表6-8..6-19，p.18–24）
enum : uint8_t {
    kCtl1 = 0x08, kCtl2 = 0x09, kCtl3 = 0x0A, kCfg = 0x0B, kDeDly = 0x32, kDeCtl = 0x33, kDeTop = 0x34,
    kDeCntL = 0x36, kDeCntH = 0x37, kDeLinL = 0x38, kDeLinH = 0x39, kHResL = 0x3A, kVResL = 0x3C
};

unsigned ones(unsigned v) {
    unsigned n = 0;
    for (; v; v >>= 1) n += v & 1u;
    return n;
}
}  // namespace

// 构造：读json → 注册TLM回调 → 注册进程
//   on_state不加dont_initialize，仿真开始时执行一次，取各引脚初值并建立基准；
//   tmds_thread只由组入队和切断事件唤醒。
TFP410::TFP410(sc_module_name name, const std::string& config_file)
    : sc_module(name), pixel("pixel"), tmds("tmds"), i2c("i2c"), pd_n("pd_n"), isel("isel"), htplg("htplg"),
      rx_detect("rx_detect"), cfg("cfg"), msen("msen") {
    load_config(config_file);
    pixel.register_b_transport(this, &TFP410::pixel_transport);
    i2c.register_b_transport(this, &TFP410::i2c_transport);
    reset_regs();
    SC_THREAD(tmds_thread);
    SC_METHOD(on_state);
    sensitive << pd_n << isel << rx_detect << htplg << cfg_ev_;
}

// 读json：基本信息直接取值，功能配置与性能参数经param()检查范围
// timing_enabled为false时，流水线延迟置0，account()也不积分能耗
void TFP410::load_config(const std::string& config_file) {
    std::ifstream f(config_file);
    if (!f) throw std::runtime_error("cannot open config file: " + config_file);
    const json cfgj = json::parse(f);

    // 基本信息，供get_*接口读取
    name_ = cfgj.at("name").at("value").get<std::string>();
    version_ = cfgj.at("version").at("value").get<double>();
    latency_ns_ = cfgj.at("latency").at("value").get<double>();
    power_mw_ = cfgj.at("power").at("value").get<double>();
    area_mm2_ = cfgj.at("area").at("value").get<double>();

    // 功能配置参数
    timing_enabled_ = cfgj.at("timing_enabled").at("value").get<bool>();
    addr_pins_ = unsigned(param<int>(cfgj, "i2c_address_pins"));
    pixel_hz_ = param<double>(cfgj, "pixel_clock_frequency");
    i2c_hz_ = param<double>(cfgj, "i2c_clock");
    vlow_ = cfgj.at("vref_low_swing").at("value").get<bool>();
    pin_bsel_ = cfgj.at("pin_bsel").at("value").get<bool>();
    pin_edge_ = cfgj.at("pin_edge").at("value").get<bool>();
    pin_dsel_ = cfgj.at("pin_dsel").at("value").get<bool>();
    pin_dken_ = cfgj.at("pin_dken").at("value").get<bool>();
    pin_dk_ = unsigned(param<int>(cfgj, "pin_dk"));
    // 性能参数：时序
    deskew_step_ps_ = param<double>(cfgj, "deskew_step");
    t_pix_ = sc_time(1e12 / pixel_hz_, SC_PS);
    t_pipe_ = timing_enabled_ ? t_pix_ * double(param<int>(cfgj, "pipeline_delay")) : SC_ZERO_TIME;
    // 性能参数：供电与电流
    vdd_ = param<double>(cfgj, "supply_voltage");
    idd_normal_ma_ = param<double>(cfgj, "supply_current_normal");
    idd_pd_ma_ = param<double>(cfgj, "supply_current_powerdown");
}

// ---- 外部可读信息 ----
// 构造时已从json缓存，这里直接返回，不再重复读文件
std::string TFP410::get_name() const { return name_; }
double TFP410::get_version() const { return version_; }
double TFP410::get_latency() const { return latency_ns_; }
double TFP410::get_power() const { return power_mw_; }
double TFP410::get_area() const { return area_mm2_; }

// ---- T.M.D.S.编码（DVI 1.0，手册6.3.1节p.11只描述原理，算法取自DVI 1.0规范）----
// 8位数据：先8→9位——按1的个数选XOR或XNOR链，使跳变最少，第9位记录所用的运算；
// 再9→10位——按该通道已发送的运行差值决定是否取反低8位，使直流平衡（“发送使跳变最少且近似直流平衡的字符”）。
// disparity＝已发送的1比0多的个数，每个通道一个，随字符更新。
uint16_t TFP410::encode_data(uint8_t d, int& cnt) {
    const unsigned n1 = ones(d);
    unsigned qm = d & 1u;  // q_m[0]
    unsigned prev = qm;
    const bool xnor = n1 > 4 || (n1 == 4 && !(d & 1u));
    for (unsigned i = 1; i < 8; ++i) {
        const unsigned bit = (d >> i) & 1u;
        prev = xnor ? (~(prev ^ bit) & 1u) : (prev ^ bit);
        qm |= prev << i;
    }
    const unsigned qm8 = xnor ? 0u : 1u;
    const int n1q = int(ones(qm)), n0q = 8 - n1q;
    unsigned q;
    if (cnt == 0 || n1q == n0q) {
        q = (qm8 ? 0u : 0x200u) | qm8 << 8 | (qm8 ? qm : (~qm & 0xFFu));
        cnt += qm8 ? (n1q - n0q) : (n0q - n1q);
    } else if ((cnt > 0 && n1q > n0q) || (cnt < 0 && n0q > n1q)) {
        q = 0x200u | qm8 << 8 | (~qm & 0xFFu);
        cnt += 2 * int(qm8) + (n0q - n1q);
    } else {
        q = qm8 << 8 | qm;
        cnt += -2 * int(1u - qm8) + (n1q - n0q);
    }
    return uint16_t(q);
}

// 控制字符（DVI 1.0）：(C1,C0)＝00→1101010100，01→0010101011，10→0101010100，11→1010101011；bit0最先发送
uint16_t TFP410::encode_control(unsigned c1c0) {
    static const uint16_t tok[4] = {0x354, 0x0AB, 0x154, 0x2AB};
    return tok[c1c0 & 3u];
}

// 解码：bit9为1则低8位取反；bit8为1则按XOR还原，否则按XNOR还原
uint8_t TFP410::decode_data(uint16_t q) {
    const unsigned x = (q & 0x200u) ? (~q & 0xFFu) : (q & 0xFFu);
    unsigned d = x & 1u;
    for (unsigned i = 1; i < 8; ++i) {
        const unsigned t = ((x >> i) ^ (x >> (i - 1))) & 1u;
        d |= ((q & 0x100u) ? t : (t ^ 1u)) << i;
    }
    return uint8_t(d);
}

// ---- 寄存器与配置 ----
// 复位值（表6-8..6-17，p.19–23）：CTL_1_MODE＝0xBE（PD＝0，上电或复位后掉电），CTL_3_MODE＝0x80（DK＝100），
// 保留寄存器0x0C–0x0E读出0xA9、0xD0、0x97（p.22，按6.6.9节的复位值0x97D0A9），DE发生器寄存器为0
void TFP410::reset_regs() {
    for (unsigned a = 0; a < 0x40; ++a) regs_[a] = 0;
    regs_[kCtl1] = 0xBE;
    regs_[kCtl3] = 0x80;
    regs_[0x0C] = 0xA9;
    regs_[0x0D] = 0xD0;
    regs_[0x0E] = 0x97;
    mdi_ = false;
    ptr_ = 0;
    h_res_ = 0;
    v_res_ = 0;
}

// 当前配置：ISEL=1取寄存器（CTL_1_MODE、CTL_3_MODE），ISEL=0取json给出的配置引脚（p.12 6.4.1节、p.15 6.4.4节）
bool TFP410::bsel() const { return isel.read() ? (regs_[kCtl1] & 0x04) != 0 : pin_bsel_; }
bool TFP410::is_12bit() const { return !bsel(); }
bool TFP410::latch_rising() const { return isel.read() ? (regs_[kCtl1] & 0x02) != 0 : pin_edge_; }
bool TFP410::dken() const { return isel.read() ? (regs_[kCtl3] & 0x10) != 0 : pin_dken_; }
unsigned TFP410::dk() const { return isel.read() ? unsigned(regs_[kCtl3] >> 5) : pin_dk_; }
// 去偏斜量 t(CD) ＝ (DK[3:1]－4)×t(STEP)，DKEN＝0时用默认设置（DK＝4，即0）（式1，p.15）。仅作信息，模型的锁存是理想的。
int TFP410::deskew_ps() const { return dken() ? int(std::lround((int(dk()) - 4) * deskew_step_ps_)) : 0; }

// 掉电（p.4 PD、p.20 表6-8 PD）：ISEL=1取PD寄存器位（复位后为0＝掉电），ISEL=0取PD引脚（低＝掉电）
bool TFP410::powered_down() const { return isel.read() ? !(regs_[kCtl1] & 0x01) : !pd_n.read(); }
// TMDS使能：未掉电且TDIS＝0（TDIS仅I2C模式有，p.20）
bool TFP410::tmds_on() const { return !powered_down() && !(isel.read() && (regs_[kCtl1] & 0x40)); }

// 读寄存器（表6-8..6-19）。ID寄存器为硬连线：VEN_ID＝0x014C、DEV_ID＝0x0410、REV_ID＝0x00，
// 0x05–0x07读0x00、0x14、0x64（按6.6.4节复位值0x641400）。CTL_2_MODE的VLOW、RSEN、HTPLG、MDI为动态位。
uint8_t TFP410::reg(unsigned a) const {
    switch (a) {
    case 0x00: return 0x4C;
    case 0x01: return 0x01;
    case 0x02: return 0x10;
    case 0x03: return 0x04;
    case 0x04: return 0x00;
    case 0x05: return 0x00;
    case 0x06: return 0x14;
    case 0x07: return 0x64;
    case kCtl2: {
        const bool rsen = tmds_on() && rx_detect.read();
        return uint8_t((vlow_ ? 0x80 : 0) | (regs_[kCtl2] & 0x78) | (rsen ? 0x04 : 0) | (htplg.read() ? 0x02 : 0) | (mdi_ ? 0x01 : 0));
    }
    case kCfg: return uint8_t(cfg.read().to_uint());
    case kHResL: return uint8_t(h_res_ & 0xFF);
    case kHResL + 1: return uint8_t((h_res_ >> 8) & 0x07);
    case kVResL: return uint8_t(v_res_ & 0xFF);
    case kVResL + 1: return uint8_t((v_res_ >> 8) & 0x07);
    case kCtl1: case kCtl3: case 0x0C: case 0x0D: case 0x0E: case kDeDly: case kDeCtl: case kDeTop: case 0x35:
    case kDeCntL: case kDeCntH: case kDeLinL: case kDeLinH:
        return regs_[a];
    default: return 0;  // 未定义地址
    }
}

// 写寄存器：ID、CFG、H_RES、V_RES只读，写忽略；CTL_2_MODE只有MSEL、TSEL可写，MDI写1清零（写0无效，6.4.3节p.15），
// VLOW、RSEN、HTPLG只读；DE_CNT、DE_LIN的高字节只有低3位。TSEL改变时重建监测基准，避免切换信号源本身产生中断。
void TFP410::write_reg(uint8_t a, uint8_t v) {
    switch (a) {
    case kCtl2: {
        const bool old_tsel = (regs_[kCtl2] & 0x08) != 0;
        regs_[kCtl2] = uint8_t(v & 0x78);
        if (v & 0x01) mdi_ = false;
        if (((v & 0x08) != 0) != old_tsel) sel_prev_ = (v & 0x08) ? htplg.read() : (tmds_on() && rx_detect.read());
        break;
    }
    case kCtl1: case kCtl3: case 0x0C: case 0x0D: case 0x0E: case kDeDly: case kDeCtl: case kDeTop: case 0x35:
    case kDeCntL: case kDeLinL:
        regs_[a] = v;
        break;
    case kDeCntH: case kDeLinH:
        regs_[a] = uint8_t(v & 0x07);
        break;
    default:
        return;
    }
    cfg_ev_.notify(SC_ZERO_TIME);  // 配置、MSEL、MDI可能变化，让on_state重新评估
}

// ---- I2C ----
// 推进I2C总线时间：每字节9个SCL；只计字节本身；timing_enabled为false时为0
void TFP410::bus_wait(unsigned scl_cycles, double hz) {
    if (timing_enabled_) wait(sc_time(scl_cycles / hz, SC_SEC));
}

// 一次调用 = 一条I2C报文（p.17–18 6.5.1节）：
//   地址字节占9个SCL；ISEL为低（I2C禁用）或地址不符不应答，返回TLM_ADDRESS_ERROR_RESPONSE；
//   写：第1字节为子地址，其后各字节写入寄存器，子地址每个数据周期自增（p.17）；
//   读：从当前子地址起连续读，自增；子地址在报文之间保持，复位为0。
void TFP410::i2c_transport(tlm_generic_payload& t, sc_time& delay) {
    interconnect::i2c::consume_delay(delay);
    if (t.get_command() == TLM_IGNORE_COMMAND) { t.set_response_status(TLM_OK_RESPONSE); return; }
    if (!interconnect::i2c::valid(t)) return;
    if (interconnect::i2c::split_write_read(t, delay, [this](auto& phase, auto& time) {
        i2c_transport(phase, time);
    })) return;
    const double hz = interconnect::i2c::target_clock(t, i2c_hz_, timing_enabled_);
    bus_wait(9, hz);
    if (!isel.read() || t.get_address() != i2c_address()) { t.set_response_status(TLM_ADDRESS_ERROR_RESPONSE); return; }
    unsigned char* d = t.get_data_ptr();
    const unsigned n = t.get_data_length();
    for (unsigned i = 0; i < n; ++i) {
        bus_wait(9, hz);  // 每字节在其ACK时刻生效
        if (t.get_command() == TLM_WRITE_COMMAND) {
            if (i == 0) ptr_ = d[0];
            else write_reg(ptr_++, d[i]);
        } else {
            d[i] = reg(ptr_++);
        }
    }
    t.set_response_status(TLM_OK_RESPONSE);
}

// ---- 像素侧 ----
// 严格晚于t的第一个锁存沿（p.12 6.4.1节）：EDGE＝1在IDCK上升沿（周期起点），EDGE＝0在下降沿（周期中点）。
// 12位双沿模式下这是“主锁存沿”，即低半像素P0L的锁存沿。
sc_time TFP410::next_edge(sc_time t) const {
    const sc_time e0 = latch_rising() ? SC_ZERO_TIME : t_pix_ * 0.5;
    if (t < e0) return e0;
    const sc_dt::uint64 n = (t - e0).value() / t_pix_.value() + 1;
    return e0 + t_pix_ * double(n);
}

// HSYNC/VSYNC有效沿计数与DE发生器（6.4.5节p.16，寄存器p.22–24）。有效电平由DE_CTL的HS_POL、VS_POL给出（0＝低有效）。
//   像素计数在每个HSYNC有效沿清零（该像素为0），行计数在每个VSYNC有效沿清零（所在行为0），之后每个HSYNC有效沿加1。
//   H_RES＝相邻HSYNC有效沿间的像素数，V_RES＝相邻VSYNC有效沿间的HSYNC有效沿数；一直更新，与DE发生器是否使能无关，
//   掉电时I/O缓冲仍工作，所以计数照常（p.3 PD）。
//   DE发生器（DE_GEN＝1，仅I2C模式）：行计数∈[DE_TOP, DE_TOP＋DE_LIN) 且 像素计数∈[DE_DLY, DE_DLY＋DE_CNT) 时DE有效，
//   此时DE输入被忽略；见到HSYNC和VSYNC有效沿之前DE无效。DE_TOP的单位手册写“pixels”（p.23），按上下文取行。
bool TFP410::track_sync(bool de_in, bool hs, bool vs) {
    const bool hs_act = hs == ((regs_[kDeCtl] & 0x10) != 0);
    const bool vs_act = vs == ((regs_[kDeCtl] & 0x20) != 0);
    ++pix_cnt_;
    if (hs_act && !hs_prev_) {
        if (seen_hs_) h_res_ = pix_cnt_ & 0x7FF;
        seen_hs_ = true;
        pix_cnt_ = 0;
        ++line_cnt_;
    }
    if (vs_act && !vs_prev_) {
        if (seen_vs_) v_res_ = line_cnt_ & 0x7FF;
        seen_vs_ = true;
        line_cnt_ = 0;
    }
    hs_prev_ = hs_act;
    vs_prev_ = vs_act;
    if (!(isel.read() && (regs_[kDeCtl] & 0x40))) return de_in;
    if (!(seen_hs_ && seen_vs_)) return false;
    const unsigned dly = regs_[kDeDly] | unsigned(regs_[kDeCtl] & 1u) << 8;
    const unsigned top = regs_[kDeTop];
    const unsigned cnt = regs_[kDeCntL] | unsigned(regs_[kDeCntH] & 7u) << 8;
    const unsigned lin = regs_[kDeLinL] | unsigned(regs_[kDeLinH] & 7u) << 8;
    return line_cnt_ >= top && line_cnt_ < top + lin && pix_cnt_ >= dly && pix_cnt_ < dly + cnt;
}

// 一个元素编码成3个10位字符（p.11 6.3.1节表）：
//   DE高：通道0＝蓝、通道1＝绿、通道2＝红，各自按运行差值做数据编码；
//   DE低：通道0＝控制字符(C1,C0)＝(VSYNC,HSYNC)，通道1＝(CTL1,CTL0)，通道2＝(CTL3,CTL2)；CTL0无引脚、CTL3恒为0（p.11脚注），
//         所以通道1的C0＝0、通道2的C1＝0；控制期各通道运行差值清零。
//   HEN／VEN＝0时HSYNC／VSYNC作为固定低发送（p.20，仅I2C模式）；I2C模式下CTL取自CTL_3_MODE的CTL[2:1]（bit2＝CTL2，bit1＝CTL1，p.21）。
//   24位模式按表6-3取D[23:16]、D[15:8]、D[7:0]；12位模式按表6-2由两个锁存沿的12位拼成。
void TFP410::encode_pixel(uint32_t w, bool de, std::vector<uint8_t>& out) {
    const uint32_t data = w & 0xFFFFFFu;
    const bool i2c_mode = isel.read();
    bool hs = (w >> 25) & 1u, vs = (w >> 26) & 1u, c1 = (w >> 27) & 1u, c2 = (w >> 28) & 1u;
    if (i2c_mode) {
        hs = hs && (regs_[kCtl1] & 0x10);
        vs = vs && (regs_[kCtl1] & 0x20);
        c1 = (regs_[kCtl3] >> 1) & 1u;
        c2 = (regs_[kCtl3] >> 2) & 1u;
    }
    unsigned r, g, b;
    if (bsel()) {
        r = data >> 16 & 0xFFu; g = data >> 8 & 0xFFu; b = data & 0xFFu;
    } else {
        const unsigned lo = data & 0xFFFu, hi = data >> 12 & 0xFFFu;
        b = lo & 0xFFu;
        g = (lo >> 8 & 0xFu) | (hi & 0xFu) << 4;
        r = hi >> 4 & 0xFFu;
    }
    uint16_t q[3];
    if (de) {
        q[0] = encode_data(uint8_t(b), disp_[0]);
        q[1] = encode_data(uint8_t(g), disp_[1]);
        q[2] = encode_data(uint8_t(r), disp_[2]);
    } else {
        q[0] = encode_control(unsigned(vs) << 1 | unsigned(hs));
        q[1] = encode_control(unsigned(c1) << 1);
        q[2] = encode_control(unsigned(c2));
        disp_[0] = disp_[1] = disp_[2] = 0;
    }
    for (unsigned c = 0; c < 3; ++c) {
        out.push_back(uint8_t(q[c] & 0xFF));
        out.push_back(uint8_t(q[c] >> 8));
    }
}

// 一次调用 = 一个突发：N个元素，每元素一个IDCK周期（见.h开头）。
// 第一个元素取调用时刻之后第一个锁存沿，其后每周期一个，在各自的锁存沿被采样，最后一个被采样时返回。
// 每个元素：先更新同步计数（掉电时I/O缓冲仍工作），再看TMDS是否使能：未使能则丢弃，并截断正在攒的一组；
// 使能则编码。字符在“锁存沿＋(12位模式为半个周期)＋流水线延迟”开始发出，一组的送出时刻为其最后一个字符发完。
// 返回状态：全部发送为OK；有元素被丢弃为TLM_GENERIC_ERROR_RESPONSE。
// 配置（位宽、锁存沿）每个元素现取，所以突发中途改寄存器立即生效。
void TFP410::pixel_transport(tlm_generic_payload& t, sc_time&) {
    const unsigned char* p = t.get_data_ptr();
    const unsigned n = t.get_data_length() / 4;
    const sc_time e = next_edge(sc_time_stamp());
    std::vector<uint8_t> buf;
    unsigned m = 0;
    sc_time start;
    bool all_ok = true;
    for (unsigned i = 0; i < n; ++i) {
        const sc_time s = e + t_pix_ * double(i);
        if (s > sc_time_stamp()) wait(s - sc_time_stamp());
        const uint32_t w = p[4 * i] | uint32_t(p[4 * i + 1]) << 8 | uint32_t(p[4 * i + 2]) << 16 | uint32_t(p[4 * i + 3]) << 24;
        const bool de = track_sync((w >> 24) & 1u, (w >> 25) & 1u, (w >> 26) & 1u);
        if (!tmds_on()) {
            ++pixels_dropped_;
            all_ok = false;
            close_group(buf, m, start, true);
            continue;
        }
        if (m == 0) start = sc_time_stamp() + (is_12bit() ? t_pix_ * 0.5 : SC_ZERO_TIME) + t_pipe_;
        encode_pixel(w, de, buf);
        ++m;
    }
    close_group(buf, m, start, false);
    t.set_response_status(all_ok ? TLM_OK_RESPONSE : TLM_GENERIC_ERROR_RESPONSE);
}

// 把攒好的m个像素作为一组放入队列，送出时刻＝起点＋m个字符周期。
// cut为真表示因TMDS关断而截断：只保留关断时刻前已发完的字符，其余计入丢弃（输出在关断时立即进入关闭状态）。
void TFP410::close_group(std::vector<uint8_t>& buf, unsigned& m, sc_time start, bool cut) {
    if (m == 0) return;
    unsigned keep = m;
    if (cut) keep = cut_at_ > start ? unsigned(std::min<sc_dt::uint64>(m, (cut_at_ - start).value() / t_pix_.value())) : 0u;
    pixels_dropped_ += m - keep;
    pixels_sent_ += keep;
    if (keep > 0) {
        Group g;
        g.ext.start = start;
        g.ext.pixel_period = t_pix_;
        g.ext.pixels = keep;
        g.due = start + t_pix_ * double(keep);
        g.data.assign(buf.begin(), buf.begin() + 6 * keep);
        out_q_.push_back(std::move(g));
        out_ev_.notify(SC_ZERO_TIME);
    }
    buf.clear();
    m = 0;
}

// ---- TMDS侧 ----
// 按送出时刻依次处理队列。每组在其最后一个字符发完的时刻调用一次tmds->b_transport，
// 接收方返回OK计为送出，返回错误计为丢组；TMDS不能反压，不重发。
void TFP410::tmds_thread() {
    while (true) {
        while (out_q_.empty()) wait(out_ev_);
        const sc_time now = sc_time_stamp();
        const sc_time due = out_q_.front().due;
        if (due > now) {  // 未到送出时刻；期间若队列被切断或有新组，重新判断
            wait(due - now, out_ev_);
            continue;
        }
        Group g = std::move(out_q_.front());
        out_q_.pop_front();
        tlm_generic_payload t;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_address(0);
        t.set_data_ptr(g.data.data());
        t.set_data_length(unsigned(g.data.size()));
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        t.set_extension(&g.ext);
        sc_time delay = SC_ZERO_TIME;
        tmds->b_transport(t, delay);
        t.clear_extension(&g.ext);  // ext属于g，清除后payload析构时不再释放
        if (t.get_response_status() == TLM_OK_RESPONSE) ++groups_sent_;
        else ++groups_lost_;
    }
}

// 关断时刻t：该组只保留已发完的字符（起点后每个周期一个），其余计入丢弃
void TFP410::trim_group(Group& g, sc_time t) {
    const unsigned keep = t > g.ext.start ? unsigned(std::min<sc_dt::uint64>(g.ext.pixels, (t - g.ext.start).value() / t_pix_.value())) : 0u;
    pixels_dropped_ += g.ext.pixels - keep;
    pixels_sent_ -= g.ext.pixels - keep;
    g.ext.pixels = keep;
    g.data.resize(size_t(6) * keep);
    g.due = g.ext.start + t_pix_ * double(keep);
}

// ---- 控制 ----
// pd_n、isel、rx_detect、htplg或寄存器变化时重新评估：
//   ISEL上升沿：寄存器回到默认值（p.15 6.4.4节），I2C状态复位；
//   TMDS使能下降沿（掉电或TDIS）：输出切断，队列中的组只保留已发完的字符，运行差值清零（p.4：掉电时只有数字I/O缓冲和I2C工作）；
//   监测：RSEN＝TMDS使能且rx_detect；被监测信号（TSEL选RSEN或HTPLG）变化置MDI（I2C模式，6.4.3节p.15）；
//   MSEN：ISEL=0时输出RSEN；ISEL=1按MSEL选择：000禁用（输出高）、001 MDI、010 RSEN、011 HTPLG，其余保留按禁用（表6-9，p.21）。
// 第一次执行只建立基准。
void TFP410::on_state() {
    account();
    const bool i = isel.read();
    bool did_reset = false;
    if (i && !isel_prev_ && !state_init_) { reset_regs(); did_reset = true; }
    isel_prev_ = i;
    const bool on = tmds_on();
    if (!on && on_prev_) {
        cut_at_ = sc_time_stamp();
        for (Group& g : out_q_) trim_group(g, cut_at_);
        while (!out_q_.empty() && out_q_.front().ext.pixels == 0) out_q_.pop_front();
        out_ev_.notify(SC_ZERO_TIME);
    }
    if (on != on_prev_) disp_[0] = disp_[1] = disp_[2] = 0;
    on_prev_ = on;
    const bool rsen = on && rx_detect.read();
    const bool sel = (regs_[kCtl2] & 0x08) ? htplg.read() : rsen;
    if (state_init_ || did_reset) sel_prev_ = sel;
    else if (sel != sel_prev_) {
        sel_prev_ = sel;
        if (i) mdi_ = true;
    }
    state_init_ = false;
    bool out = true;
    if (!i) {
        out = rsen;
    } else {
        switch ((regs_[kCtl2] >> 4) & 7u) {
        case 1: out = mdi_; break;
        case 2: out = rsen; break;
        case 3: out = htplg.read(); break;
        default: out = true; break;
        }
    }
    msen.write(out);
    set_power();
}

// ---- 功耗 ----
// 两个状态（p.7 Electrical Characteristics）：掉电取IPD，其余取IIDD。IIDD为最坏图样（棋盘）的典型值，
// 不随像素时钟或数据活动变化；TDIS＝1（TMDS禁用但未掉电）手册没有给出电流，按IIDD计（偏保守）。
// 先account()按旧功率结算到当前时刻，再算新功率。
void TFP410::set_power() {
    account();
    power_now_mw_ = vdd_ * (powered_down() ? idd_pd_ma_ : idd_normal_ma_);  // V×mA = mW
}

// 能耗积分：从上次结算时刻到现在，按当前功率累加。mW×s×1e6 = nJ。timing_enabled为false时不积分。
void TFP410::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += power_now_mw_ * (now - power_since_).to_seconds() * 1e6;
    power_since_ = now;
}

// 读累计能耗前先结算到当前时刻，保证读到的是最新值
double TFP410::energy_nj() {
    account();
    return energy_nj_;
}
