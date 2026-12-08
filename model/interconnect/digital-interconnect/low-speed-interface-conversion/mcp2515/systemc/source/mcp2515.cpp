// MCP2515 独立CAN控制器（SPI接口）—— 实现
//
// 结构：
//   SPI目标侧   b_transport → spi_frame：逐字节计时（spi_wait），指令字节解码后按地址读写寄存器，一次b_transport即一次CS低电平期间的传输。
//   寄存器      read_reg / write_reg集中处理地址映射、只读位、配置模式限制和BIT MODIFY的位掩码。
//   发送        tx_thread按优先级选缓冲，等帧时间，经can_tx发出（回环模式在内部送入接收路径），按应答结果更新TXREQ、标志与错误计数。
//   接收        can_rx_transport / rx_deliver：验收滤波、写接收缓冲、滚转、溢出、RXnIF与RXnBF。
//   中断与引脚  drive_pins是INT与RXnBF的唯一驱动者；set_flag与寄存器写入后通知它。
//   功耗        状态变化时set_power()重算当前功率，account()对时间积分得到能耗。
// 总线假设：点对点，仲裁与多节点由外部总线模型负责；本器件在帧结束时才与对端交换整帧，所以不会出现仲裁丢失（MLOA从不置位）。
// 手册页码均指 Microchip DS20001801J（doc/MCP2515.pdf）中印刷的页码。
#include "mcp2515.h"

#include <algorithm>
#include <fstream>
#include <nlohmann/json.hpp>
#include <sstream>
#include <stdexcept>

using json = nlohmann::json;
using namespace sc_core;
using namespace tlm;

namespace {
// SPI指令（表12-1，p.67）
constexpr uint8_t kInsReset = 0xC0;     // RESET
constexpr uint8_t kInsRead = 0x03;      // READ
constexpr uint8_t kInsWrite = 0x02;     // WRITE
constexpr uint8_t kInsBitMod = 0x05;    // BIT MODIFY
constexpr uint8_t kInsReadStat = 0xA0;  // READ STATUS
constexpr uint8_t kInsRxStat = 0xB0;    // RX STATUS
// READ RX BUFFER 1001 0nm0（掩码F9h）、LOAD TX BUFFER 0100 0abc（掩码F8h）、RTS 1000 0nnn（掩码F8h）

// TXBnCTRL各位（寄存器3-1，p.18）
constexpr uint8_t kTxreq = 0x08;  // TXREQ：本缓冲待发送
constexpr uint8_t kTxerr = 0x10;  // TXERR：发送中发生总线错误
constexpr uint8_t kAbtf = 0x40;   // ABTF：报文被中止
// CANCTRL各位（寄存器10-1，p.60）
constexpr uint8_t kAbat = 0x10;   // ABAT：中止所有待发缓冲
constexpr uint8_t kOsm = 0x08;    // OSM：单次发送模式
// 错误计数阈值（p.47、p.50）
constexpr unsigned kWarnLimit = 96;      // 错误警告限
constexpr unsigned kPassiveLimit = 128;  // 错误被动限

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

// CAN的CRC-15（多项式4599h），逐位计算，p.9
unsigned crc15(const std::vector<uint8_t>& bits) {
    unsigned crc = 0;
    for (uint8_t b : bits) {
        const unsigned nxt = b ^ ((crc >> 14) & 1);
        crc = (crc << 1) & 0x7FFF;
        if (nxt) crc ^= 0x4599;
    }
    return crc;
}
void push_bits(std::vector<uint8_t>& v, uint32_t x, int n) {  // 高位在前压入n位
    for (int i = n - 1; i >= 0; --i) v.push_back(uint8_t((x >> i) & 1));
}
}  // namespace

// 构造：读json → 注册TLM回调 → 注册进程
//   drive_pins不加dont_initialize，仿真开始时写出INT与RXnBF的初始电平；
//   寄存器成员的默认值就是上电复位值（表11-2，p.63），所以构造时不再调用do_reset；
//   上电后OST保持复位128个振荡周期（p.55），ready_at_在此设置。
MCP2515::MCP2515(sc_module_name name, const std::string& config_file)
    : sc_module(name), spi("spi"), can_tx("can_tx"), can_rx("can_rx"), int_n("int_n"), rxbf_n("rxbf_n"),
      rxbf_oe("rxbf_oe"), txrts_n("txrts_n"), reset_n("reset_n") {
    load_config(config_file);
    spi.register_b_transport(this, &MCP2515::b_transport);
    can_rx.register_b_transport(this, &MCP2515::can_rx_transport);
    SC_THREAD(tx_thread);
    SC_METHOD(on_reset);
    sensitive << reset_n;
    dont_initialize();
    SC_METHOD(on_rts_pins);
    sensitive << txrts_n;
    dont_initialize();
    SC_METHOD(drive_pins);
    sensitive << pins_ev_;
    ready_at_ = ost();
    set_power();
}

// 读json：基本信息直接取值，功能配置与性能参数经param()检查范围
// timing_enabled为false时所有传输时间在使用处直接取0，后面的代码不再区分
void MCP2515::load_config(const std::string& config_file) {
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
    fosc_hz_ = param<double>(cfg, "oscillator_frequency");
    ost_cycles_ = unsigned(param<int>(cfg, "oscillator_startup_cycles"));
    ifs_bits_ = unsigned(param<int>(cfg, "intermission_bits"));
    // 性能参数：功耗相关
    vdd_ = param<double>(cfg, "supply_voltage");
    idd_active_ua_ = param<double>(cfg, "supply_current_active");
    idd_sleep_ua_ = param<double>(cfg, "supply_current_sleep");
}

// ---- 外部可读信息 ----
// 构造时已从json缓存，这里直接返回，不再重复读文件
std::string MCP2515::get_name() const { return name_; }
double MCP2515::get_version() const { return version_; }
double MCP2515::get_latency() const { return latency_ns_; }
double MCP2515::get_power() const { return power_mw_; }
double MCP2515::get_area() const { return area_mm2_; }

// ---- 可测性接口 ----
uint8_t MCP2515::reg(unsigned a) const { return read_reg(a); }
unsigned MCP2515::mode() const { return unsigned(mode_); }
unsigned MCP2515::tec() const { return tec_; }
bool MCP2515::tx_busy() const { return tx_busy_; }

// ---- 时间 ----
// TQ = 2×(BRP+1)/FOSC（寄存器5-1，p.44）；功能运行为0
sc_time MCP2515::tq() const {
    return timing_enabled_ ? sc_time(2.0 * ((cnf1_ & 0x3F) + 1) / fosc_hz_, SC_SEC) : SC_ZERO_TIME;
}
// 起振定时器：OST周期数个OSC1周期（p.55）
sc_time MCP2515::ost() const { return timing_enabled_ ? sc_time(ost_cycles_ / fosc_hz_, SC_SEC) : SC_ZERO_TIME; }
// 名义位时间 = SyncSeg(1) + PropSeg + PS1 + PS2（等式5-2之后，p.39–40）：
//   PropSeg = PRSEG+1（CNF2[2:0]），PS1 = PHSEG1+1（CNF2[5:3]），
//   PS2 = BTLMODE=1时为PHSEG2+1（CNF3[2:0]），否则取PS1与IPT（2 TQ）中较大者（寄存器5-2，p.44）。
//   同步跳转宽度SJW与重同步不影响名义位时间，不建模；SAM（三次采样）不影响位长，只记录。
sc_time MCP2515::bit_time() const {
    const unsigned prop = (cnf2_ & 7) + 1, ps1 = ((cnf2_ >> 3) & 7) + 1;
    const unsigned ps2 = (cnf2_ & 0x80) ? (cnf3_ & 7) + 1 : std::max(ps1, 2u);
    return tq() * double(1 + prop + ps1 + ps2);
}

// 一帧从SOF到EOF结束的位数（p.9–13）：
//   标准帧 SOF + ID11 + RTR + IDE + r0 + DLC4 + 数据 + CRC15；扩展帧 SOF + ID11 + SRR + IDE + ID18 + RTR + r1 + r0 + DLC4 + 数据 + CRC15。
//   从SOF到CRC序列末尾按CAN位填充规则：连续5个相同位后插入1个相反位，填充位也参与下一次计数；
//   CRC界定符、应答槽、应答界定符各1位，EOF 7位，这几位不填充。帧间隔另计（ifs_bits_）。
//   数据字节数为min(DLC,8)，远程帧无数据场（寄存器3-7注，p.22）。
unsigned MCP2515::frame_bits(const CanExtension& f) {
    std::vector<uint8_t> b;
    b.push_back(0);  // SOF，显性
    if (f.extended) {
        push_bits(b, f.id >> 18, 11);   // 基本ID
        b.push_back(1);                 // SRR，隐性
        b.push_back(1);                 // IDE，隐性
        push_bits(b, f.id & 0x3FFFF, 18);  // 扩展ID
        b.push_back(f.rtr ? 1 : 0);     // RTR
        b.push_back(0);                 // r1
        b.push_back(0);                 // r0
    } else {
        push_bits(b, f.id, 11);
        b.push_back(f.rtr ? 1 : 0);     // RTR
        b.push_back(0);                 // IDE，显性
        b.push_back(0);                 // r0
    }
    push_bits(b, f.dlc & 0xF, 4);
    if (!f.rtr)
        for (unsigned i = 0; i < std::min<unsigned>(f.dlc, 8); ++i) push_bits(b, f.data[i], 8);
    push_bits(b, crc15(b), 15);
    unsigned total = 0, run = 0;
    int last = -1;
    for (uint8_t x : b) {
        ++total;
        if (x == last) ++run; else { last = x; run = 1; }
        if (run == 5) { ++total; last = 1 - x; run = 1; }  // 插入的填充位是下一轮计数的第1位
    }
    return total + 1 + 1 + 1 + 7;  // CRC界定符、ACK槽、ACK界定符、EOF
}

// ---- SPI目标侧 ----
// 一次调用 = 一次CS低电平期间的传输。读出字节写入扩展的miso，响应写回payload。
// 不应答（spi_frame返回false）：miso留空，响应为TLM_ADDRESS_ERROR_RESPONSE，总线按全1处理。
// 在SC_THREAD中先同步delay；帧首交付时按字节推进SCK，已完成的帧在当前时刻提交。
void MCP2515::b_transport(tlm_generic_payload& trans, sc_time& delay) {
    auto* frame = interconnect::spi::receive(trans, delay);
    if (!frame) return;
    SpiExtension& ext = *frame;
    const bool sel = spi_frame(trans.get_data_ptr(), trans.get_data_length(), ext);
    trans.set_response_status(sel ? TLM_OK_RESPONSE : TLM_ADDRESS_ERROR_RESPONSE);
}

// 按SCK推进时间：每个SCK周期为1/hz；只计字节本身（8个SCK），不计CS建立/保持与帧间间隔（表13-6，p.77）。
void MCP2515::spi_wait(unsigned sck_cycles, double hz) {
    if (timing_enabled_) wait(sc_time(sck_cycles / hz, SC_SEC));
}

// 可BIT MODIFY的寄存器（表11-1的阴影位置，p.63、p.66）：BFPCTRL、TXRTSCTRL、CANCTRL、CNF1–3、CANINTE、CANINTF、EFLG、
// TXBnCTRL、RXBnCTRL。阴影在文本提取中不可见，已按PDF第63页渲染图逐格核对，与这一组一致。
// 其余寄存器上的BIT MODIFY把掩码强制为FFh，等于字节写（p.66）。
bool MCP2515::bit_modifiable(unsigned a) const {
    if ((a & 0x0F) == 0x0F) return true;  // 各行的CANCTRL镜像
    return a == kBfpctrl || a == kTxrtsctrl || (a >= kCnf3 && a <= kEflg) || a == kTxb0 || a == kTxb1 || a == kTxb2 ||
           a == kRxb0 || a == kRxb1;
}

// 一次片选期间的传输（p.65–70）：
//   不应答的条件：复位中或OST未结束（p.55“no SPI operations should be attempted until after the OST has expired”）、
//   模式不是0,0或1,1、不是MSB先发（p.65）。不应答时仍消耗各字节的SCK时间（总线在动），miso留空。
//   指令（第0字节）解码后，其余字节按指令格式处理：
//     READ 03h：地址、数据out；READ RX BUFFER：数据out，起点由n、m决定，CS升高时清RXnIF；
//     WRITE 02h：地址、数据；LOAD TX BUFFER：数据，起点由a、b、c决定；RTS：单字节，置TXREQ；
//     READ STATUS/RX STATUS：之后每个字节都输出同一状态（p.66）；BIT MODIFY：地址、掩码、数据；RESET：单字节。
//   地址每字节加1（READ、WRITE、读写缓冲指令的顺序访问，p.65）。
bool MCP2515::spi_frame(const unsigned char* d, unsigned len, SpiExtension& ext) {
    const bool ignore = ext.lsb_first || (ext.mode != 0 && ext.mode != 3) || !reset_n.read() || sc_time_stamp() < ready_at_;
    ext.miso.assign(len, 0xFF);
    uint8_t ins = 0;
    unsigned addr = 0;
    int rxn = -1;  // READ RX BUFFER所读的缓冲，CS升高时清其RXnIF
    for (unsigned i = 0; i < len; ++i) {
        if (!ext.wire_time_elapsed) spi_wait(8, ext.sclk_hz);  // 第i字节的8个SCK
        if (ignore) continue;
        if (i == 0) {
            ins = d[0];
            if (ins == kInsReset) {  // RESET：等同RESET引脚，进入配置模式，之后的字节无意义（p.65）
                do_reset();
                break;
            }
            if ((ins & 0xF9) == 0x90) {  // READ RX BUFFER 1001 0nm0
                rxn = (ins >> 2) & 1;
                addr = (rxn ? kRxb1 : kRxb0) + (((ins >> 1) & 1) ? 6 : 1);  // m=0从RXBnSIDH起，m=1从RXBnD0起
            } else if ((ins & 0xF8) == 0x40) {  // LOAD TX BUFFER 0100 0abc：abc=000/001/010/011/100/101
                const unsigned buf = (ins >> 1) & 3;
                addr = kTxb0 + 0x10 * buf + ((ins & 1) ? 6 : 1);  // c=0从TXBnSIDH起，c=1从TXBnD0起
                if (buf == 3) SC_REPORT_WARNING(name(), "LOAD TX BUFFER with undefined address bits abc=11x ignored");
            } else if ((ins & 0xF8) == 0x80) {  // RTS 1000 0nnn：nnn=000被忽略（p.65）
                for (unsigned n = 0; n < 3; ++n)
                    if ((ins >> n) & 1) request_tx(n);
            } else if (ins != kInsRead && ins != kInsWrite && ins != kInsBitMod && ins != kInsReadStat && ins != kInsRxStat) {
                std::ostringstream s;
                s << "undefined SPI instruction 0x" << std::hex << unsigned(ins) << " ignored";
                SC_REPORT_WARNING(name(), s.str().c_str());
            }
            continue;
        }
        if (ins == kInsRead) {
            if (i == 1) addr = d[1];
            else { ext.miso[i] = read_reg(addr); addr = (addr + 1) & 0xFF; }
        } else if (ins == kInsWrite) {
            if (i == 1) addr = d[1];
            else { write_reg(addr, d[i], 0xFF); addr = (addr + 1) & 0xFF; }
        } else if ((ins & 0xF9) == 0x90) {  // READ RX BUFFER：第1字节起就是数据
            ext.miso[i] = read_reg(addr);
            addr = (addr + 1) & 0xFF;
        } else if ((ins & 0xF8) == 0x40) {  // LOAD TX BUFFER：第1字节起就是数据
            if (((ins >> 1) & 3) != 3) write_reg(addr, d[i], 0xFF);
            addr = (addr + 1) & 0xFF;
        } else if (ins == kInsReadStat) {
            ext.miso[i] = status_byte();
        } else if (ins == kInsRxStat) {
            ext.miso[i] = rx_status_byte();
        } else if (ins == kInsBitMod) {  // 地址、掩码、数据
            if (i == 1) addr = d[1];
            else if (i == 3) {
                const uint8_t mask = bit_modifiable(addr) ? d[2] : uint8_t(0xFF);  // 不可位修改的寄存器，掩码强制FFh（p.66）
                write_reg(addr, d[3], mask);
            }
        }
    }
    if (!ignore && rxn >= 0) {  // CS升高：清除所读接收缓冲的RXnIF（p.23、p.65）
        canintf_ &= uint8_t(~(kRx0 << rxn));
        pins_ev_.notify(SC_ZERO_TIME);
    }
    if (ignore) ext.miso.clear();
    return !ignore;
}

// ---- 寄存器 ----
// 滤波器、屏蔽与寄存器读出（表11-1，p.63；各寄存器定义p.18–61）：
//   xEh、xFh是CANSTAT、CANCTRL的镜像；滤波器与屏蔽在非配置模式读0（p.34 Note）；地址≥80h不存在，读0。
uint8_t MCP2515::read_reg(unsigned a) const {
    if (a >= 0x80) return 0;
    if ((a & 0x0F) == 0x0E) return uint8_t(mode_ << 5 | icod() << 1);  // CANSTAT：OPMOD与ICOD（寄存器10-2，p.61）
    if ((a & 0x0F) == 0x0F) return canctrl_;
    switch (a) {
    case kBfpctrl: {  // BnBFS位在中断模式下读0（寄存器4-3，p.29）
        uint8_t v = bfpctrl_ & 0x0F;
        for (unsigned n = 0; n < 2; ++n)
            if (!((bfpctrl_ >> n) & 1)) v |= bfpctrl_ & (0x10 << n);
        return v;
    }
    case kTxrtsctrl: {  // BnRTS：数字输入模式读引脚电平，RTS模式读0（寄存器3-2，p.19）
        uint8_t v = txrtsctrl_ & 7;
        const uint8_t pins = uint8_t(txrts_n.read().to_uint());
        for (unsigned n = 0; n < 3; ++n)
            if (!((txrtsctrl_ >> n) & 1)) v |= (pins & (1 << n)) ? (8 << n) : 0;
        return v;
    }
    case kTec: return uint8_t(tec_);
    case kRec: return uint8_t(rec_);
    case kCnf3: return cnf3_;
    case kCnf2: return cnf2_;
    case kCnf1: return cnf1_;
    case kCaninte: return caninte_;
    case kCanintf: return canintf_;
    case kEflg: return eflg_value();
    default: break;
    }
    if (a < 0x28) {  // 滤波器RXF0–5（00h–1Bh，扣除0Ch–0Dh、1Ch–1Dh）、屏蔽RXM0–1（20h–27h）
        if (!config_mode()) return 0;
        if (a >= 0x20) return mask_[(a >> 2) & 1][a & 3];
        return filt_[((a >> 4) & 1) * 3 + ((a & 0x0F) >> 2)][a & 3];
    }
    if (a >= kTxb0 && a < kRxb0) {  // 发送缓冲：[行0x30/0x40/0x50]+0..0x0D
        const unsigned n = (a >> 4) - 3, off = a & 0x0F;
        if (off == 0) return uint8_t(txb_[n][0] | txf_[n]);  // TXBnCTRL：ABTF MLOA TXERR TXREQ TXP
        return txb_[n][off];
    }
    // 接收缓冲：[行0x60/0x70]
    const unsigned n = (a >> 4) - 6, off = a & 0x0F;
    if (off == 0) {  // RXBnCTRL，寄存器4-1、4-2，p.27–28
        const uint8_t rxm = rxb_[n][0] & 0x60;
        if (n == 0) {  // RXM、RXRTR、BUKT、BUKT的只读副本、FILHIT0
            const unsigned bukt = (rxb_[0][0] >> 2) & 1;
            return uint8_t(rxm | (rxrtr_[0] ? 8 : 0) | bukt << 2 | bukt << 1 | (rxfilhit_[0] & 1));
        }
        return uint8_t(rxm | (rxrtr_[1] ? 8 : 0) | (rxfilhit_[1] & 7));  // RXM、RXRTR、FILHIT[2:0]
    }
    return rxb_[n][off];
}

// 寄存器写（寄存器定义p.18–61）。m是本次实际改变的位掩码：SPI WRITE为FFh，BIT MODIFY为掩码字节。
//   只读位与只读寄存器的写入被忽略；滤波器、屏蔽、CNF1–3、TXRTSCTRL只有配置模式可写（p.59）；
//   接收缓冲内容只读（由器件写入）；CANINTF可被MCU写成任意值，包括置位（p.51）。
void MCP2515::write_reg(unsigned a, uint8_t v, uint8_t m) {
    if (a >= 0x80) return;
    auto merge = [&](uint8_t old, uint8_t wmask) { return uint8_t((old & ~m) | (v & m & wmask)); };
    if ((a & 0x0F) == 0x0F) {  // CANCTRL：写REQOP请求切换模式，ABAT中止全部待发（p.16、p.59–60）
        const uint8_t old = canctrl_;
        canctrl_ = merge(canctrl_, 0xFF);
        abat_ = (canctrl_ & kAbat) != 0;
        if (m & 0xE0) request_mode(canctrl_ >> 5);
        if (abat_ && !(old & kAbat)) abort_pending();
        tx_ev_.notify();
        return;
    }
    if ((a & 0x0F) == 0x0E) return;  // CANSTAT只读
    switch (a) {
    case kBfpctrl: bfpctrl_ = merge(bfpctrl_, 0x3F); pins_ev_.notify(SC_ZERO_TIME); return;
    case kTxrtsctrl: if (config_mode()) txrtsctrl_ = merge(txrtsctrl_, 0x07); return;
    case kTec:
    case kRec: return;  // 只读
    case kCnf3: if (config_mode()) cnf3_ = merge(cnf3_, 0xC7); return;
    case kCnf2: if (config_mode()) cnf2_ = merge(cnf2_, 0xFF); return;
    case kCnf1: if (config_mode()) cnf1_ = merge(cnf1_, 0xFF); return;
    case kCaninte: caninte_ = merge(caninte_, 0xFF); pins_ev_.notify(SC_ZERO_TIME); return;
    case kCanintf: {
        const uint8_t old = canintf_;
        canintf_ = merge(canintf_, 0xFF);
        // MCU置位WAKIF：睡眠中且WAKIE置位时唤醒器件（p.59）
        if (!(old & kWak) && (canintf_ & kWak) && mode_ == kSleep && (caninte_ & kWak)) wake_up();
        pins_ev_.notify(SC_ZERO_TIME);
        return;
    }
    case kEflg: eflg_ = uint8_t((eflg_ & ~(m & 0xC0)) | (v & m & 0xC0)); return;  // 只有RX1OVR、RX0OVR可由MCU清除（p.50）
    default: break;
    }
    if (a < 0x28) {  // 滤波器与屏蔽：只有配置模式可写；SIDL中的未实现位读0（寄存器4-11、4-15）
        if (!config_mode()) return;
        if (a >= 0x20) {
            uint8_t& r = mask_[(a >> 2) & 1][a & 3];
            r = merge(r, (a & 3) == 1 ? 0xE3 : 0xFF);
        } else {
            uint8_t& r = filt_[((a >> 4) & 1) * 3 + ((a & 0x0F) >> 2)][a & 3];
            r = merge(r, (a & 3) == 1 ? 0xEB : 0xFF);
        }
        return;
    }
    if (a >= kTxb0 && a < kRxb0) {  // 发送缓冲
        const unsigned n = (a >> 4) - 3, off = a & 0x0F;
        if (off == 0) {  // TXBnCTRL：只有TXREQ与TXP可写，ABTF/MLOA/TXERR只读（寄存器3-1，p.18）
            if (m & kTxreq) {
                if (v & kTxreq) {
                    request_tx(n);
                } else if (txb_[n][0] & kTxreq) {  // 清TXREQ = 请求中止，不置ABTF；正在发送的帧继续发完，失败才中止（p.16）
                    if (tx_busy_ && tx_buf_ == int(n)) tx_abort_ = true;
                    else txb_[n][0] &= uint8_t(~kTxreq);
                }
            }
            txb_[n][0] = uint8_t((txb_[n][0] & ~(m & 3)) | (v & m & 3));
            tx_ev_.notify();
            return;
        }
        const uint8_t wmask = off == 2 ? 0xEB : off == 5 ? 0x4F : 0xFF;  // TXBnSIDL、TXBnDLC的未实现位（寄存器3-4、3-7）
        txb_[n][off] = merge(txb_[n][off], wmask);
        return;
    }
    // 接收缓冲：只有RXBnCTRL中的RXM与RXB0CTRL的BUKT可写，内容由器件写入（寄存器4-1、4-2、4-4–4-9）
    const unsigned n = (a >> 4) - 6;
    if ((a & 0x0F) == 0) rxb_[n][0] = merge(rxb_[n][0], n == 0 ? 0x64 : 0x60);
}

// READ STATUS（图12-8，p.70）：bit0 RX0IF、1 RX1IF、2 TXB0的TXREQ、3 TX0IF、4 TXB1的TXREQ、5 TX1IF、6 TXB2的TXREQ、7 TX2IF
uint8_t MCP2515::status_byte() const {
    uint8_t v = 0;
    if (canintf_ & kRx0) v |= 0x01;
    if (canintf_ & kRx1) v |= 0x02;
    for (unsigned n = 0; n < 3; ++n) {
        if (txb_[n][0] & kTxreq) v |= uint8_t(0x04 << (2 * n));
        if (canintf_ & (kTx0 << n)) v |= uint8_t(0x08 << (2 * n));
    }
    return v;
}

// RX STATUS（图12-9，p.70）：bit7:6 RXnIF（bit6=RXB0，bit7=RXB1）；bit4:3 报文类型（bit4=扩展，bit3=RTR）；bit2:0 滤波器命中
//   两个缓冲都有报文时报告优先级高的RXB0；RXB1中由RXB0滚转进来的报文（命中RXF0/RXF1）编码为110/111。
uint8_t MCP2515::rx_status_byte() const {
    uint8_t v = uint8_t(((canintf_ & kRx0) ? 0x40 : 0) | ((canintf_ & kRx1) ? 0x80 : 0));
    const int n = (canintf_ & kRx0) ? 0 : (canintf_ & kRx1) ? 1 : -1;
    if (n < 0) return v;
    const bool ext = (rxb_[n][2] & 0x08) != 0;
    const bool rtr = ext ? (rxb_[n][5] & 0x40) != 0 : (rxb_[n][2] & 0x10) != 0;
    unsigned hit = rxfilhit_[n];
    if (n == 1 && hit < 2) hit += 6;
    return uint8_t(v | (ext ? 0x10 : 0) | (rtr ? 0x08 : 0) | hit);
}

// ---- 模式 ----
// 请求工作模式（CANCTRL.REQOP，p.59）：没有帧在发送就立即切换，否则等当前帧发完（tx_finish里再执行）。
// REQOP的无效值（101–111）手册称不应使用，模型忽略。
void MCP2515::request_mode(unsigned req) {
    if (req > 4) return;
    if (tx_busy_) { mode_pending_ = true; return; }
    enter_mode(Mode(req));
}

// 切换到模式m：
//   配置模式与只听模式清错误计数（p.59–60）；睡眠停止内部振荡器，功耗取睡眠电流；
//   退出睡眠只有两种途径（总线唤醒、MCU置WAKIF），那里直接调用wake_up，不经此处；这里从睡眠请求别的模式时同样需要重新起振。
void MCP2515::enter_mode(Mode m) {
    if (m == mode_) return;
    const Mode old = mode_;
    mode_ = m;
    if (old == kSleep) ready_at_ = sc_time_stamp() + ost();  // 睡眠→其他模式：起振定时器重新计时（p.55）
    if (m == kConfig || m == kListen) {
        tec_ = rec_ = 0;
        update_error_flags();
    }
    set_power();
    pins_ev_.notify(SC_ZERO_TIME);
    tx_ev_.notify();
}

// 从睡眠唤醒（p.59）：器件醒来进入只听模式，起振定时器重新计时；引起唤醒的帧与OST期间的帧都被忽略。
void MCP2515::wake_up() {
    mode_ = kListen;
    ready_at_ = sc_time_stamp() + ost();
    tec_ = rec_ = 0;
    set_power();
    pins_ev_.notify(SC_ZERO_TIME);
}

// ---- 复位 ----
// 硬件复位或SPI复位（p.57、p.65）：所有寄存器取复位值（表11-2，p.63），进入配置模式，打断发送，起振定时器重新计时。
// 滤波器与接收缓冲内容手册为“x”，模型取0。
void MCP2515::do_reset() {
    ++epoch_;
    reset_ev_.notify();
    for (auto& f : filt_) std::fill(f, f + 4, 0);
    for (auto& m : mask_) std::fill(m, m + 4, 0);
    for (auto& t : txb_) std::fill(t, t + 14, 0);
    for (auto& r : rxb_) std::fill(r, r + 14, 0);
    std::fill(txf_, txf_ + 3, 0);
    rxfilhit_[0] = rxfilhit_[1] = 0;
    rxrtr_[0] = rxrtr_[1] = false;
    bfpctrl_ = txrtsctrl_ = cnf1_ = cnf2_ = cnf3_ = caninte_ = canintf_ = eflg_ = 0;
    canctrl_ = 0x87;
    tec_ = rec_ = 0;
    err_prev_ = 0;
    mode_ = kConfig;
    mode_pending_ = tx_busy_ = tx_abort_ = abat_ = false;
    tx_buf_ = -1;
    ready_at_ = sc_time_stamp() + ost();
    set_power();
    pins_ev_.notify(SC_ZERO_TIME);
    tx_ev_.notify();
}

// RESET引脚：低电平时复位；释放后OST再保持128个振荡周期（p.55、p.57）
void MCP2515::on_reset() {
    if (!reset_n.read()) do_reset();
    else ready_at_ = sc_time_stamp() + ost();
}

// TXnRTS引脚（p.16）：配置为RTS模式（TXRTSCTRL.BnRTSM=1）的引脚，下降沿请求发送对应缓冲，TXREQ由下降沿锁存。
void MCP2515::on_rts_pins() {
    const uint8_t now = uint8_t(txrts_n.read().to_uint());
    const uint8_t fall = uint8_t(rts_prev_ & ~now);
    rts_prev_ = now;
    for (unsigned n = 0; n < 3; ++n)
        if (((fall >> n) & 1) && ((txrtsctrl_ >> n) & 1)) request_tx(n);
}

// ---- 发送 ----
// 请求发送（p.15）：置TXREQ，清ABTF/MLOA/TXERR；真正开始发送要等总线可用，由引擎判断。
// ABAT=1期间新请求同样被中止（“必须清除ABAT才能继续发送”，p.16）。
void MCP2515::request_tx(unsigned n) {
    if (txb_[n][0] & kTxreq) return;
    txb_[n][0] |= kTxreq;
    txf_[n] = 0;
    if (abat_) { txb_[n][0] &= uint8_t(~kTxreq); txf_[n] = kAbtf; }
    tx_ev_.notify();
}

// ABAT置位（p.16）：中止所有尚未开始发送的待发缓冲并置ABTF；正在发送的帧继续，失败后中止。
void MCP2515::abort_pending() {
    for (unsigned n = 0; n < 3; ++n) {
        if (!(txb_[n][0] & kTxreq)) continue;
        if (tx_busy_ && tx_buf_ == int(n)) { tx_abort_ = true; continue; }
        txb_[n][0] &= uint8_t(~kTxreq);
        txf_[n] = kAbtf;
    }
}

// 选择下一个发送缓冲（p.15）：TXREQ置位的缓冲中，TXP[1:0]最高者先发；优先级相同取编号大者。
int MCP2515::pick_tx() const {
    int best = -1;
    unsigned bp = 0;
    for (unsigned n = 0; n < 3; ++n) {
        if (!(txb_[n][0] & kTxreq)) continue;
        const unsigned p = txb_[n][0] & 3;
        if (best < 0 || p >= bp) { best = int(n); bp = p; }  // >=：同级时编号大的后遍历，取之
    }
    return best;
}

// 只有正常模式向总线发送（p.60）；回环模式在内部发送（p.60）；ABAT置位时不发（p.16）。
bool MCP2515::can_transmit_now() const { return (mode_ == kNormal || mode_ == kLoopback) && !abat_; }

// 把发送缓冲的寄存器组装成帧（p.18–22）：EXIDE(TXBnSIDL[3])选扩展帧，RTR来自TXBnDLC[6]，DLC>8时只发8字节。
MCP2515::CanExtension MCP2515::load_tx_frame(unsigned n) const {
    const uint8_t* b = txb_[n];
    CanExtension f;
    f.extended = (b[2] & 0x08) != 0;
    if (f.extended)
        f.id = uint32_t(b[1]) << 21 | uint32_t(b[2] >> 5) << 18 | uint32_t(b[2] & 3) << 16 | uint32_t(b[3]) << 8 | b[4];
    else
        f.id = uint32_t(b[1]) << 3 | (b[2] >> 5);
    f.rtr = (b[5] & 0x40) != 0;
    f.dlc = b[5] & 0x0F;
    for (unsigned i = 0; i < 8; ++i) f.data[i] = b[6 + i];
    return f;
}

// 发送引擎的等待：时间只在timing_enabled时推进；被复位打断（epoch变化）时interrupted=true
void MCP2515::tx_wait(sc_time t, unsigned epoch, bool& interrupted) {
    if (timing_enabled_ && t > SC_ZERO_TIME) wait(t, reset_ev_);
    interrupted = epoch != epoch_;
}

// 发送引擎（p.15–17，图3-1）：
//   有TXREQ且允许发送时，先比较优先级选缓冲，发送整帧：等帧时间（含填充位的帧位数×位时间）后，
//   正常模式经can_tx发出并读ack，回环模式把帧送入自己的接收路径、忽略ACK（p.60）。
//   成功：清TXREQ，置TXnIF；失败（无应答）：置TXERR、MERRF，TXREQ保持，按错误帧加帧间隔后重发；
//   单次发送模式（OSM）或已被中止时不重发（tx_finish）。
//   之后等帧间隔（intermission 3位，p.8）；功能运行中应答错误后不能靠时间推进重试，改为等tx_ev_（有新请求、新接收或模式变化）。
void MCP2515::tx_thread() {
    while (true) {
        const int b = pick_tx();
        if (b < 0 || !can_transmit_now()) { wait(tx_ev_); continue; }
        if (sc_time_stamp() < ready_at_) { wait(ready_at_ - sc_time_stamp(), tx_ev_); continue; }  // OST未结束
        const unsigned ep = epoch_;
        tx_busy_ = true;
        tx_buf_ = b;
        tx_abort_ = false;
        CanExtension f = load_tx_frame(unsigned(b));
        bool intr = false;
        tx_wait(bit_time() * double(frame_bits(f)), ep, intr);
        if (intr) continue;  // 被复位打断：do_reset已清掉发送状态
        bool ok;
        if (mode_ == kLoopback) {
            rx_deliver(f);
            ok = true;
        } else {
            tlm_generic_payload t;
            sc_time delay = SC_ZERO_TIME;
            t.set_command(TLM_WRITE_COMMAND);
            t.set_address(0);
            t.set_data_ptr(nullptr);
            t.set_data_length(0);
            t.set_response_status(TLM_INCOMPLETE_RESPONSE);
            f.ack = false;
            t.set_extension(&f);
            can_tx->b_transport(t, delay);
            t.clear_extension(&f);  // 扩展在栈上，载荷析构前必须摘下
            ok = f.ack;
        }
        tx_finish(unsigned(b), ok);
        if (mode_pending_) { mode_pending_ = false; request_mode(canctrl_ >> 5); }
        // 帧间隔；失败重发时先走错误帧（6位错误标志+8位界定符），错误被动再加8位挂起（p.8、p.47）
        unsigned gap = ifs_bits_;
        if (!ok) gap += 14 + (tec_ >= kPassiveLimit ? 8 : 0);
        if (!ok && !timing_enabled_ && (txb_[unsigned(b)][0] & kTxreq)) { wait(tx_ev_); continue; }
        tx_wait(bit_time() * double(gap), ep, intr);
    }
}

// 一帧发送结束（p.15–16、p.47）：
//   成功：清TXREQ，置TXnIF（缓冲空，可装新帧），TEC减1。
//   失败（无应答，p.47）：置TXERR与MERRF；TEC加8，但错误被动后（TEC≥128）应答错误不再增加（CAN规范，模型假设），
//         因此单个节点孤立在总线上时TEC停在128，不会进入总线关闭；
//         单次发送模式或已被中止时清TXREQ、置ABTF（p.16注2），否则保持TXREQ等待重发。
void MCP2515::tx_finish(unsigned n, bool ok) {
    tx_busy_ = false;
    tx_buf_ = -1;
    const bool aborted = tx_abort_;
    tx_abort_ = false;
    if (ok) {
        txb_[n][0] &= uint8_t(~kTxreq);
        set_flag(uint8_t(kTx0 << n));
        if (tec_ > 0) --tec_;
        update_error_flags();
        return;
    }
    txf_[n] |= kTxerr;
    set_flag(kMerr);
    if (tec_ < kPassiveLimit) tec_ += 8;
    update_error_flags();
    if ((canctrl_ & kOsm) || abat_ || aborted) {
        txb_[n][0] &= uint8_t(~kTxreq);
        if ((canctrl_ & kOsm) || abat_) txf_[n] |= kAbtf;
    }
}

// ---- 接收 ----
// can_rx入口：对端发来的一帧，在其EOF结束时到达（p.51：接收中断在EOF之后立即激活）。
//   OST期间或复位中不处理；正常模式应答（对任何无错误的帧，不论是否通过滤波，p.7）并进入验收滤波；
//   只听模式不应答、不发送，接收所有帧（p.59）；睡眠模式下总线活动在WAKIE置位时置WAKIF并唤醒，引起唤醒的帧被忽略（p.59）；
//   回环与配置模式忽略总线上的帧。
void MCP2515::can_rx_transport(tlm_generic_payload& trans, sc_time&) {
    CanExtension& f = *trans.get_extension<CanExtension>();
    trans.set_response_status(TLM_OK_RESPONSE);
    if (!reset_n.read() || sc_time_stamp() < ready_at_) return;
    switch (mode_) {
    case kNormal: f.ack = true; rx_deliver(f); break;
    case kListen: rx_deliver(f); break;
    case kSleep:
        if (caninte_ & kWak) { set_flag(kWak); wake_up(); }
        break;
    default: break;
    }
    tx_ev_.notify();  // 功能运行中，新的总线活动是应答错误后重试的条件
}

// 屏蔽与滤波器比较（表4-2，p.33）：屏蔽位为0的位恒接受；屏蔽位为1时报文位必须等于滤波器位。
//   滤波器的EXIDE位决定它只用于扩展帧还是标准帧（寄存器4-11，p.35；RXM=00时，p.23）。
//   扩展帧：比较29位。标准帧：比较11位标识符，标准数据帧另把滤波器与屏蔽的EID15:0用于前两个数据字节（p.33，图4-4）；
//   数据不足两字节的帧，缺的字节按0比较，标准远程帧没有数据场，不做数据比较（手册未规定，模型假设）。
bool MCP2515::filter_match(const CanExtension& f, unsigned filt, unsigned mask, int& hit) const {
    const uint8_t* F = filt_[filt];
    const uint8_t* M = mask_[mask];
    if (((F[1] & 0x08) != 0) != f.extended) return false;
    if (f.extended) {
        const uint32_t fid = uint32_t(F[0]) << 21 | uint32_t(F[1] >> 5) << 18 | uint32_t(F[1] & 3) << 16 | uint32_t(F[2]) << 8 | F[3];
        const uint32_t mid = uint32_t(M[0]) << 21 | uint32_t(M[1] >> 5) << 18 | uint32_t(M[1] & 3) << 16 | uint32_t(M[2]) << 8 | M[3];
        if (((f.id ^ fid) & mid & 0x1FFFFFFF) != 0) return false;
    } else {
        const uint32_t fid = uint32_t(F[0]) << 3 | (F[1] >> 5), mid = uint32_t(M[0]) << 3 | (M[1] >> 5);
        if (((f.id ^ fid) & mid & 0x7FF) != 0) return false;
        if (!f.rtr) {
            const uint8_t d0 = f.dlc > 0 ? f.data[0] : 0, d1 = f.dlc > 1 ? f.data[1] : 0;
            if ((((d0 ^ F[2]) & M[2]) | ((d1 ^ F[3]) & M[3])) != 0) return false;
        }
    }
    hit = int(filt);
    return true;
}

// 一帧进入接收路径（p.23–26，图4-3）：
//   先套用RXB0的屏蔽与RXF0/1，再RXB1的屏蔽与RXF2–5；只有一个滤波器命中，按编号从小到大找第一个（p.34）。
//   RXM=11（或只听模式）的缓冲接收所有报文（p.23）。
//   命中RXB0：RX0IF=0则存入RXB0；否则BUKT=1时滚转到RXB1（RX1IF=0则存入，FILHIT为0/1，否则RX1OVR），BUKT=0则RX0OVR。
//   命中RXB1：RX1IF=0则存入，否则RX1OVR。溢出时新报文丢弃，置EFLG溢出位与ERRIF（p.52）。
//   存入时整个缓冲被覆盖，置RXnIF，REC减1。
void MCP2515::rx_deliver(const CanExtension& f) {
    const bool all = mode_ == kListen;
    int hit0 = 0, hit1 = 0;
    bool acc0 = all || ((rxb_[0][0] >> 5) & 3) == 3;
    bool acc1 = all || ((rxb_[1][0] >> 5) & 3) == 3;
    for (unsigned i = 0; !acc0 && i < 2; ++i) acc0 = filter_match(f, i, 0, hit0);
    for (unsigned i = 2; !acc1 && i < 6; ++i) acc1 = filter_match(f, i, 1, hit1);
    auto store = [&](unsigned n, int hit) {
        uint8_t* b = rxb_[n];
        if (f.extended) {
            b[1] = uint8_t(f.id >> 21);
            b[2] = uint8_t(((f.id >> 18) & 7) << 5 | 0x10 | 0x08 | ((f.id >> 16) & 3));  // SRR隐性（模型假设）、IDE=1
            b[3] = uint8_t(f.id >> 8);
            b[4] = uint8_t(f.id);
            b[5] = uint8_t((f.rtr ? 0x40 : 0) | (f.dlc & 0x0F));
        } else {
            b[1] = uint8_t(f.id >> 3);
            b[2] = uint8_t((f.id & 7) << 5 | (f.rtr ? 0x10 : 0));  // SRR=RTR，IDE=0
            b[3] = b[4] = 0;
            b[5] = uint8_t(f.dlc & 0x0F);
        }
        for (unsigned i = 0; i < 8; ++i) b[6 + i] = (!f.rtr && i < f.dlc) ? f.data[i] : 0;
        rxrtr_[n] = f.rtr;
        rxfilhit_[n] = uint8_t(hit);
        set_flag(uint8_t(kRx0 << n));
        if (rec_ > 0) --rec_;
        update_error_flags();
    };
    auto overflow = [&](unsigned n) {
        eflg_ |= uint8_t(n ? 0x80 : 0x40);  // RX1OVR、RX0OVR（寄存器6-3，p.50）
        set_flag(kErr);
    };
    if (acc0) {
        if (!(canintf_ & kRx0)) store(0, hit0);
        else if (rxb_[0][0] & 0x04) {  // BUKT：滚转
            if (!(canintf_ & kRx1)) store(1, hit0);
            else overflow(1);
        } else overflow(0);
    } else if (acc1) {
        if (!(canintf_ & kRx1)) store(1, hit1);
        else overflow(1);
    }
}

// ---- 中断、错误与引脚 ----
// 置CANINTF位并刷新引脚。标志总是置位，INT是否有效由CANINTE决定（p.51–52）。
void MCP2515::set_flag(uint8_t bits) {
    canintf_ |= bits;
    pins_ev_.notify(SC_ZERO_TIME);
}

// EFLG由错误计数器算出的位（寄存器6-3，p.50）：EWARN（TEC或REC≥96）、RXWAR、TXWAR、RXEP、TXEP（≥128）。
// TXBO（总线关闭）不建模，恒为0。
uint8_t MCP2515::eflg_value() const {
    const bool tw = tec_ >= kWarnLimit, rw = rec_ >= kWarnLimit;
    const uint8_t v = uint8_t((tw || rw ? 0x01 : 0) | (rw ? 0x02 : 0) | (tw ? 0x04 : 0) | (rec_ >= kPassiveLimit ? 0x08 : 0) |
                              (tec_ >= kPassiveLimit ? 0x10 : 0));
    return uint8_t(v | (eflg_ & 0xC0));
}

// 错误状态改变（警告或被动位变化）时置ERRIF（p.52）
void MCP2515::update_error_flags() {
    const uint8_t cur = eflg_value() & 0x3F;
    if (cur != err_prev_) {
        err_prev_ = cur;
        set_flag(kErr);
    }
}

// ICOD[2:0]（表7-1，p.51）：只反映已使能的中断，编号越小优先级越高：
//   001 错误、010 唤醒、011 TXB0、100 TXB1、101 TXB2、110 RXB0、111 RXB1；000 无。
//   MERRF按错误中断处理（手册表7-1只列ERRIF，MERRF的编码未说明，模型假设）。
unsigned MCP2515::icod() const {
    const uint8_t p = canintf_ & caninte_;
    if (p & (kErr | kMerr)) return 1;
    if (p & kWak) return 2;
    if (p & kTx0) return 3;
    if (p & kTx1) return 4;
    if (p & kTx2) return 5;
    if (p & kRx0) return 6;
    if (p & kRx1) return 7;
    return 0;
}

// 驱动INT与RXnBF（p.24–25，表4-1，p.51）：
//   INT：有任一已使能的中断标志时为低；
//   RXnBF：BnBFE=0时高阻；BnBFE=1且BnBFM=1时为接收缓冲满中断脚，RXnIF置位则为低；BnBFE=1且BnBFM=0时为数字输出，取BnBFS。
void MCP2515::drive_pins() {
    int_n.write((canintf_ & caninte_) == 0);
    unsigned out = 0, oe = 0;
    for (unsigned n = 0; n < 2; ++n) {
        if (!((bfpctrl_ >> (2 + n)) & 1)) continue;
        oe |= 1u << n;
        const bool level = ((bfpctrl_ >> n) & 1) ? !(canintf_ & (kRx0 << n)) : ((bfpctrl_ >> (4 + n)) & 1) != 0;
        if (level) out |= 1u << n;
    }
    rxbf_n.write(out);
    rxbf_oe.write(oe);
}

// ---- 功耗 ----
// 睡眠取IDDS典型值，其余状态取IDD典型值（首页，p.1）；先account()按旧功率结算到当前时刻，再算新功率。
void MCP2515::set_power() {
    account();
    power_now_mw_ = vdd_ * (mode_ == kSleep ? idd_sleep_ua_ : idd_active_ua_) * 1e-3;  // V×uA×1e-3 = mW
}

// 能耗积分：从上次结算时刻到现在，按当前功率累加。mW×s×1e6 = nJ。
void MCP2515::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += power_now_mw_ * (now - power_since_).to_seconds() * 1e6;
    power_since_ = now;
}

// 读累计能耗前先结算到当前时刻，保证读到的是最新值
double MCP2515::energy_nj() {
    account();
    return energy_nj_;
}
