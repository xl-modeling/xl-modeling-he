#include "../../../../protocols/i2c.h"
// SN65DSI83 MIPI DSI 到单路 FlatLink LVDS 桥 —— 实现
//
// 结构：
//   DSI侧    dsi_transport 等包时间 → handle_packet（ECC、CRC、同步事件、像素包）
//            同步事件 line_start 关闭上一行并开始新行；像素包 add_pixels 挂到当前行。
//   LVDS侧   close_line 把一行按像素时钟展开成符号放入 out_q_；lvds_thread 在行末调用 lvds。
//   I2C侧    i2c_transport → write_csr / reg，CSR副作用（SOFT_RESET、PLL_EN、W1C）在 write_csr。
//   时钟     PLL_EN置位时按CSR算像素时钟并开始锁定计时；锁定前或失锁后视频通路不运行。
//   功耗     EN／ULPS变化时set_power()重算当前功率，account()对时间积分得到能耗。
// 手册页码均指TI SLLSEC1I（doc/SN65DSI83.pdf）的印刷页码。
#include "sn65dsi83.h"

#include <algorithm>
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

// CSR地址（Table 7-4..7-9，p.24–29）
enum : uint8_t {
    kSoftReset = 0x09, kLvdsPll = 0x0A, kClkDiv = 0x0B, kPllEn = 0x0D, kDsiCfg = 0x10, kDsiClkRange = 0x12,
    kLvdsFmt = 0x18, kLvdsDrv = 0x19, kLvdsPin = 0x1A, kLineLenL = 0x20, kLineLenH = 0x21, kSyncDlyL = 0x28,
    kSyncDlyH = 0x29, kHswL = 0x2C, kHswH = 0x2D, kVswL = 0x30, kVswH = 0x31, kTestPat = 0x3C,
    kIrqEn = 0xE0, kIrqMask = 0xE1, kIrqStat = 0xE5
};
// IRQ状态位（Table 7-9，p.29）
enum : uint8_t {
    kStSynch = 0x80, kStCrc = 0x40, kStUncEcc = 0x20, kStCorEcc = 0x10, kStLlp = 0x08, kStPllUnlock = 0x01
};

// 有定义的CSR：地址、复位值、I2C可写位（p.24–29）。未列出的地址读0、写忽略。
// 0x00–0x08的ID、0x09（W/O，自清零）和0xE5（W1C）在read/write里单独处理，不在此表。
struct CsrDef { uint8_t addr, reset, wmask; };
const CsrDef kCsr[] = {
    {0x0A, 0x0A, 0x0F},  // LVDS_CLK_RANGE=101、HS_CLK_SRC=0（bit7状态位只读）
    {0x0B, 0x00, 0xFF},  // DSI_CLK_DIVIDER、REFCLK_MULTIPLIER
    {0x0D, 0x00, 0x01},  // PLL_EN
    {0x10, 0x38, 0xFF},  // 6:5=01保留，CHA_DSI_LANES=11（1条通道）
    {0x11, 0x00, 0xFF},  // 均衡，不建模
    {0x12, 0x00, 0xFF},  // CHA_DSI_CLK_RANGE
    {0x18, 0x70, 0xFF},  // HS、VS为负极性，bit4保留为1
    {0x19, 0x00 | 0x04, 0xFF},  // CHA_LVDS_VOD_SWING=01，电气不建模
    {0x1A, 0x02, 0xFF},  // CHA_LVDS_TERM=1，bit5 CHA_REVERSE_LVDS=0
    {0x1B, 0x00, 0xFF},  // CHA_LVDS_CM_ADJUST，不建模
    {0x20, 0x00, 0xFF}, {0x21, 0x00, 0x0F},  // CHA_ACTIVE_LINE_LENGTH 12位
    {0x24, 0x00, 0xFF}, {0x25, 0x00, 0x0F},  // CHA_VERTICAL_DISPLAY_SIZE，仅测试图样
    {0x28, 0x00, 0xFF}, {0x29, 0x00, 0x0F},  // CHA_SYNC_DELAY 12位
    {0x2C, 0x00, 0xFF}, {0x2D, 0x00, 0x03},  // CHA_HSYNC_PULSE_WIDTH 10位
    {0x30, 0x00, 0xFF}, {0x31, 0x00, 0x03},  // CHA_VSYNC_PULSE_WIDTH 10位
    {0x34, 0x00, 0xFF}, {0x36, 0x00, 0xFF}, {0x38, 0x00, 0xFF}, {0x3A, 0x00, 0xFF},  // 后肩、前肩，仅测试图样
    {0x3C, 0x00, 0x10},  // CHA_TEST_PATTERN
    {0xE0, 0x00, 0x01},  // IRQ_EN
    {0xE1, 0x00, 0xFD},  // 各错误使能
    {0xE5, 0x01, 0x00},  // 状态，PLL_UNLOCK复位为1；只能W1C
};
// 0x00..0x08 ID（Table 7-4，p.24）：地址0x08..0x00 = {0x01,0x20,0x20,0x20,0x44,0x53,0x49,0x38,0x35}
const uint8_t kId[9] = {0x35, 0x38, 0x49, 0x53, 0x44, 0x20, 0x20, 0x20, 0x01};

// DSI包头ECC：手册只给出包头里有ECC字段（图7-9..7-11，p.20–21），生成式取自MIPI DSI规范（手册之外的依据，测试用公开包头向量核对）。
// P0..P5各覆盖的包头位，D0..D7=DI，D8..D15=WC_L，D16..D23=WC_H
const unsigned kP0[] = {0, 1, 2, 4, 5, 7, 10, 11, 13, 16, 20, 21, 22, 23};
const unsigned kP1[] = {0, 1, 3, 4, 6, 8, 10, 12, 14, 17, 20, 21, 22, 23};
const unsigned kP2[] = {0, 2, 3, 5, 6, 9, 11, 12, 15, 18, 20, 21, 22};
const unsigned kP3[] = {1, 2, 3, 7, 8, 9, 13, 14, 15, 19, 20, 21, 23};
const unsigned kP4[] = {4, 5, 6, 7, 8, 9, 16, 17, 18, 19, 20, 22, 23};
const unsigned kP5[] = {10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 21, 22, 23};

struct EccTable {
    uint32_t mask[6] = {};  // 第p个校验位覆盖的包头位掩码
    uint8_t col[24] = {};   // 包头位i出错时的校验子
    EccTable() {
        for (unsigned b : kP0) mask[0] |= 1u << b;
        for (unsigned b : kP1) mask[1] |= 1u << b;
        for (unsigned b : kP2) mask[2] |= 1u << b;
        for (unsigned b : kP3) mask[3] |= 1u << b;
        for (unsigned b : kP4) mask[4] |= 1u << b;
        for (unsigned b : kP5) mask[5] |= 1u << b;
        for (unsigned i = 0; i < 24; ++i)
            for (unsigned p = 0; p < 6; ++p) col[i] |= uint8_t(((mask[p] >> i) & 1u) << p);
    }
};
const EccTable& ecc_table() {
    static const EccTable t;
    return t;
}

unsigned parity32(uint32_t v) {
    v ^= v >> 16; v ^= v >> 8; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1;
    return v & 1u;
}

// 从字节流取bit位置pos起的n位，低位先行（18bpp紧凑格式，图7-10，p.20）
unsigned stream_bits(const uint8_t* p, unsigned pos, unsigned n) {
    unsigned v = 0;
    for (unsigned i = 0; i < n; ++i) v |= unsigned((p[(pos + i) >> 3] >> ((pos + i) & 7)) & 1u) << i;
    return v;
}

// 按手册图7-4..7-7的位置表生成A_Y0..A_Y2、A_Y3的7位符号（bit0＝第1个串行位置）
// 18bpp、24bpp→18bpp转换与格式1共用同一张表（18bpp的6位分量即8位分量的高6位），仅A_Y3不同（图7-4、7-7）
void lane_symbols(unsigned r, unsigned g, unsigned b, unsigned de, unsigned vs, unsigned hs, bool mode24, bool fmt1,
                  uint8_t s[4]) {
    auto B = [](unsigned v, unsigned n) { return (v >> n) & 1u; };
    auto P = [](unsigned a, unsigned b1, unsigned c, unsigned d, unsigned e, unsigned f, unsigned g1) {
        return uint8_t(a | b1 << 1 | c << 2 | d << 3 | e << 4 | f << 5 | g1 << 6);
    };
    if (!mode24 || fmt1) {  // 格式1：高6位在A_Y0..A_Y2，低2位在A_Y3（图7-6）；18bpp时A_Y3禁用（图7-4、7-7）
        s[0] = P(B(g, 2), B(r, 7), B(r, 6), B(r, 5), B(r, 4), B(r, 3), B(r, 2));
        s[1] = P(B(b, 3), B(b, 2), B(g, 7), B(g, 6), B(g, 5), B(g, 4), B(g, 3));
        s[2] = P(de, vs, hs, B(b, 7), B(b, 6), B(b, 5), B(b, 4));
        s[3] = mode24 ? P(0, B(b, 1), B(b, 0), B(g, 1), B(g, 0), B(r, 1), B(r, 0)) : uint8_t(0);
    } else {  // 格式2：低6位在A_Y0..A_Y2，高2位在A_Y3（图7-5）
        s[0] = P(B(g, 0), B(r, 5), B(r, 4), B(r, 3), B(r, 2), B(r, 1), B(r, 0));
        s[1] = P(B(b, 1), B(b, 0), B(g, 5), B(g, 4), B(g, 3), B(g, 2), B(g, 1));
        s[2] = P(de, vs, hs, B(b, 5), B(b, 4), B(b, 3), B(b, 2));
        s[3] = P(0, B(b, 7), B(b, 6), B(g, 7), B(g, 6), B(r, 7), B(r, 6));
    }
}
}  // namespace

// 构造：读json → 注册TLM回调 → 注册进程
//   on_en不加dont_initialize，仿真开始时执行一次，取EN的初值；
//   lock_ev_/irq_ev_只由事件触发；drive_irq仿真开始时执行一次，把IRQ初值写为0。
SN65DSI83::SN65DSI83(sc_module_name name, const std::string& config_file)
    : sc_module(name), dsi("dsi"), lvds("lvds"), i2c("i2c"), en("en"), irq("irq") {
    load_config(config_file);
    dsi.register_b_transport(this, &SN65DSI83::dsi_transport);
    i2c.register_b_transport(this, &SN65DSI83::i2c_transport);
    SC_THREAD(lvds_thread);
    SC_METHOD(on_en);
    sensitive << en;
    SC_METHOD(on_lock);
    sensitive << lock_ev_;
    dont_initialize();
    SC_METHOD(drive_irq);
    sensitive << irq_ev_;
    reset_csr();
}

// 读json：基本信息直接取值，功能配置与性能参数经param()检查范围
// timing_enabled为false时，器件延迟置0，account()也不积分能耗
void SN65DSI83::load_config(const std::string& config_file) {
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
    addr_pin_ = unsigned(param<int>(cfg, "i2c_address_pin"));
    dsi_clk_hz_ = param<double>(cfg, "dsi_clock_frequency");
    refclk_hz_ = param<double>(cfg, "refclk_frequency");
    i2c_hz_ = param<double>(cfg, "i2c_clock");
    max_line_clocks_ = unsigned(param<int>(cfg, "max_line_clocks"));
    // 性能参数：时间
    t_pll_ = timing_enabled_ ? sc_time(param<double>(cfg, "pll_lock_time"), SC_MS) : SC_ZERO_TIME;
    t_enable_ = timing_enabled_ ? sc_time(param<double>(cfg, "enable_time"), SC_MS) : SC_ZERO_TIME;
    t_reset_min_ = sc_time(param<double>(cfg, "reset_time"), SC_MS);
    pipe_clocks_ = timing_enabled_ ? unsigned(param<int>(cfg, "pipeline_delay")) : 0u;
    sync_delay_min_ = unsigned(param<int>(cfg, "sync_delay_min"));
    // 性能参数：供电与电流
    vcc_ = param<double>(cfg, "supply_voltage");
    icc_active_ma_ = param<double>(cfg, "supply_current_active");
    icc_ulps_ma_ = param<double>(cfg, "supply_current_ulps");
    icc_rst_ma_ = param<double>(cfg, "supply_current_shutdown");
}

// ---- 外部可读信息 ----
// 构造时已从json缓存，这里直接返回，不再重复读文件
std::string SN65DSI83::get_name() const { return name_; }
double SN65DSI83::get_version() const { return version_; }
double SN65DSI83::get_latency() const { return latency_ns_; }
double SN65DSI83::get_power() const { return power_mw_; }
double SN65DSI83::get_area() const { return area_mm2_; }

// ---- DSI包辅助函数 ----
// 包头ECC：24位包头 → 6位校验（高2位为0）。已对照公开向量：VSS 01 00 00→0x07，HSS→0x12，DCS 05 29 00→0x1C
uint8_t SN65DSI83::dsi_ecc(uint32_t header24) {
    const EccTable& t = ecc_table();
    unsigned e = 0;
    for (unsigned p = 0; p < 6; ++p) e |= parity32(header24 & t.mask[p]) << p;
    return uint8_t(e);
}

// 校验子 → 出错的包头位；ECC单比特纠错（DSI规范），手册p.29 CHA_COR_ECC_ERR对应此情形
int SN65DSI83::dsi_ecc_error_bit(uint8_t syndrome) {
    const EccTable& t = ecc_table();
    for (unsigned i = 0; i < 24; ++i)
        if (t.col[i] == syndrome) return int(i);
    return -1;
}

// 长包负载CRC-16：多项式x^16+x^12+x^5+1，初值0xFFFF，低位先行，无末尾取反（CRC-16/MCRF4XX，"123456789"→0x6F91）
uint16_t SN65DSI83::dsi_crc(const uint8_t* p, unsigned n) {
    uint16_t c = 0xFFFF;
    for (unsigned i = 0; i < n; ++i) {
        c = uint16_t(c ^ p[i]);
        for (unsigned k = 0; k < 8; ++k) c = (c & 1u) ? uint16_t((c >> 1) ^ 0x8408) : uint16_t(c >> 1);
    }
    return c;
}

// ---- CSR ----
// CSR当前值（p.24–29）：0x00–0x08为ID；0x09为W/O，读回0（p.24）；0x0A.7为PLL状态；其余取存储值。
// PLL状态位：表7-5称PLL_EN_STAT，7.3.2节称PLL_LOCK，二者矛盾。模型取“锁定后为1”，这样先轮询再等待与直接等3 ms两种软件都能工作。
uint8_t SN65DSI83::reg(unsigned a) const {
    if (a <= 8) return kId[a];
    if (a == kSoftReset) return 0;
    if (a == kLvdsPll) return uint8_t(csr_[a] | (locked_ ? 0x80 : 0x00));
    return csr_[a & 0xFF];
}

// 复位值（EN低或上电）：全部CSR取表中的复位值，ID由reg()给出；PLL、ULPS和视频通路状态清零；计数器保留
void SN65DSI83::reset_csr() {
    for (unsigned a = 0; a < 256; ++a) { csr_[a] = 0; csr_wmask_[a] = 0; }
    for (const CsrDef& d : kCsr) { csr_[d.addr] = d.reset; csr_wmask_[d.addr] = d.wmask; }
    ptr_ = 0;
    ulps_ = false;
    pll_en_ = false;
    pll_ok_ = false;
    locked_ = false;
    reset_done_ = false;
    lock_ev_.cancel();
    discard_pipeline();
    vs_left_ = 0;
    line_idx_ = 0;
    irq_ev_.notify(SC_ZERO_TIME);
}

// 写一个CSR：只读地址和未定义地址忽略；W1C位清零；有副作用的寄存器在此触发动作。
void SN65DSI83::write_csr(uint8_t a, uint8_t v) {
    if (a == kSoftReset) {  // W/O，自清零，p.24
        if (v & 1u) soft_reset();
        return;
    }
    if (a == kIrqStat) {  // R/W1C，写1清零，p.29
        csr_[a] = uint8_t(csr_[a] & ~(v & 0xFD));
        irq_ev_.notify(SC_ZERO_TIME);
        return;
    }
    if (csr_wmask_[a] == 0) return;  // ID、状态位和未定义地址
    if ((a == kLvdsPll || a == kClkDiv) && pll_en_)
        SC_REPORT_WARNING("sn65dsi83/pll_csr", "CSR 0x0A/0x0B written while PLL_EN=1; PLL must be disabled first (p.25), value stored but the running clock is unchanged");
    csr_[a] = uint8_t((csr_[a] & ~csr_wmask_[a]) | (v & csr_wmask_[a]));
    if (a == kPllEn) {  // PLL_EN边沿，p.25
        const bool want = csr_[a] & 1u;
        if (want && !pll_en_) { pll_en_ = true; pll_start(); }
        else if (!want && pll_en_) { pll_en_ = false; pll_stop(); }
    } else if (a == kTestPat && (v & 0x10)) {
        SC_REPORT_WARNING("sn65dsi83/test_pattern", "CHA_TEST_PATTERN not modelled: DSI input ignored and no LVDS output while set (p.14, p.28)");
    } else if (a == kIrqEn || a == kIrqMask) {
        irq_ev_.notify(SC_ZERO_TIME);
    }
}

// SOFT_RESET（p.24、p.16 Init seq 7）：器件回到默认状态但保留CSR，视频通路清空。
// 手册要求在更新CSR后、PLL锁定后执行；模型把它当作视频通路的启动条件（reset_done_），
// PLL_EN清零、ULPS进入和EN低使之失效。同步延迟小于最小值32时警告（p.27）。
void SN65DSI83::soft_reset() {
    const unsigned sd = csr_[kSyncDlyL] | unsigned(csr_[kSyncDlyH] & 0x0F) << 8;
    if (sd < sync_delay_min_)
        SC_REPORT_WARNING("sn65dsi83/sync_delay", "CHA_SYNC_DELAY below 32 pixel clocks, datasheet requires at least 32 (p.27)");
    discard_pipeline();
    vs_left_ = 0;
    line_idx_ = 0;
    reset_done_ = !ulps_;
}

// 视频通路运行条件（p.15–16 初始化序列，p.24 SOFT_RESET，p.14 测试图样）
bool SN65DSI83::running() const {
    return en_ && locked_ && reset_done_ && !ulps_ && !(csr_[kTestPat] & 0x10);
}

// CHA_DSI_LANES（0x10.4:3）：00＝4条，01＝3条，10＝2条，11＝1条（p.25）
unsigned SN65DSI83::dsi_lanes() const { return 4u - ((csr_[kDsiCfg] >> 3) & 3u); }

// DSI包接收时间：字节在各通道上轮流分布（图7-8，p.19），每条通道每字节8位，DDR所以每个时钟2位
sc_time SN65DSI83::packet_time(unsigned bytes) const {
    const unsigned lanes = dsi_lanes();
    const unsigned per_lane = (bytes + lanes - 1) / lanes;
    return sc_time(per_lane * 4.0 / dsi_clk_hz_, SC_SEC);
}

// ---- PLL与时钟 ----
// 按CSR求LVDS像素时钟并检查（p.14 7.3.1、p.24 Table 7-5）：
//   HS_CLK_SRC=1：DSI HS时钟 ÷ (DSI_CLK_DIVIDER+1)，分频值0..24有效，且CHA_DSI_CLK_RANGE须等于DSI时钟所在5 MHz档；
//   HS_CLK_SRC=0：REFCLK × (REFCLK_MULTIPLIER+1)；
//   结果须落在LVDS_CLK_RANGE指示的档内。手册说范围设错“PLL不能正确工作”，模型取为永不锁定（模型假设）。
bool SN65DSI83::pll_config(double& f_hz) const {
    const unsigned rng = (csr_[kLvdsPll] >> 1) & 7u;
    const bool src_dsi = csr_[kLvdsPll] & 1u;
    const unsigned div = csr_[kClkDiv] >> 3, mul = csr_[kClkDiv] & 3u;
    if (src_dsi) {
        if (div > 24) return false;  // 25..31保留
        const unsigned code = 8u + unsigned((dsi_clk_hz_ - 40e6) / 5e6 + 1e-6);  // 0x08＝40–45 MHz，…，0x64＝500 MHz
        if (csr_[kDsiClkRange] != code) return false;
        f_hz = dsi_clk_hz_ / (div + 1);
    } else {
        f_hz = refclk_hz_ * (mul + 1);
    }
    static const double lo[6] = {25e6, 37.5e6, 62.5e6, 87.5e6, 112.5e6, 137.5e6};
    static const double hi[6] = {37.5e6, 62.5e6, 87.5e6, 112.5e6, 137.5e6, 154e6};
    if (rng > 5) return false;  // 110、111保留
    return f_hz >= lo[rng] && (rng == 5 ? f_hz <= hi[rng] : f_hz < hi[rng]);
}

// PLL_EN上升沿：锁存时钟周期，配置合法则开始锁定计时（p.14：改完设置后再使能）
void SN65DSI83::pll_start() {
    double f = 0;
    pll_ok_ = pll_config(f);
    if (!pll_ok_) return;
    t_pix_ = sc_time(1e12 / f, SC_PS);
    if (ulps_) return;  // ULPS退出后再锁定
    if (t_pll_ == SC_ZERO_TIME) locked_ = true;
    else lock_ev_.notify(t_pll_);
}

// PLL_EN下降沿：失锁；SOFT_RESET须在重新使能并锁定后再执行（p.30 8.1.1）
void SN65DSI83::pll_stop() {
    drop_lock();
    reset_done_ = false;
}

// 失锁公共处理：锁定→失锁时置PLL_UNLOCK状态（p.29），取消锁定计时，视频通路清空
void SN65DSI83::drop_lock() {
    lock_ev_.cancel();
    if (locked_) {
        locked_ = false;
        set_irq_status(kStPllUnlock);
    }
    discard_pipeline();
}

// 锁定计时到期：PLL仍使能、配置合法且不在ULPS
void SN65DSI83::on_lock() {
    if (en_ && pll_en_ && pll_ok_ && !ulps_) locked_ = true;
}

// ---- EN与IRQ ----
// EN（p.15 7.4.1）：低＝关断，输入被忽略，输出高阻，CSR回复位值；高＝I2C可用。
// 仿真开始时的第一次调用只取初值，不算下降沿。EN低电平短于treset（10 ms）时警告（p.10、p.15）。
void SN65DSI83::on_en() {
    account();
    const bool e = en.read();
    if (e == en_ && !first_en_) { set_power(); return; }
    const bool first = first_en_;
    first_en_ = false;
    en_ = e;
    if (!e) {
        reset_csr();
        if (!first) { have_fall_ = true; t_fall_ = sc_time_stamp(); }
    } else if (have_fall_ && timing_enabled_ && sc_time_stamp() - t_fall_ < t_reset_min_) {
        SC_REPORT_WARNING("sn65dsi83/treset", "EN low for less than 10 ms (treset, p.10); device may not be properly reset");
    }
    set_power();
}

// IRQ（p.29、p.30 8.1.3）：IRQ_EN为1且某个状态位与其使能位同时为1时输出高；否则高阻（建模为低）
void SN65DSI83::drive_irq() {
    const bool active = (csr_[kIrqEn] & 1u) && (csr_[kIrqStat] & csr_[kIrqMask] & 0xFD);
    irq.write(active);
}

void SN65DSI83::set_irq_status(uint8_t bits) {
    csr_[kIrqStat] |= bits;
    irq_ev_.notify(SC_ZERO_TIME);
}

// ---- I2C ----
// 推进I2C总线时间：每字节9个SCL；只计字节本身；timing_enabled为false时为0
void SN65DSI83::bus_wait(unsigned scl_cycles, double hz) {
    if (timing_enabled_) wait(sc_time(scl_cycles / hz, SC_SEC));
}

// 一次调用 = 一条I2C报文（p.22–23 7.5.1）：
//   地址字节占9个SCL；地址不符或EN低不应答，返回TLM_ADDRESS_ERROR_RESPONSE；
//   写：第1字节为子地址，其后各字节写入CSR，子地址自增（手册未明说写自增，模型假设）；
//   读：从当前子地址起连续读，自增；子地址在报文之间保持，复位为0（p.23：未先写子地址则从0x00开始）。
void SN65DSI83::i2c_transport(tlm_generic_payload& t, sc_time& delay) {
    interconnect::i2c::consume_delay(delay);
    if (t.get_command() == TLM_IGNORE_COMMAND) { t.set_response_status(TLM_OK_RESPONSE); return; }
    if (!interconnect::i2c::valid(t)) return;
    if (interconnect::i2c::split_write_read(t, delay, [this](auto& phase, auto& time) {
        i2c_transport(phase, time);
    })) return;
    const double hz = interconnect::i2c::target_clock(t, i2c_hz_, timing_enabled_);
    bus_wait(9, hz);
    if (!en_ || t.get_address() != i2c_address()) { t.set_response_status(TLM_ADDRESS_ERROR_RESPONSE); return; }
    unsigned char* d = t.get_data_ptr();
    const unsigned n = t.get_data_length();
    for (unsigned i = 0; i < n; ++i) {
        bus_wait(9, hz);  // 每字节在其ACK时刻生效
        if (t.get_command() == TLM_WRITE_COMMAND) {
            if (i == 0) ptr_ = d[0];
            else write_csr(ptr_++, d[i]);
        } else {
            d[i] = reg(ptr_++);
        }
    }
    t.set_response_status(TLM_OK_RESPONSE);
}

// ---- DSI侧 ----
// 一次调用 = 一个DSI包或一个链路事件（见.h开头）。
// 包：先等包到达时间（最后一个字节到达），再处理。EN低或ULPS中不接收，返回错误响应、不占时间。
// ULPS（p.14 7.3.2）：进入后PLL停止、通路清空，CSR仍可经I2C访问；退出后PLL在t_enable_后重新锁定，
// 须再SOFT_RESET通路才运行。
void SN65DSI83::dsi_transport(tlm_generic_payload& t, sc_time&) {
    const sc_dt::uint64 a = t.get_address();
    if (!en_ || (ulps_ && a == 0)) { t.set_response_status(TLM_GENERIC_ERROR_RESPONSE); return; }
    if (a == 1) {  // 进入ULPS
        ulps_ = true;
        reset_done_ = false;
        drop_lock();
        set_power();
    } else if (a == 2) {  // 退出ULPS
        if (ulps_) {
            ulps_ = false;
            if (pll_en_ && pll_ok_) {
                if (t_enable_ == SC_ZERO_TIME) locked_ = true;
                else lock_ev_.notify(t_enable_);
            }
            set_power();
        }
    } else {
        wait(packet_time(t.get_data_length()));
        handle_packet(t.get_data_ptr(), t.get_data_length());
    }
    t.set_response_status(TLM_OK_RESPONSE);
}

// 处理一个DSI包（包的最后一个字节刚到）：
//   1. 包头ECC：校验子为0正常；对应单比特则纠正并置COR_ECC；校验位本身出错（校验子为单比特）也纠正并置COR_ECC；
//      其余为不可纠正错误，置UNC_ECC并丢弃包（p.29）。
//   2. 长包：负载不足（长度小于WC+6）置LLP_ERR并丢弃；CRC不符置CRC_ERR，但负载照常使用（手册未说明，模型假设）。
//   3. 视频通路未运行：同步包置SYNCH_ERR（“意外的同步包”，模型解释，p.30注），像素包丢弃。
//   4. 类型：VSS/HSS/VSE开始新行；HSE、EoTp、空包、消隐包忽略；18/24bpp像素包挂到当前行；
//      16bpp（0x0E）等其余类型警告。虚拟通道被忽略（p.22）。
void SN65DSI83::handle_packet(const uint8_t* d, unsigned len) {
    uint8_t h[3] = {d[0], d[1], d[2]};
    const uint8_t syn = uint8_t(dsi_ecc(h[0] | h[1] << 8 | h[2] << 16) ^ (d[3] & 0x3F));
    if (syn != 0) {
        const int bit = dsi_ecc_error_bit(syn);
        if (bit >= 0) {
            h[bit / 8] = uint8_t(h[bit / 8] ^ (1u << (bit % 8)));
            set_irq_status(kStCorEcc);
        } else if ((syn & (syn - 1)) == 0) {  // ECC位自身单比特出错，包头无需修正
            set_irq_status(kStCorEcc);
        } else {
            set_irq_status(kStUncEcc);
            return;
        }
    }
    ++packets_rx_;
    const unsigned dt = h[0] & 0x3Fu;
    const unsigned wc = h[1] | unsigned(h[2]) << 8;
    const bool is_pixel = dt == 0x1E || dt == 0x2E || dt == 0x3E;
    const bool is_sync = dt == 0x01 || dt == 0x11 || dt == 0x21;
    const bool is_long = is_pixel || dt == 0x09 || dt == 0x19;
    if (is_long) {
        if (len < wc + 6) { set_irq_status(kStLlp); return; }
        const uint16_t crc = uint16_t(d[4 + wc] | d[5 + wc] << 8);
        if (crc != dsi_crc(d + 4, wc)) set_irq_status(kStCrc);
    }
    if (is_sync || is_pixel) {
        if (!running()) {
            ++packets_dropped_;
            if (is_sync) set_irq_status(kStSynch);
            return;
        }
        if (is_sync) line_start(dt == 0x01);
        else add_pixels(dt, d + 4, wc);
    } else if (dt != 0x31 && dt != 0x08 && dt != 0x09 && dt != 0x19) {
        SC_REPORT_WARNING("sn65dsi83/dsi_type", "DSI data type not supported by the model (only VSS/VSE/HSS/HSE and 18/24 bpp pixel streams, p.20-21)");
    }
}

// 同步事件 VSS(0x01)、VSE(0x11)、HSS(0x21) 开始新一行（p.21 7.4.6：第一行以VSS开头，其余行以VSE或HSS开头）。
//   新行HS起点 ＝ 包末尾 ＋ (CHA_SYNC_DELAY ＋ 流水线延迟) 个像素时钟（p.27）。
//   上一行在此刻结束：行长 ＝ 两个HS起点间隔按像素时钟四舍五入（模型假设：LVDS时钟连续，行边界落在像素时钟栅格上）；
//   超过max_line_clocks的行被截断，新行从原始起点开始（不对齐旧栅格）。
//   VS：VSS把VS计数置为VSYNC_PULSE_WIDTH（行数），之后每行（含VSS行）若计数非0则VS有效并减1（p.21、p.27）。
void SN65DSI83::line_start(bool vss) {
    const sc_time now = sc_time_stamp();
    const unsigned sd = csr_[kSyncDlyL] | unsigned(csr_[kSyncDlyH] & 0x0F) << 8;
    const sc_time raw = now + t_pix_ * double(sd + pipe_clocks_);
    sc_time start = raw;
    if (cur_open_) {
        const sc_dt::uint64 tv = t_pix_.value();
        const sc_dt::uint64 d = raw > cur_.start ? (raw - cur_.start).value() : 0;
        const sc_dt::uint64 n = (d + tv / 2) / tv;
        if (n > max_line_clocks_) {
            ++lines_overlong_;
            close_line(max_line_clocks_);
        } else {
            close_line(unsigned(n));
            start = cur_.start + t_pix_ * double(n);
        }
    }
    if (vss) {
        vs_left_ = csr_[kVswL] | unsigned(csr_[kVswH] & 0x03) << 8;
        ++frames_;
        line_idx_ = 0;
    }
    cur_ = OpenLine();
    cur_.start = start;
    cur_.vs = vs_left_ > 0;
    if (vs_left_ > 0) --vs_left_;
    cur_.frame = unsigned(frames_);
    cur_.index = line_idx_++;
    cur_open_ = true;
    wake_ev_.notify(SC_ZERO_TIME);
}

// 像素包（p.20–21 图7-9..7-11）：解码成每色8位的像素挂到当前行，可分多个包（行缓冲，p.21）。
//   0x3E 24bpp：每像素3字节R、G、B。
//   0x2E 18bpp松散：每像素3字节，每字节的6位分量在bit7:2（图7-9，R0在bit2），低2位无效。
//   0x1E 18bpp紧凑：每像素18位，R5:0、G5:0、B5:0依次紧挨着从低位起排（图7-10，4像素9字节）。
//   18bpp分量左移2位成8位，低2位为0；LVDS 18bpp输出只取高6位，因此往返无损。
//   无当前行（同步包之前的像素）则丢弃。像素在包末尾＋流水线延迟后才能输出（模型假设，包级建模）。
void SN65DSI83::add_pixels(unsigned dt, const uint8_t* p, unsigned wc) {
    const unsigned n = dt == 0x1E ? wc * 8 / 18 : wc / 3;
    if (!cur_open_) { pixels_discarded_ += n; return; }
    if (n == 0) return;
    Segment seg{unsigned(cur_.pix.size()), n, sc_time_stamp() + t_pix_ * double(pipe_clocks_)};
    for (unsigned i = 0; i < n; ++i) {
        unsigned r, g, b;
        if (dt == 0x3E) {
            r = p[3 * i]; g = p[3 * i + 1]; b = p[3 * i + 2];
        } else if (dt == 0x2E) {
            r = p[3 * i] & 0xFCu; g = p[3 * i + 1] & 0xFCu; b = p[3 * i + 2] & 0xFCu;
        } else {
            r = stream_bits(p, 18 * i, 6) << 2; g = stream_bits(p, 18 * i + 6, 6) << 2; b = stream_bits(p, 18 * i + 12, 6) << 2;
        }
        cur_.pix.push_back(r << 16 | g << 8 | b);
    }
    cur_.segs.push_back(seg);
}

// 把当前行按n个像素时钟展开（p.17–18 图7-4..7-7，p.21 图7-12），放入待送队列。CSR取行结束时的值。
//   HS：从第0个时钟起有效CHA_HSYNC_PULSE_WIDTH个时钟；VS：整行保持cur_.vs；极性按0x18的bit6:5。
//   DE：从第一个像素可输出的时钟起，有效CHA_ACTIVE_LINE_LENGTH个时钟，极性按0x18.7；
//       DE不早于本行HS起点（像素在行缓冲中等待）。无像素的行（垂直消隐）DE一直无效。
//   像素j在时钟de_start+j输出；若其可用时刻晚于该时钟起点，或根本没收到，输出零并计欠载（p.21：队列空则输出0）。
//   DE无效期间输出零像素，HS/VS状态照常（p.16 7.4.3）。
//   符号位置见lane_symbols；CHA_REVERSE_LVDS（0x1A.5）重排引脚（p.26）：A_Y0→A_Y3、A_Y1→A_CLK、A_CLK→A_Y1、A_Y3→A_Y0。
void SN65DSI83::close_line(unsigned n) {
    const uint8_t fmt = csr_[kLvdsFmt];
    const bool de_neg = fmt & 0x80, hs_neg = fmt & 0x40, vs_neg = fmt & 0x20, mode24 = fmt & 0x08, fmt1 = fmt & 0x02;
    const bool reverse = csr_[kLvdsPin] & 0x20;
    const unsigned len = csr_[kLineLenL] | unsigned(csr_[kLineLenH] & 0x0F) << 8;
    const unsigned hsw = csr_[kHswL] | unsigned(csr_[kHswH] & 0x03) << 8;
    const sc_dt::uint64 tv = t_pix_.value(), t0 = cur_.start.value();

    LineRec r;
    r.due = cur_.start + t_pix_ * double(n);
    LvdsLineExtension& e = r.ext;
    e.start = cur_.start;
    e.pixel_period = t_pix_;
    e.clocks = n;
    e.hs_clocks = std::min(hsw, n);
    e.frame_index = cur_.frame;
    e.line_index = cur_.index;
    e.vs = cur_.vs;
    e.bpp24 = mode24;
    unsigned de0 = 0, den = 0;
    if (!cur_.segs.empty()) {
        const sc_dt::uint64 first = cur_.segs.front().avail.value();
        de0 = first > t0 ? unsigned((first - t0 + tv - 1) / tv) : 0u;
        den = de0 < n ? std::min(len, n - de0) : 0u;
    }
    e.de_start = den ? de0 : 0;
    e.de_clocks = den;
    if (cur_.pix.size() > den) pixels_discarded_ += cur_.pix.size() - den;

    r.data.assign(size_t(n) * 5, 0);
    size_t seg = 0;
    for (unsigned k = 0; k < n; ++k) {
        const bool de = den > 0 && k >= de0 && k < de0 + den;
        uint32_t px = 0;
        if (de) {
            const unsigned j = k - de0;
            if (j < cur_.pix.size()) {
                while (cur_.segs[seg].first + cur_.segs[seg].count <= j) ++seg;
                if (cur_.segs[seg].avail.value() <= t0 + tv * k) px = cur_.pix[j];
                else ++e.underrun;
            } else {
                ++e.underrun;
            }
        }
        uint8_t s[4];
        lane_symbols(px >> 16 & 0xFF, px >> 8 & 0xFF, px & 0xFF, unsigned(de) ^ unsigned(de_neg),
                     unsigned(cur_.vs) ^ unsigned(vs_neg), unsigned(k < e.hs_clocks) ^ unsigned(hs_neg), mode24, fmt1, s);
        const uint8_t clk = 0x0F;  // CLK高电平4/7，t0对齐上升沿（p.10）
        uint8_t* o = &r.data[size_t(k) * 5];
        if (!reverse) {
            o[0] = s[0]; o[1] = s[1]; o[2] = s[2]; o[3] = s[3]; o[4] = clk;
        } else {
            o[0] = s[3]; o[1] = clk; o[2] = s[2]; o[3] = s[0]; o[4] = s[1];
        }
    }
    out_q_.push_back(std::move(r));
    wake_ev_.notify(SC_ZERO_TIME);
}

// 丢弃当前行和排队行：复位、失锁、ULPS、SOFT_RESET时调用，排队行计入lines_dropped_
void SN65DSI83::discard_pipeline() {
    cur_open_ = false;
    cur_ = OpenLine();
    lines_dropped_ += out_q_.size();
    out_q_.clear();
    wake_ev_.notify(SC_ZERO_TIME);
}

// ---- LVDS侧 ----
// 行末送出：每行在其最后一个像素时钟离开引脚时（due）调用一次lvds->b_transport。
// 同一线程还负责截断超长行：当前行超过max_line_clocks仍没有下一个同步事件时，按该长度关闭，其后不再有记录，直到下一个同步事件。
// 接收方返回错误计为丢行；LVDS不能反压，不重发。
void SN65DSI83::lvds_thread() {
    while (true) {
        const sc_time now = sc_time_stamp();
        if (cur_open_ && now >= cur_.start + t_pix_ * double(max_line_clocks_)) {
            ++lines_overlong_;
            close_line(max_line_clocks_);
            cur_open_ = false;
        }
        if (!out_q_.empty() && out_q_.front().due <= now) {
            LineRec r = std::move(out_q_.front());
            out_q_.pop_front();
            send_line(r);
            continue;
        }
        bool have = false;
        sc_time next;
        if (!out_q_.empty()) { next = out_q_.front().due; have = true; }
        if (cur_open_) {
            const sc_time t = cur_.start + t_pix_ * double(max_line_clocks_);
            if (!have || t < next) next = t;
            have = true;
        }
        if (have) wait(next - now, wake_ev_);
        else wait(wake_ev_);
    }
}

void SN65DSI83::send_line(LineRec& r) {
    tlm_generic_payload t;
    t.set_command(TLM_WRITE_COMMAND);
    t.set_address(0);
    t.set_data_ptr(r.data.data());
    t.set_data_length(unsigned(r.data.size()));
    t.set_response_status(TLM_INCOMPLETE_RESPONSE);
    t.set_extension(&r.ext);
    sc_time delay = SC_ZERO_TIME;
    lvds->b_transport(t, delay);
    t.clear_extension(&r.ext);  // ext属于LineRec，清除后payload析构时不再释放
    if (t.get_response_status() == TLM_OK_RESPONSE) ++lines_sent_;
    else ++lines_lost_;
}

// ---- 功耗 ----
// 三个状态（p.7 Electrical Characteristics）：EN低＝关断，IRST；ULPS＝待机，IULPS；其余＝工作，ICC。
// 手册没有“EN高但视频未运行”的电流，按ICC计（偏保守）；ICC只给了一个典型工况（83 MHz、4条DSI通道、1280×800），不随像素时钟或通道数变化。
// 先account()按旧功率结算到当前时刻，再算新功率。
void SN65DSI83::set_power() {
    account();
    const double ma = !en_ ? icc_rst_ma_ : (ulps_ ? icc_ulps_ma_ : icc_active_ma_);
    power_now_mw_ = vcc_ * ma;  // V×mA = mW
}

// 能耗积分：从上次结算时刻到现在，按当前功率累加。mW×s×1e6 = nJ。timing_enabled为false时不积分。
void SN65DSI83::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += power_now_mw_ * (now - power_since_).to_seconds() * 1e6;
    power_since_ = now;
}

// 读累计能耗前先结算到当前时刻，保证读到的是最新值
double SN65DSI83::energy_nj() {
    account();
    return energy_nj_;
}
