// LAN9514 USB 2.0 四口集线器 + 10/100以太网控制器 —— 实现
//
// 结构：
//   集线器   与usb2514b相同的路由、请求处理、描述符、过流、TT时间；端口1是内部以太网控制器，端口2–5是外部下游口。
//   控制器   eth_usb：控制端点（标准请求＋厂商寄存器读写）、批量OUT（TX命令字＋帧 → TX FIFO）、批量IN（RX FIFO → 状态字＋帧）、中断端点。
//   MAC      eth_b_transport：eth_rx上一帧 → 线路时间 → 长度、FCS、地址过滤 → RX FIFO；tx_thread：TX FIFO → 线路时间 → eth_tx。
//   功耗     set_power按复位／挂起模式／工作（链路速率×USB速率）查表，account对时间积分得能耗。
// 手册页码均指LAN9514/LAN9514i DS00002306A（印刷页码与PDF页码一致），见doc/LAN9514_LAN9514i.pdf。
// 手册没有的部分（以太网控制器的寄存器、厂商请求、命令字、状态字、FIFO大小；集线器类请求、TT分段事务）在注释中标“模型约定”或“USB 2.0”。
#include "lan9514.h"
#include "../../../../protocols/ethernet.h"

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

// IEEE 802.3 FCS：CRC-32，多项式0xEDB88320（反射），初值全1，结果取反；小端写入帧尾
uint32_t crc32_fcs(const uint8_t* p, std::size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < n; ++i) {
        c ^= p[i];
        for (int b = 0; b < 8; ++b) c = (c >> 1) ^ ((c & 1) ? 0xEDB88320u : 0);
    }
    return ~c;
}

// 组播哈希：对6字节DA求大端CRC-32（多项式0x04C11DB7，初值全1，不取反），取最高6位作哈希表下标；模型约定，手册只写“64 hash-filtered multicast addresses”
unsigned hash_index(const uint8_t* da) {
    uint32_t c = 0xFFFFFFFFu;
    for (int i = 0; i < 6; ++i) {
        c ^= uint32_t(da[i]) << 24;
        for (int b = 0; b < 8; ++b) c = (c & 0x80000000u) ? (c << 1) ^ 0x04C11DB7u : (c << 1);
    }
    return c >> 26;
}

uint32_t le32(const uint8_t* p) { return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24); }
void put_le32(uint8_t* p, uint32_t v) { for (int i = 0; i < 4; ++i) p[i] = uint8_t(v >> (8 * i)); }
}  // namespace

// 构造：读json → 注册TLM回调 → 生成集线器配置字节与以太网寄存器复位值 → 注册进程 → 启动每口一个后台线程
// 外部下游口的连接在仿真开始时由start_of_simulation探测，此时绑定关系已经完成。
LAN9514::LAN9514(sc_module_name name, const std::string& config_file)
    : sc_module(name), upstream("upstream"), eth_tx("eth_tx"), eth_rx("eth_rx") {
    load_config(config_file);
    upstream.register_b_transport(this, &LAN9514::b_transport);
    eth_rx.register_b_transport(this, &LAN9514::eth_b_transport);
    upstream_hs_ = true;
    load_defaults();
    eth_soft_reset();
    port_[kEthPort].attached = true;  // 端口1是内部以太网控制器，不能拔出
    port_[kEthPort].speed = Speed::high;
    for (unsigned p = 1; p <= kPorts; ++p) phys_of_logical_[p] = p;
    n_logical_ = kPorts;

    SC_METHOD(on_nreset);  // 仿真开始时也运行一次，按nRESET初始电平决定是否处于复位
    sensitive << nreset;
    SC_THREAD(lifecycle);
    SC_METHOD(on_vbus);
    sensitive << vbus_det;
    dont_initialize();
    SC_METHOD(on_ocs);
    for (unsigned i = 0; i < kExtPorts; ++i) sensitive << ocs_n[i];
    sensitive << oc_ev_;
    dont_initialize();
    SC_METHOD(on_link);
    sensitive << eth_link;
    SC_METHOD(drive_pins);
    sensitive << pins_ev_;
    SC_THREAD(tx_thread);
    for (unsigned p = 1; p <= kPorts; ++p) sc_spawn(sc_bind(&LAN9514::port_proc, this, p), sc_gen_unique_name("port"));
    set_power();
}

// 读json：基本信息直接取值，功能配置与性能参数经param()检查范围
// timing_enabled为false时，所有时间参数直接置0，后面的代码不再区分
void LAN9514::load_config(const std::string& config_file) {
    std::ifstream f(config_file);
    if (!f) throw std::runtime_error("cannot open config file: " + config_file);
    const json cfg = json::parse(f);

    // 基本信息，供get_*接口读取
    name_ = cfg.at("name").at("value").get<std::string>();
    version_ = cfg.at("version").at("value").get<double>();
    latency_ns_ = cfg.at("latency").at("value").get<double>();
    typical_power_mw_ = cfg.at("power").at("value").get<double>();
    area_mm2_ = cfg.at("area").at("value").get<double>();

    // 功能配置参数：集线器（Table 3-3–3-6，p.21–31）
    timing_enabled_ = cfg.at("timing_enabled").at("value").get<bool>();
    vid_ = uint16_t(param<int>(cfg, "vendor_id"));
    pid_ = uint16_t(param<int>(cfg, "product_id"));
    did_ = uint16_t(param<int>(cfg, "device_id"));
    self_powered_cfg_ = cfg.at("self_powered").at("value").get<bool>();
    hs_disable_cfg_ = cfg.at("hs_disable").at("value").get<bool>();
    mtt_enable_cfg_ = cfg.at("multi_tt_enable").at("value").get<bool>();
    eop_disable_cfg_ = cfg.at("eop_disable").at("value").get<bool>();
    current_sns_cfg_ = unsigned(param<int>(cfg, "over_current_sense"));
    port_pwr_cfg_ = param<int>(cfg, "port_power_switching") != 0;
    oc_timer_cfg_ = unsigned(param<int>(cfg, "oc_timer"));
    compound_cfg_ = cfg.at("compound_device").at("value").get<bool>();
    cfg3_cfg_ = uint8_t(param<int>(cfg, "cfg_data_byte3"));
    nrd_cfg_ = uint8_t(param<int>(cfg, "non_removable"));
    pds_cfg_ = uint8_t(param<int>(cfg, "port_disable_self"));
    pdb_cfg_ = uint8_t(param<int>(cfg, "port_disable_bus"));
    max_power_sp_ = uint8_t(param<int>(cfg, "max_power_self"));
    max_power_bp_ = uint8_t(param<int>(cfg, "max_power_bus"));
    hc_max_sp_ = uint8_t(param<int>(cfg, "hc_max_current_self"));
    hc_max_bp_ = uint8_t(param<int>(cfg, "hc_max_current_bus"));
    power_on_time_ = uint8_t(param<int>(cfg, "power_on_time"));

    // 功能配置参数：以太网控制器（Table 3-11，p.32）
    eth_vid_ = uint16_t(param<int>(cfg, "eth_vendor_id"));
    eth_pid_ = uint16_t(param<int>(cfg, "eth_product_id"));
    eth_did_ = uint16_t(param<int>(cfg, "eth_device_id"));
    eth_flags_ = uint8_t(param<int>(cfg, "eth_config_flags"));
    eth_max_power_ = uint8_t(param<int>(cfg, "eth_max_power"));
    eth_fs_poll_ = uint8_t(param<int>(cfg, "eth_fs_poll_interval"));
    eth_hs_poll_ = uint8_t(param<int>(cfg, "eth_hs_poll_interval"));
    mac_default_ = param<unsigned long long>(cfg, "mac_address");
    id_rev_ = uint32_t(param<unsigned long long>(cfg, "id_rev"));
    rx_fifo_bytes_ = std::size_t(param<int>(cfg, "rx_fifo_bytes"));
    tx_fifo_bytes_ = std::size_t(param<int>(cfg, "tx_fifo_bytes"));
    phy_speed_ = unsigned(param<int>(cfg, "phy_speed"));
    if (phy_speed_ != 10 && phy_speed_ != 100) throw std::runtime_error("parameter out of valid_range: phy_speed");
    phy_full_duplex_ = cfg.at("phy_full_duplex").at("value").get<bool>();
    preamble_bytes_ = unsigned(param<int>(cfg, "preamble_sfd_bytes"));
    ifg_bits_ = unsigned(param<int>(cfg, "ifg_bits"));
    min_frame_ = unsigned(param<int>(cfg, "min_frame_bytes"));
    max_frame_ = unsigned(param<int>(cfg, "max_frame_bytes"));

    // 性能参数：USB线上时间、中继、复位与启动
    hs_bps_ = param<double>(cfg, "hs_bit_rate");
    fs_bps_ = param<double>(cfg, "fs_bit_rate");
    ls_bps_ = param<double>(cfg, "ls_bit_rate");
    hs_overhead_ = unsigned(param<int>(cfg, "hs_overhead_bytes"));
    fs_overhead_ = unsigned(param<int>(cfg, "fs_overhead_bytes"));
    ls_overhead_ = unsigned(param<int>(cfg, "ls_overhead_bytes"));
    hub_delay_ = timing_enabled_ ? sc_time(param<double>(cfg, "hub_delay"), SC_NS) : SC_ZERO_TIME;
    reset_time_ = timing_enabled_ ? sc_time(param<double>(cfg, "port_reset_time"), SC_MS) : SC_ZERO_TIME;
    resume_time_ = timing_enabled_ ? sc_time(param<double>(cfg, "port_resume_time"), SC_MS) : SC_ZERO_TIME;
    startup_time_ = timing_enabled_ ? sc_time(param<double>(cfg, "startup_time"), SC_US) : SC_ZERO_TIME;

    // 性能参数：供电与功耗（表4-1–4-4，p.39–40）
    vdd_ = param<double>(cfg, "supply_vdd33");
    icc_susp0_ = param<double>(cfg, "icc_suspend0");
    icc_susp1_ = param<double>(cfg, "icc_suspend1");
    icc_susp2_ = param<double>(cfg, "icc_suspend2");
    icc_100_hs_ = param<double>(cfg, "icc_100tx_hs");
    icc_10_hs_ = param<double>(cfg, "icc_10t_hs");
    icc_10_fs_ = param<double>(cfg, "icc_10t_fs");
    icc_100_fs_ = param<double>(cfg, "icc_100tx_fs");
}

// ---- 外部可读信息 ----
// 构造时已从json缓存，这里直接返回，不再重复读文件
std::string LAN9514::get_name() const { return name_; }
double LAN9514::get_version() const { return version_; }
double LAN9514::get_latency() const { return latency_ns_; }
double LAN9514::get_power() const { return typical_power_mw_; }
double LAN9514::get_area() const { return area_mm2_; }

bool LAN9514::online() const { return !in_reset_ && cfg_done_ && vbus_det.read(); }

uint32_t LAN9514::eth_reg(unsigned offset) const {
    uint32_t v = 0;
    eth_reg_read(offset, v);
    return v;
}

double LAN9514::energy_nj() {
    account();
    return energy_nj_;
}

// 仿真开始：相当于上电后的连接检测。绑定了设备的外部下游口探测一次；未绑定的口视为无设备。端口1恒有设备。
void LAN9514::start_of_simulation() {
    for (unsigned p = 2; p <= kPorts; ++p)
        if (downstream[p - 2].size() > 0) probe(p, BusEvent::none, true);
    set_power();
}

// ---- 集线器配置（Table 3-3，p.21–27）----
// 默认值取自json（对应手册硬件默认值）；STCD默认USB_ATTACH=1（p.31）。EEPROM自动加载未建模，等价于“没有有效EEPROM”（§3.2）。
void LAN9514::load_defaults() {
    std::fill(hub_, hub_ + HUB_REGS, uint8_t(0));
    hub_[VIDL] = uint8_t(vid_);
    hub_[VIDM] = uint8_t(vid_ >> 8);
    hub_[PIDL] = uint8_t(pid_);
    hub_[PIDM] = uint8_t(pid_ >> 8);
    hub_[DIDL] = uint8_t(did_);
    hub_[DIDM] = uint8_t(did_ >> 8);
    hub_[CFG1] = uint8_t((self_powered_cfg_ ? 0x80 : 0) | (hs_disable_cfg_ ? 0x20 : 0) | (mtt_enable_cfg_ ? 0x10 : 0) |
                         (eop_disable_cfg_ ? 0x08 : 0) | ((current_sns_cfg_ & 3) << 1) | (port_pwr_cfg_ ? 1 : 0));
    hub_[CFG2] = uint8_t(((oc_timer_cfg_ & 3) << 4) | (compound_cfg_ ? 0x08 : 0));
    hub_[CFG3] = cfg3_cfg_;
    hub_[NRD] = nrd_cfg_;
    hub_[PDS] = pds_cfg_;
    hub_[PDB] = pdb_cfg_;
    hub_[MAXPS] = max_power_sp_;
    hub_[MAXPB] = max_power_bp_;
    hub_[HCMCS] = hc_max_sp_;
    hub_[HCMCB] = hc_max_bp_;
    hub_[PWRT] = power_on_time_;
    hub_[PRTR12] = 0x21;  // 端口重映射寄存器默认值，Table 3-3；映射模式未建模，只保存
    hub_[PRTR34] = 0x43;
    hub_[PRTR5] = 0x05;
    hub_[STCD] = 0x01;
}

// 启动完成时锁存端口配置：按供电方式选PDS（自供电）或PDB（总线供电）禁用口，扣除后其余口按顺序重新编号（p.23、CFG3 PRTMAP_EN=0，p.30）。
// PortMap映射模式（CFG3 bit3）未建模。
void LAN9514::latch_config() {
    const uint8_t dis = effective_self_powered() ? hub_[PDS] : hub_[PDB];
    n_logical_ = 0;
    for (unsigned p = 1; p <= kPorts; ++p) {
        port_[p].disabled = ((dis >> p) & 1) != 0;
        if (!port_[p].disabled) phys_of_logical_[++n_logical_] = p;
    }
    if (hub_[CFG3] & 0x08) SC_REPORT_WARNING("LAN9514", "port re-mapping mode is not modelled; standard port numbering is used");
}

// ---- 复位 ----
// nRESET有效（p.43）：端口断电、事务终止、集线器配置回默认、以太网控制器寄存器与FIFO回复位值、USB地址回0。
void LAN9514::hardware_reset() {
    in_reset_ = true;
    cfg_done_ = false;
    load_defaults();
    eth_soft_reset();
    bus_reset_state();
    for (unsigned p = 1; p <= kPorts; ++p) {
        port_[p].disabled = false;
        phys_of_logical_[p] = p;
    }
    n_logical_ = kPorts;
    set_power();
    notify_pins();
}

// 上游总线复位（USB 2.0 §11.10）：地址0、未配置、所有端口断电、清空TT缓冲、退出挂起。不向下游设备传播复位；端口的复位、挂起、变化位一并清除。
// 端口1断电使内部以太网控制器回到未编址状态。
void LAN9514::bus_reset_state() {
    hub_addr_ = 0;
    configured_ = false;
    alt_multi_ = false;
    suspended_ = false;
    remote_wakeup_ = false;
    c_hub_oc_ = false;
    for (unsigned p = 1; p <= kPorts; ++p) {
        PortState& ps = port_[p];
        ++port_gen_[p];
        ps.busy = false;
        ps.enabled = ps.resetting = ps.suspended = false;
        ps.c_connection = ps.c_enable = ps.c_suspend = ps.c_oc = ps.c_reset = false;
        ps.power = false;
        tt_free_[p] = sc_time_stamp();
    }
    eth_usb_reset();
    set_power();
    notify_pins();
    tx_ev_.notify(SC_ZERO_TIME);
}

void LAN9514::on_nreset() {
    if (!nreset.read()) {
        hardware_reset();
    } else {
        in_reset_ = false;
        set_power();
        notify_pins();
    }
}

// VBUS_DET下降沿：上游VBUS消失，相当于集线器与主机断开，复位集线器状态（p.9）。
void LAN9514::on_vbus() {
    if (!vbus_det.read()) bus_reset_state();
    set_power();
    notify_pins();
}

// 链路变化：置PHY_INT（启动完成后），唤醒发送线程，功耗行与LED随之变化。链路速率与双工由json给出（自协商结果）。
void LAN9514::on_link() {
    const bool l = eth_link.read();
    if (l != link_) {
        link_ = l;
        if (cfg_done_) int_sts_ |= INT_PHY;
        tx_ev_.notify(SC_ZERO_TIME);
    }
    set_power();
    notify_pins();
}

// 生命周期：nRESET释放后经启动时间（EEPROM探测，见json startup_time）连接上游；STCD默认USB_ATTACH=1，不等待主机配置。
// 期间nRESET再次有效则重新开始。
void LAN9514::lifecycle() {
    for (;;) {
        if (!nreset.read()) wait(nreset.posedge_event());
        wait(startup_time_, nreset.negedge_event());
        if (!nreset.read()) continue;
        cfg_done_ = true;
        link_ = eth_link.read();
        latch_config();
        set_power();
        notify_pins();
        tx_ev_.notify(SC_ZERO_TIME);
        wait(nreset.negedge_event());
    }
}

// ---- 引脚 ----
// 输出引脚的唯一写入者：PRTCTL[2..5]跟随端口2–5的供电；LED为低有效：链路建立、全双工、100 Mbit/s。
void LAN9514::drive_pins() {
    upstream_attached_.write(online());
    for (unsigned p = 2; p <= kPorts; ++p) prtpwr[p - 2].write(port_[p].power);
    led_lnk_n.write(!link_);
    led_fdx_n.write(!(link_ && phy_full_duplex_));
    led_spd_n.write(!(link_ && phy_speed_ == 100));
}

// ---- 过流（p.10、§2.2；CFG1 CURRENT_SNS；CFG2 OC_TIMER；USB 2.0 §11.12.5）----
// CURRENT_SNS：00成组（所有ocs_n或在一起，状态记在口2）、01逐口、1x不检测（p.29）。
// ocs_n有效持续超过OC_TIMER才算过流；过流时端口断电并禁用，置PORT_OVER_CURRENT与C_PORT_OVER_CURRENT；
// 输入恢复后状态位清除，同样置变化位。过流期间PORT_POWER不能再置位。端口1（内部）没有过流引脚，成组时随其他口断电。
// OC_TIMER按手册字面取50／100／200／400 ns（Table 3-5 p.29），见说明文档“手册疑点”。
sc_time LAN9514::oc_filter() const {
    static const double ns[4] = {50, 100, 200, 400};  // OC_TIMER编码，p.29
    return timing_enabled_ ? sc_time(ns[(hub_[CFG2] >> 4) & 3], SC_NS) : SC_ZERO_TIME;
}

void LAN9514::on_ocs() {
    const unsigned mode = (hub_[CFG1] >> 1) & 3;
    if (mode >= 2) return;
    const sc_time now = sc_time_stamp(), filter = oc_filter();
    sc_time next;
    bool have = false;
    const unsigned groups = mode == 0 ? 1 : kExtPorts;
    for (unsigned g = 1; g <= groups; ++g) {
        bool low = !ocs_n[g - 1].read();
        if (mode == 0)
            for (unsigned i = 0; i < kExtPorts; ++i) low = low || !ocs_n[i].read();
        PortState& ps = port_[g + 1];
        if (low) {
            if (!ps.oc && !ps.oc_pending) {
                ps.oc_pending = true;
                ps.oc_since = now;
            }
            if (ps.oc_pending) {
                if (now - ps.oc_since >= filter) {
                    ps.oc_pending = false;
                    apply_oc(g + 1, true);
                } else if (!have || ps.oc_since + filter < next) {
                    next = ps.oc_since + filter;
                    have = true;
                }
            }
        } else {
            ps.oc_pending = false;
            if (ps.oc) apply_oc(g + 1, false);
        }
    }
    if (have) oc_ev_.notify(next - now);
}

// 过流状态改变：成组时所有口（含端口1）同时改变并置C_HUB_OVER_CURRENT，逐口时只改变口p。
void LAN9514::apply_oc(unsigned p, bool asserted) {
    const bool ganged = ((hub_[CFG1] >> 1) & 3) == 0;
    for (unsigned q = ganged ? 1 : p; q <= (ganged ? kPorts : p); ++q) {
        PortState& s = port_[q];
        if (s.oc == asserted) continue;
        s.oc = asserted;
        s.c_oc = true;
        if (asserted) {
            s.power = false;
            s.enabled = s.resetting = s.suspended = false;
            ++port_gen_[q];
            s.busy = false;
            if (q == kEthPort) eth_usb_reset();
        }
    }
    if (ganged) {
        hub_oc_ = asserted;
        c_hub_oc_ = true;
    }
    set_power();
    notify_pins();
}

// 端口供电：PORT_PWR=0时成组，所有口同步；过流的口不能上电；断电使端口回到未使能（端口1断电使以太网控制器回到未编址状态）。禁用的口不上电。
void LAN9514::set_port_power(unsigned p, bool on) {
    const bool ganged = (hub_[CFG1] & 1) == 0;
    for (unsigned q = ganged ? 1 : p; q <= (ganged ? kPorts : p); ++q) {
        PortState& s = port_[q];
        if (s.disabled) continue;
        if (on) {
            if (s.oc || s.power) continue;
            s.power = true;
            if (s.attached) s.c_connection = true;
        } else {
            s.power = false;
            s.enabled = s.resetting = s.suspended = false;
            ++port_gen_[q];
            s.busy = false;
            if (q == kEthPort) eth_usb_reset();
        }
    }
    set_power();
    notify_pins();
}

// ---- 端口后台线程 ----
// 复位（USB 2.0 §11.24.2.13）：TDRST期间不使能，结束后使能、置C_PORT_RESET，并向设备发总线复位（设备回到地址0、重新报告速率）。
// 恢复（§11.24.2.7.1.3）：ClearPortFeature(PORT_SUSPEND)后集线器驱动恢复信号TDRSMDN，结束后清挂起位并置C_PORT_SUSPEND。
// 主机在后台操作期间可继续访问集线器；操作中途断电、过流或复位使代数改变，操作作废。
void LAN9514::port_proc(unsigned p) {
    for (;;) {
        wait(port_req_[p]);
        PortState& ps = port_[p];
        const unsigned gen = port_gen_[p];
        const PortOp op = port_op_[p];
        spend(op == PortOp::reset ? reset_time_ : resume_time_);
        if (gen != port_gen_[p]) continue;
        ps.busy = false;
        if (op == PortOp::reset) {
            ps.resetting = false;
            probe(p, BusEvent::reset);
            if (gen == port_gen_[p] && ps.attached) {
                ps.enabled = true;
                ps.c_reset = true;
            }
        } else {
            ps.suspended = false;
            ps.c_suspend = true;
        }
        set_power();
        notify_pins();
    }
}

// ---- 上游口 ----
// 一次调用 = 一次完整USB传输（USB 2.0 §8）。路由顺序：
//   TLM_IGNORE_COMMAND → 总线事件（复位／挂起／恢复）；
//   集线器未连接上游或已挂起 → 无应答；
//   地址为集线器自身（默认0，直到SET_ADDRESS）的控制传输 → hub_request；已配置后地址为集线器的端点1中断传输 → 状态变化端点；
//   其余 → 依次交给已使能、未挂起的端口1–5，地址匹配的设备应答（TLM_OK），该口的速率决定时间。端口1即以太网控制器，其批量传输就是USB与以太网之间的路径。
// 高速集线器下，全速／低速设备经该口的TT完成，高速设备经中继完成；全速集线器下所有设备直接以全速／低速完成。
// 无设备应答时仍占用上游，响应为TLM_ADDRESS_ERROR。控制传输的数据阶段长度取载荷的data_length，与setup.wLength一致。
void LAN9514::b_transport(tlm_generic_payload& trans, sc_time& delay) {
    UsbExtension* extension = interconnect::usb::begin(trans, delay);
    if (!extension) return;
    UsbExtension& e = *extension;
    if (trans.get_command() == TLM_IGNORE_COMMAND) {
        if (e.event() == BusEvent::none)
            e.attachment_changed = &upstream_attached_.value_changed_event();
        if (!online()) {
            trans.set_response_status(TLM_ADDRESS_ERROR_RESPONSE);
            return;
        }
        bus_event(e);
        e.speed = upstream_hs_ ? Speed::high : Speed::full;
        answer(trans, e, Handshake::ack);
        return;
    }
    const unsigned n = trans.get_data_length();
    const bool control = e.type == TransferType::control;
    const Speed up = upstream_hs_ ? Speed::high : Speed::full;
    if (!online() || suspended_) {
        answer(trans, e, Handshake::none);
        return;
    }
    if (control && e.device_address == hub_addr_) {
        direct_transfer(e, n, e.type, nullptr, up);
        answer(trans, e, hub_request(trans, e));
        return;
    }
    if (e.type == TransferType::interrupt && e.endpoint == 1 && configured_ && hub_addr_ != 0 &&
        e.device_address == hub_addr_) {
        const Handshake h = hub_status_endpoint(trans, e);
        direct_transfer(e, e.actual_length, e.type, nullptr, up);
        answer(trans, e, h);
        return;
    }
    unsigned owner = 0;
    for (unsigned p = 1; p <= kPorts && owner == 0; ++p) {
        const PortState& ps = port_[p];
        if (!ps.enabled || !ps.attached || ps.suspended || ps.resetting) continue;
        trans.set_response_status(TLM_INCOMPLETE_RESPONSE);
        call_device(p, trans);
        if (trans.get_response_status() == TLM_OK_RESPONSE) owner = p;
    }
    if (owner == 0) {
        if (!e.forwarded) {
            direct_transfer(e, interconnect::usb::unanswered_bytes(e, n), e.type, nullptr, up);
        }
        answer(trans, e, Handshake::none);
        return;
    }
    const Speed s = eff_speed(owner);
    const unsigned m = interconnect::usb::forwarded_bytes(e, n, s);
    const std::shared_ptr<TxEntry> pending = std::move(tx_new_);  // 以太网控制器刚收到的TX帧：设备在传输开始时处理，数据要等传输结束才算到齐
    tx_new_.reset();
    if (s == Speed::high) direct_transfer(e, m, e.type, &downstream_free_[owner], Speed::high);
    else if (upstream_hs_) tt_transfer(e, m, e.type, owner, s);
    else direct_transfer(e, m, e.type, &downstream_free_[owner], s);
    if (pending) {
        pending->ready = true;
        tx_ev_.notify(SC_ZERO_TIME);
    }
}

// 把传输交给端口p的设备：端口1是内部以太网控制器（eth_usb），端口2–5是外部下游口。
void LAN9514::call_device(unsigned p, tlm_generic_payload& trans) {
    if (p == kEthPort) {
        eth_usb(trans);
    } else {
        interconnect::usb::forward(downstream[p - 2], trans);
    }
}

// 上游总线事件（TLM_IGNORE_COMMAND）：
//   reset  总线复位；ext.speed为主机速率能力，决定集线器工作为高速或全速集线器（HS_DISABLE=1时只能全速）；
//   suspend／resume 上游总线挂起／恢复（电流取表4-1–4-3，由PM_CTRL的SUS_MODE选择）。
void LAN9514::bus_event(UsbExtension& e) {
    switch (e.event()) {
    case BusEvent::reset:
        bus_reset_state();
        upstream_hs_ = e.speed == Speed::high && (hub_[CFG1] & 0x20) == 0;
        break;
    case BusEvent::suspend: suspended_ = true; break;
    case BusEvent::resume:
        suspended_ = false;
        tx_ev_.notify(SC_ZERO_TIME);
        break;
    case BusEvent::none: break;
    }
    set_power();
    notify_pins();
}

// 向端口p的设备发TLM_IGNORE_COMMAND。none／reset时设备应答TLM_OK并回写速率；reset时设备同时回到默认地址0，对应USB总线复位。
// 端口1是内部以太网控制器：恒应答，速率为高速（支持高速与全速，p.4），reset使其回到未编址状态。
void LAN9514::probe(unsigned p, BusEvent ev, bool watch) {
    if (p == kEthPort) {
        if (ev == BusEvent::reset) eth_usb_reset();
        return;
    }
    Speed speed = upstream_hs_ ? Speed::high : Speed::full;
    const sc_event* changed = nullptr;
    const bool present = interconnect::usb::send_event(downstream[p - 2], ev, speed, &changed);
    if (watch) interconnect::usb::watch_attachment(changed, [this, p] { probe(p, BusEvent::none); });
    if (ev != BusEvent::none && ev != BusEvent::reset) return;
    auto& port = port_[p];
    if (port.attached != present) {
        port.attached = present;
        if (port.power) port.c_connection = true;
        if (!present) {
            ++port_gen_[p];
            port.busy = port.enabled = port.resetting = port.suspended = false;
        }
        set_power();
        notify_pins();
    }
    port.speed = speed;
}

// 数据回写：按数据阶段长度（载荷data_length）截断，实际长度写入扩展。
void LAN9514::reply(tlm_generic_payload& trans, UsbExtension& e, const uint8_t* src, unsigned len) {
    const unsigned m = std::min<unsigned>(len, trans.get_data_length());
    std::copy(src, src + m, trans.get_data_ptr());
    e.actual_length = m;
}

// 端口p设备经本集线器的有效速率：全速集线器（上游为全速主机或HS_DISABLE）下，高速设备只能以全速工作（USB 2.0 §11.8）。
LAN9514::Speed LAN9514::eff_speed(unsigned p) const {
    const Speed s = port_[p].speed;
    return (!upstream_hs_ && s == Speed::high) ? Speed::full : s;
}

// ---- 集线器自身的请求（USB 2.0 §9.4、§11.24）----
// 标准请求按类型位（bit6:5）分流：0标准、1集线器类；厂商请求未建模，返回STALL。
LAN9514::Handshake LAN9514::hub_request(tlm_generic_payload& trans, UsbExtension& e) {
    const unsigned type = (e.setup.bmRequestType >> 5) & 3;
    if (type == 0) return hub_standard(trans, e);
    if (type == 1) return hub_class(trans, e);
    return Handshake::stall;
}

// 标准请求（只处理接收者为设备的请求，以及接口0）：
//   SET_ADDRESS、SET_CONFIGURATION（0或1）、GET_CONFIGURATION、GET_STATUS、SET/CLEAR_FEATURE（DEVICE_REMOTE_WAKEUP只存储）、
//   GET_DESCRIPTOR（设备、配置、设备限定符；字符串描述符来自EEPROM，未建模）、GET/SET_INTERFACE（备用设置1＝多TT，需MTT_ENABLE，USB 2.0 §11.23.1）。
//   TEST_MODE与SET_DESCRIPTOR未建模，警告并STALL。
LAN9514::Handshake LAN9514::hub_standard(tlm_generic_payload& trans, UsbExtension& e) {
    const SetupPacket& s = e.setup;
    const uint8_t rt = s.bmRequestType;
    uint8_t buf[96];
    switch (s.bRequest) {
    case 5:  // SET_ADDRESS
        if (rt != 0x00) break;
        hub_addr_ = uint8_t(s.wValue);
        return Handshake::ack;
    case 9:  // SET_CONFIGURATION：非0为已配置；配置时备用设置回到0（单TT）
        if (rt != 0x00 || s.wValue > 1) break;
        configured_ = s.wValue != 0;
        alt_multi_ = false;
        set_power();
        return Handshake::ack;
    case 8:  // GET_CONFIGURATION
        if (rt != 0x80) break;
        buf[0] = configured_ ? 1 : 0;
        reply(trans, e, buf, 1);
        return Handshake::ack;
    case 0:  // GET_STATUS(device)：bit0自供电，bit1远程唤醒
        if (rt != 0x80) break;
        buf[0] = uint8_t((effective_self_powered() ? 1 : 0) | (remote_wakeup_ ? 2 : 0));
        buf[1] = 0;
        reply(trans, e, buf, 2);
        return Handshake::ack;
    case 1:  // CLEAR_FEATURE(device)
    case 3:  // SET_FEATURE(device)
        if (rt != 0x00) break;
        if (s.wValue == 1) {  // DEVICE_REMOTE_WAKEUP
            remote_wakeup_ = s.bRequest == 3;
            return Handshake::ack;
        }
        if (s.wValue == 2 && s.bRequest == 3) SC_REPORT_WARNING("LAN9514", "TEST_MODE is not modelled");
        break;
    case 6: {  // GET_DESCRIPTOR
        if (rt != 0x80) break;
        const unsigned dtype = s.wValue >> 8, idx = s.wValue & 0xFF;
        unsigned len = 0;
        if (dtype == 1 && idx == 0) {
            len = device_descriptor(buf);
        } else if (dtype == 2 && idx == 0) {
            len = config_descriptor(buf);
        } else if (dtype == 6 && (hub_[CFG1] & 0x20) == 0) {  // 设备限定符：支持高速的集线器必须提供，USB 2.0 §9.6.2
            const uint8_t q[10] = {10, 6, 0x00, 0x02, 9, 0, uint8_t((hub_[CFG1] & 0x10) ? 2 : 1), 64, 1, 0};
            std::copy(q, q + 10, buf);
            len = 10;
        }
        if (len == 0) break;
        reply(trans, e, buf, len);
        return Handshake::ack;
    }
    case 7:  // SET_DESCRIPTOR
        SC_REPORT_WARNING("LAN9514", "SET_DESCRIPTOR is not modelled");
        break;
    case 10:  // GET_INTERFACE
        if (rt != 0x81 || s.wIndex != 0) break;
        buf[0] = alt_multi_ ? 1 : 0;
        reply(trans, e, buf, 1);
        return Handshake::ack;
    case 11:  // SET_INTERFACE：备用设置1选择多TT，仅在MTT_ENABLE=1时存在
        if (rt != 0x01 || s.wIndex != 0 || s.wValue > 1 || (s.wValue == 1 && (hub_[CFG1] & 0x10) == 0)) break;
        alt_multi_ = s.wValue == 1;
        return Handshake::ack;
    default: break;
    }
    return Handshake::stall;
}

// 集线器类请求（USB 2.0 §11.24.2）：接收者为设备时是集线器本身，为其他（3）时是端口。
//   GET_STATUS(hub)：wHubStatus bit1过流；LAN9514没有LOCAL_PWR引脚，bit0（本地电源丢失）恒为0。
//   CLEAR_FEATURE(hub)：C_HUB_LOCAL_POWER(0，无效果)、C_HUB_OVER_CURRENT(1)。集线器没有可设置的特性。
//   GET_DESCRIPTOR(hub)：wValue 0x2900。SET_DESCRIPTOR未建模，警告并STALL。
LAN9514::Handshake LAN9514::hub_class(tlm_generic_payload& trans, UsbExtension& e) {
    const SetupPacket& s = e.setup;
    if ((s.bmRequestType & 0x1F) == 3) return port_request(trans, e);
    if ((s.bmRequestType & 0x1F) != 0) return Handshake::stall;
    uint8_t buf[32];
    if (s.bmRequestType == 0xA0 && s.bRequest == 0) {  // GET_STATUS(hub)
        const uint16_t status = uint16_t(hub_oc_ ? 2 : 0);
        const uint16_t change = uint16_t(c_hub_oc_ ? 2 : 0);
        buf[0] = uint8_t(status);
        buf[1] = uint8_t(status >> 8);
        buf[2] = uint8_t(change);
        buf[3] = uint8_t(change >> 8);
        reply(trans, e, buf, 4);
        return Handshake::ack;
    }
    if (s.bmRequestType == 0x20 && s.bRequest == 1) {  // CLEAR_FEATURE(hub)
        if (s.wValue == 0) {
        } else if (s.wValue == 1) {
            c_hub_oc_ = false;
        } else {
            return Handshake::stall;
        }
        return Handshake::ack;
    }
    if (s.bmRequestType == 0xA0 && s.bRequest == 6 && s.wValue == 0x2900) {  // GET_DESCRIPTOR(hub)
        reply(trans, e, buf, hub_descriptor(buf));
        return Handshake::ack;
    }
    if (s.bmRequestType == 0x20 && s.bRequest == 7) SC_REPORT_WARNING("LAN9514", "SET_DESCRIPTOR(hub) is not modelled");
    return Handshake::stall;
}

// 端口类请求，wIndex为逻辑口号（1–N，禁用的口已被扣除）：
//   GET_STATUS：wPortStatus bit0连接、1使能、2挂起、3过流、4复位、8供电、9低速、10高速；wPortChange bit0–4为C_PORT_*。
//   SET_FEATURE：PORT_RESET(4)、PORT_POWER(8)、PORT_SUSPEND(2)；PORT_ENABLE(1)只能由复位使能，按确认处理但无效果。
//   CLEAR_FEATURE：PORT_ENABLE、PORT_SUSPEND（启动恢复）、PORT_POWER、C_PORT_*(16–20)。
//   CLEAR_TT_BUFFER(8)、RESET_TT(9)：确认，RESET_TT使该TT空闲。其余（GET_STATE、GET_TT_STATE、STOP_TT、PORT_TEST、PORT_INDICATOR）未建模。
LAN9514::Handshake LAN9514::port_request(tlm_generic_payload& trans, UsbExtension& e) {
    const SetupPacket& s = e.setup;
    if (s.wIndex < 1 || s.wIndex > n_logical_) return Handshake::stall;
    const unsigned p = phys_of_logical_[s.wIndex];
    PortState& ps = port_[p];
    const uint8_t rt = s.bmRequestType;
    if (rt == 0xA3 && s.bRequest == 0) {  // GET_STATUS(port)
        const bool conn = ps.power && ps.attached;
        const Speed sp = eff_speed(p);
        const uint16_t status = uint16_t((conn ? 0x001 : 0) | (ps.enabled ? 0x002 : 0) | (ps.suspended ? 0x004 : 0) |
                                         (ps.oc ? 0x008 : 0) | (ps.resetting ? 0x010 : 0) | (ps.power ? 0x100 : 0) |
                                         (conn && sp == Speed::low ? 0x200 : 0) | (conn && sp == Speed::high ? 0x400 : 0));
        const uint16_t change = uint16_t((ps.c_connection ? 0x01 : 0) | (ps.c_enable ? 0x02 : 0) | (ps.c_suspend ? 0x04 : 0) |
                                         (ps.c_oc ? 0x08 : 0) | (ps.c_reset ? 0x10 : 0));
        const uint8_t d[4] = {uint8_t(status), uint8_t(status >> 8), uint8_t(change), uint8_t(change >> 8)};
        reply(trans, e, d, 4);
        return Handshake::ack;
    }
    if (rt == 0x23 && s.bRequest == 3) {  // SET_FEATURE(port)
        switch (s.wValue) {
        case 1: return Handshake::ack;  // PORT_ENABLE：只能由复位使能，USB 2.0 §11.24.2.13
        case 2:                         // PORT_SUSPEND：仅使能的口可挂起；设备收到挂起事件，之后不再转发传输
            if (!ps.enabled) return Handshake::stall;
            if (!ps.suspended) {
                ps.suspended = true;
                probe(p, BusEvent::suspend);
                set_power();
            }
            return Handshake::ack;
        case 4:  // PORT_RESET：未供电或无设备不能复位；复位在后台线程完成
            if (!ps.power || !ps.attached) return Handshake::stall;
            if (ps.busy) return Handshake::ack;  // 正在复位或恢复：忽略
            ps.busy = true;
            ps.resetting = true;
            ps.enabled = false;
            ps.suspended = false;
            port_op_[p] = PortOp::reset;
            port_req_[p].notify(SC_ZERO_TIME);
            set_power();
            return Handshake::ack;
        case 8: set_port_power(p, true); return Handshake::ack;  // PORT_POWER
        case 21:
        case 22: SC_REPORT_WARNING("LAN9514", "PORT_TEST and PORT_INDICATOR are not modelled"); return Handshake::stall;
        default: return Handshake::stall;
        }
    }
    if (rt == 0x23 && s.bRequest == 1) {  // CLEAR_FEATURE(port)
        switch (s.wValue) {
        case 1:  // PORT_ENABLE
            ps.enabled = false;
            ps.suspended = false;
            set_power();
            return Handshake::ack;
        case 2:  // PORT_SUSPEND：清除即恢复，TDRSMDN后清挂起位并置C_PORT_SUSPEND
            if (ps.suspended && !ps.busy) {
                ps.busy = true;
                probe(p, BusEvent::resume);
                port_op_[p] = PortOp::resume;
                port_req_[p].notify(SC_ZERO_TIME);
            }
            return Handshake::ack;
        case 8: set_port_power(p, false); return Handshake::ack;  // PORT_POWER
        case 16: ps.c_connection = false; return Handshake::ack;
        case 17: ps.c_enable = false; return Handshake::ack;
        case 18: ps.c_suspend = false; return Handshake::ack;
        case 19: ps.c_oc = false; return Handshake::ack;
        case 20: ps.c_reset = false; return Handshake::ack;
        case 22: SC_REPORT_WARNING("LAN9514", "PORT_INDICATOR is not modelled"); return Handshake::stall;
        default: return Handshake::stall;
        }
    }
    if (rt == 0x23 && s.bRequest == 8) return Handshake::ack;  // CLEAR_TT_BUFFER：TT缓冲只在复位时清空，这里确认即可
    if (rt == 0x23 && s.bRequest == 9) {                       // RESET_TT：该TT空闲
        tt_free_[alt_multi_ ? p : 1] = sc_time_stamp();
        return Handshake::ack;
    }
    if ((rt == 0xA3 && (s.bRequest == 2 || s.bRequest == 10)) || (rt == 0x23 && s.bRequest == 11))
        SC_REPORT_WARNING("LAN9514", "GET_STATE, GET_TT_STATE and STOP_TT are not modelled");
    return Handshake::stall;
}

// 状态变化端点（端点1，中断IN，USB 2.0 §11.12.3）：返回位图，bit0为集线器变化，bit n为逻辑口n有变化；没有变化时NAK。
LAN9514::Handshake LAN9514::hub_status_endpoint(tlm_generic_payload& trans, UsbExtension& e) {
    unsigned bitmap = c_hub_oc_ ? 1 : 0;
    for (unsigned l = 1; l <= n_logical_; ++l) {
        const PortState& ps = port_[phys_of_logical_[l]];
        if (ps.c_connection || ps.c_enable || ps.c_suspend || ps.c_oc || ps.c_reset) bitmap |= 1u << l;
    }
    e.actual_length = 0;
    if (bitmap == 0) return Handshake::nak;
    const uint8_t b = uint8_t(bitmap);
    reply(trans, e, &b, 1);
    return Handshake::ack;
}

// ---- 集线器描述符（USB 2.0 §9.6、§11.23；内容取自配置字节）----
// 设备描述符：bDeviceClass 9；bDeviceProtocol：全速集线器0、高速单TT 1、高速多TT 2（USB 2.0表11-8）。字符串索引为0（EEPROM字符串未建模）。
unsigned LAN9514::device_descriptor(uint8_t* d) const {
    const uint8_t proto = upstream_hs_ ? ((hub_[CFG1] & 0x10) ? 2 : 1) : 0;
    const uint8_t dd[18] = {18, 1, 0x00, 0x02, 9, 0, proto, 64, hub_[VIDL], hub_[VIDM], hub_[PIDL], hub_[PIDM], hub_[DIDL], hub_[DIDM],
                            0, 0, 0, 1};
    std::copy(dd, dd + 18, d);
    return 18;
}

// 配置描述符＋接口0备用设置0（单TT）＋状态变化端点；MTT_ENABLE=1时再加备用设置1（多TT）与端点（USB 2.0 §11.23.1）。
// bmAttributes：总线供电0x80，自供电0xC0；bMaxPower取MAXPS（自供电）或MAXPB（总线供电），2 mA单位。
unsigned LAN9514::config_descriptor(uint8_t* d) const {
    const bool self = effective_self_powered();
    const bool mtt = (hub_[CFG1] & 0x10) != 0;
    const uint8_t ep[7] = {7, 5, 0x81, 3, 1, 0, uint8_t(upstream_hs_ ? 12 : 255)};  // 端点1 IN，中断，最大包1字节；bInterval 12（高速，256 µs）为模型假设
    unsigned n = 0;
    const unsigned total = 9 + 16 + (mtt ? 16 : 0);
    const uint8_t cd[9] = {9, 2, uint8_t(total), uint8_t(total >> 8), 1, 1, 0, uint8_t(self ? 0xC0 : 0x80),
                           uint8_t(self ? hub_[MAXPS] : hub_[MAXPB])};
    std::copy(cd, cd + 9, d + n);
    n += 9;
    const uint8_t if0[9] = {9, 4, 0, 0, 1, 9, 0, 1, 0};
    std::copy(if0, if0 + 9, d + n);
    n += 9;
    std::copy(ep, ep + 7, d + n);
    n += 7;
    if (mtt) {
        const uint8_t if1[9] = {9, 4, 0, 1, 1, 9, 0, 2, 0};
        std::copy(if1, if1 + 9, d + n);
        n += 9;
        std::copy(ep, ep + 7, d + n);
        n += 7;
    }
    return n;
}

// 集线器描述符（USB 2.0 §11.23.2.1）：bNbrPorts为向主机报告的口数；wHubCharacteristics bit1:0供电方式（CFG1 bit0：0成组、1逐口），
// bit2复合设备（CFG2 COMPOUND或NRD非0），bit4:3过流保护方式（CURRENT_SNS：0整体、1逐口、2无）；
// bPwrOn2PwrGood取PWRT（2 ms单位）；bHubContrCurrent取HCMCS／HCMCB（2 mA单位）换算为mA；
// DeviceRemovable按逻辑口号排列（NRD bit n＝物理口n非可拆卸），PortPwrCtrlMask全1。
unsigned LAN9514::hub_descriptor(uint8_t* d) const {
    const bool self = effective_self_powered();
    const uint8_t pw = (hub_[CFG1] & 1) ? 1 : 0;
    const bool compound = (hub_[CFG2] & 0x08) != 0 || hub_[NRD] != 0;
    const unsigned chars = pw | (compound ? 4u : 0u) | (((hub_[CFG1] >> 1) & 3u) << 3);
    uint8_t removable = 0;
    for (unsigned l = 1; l <= n_logical_; ++l)
        if ((hub_[NRD] >> phys_of_logical_[l]) & 1) removable |= uint8_t(1u << l);
    const unsigned cur = std::min<unsigned>(255, unsigned(self ? hub_[HCMCS] : hub_[HCMCB]) * 2);
    const uint8_t hd[9] = {9, 0x29, uint8_t(n_logical_), uint8_t(chars), uint8_t(chars >> 8), hub_[PWRT], uint8_t(cur), removable, 0xFF};
    std::copy(hd, hd + 9, d);
    return 9;
}

// ---- 内部以太网控制器：USB侧 ----
// 端口1的USB设备（p.5 §1.1.3：控制、中断、批量IN、批量OUT四个端点）。地址不匹配返回ADDRESS_ERROR（不是发给我的）；
// 控制传输始终有效，批量与中断端点在SET_CONFIGURATION之后才有效；端点号（IN 1、OUT 2、中断 3）为模型约定。
void LAN9514::eth_usb(tlm_generic_payload& trans) {
    UsbExtension& e = *trans.get_extension<UsbExtension>();
    if (e.device_address != eth_addr_) {
        trans.set_response_status(TLM_ADDRESS_ERROR_RESPONSE);
        return;
    }
    Handshake h;
    if (e.type == TransferType::control) h = eth_control(trans, e);
    else if (!eth_config_) h = Handshake::none;
    else if (e.type == TransferType::bulk && e.endpoint == 2 && !e.in) h = eth_bulk_out(trans, e);
    else if (e.type == TransferType::bulk && e.endpoint == 1 && e.in) h = eth_bulk_in(trans, e);
    else if (e.type == TransferType::interrupt && e.endpoint == 3 && e.in) h = eth_interrupt(trans, e);
    else h = Handshake::none;  // 没有这个端点
    e.handshake = h;
    trans.set_response_status(h == Handshake::none ? TLM_ADDRESS_ERROR_RESPONSE : TLM_OK_RESPONSE);
}

// 控制端点：
//   标准请求：SET_ADDRESS、SET/GET_CONFIGURATION、GET_STATUS（bit0自供电取配置标志bit0，bit1远程唤醒）、SET/CLEAR_FEATURE（DEVICE_REMOTE_WAKEUP，
//   仅配置标志bit2＝1时允许；CLEAR ENDPOINT_HALT确认）、GET_DESCRIPTOR（设备、配置、设备限定符）、GET/SET_INTERFACE（只有备用设置0）。
//   厂商请求（模型约定）：0xA0（bmRequestType 0x40）写寄存器、0xA1（0xC0）读寄存器，wIndex＝偏移，数据4字节小端；偏移不在最小集中STALL。
//   其他厂商请求（如统计量读取）未建模，警告并STALL。
LAN9514::Handshake LAN9514::eth_control(tlm_generic_payload& trans, UsbExtension& e) {
    const SetupPacket& s = e.setup;
    const uint8_t rt = s.bmRequestType;
    uint8_t buf[64];
    const unsigned type = (rt >> 5) & 3;
    if (type == 2) {
        if (rt == 0x40 && s.bRequest == 0xA0) {
            if (trans.get_data_length() < 4) return Handshake::stall;
            return eth_reg_write(s.wIndex, le32(trans.get_data_ptr())) ? Handshake::ack : Handshake::stall;
        }
        if (rt == 0xC0 && s.bRequest == 0xA1) {
            uint32_t v = 0;
            if (!eth_reg_read(s.wIndex, v)) return Handshake::stall;
            put_le32(buf, v);
            reply(trans, e, buf, 4);
            return Handshake::ack;
        }
        SC_REPORT_WARNING("LAN9514", "vendor request other than register read/write is not modelled");
        return Handshake::stall;
    }
    if (type != 0) return Handshake::stall;
    switch (s.bRequest) {
    case 5:  // SET_ADDRESS
        if (rt != 0x00) break;
        eth_addr_ = uint8_t(s.wValue);
        return Handshake::ack;
    case 9:  // SET_CONFIGURATION
        if (rt != 0x00 || s.wValue > 1) break;
        eth_config_ = s.wValue != 0;
        return Handshake::ack;
    case 8:  // GET_CONFIGURATION
        if (rt != 0x80) break;
        buf[0] = eth_config_ ? 1 : 0;
        reply(trans, e, buf, 1);
        return Handshake::ack;
    case 0:  // GET_STATUS(device)
        if (rt != 0x80) break;
        buf[0] = uint8_t((eth_flags_ & 1) | (eth_rw_ ? 2 : 0));
        buf[1] = 0;
        reply(trans, e, buf, 2);
        return Handshake::ack;
    case 1:  // CLEAR_FEATURE
    case 3:  // SET_FEATURE
        if (rt == 0x00 && s.wValue == 1 && (eth_flags_ & 4)) {  // DEVICE_REMOTE_WAKEUP，只存储
            eth_rw_ = s.bRequest == 3;
            return Handshake::ack;
        }
        if (rt == 0x02 && s.bRequest == 1 && s.wValue == 0) return Handshake::ack;  // CLEAR_FEATURE(ENDPOINT_HALT)：端点不会停止，确认
        break;
    case 6: {  // GET_DESCRIPTOR
        if (rt != 0x80) break;
        const unsigned dtype = s.wValue >> 8, idx = s.wValue & 0xFF;
        unsigned len = 0;
        if (dtype == 1 && idx == 0) {
            len = eth_device_descriptor(buf);
        } else if (dtype == 2 && idx == 0) {
            uint8_t big[64];
            len = eth_config_descriptor(big);
            reply(trans, e, big, len);
            return Handshake::ack;
        } else if (dtype == 6 && idx == 0) {  // 设备限定符：高速设备必须提供，USB 2.0 §9.6.2
            const uint8_t q[10] = {10, 6, 0x00, 0x02, 0xFF, 0, 0xFF, 64, 1, 0};
            std::copy(q, q + 10, buf);
            len = 10;
        }
        if (len == 0) break;
        reply(trans, e, buf, len);
        return Handshake::ack;
    }
    case 10:  // GET_INTERFACE
        if (rt != 0x81 || s.wIndex != 0) break;
        buf[0] = 0;
        reply(trans, e, buf, 1);
        return Handshake::ack;
    case 11:  // SET_INTERFACE：只有备用设置0
        if (rt != 0x01 || s.wIndex != 0 || s.wValue != 0) break;
        return Handshake::ack;
    default: break;
    }
    return Handshake::stall;
}

// 设备描述符（USB 2.0 §9.6.1；字段值取Table 3-11 p.32与示例Table 3-13 p.35）：类FFh、子类00h、协议FFh（厂商自定义），端点0最大包64。
unsigned LAN9514::eth_device_descriptor(uint8_t* d) const {
    const uint8_t dd[18] = {18, 1, 0x00, 0x02, 0xFF, 0x00, 0xFF, 64, uint8_t(eth_vid_), uint8_t(eth_vid_ >> 8), uint8_t(eth_pid_),
                            uint8_t(eth_pid_ >> 8), uint8_t(eth_did_), uint8_t(eth_did_ >> 8), 0, 0, 0, 1};
    std::copy(dd, dd + 18, d);
    return 18;
}

// 配置描述符：配置(9)＋接口(9)＋3个端点(7×3)，共39字节（Table 3-13：总长0027h，1个接口，3个端点，类FFh/00h/FFh）。
// bmAttributes：bit7恒1，bit6自供电（配置标志bit0），bit5远程唤醒（配置标志bit2）；bMaxPower取json（Table 3-11）。
// 端点（模型约定）：0x81批量IN、0x02批量OUT、0x83中断IN；最大包：高速512／全速64；中断端点16字节，
// bInterval取配置的轮询间隔（全速1，高速4），按手册值原样写入。
unsigned LAN9514::eth_config_descriptor(uint8_t* d) const {
    const bool hs = upstream_hs_;
    const unsigned bulk_mps = hs ? 512 : 64;
    const uint8_t attr = uint8_t(0x80 | ((eth_flags_ & 1) ? 0x40 : 0) | ((eth_flags_ & 4) ? 0x20 : 0));
    const uint8_t cd[9] = {9, 2, 39, 0, 1, 1, 0, attr, eth_max_power_};
    const uint8_t ifd[9] = {9, 4, 0, 0, 3, 0xFF, 0x00, 0xFF, 0};
    const uint8_t ep1[7] = {7, 5, 0x81, 2, uint8_t(bulk_mps), uint8_t(bulk_mps >> 8), 0};
    const uint8_t ep2[7] = {7, 5, 0x02, 2, uint8_t(bulk_mps), uint8_t(bulk_mps >> 8), 0};
    const uint8_t ep3[7] = {7, 5, 0x83, 3, 16, 0, uint8_t(hs ? eth_hs_poll_ : eth_fs_poll_)};
    unsigned n = 0;
    for (const uint8_t* src : {cd, ifd}) {
        std::copy(src, src + 9, d + n);
        n += 9;
    }
    for (const uint8_t* src : {ep1, ep2, ep3}) {
        std::copy(src, src + 7, d + n);
        n += 7;
    }
    return n;
}

// 批量OUT（端点2，TX，模型约定）：数据 = TX_CMD_A(4，小端) TX_CMD_B(4，小端) 帧数据。
//   TX_CMD_A：bit10:0 缓冲区字节数、bit13 FIRST_SEG、bit12 LAST_SEG；只支持单段帧（两位都为1），否则警告并STALL。
//   TX_CMD_B：bit10:0 帧长（不含FCS）、bit12 DISABLE_PADDING、bit13 ADD_CRC_DISABLE（帧数据已含FCS）。
//   MAC在帧长不足60字节时补零到60（除非禁止），并追加FCS（除非禁止，此时不补零）；超过max_frame_bytes的帧丢弃并计数，USB传输仍应答。
// TX_ON为0或TX FIFO放不下整帧时NAK（主机重试）；帧进入TX FIFO（空间此时占用），USB传输结束后由tx_thread按线路速率发送。
LAN9514::Handshake LAN9514::eth_bulk_out(tlm_generic_payload& trans, UsbExtension& e) {
    const unsigned n = trans.get_data_length();
    const uint8_t* d = trans.get_data_ptr();
    e.actual_length = 0;
    if (!(tx_cfg_ & TXCFG_ON)) {
        ++stats_.tx_fifo_naks;
        return Handshake::nak;
    }
    const uint32_t cmd_a = le32(d), cmd_b = le32(d + 4);
    if ((cmd_a & 0x3000) != 0x3000) {
        SC_REPORT_WARNING("LAN9514", "multi-segment TX frames are not modelled");
        return Handshake::stall;
    }
    const unsigned avail = n > 8 ? n - 8 : 0;
    const unsigned len = std::min<unsigned>(cmd_b & 0x7FF, avail);
    std::vector<uint8_t> frame(d + 8, d + 8 + len);
    if (!(cmd_b & 0x2000)) {
        if (!(cmd_b & 0x1000) && frame.size() < min_frame_ - 4) frame.resize(min_frame_ - 4, 0);
        const uint32_t crc = crc32_fcs(frame.data(), frame.size());
        frame.resize(frame.size() + 4);
        put_le32(frame.data() + frame.size() - 4, crc);
    }
    e.actual_length = n;
    if (frame.size() > max_frame_) {
        ++stats_.tx_oversize;
        return Handshake::ack;
    }
    if (tx_used_ + frame.size() > tx_fifo_bytes_) {
        ++stats_.tx_fifo_naks;
        e.actual_length = 0;
        return Handshake::nak;
    }
    tx_used_ += frame.size();
    tx_new_ = std::make_shared<TxEntry>();
    tx_new_->frame = std::move(frame);
    tx_q_.push_back(tx_new_);  // 帧在上游口的传输结束时才置ready，见b_transport
    return Handshake::ack;
}

// 批量IN（端点1，RX，模型约定）：从RX FIFO头部取帧，每帧 RX状态字(4，小端) [RXDOFF个零字节] 帧(DA…FCS) [补零到4字节边界]。
//   RX状态字：bit29:16 帧长（含FCS）、bit13 广播、bit10 组播；错误帧在MAC中丢弃，bit15（ES）恒为0。
//   HW_CFG.MEF=0时一次传输取一帧；MEF=1时在主机缓冲区放得下的范围内取多帧。
//   RX FIFO空时NAK；主机缓冲区放不下头部那一帧时STALL，帧保留在FIFO中。
LAN9514::Handshake LAN9514::eth_bulk_in(tlm_generic_payload& trans, UsbExtension& e) {
    const unsigned n = trans.get_data_length();
    uint8_t* d = trans.get_data_ptr();
    e.actual_length = 0;
    if (rx_q_.empty()) return Handshake::nak;
    const bool mef = (hw_cfg_ & HW_MEF) != 0;
    std::size_t total = 0;
    unsigned count = 0;
    while (!rx_q_.empty()) {
        const RxEntry& r = rx_q_.front();
        if (total + r.bytes > n) break;
        std::fill(d + total, d + total + r.bytes, uint8_t(0));
        put_le32(d + total, r.status);
        std::copy(r.frame.begin(), r.frame.end(), d + total + 4 + r.rxdoff);
        total += r.bytes;
        rx_used_ -= r.bytes;
        rx_q_.pop_front();
        ++count;
        if (!mef) break;
    }
    if (count == 0) return Handshake::stall;
    e.actual_length = unsigned(total);
    return Handshake::ack;
}

// 中断IN（端点3，模型约定）：返回4字节（小端）INT_STS & INT_EP_CTL；没有使能的事件挂起时NAK。读中断端点不清除INT_STS，写1清除。
LAN9514::Handshake LAN9514::eth_interrupt(tlm_generic_payload& trans, UsbExtension& e) {
    const uint32_t v = int_sts_ & int_ep_ctl_;
    e.actual_length = 0;
    if (v == 0) return Handshake::nak;
    uint8_t b[4];
    put_le32(b, v);
    reply(trans, e, b, 4);
    return Handshake::ack;
}

// ---- 以太网控制器：寄存器（模型约定的最小集，EthReg枚举）----
bool LAN9514::eth_reg_read(unsigned offset, uint32_t& v) const {
    switch (offset) {
    case ID_REV: v = id_rev_; return true;
    case INT_STS: v = int_sts_; return true;
    case TX_CFG: v = tx_cfg_; return true;
    case HW_CFG: v = hw_cfg_; return true;
    case RX_FIFO_INF:
        v = uint32_t(std::min<std::size_t>(rx_used_, 0xFFFF)) | (uint32_t(std::min<std::size_t>(rx_q_.size(), 255)) << 16);
        return true;
    case PM_CTRL: v = pm_ctrl_; return true;
    case INT_EP_CTL: v = int_ep_ctl_; return true;
    case MAC_CR: v = mac_cr_; return true;
    case ADDRH: v = uint32_t((mac_ >> 32) & 0xFFFF); return true;
    case ADDRL: v = uint32_t(mac_ & 0xFFFFFFFFu); return true;
    case HASHH: v = hash_h_; return true;
    case HASHL: v = hash_l_; return true;
    default: return false;
    }
}

// 写寄存器：ID_REV、RX_FIFO_INF只读（写入被忽略）；INT_STS写1清除；TX_CFG的FIFO_FLUSH清空TX FIFO；HW_CFG的SRST软复位；
// PM_CTRL改变挂起模式时立即更新功耗；MAC_CR的TXEN置位唤醒发送线程。
bool LAN9514::eth_reg_write(unsigned offset, uint32_t v) {
    switch (offset) {
    case ID_REV:
    case RX_FIFO_INF: return true;
    case INT_STS: int_sts_ &= ~v; return true;
    case TX_CFG:
        tx_cfg_ = v & TXCFG_ON;
        if (v & TXCFG_FLUSH) {
            tx_q_.clear();
            tx_used_ = 0;
            ++tx_gen_;
        }
        return true;
    case HW_CFG:
        if (v & HW_SRST) {
            eth_soft_reset();
            return true;
        }
        hw_cfg_ = v & (HW_MEF | (3u << HW_RXDOFF_SHIFT));
        return true;
    case PM_CTRL:
        pm_ctrl_ = v & 0x60;
        set_power();
        return true;
    case INT_EP_CTL: int_ep_ctl_ = v; return true;
    case MAC_CR:
        mac_cr_ = v & (MAC_RXEN | MAC_TXEN | MAC_BCAST_DIS | MAC_PRMS | MAC_MCPAS);
        tx_ev_.notify(SC_ZERO_TIME);
        return true;
    case ADDRH: mac_ = (mac_ & 0xFFFFFFFFull) | (uint64_t(v & 0xFFFF) << 32); return true;
    case ADDRL: mac_ = (mac_ & ~0xFFFFFFFFull) | v; return true;
    case HASHH: hash_h_ = v; return true;
    case HASHL: hash_l_ = v; return true;
    default: return false;
    }
}

// 总线复位或端口1断电：USB地址0、未配置、远程唤醒特性清除；FIFO和寄存器不变（USB复位只重新加载MAC地址，p.32 §3.3，EEPROM未建模）。
void LAN9514::eth_usb_reset() {
    eth_addr_ = 0;
    eth_config_ = false;
    eth_rw_ = false;
}

// 软复位（HW_CFG.SRST）和nRESET：寄存器回复位值（PM_CTRL默认SUSPEND2，p.5），MAC地址回json默认，两个FIFO清空。
void LAN9514::eth_soft_reset() {
    int_sts_ = 0;
    int_ep_ctl_ = 0;
    tx_cfg_ = 0;
    hw_cfg_ = 0;
    pm_ctrl_ = 0x40;
    mac_cr_ = 0;
    mac_ = mac_default_;
    hash_h_ = hash_l_ = 0;
    tx_q_.clear();
    tx_used_ = 0;
    ++tx_gen_;
    rx_q_.clear();
    rx_used_ = 0;
}

unsigned LAN9514::suspend_mode() const {
    const unsigned m = (pm_ctrl_ >> 5) & 3;
    return m > 2 ? 2 : m;
}

// ---- 以太网控制器：MAC ----
// 地址过滤（p.1：1个48位完美地址、64位哈希组播、全部组播、混杂；反向过滤未建模）：
//   混杂（PRMS）全部接收；广播接收（除非MAC_CR.BCAST禁止）；组播在MCPAS或哈希位置位时接收；单播须等于本机MAC。
//   bcast／mcast返回帧类别，用于RX状态字。
bool LAN9514::accept_frame(const std::vector<uint8_t>& f, bool& bcast, bool& mcast) const {
    bcast = std::all_of(f.begin(), f.begin() + 6, [](uint8_t b) { return b == 0xFF; });
    mcast = !bcast && (f[0] & 1);
    if (mac_cr_ & MAC_PRMS) return true;
    if (bcast) return !(mac_cr_ & MAC_BCAST_DIS);
    if (mcast) {
        if (mac_cr_ & MAC_MCPAS) return true;
        const unsigned i = hash_index(f.data());
        return ((i < 32 ? hash_l_ : hash_h_) >> (i & 31)) & 1;
    }
    uint64_t da = 0;
    for (int i = 5; i >= 0; --i) da = (da << 8) | f[i];
    return da == mac_;
}

// eth_rx：一次b_transport = 一个以太网帧（DA…FCS）。帧末位到达时刻 = 线路时间之后（半双工时先等线路空闲），
// 然后依次：链路／RXEN／挂起检查 → 长度 → FCS → 地址过滤 → RX FIFO容量，通过则入队，否则按原因计数；最后等待一个帧间隔再返回。
// 链路断开时线路上没有帧：立即丢弃，不占用时间。RX FIFO溢出置INT_STS.RXDF。响应恒为OK，对端不能背压。
void LAN9514::eth_b_transport(tlm_generic_payload& trans, sc_time& delay) {
    if (!interconnect::ethernet::begin_frame(trans, delay)) return;
    trans.set_response_status(TLM_OK_RESPONSE);
    if (!link_) {
        ++stats_.rx_dropped_down;
        return;
    }
    const std::vector<uint8_t> f(trans.get_data_ptr(), trans.get_data_ptr() + trans.get_data_length());
    const bool frame_end = interconnect::ethernet::at_frame_end(trans);
    if (frame_end) {
        // Reception has finished on the peer's clock. Keep the local
        // half-duplex transmitter off the line until the IFG has elapsed.
        if (!phy_full_duplex_ && timing_enabled_)
            medium_free_ = std::max(medium_free_, sc_time_stamp() + ifg_time());
    } else {
        const sc_time wire = eth_wire_time(f.size());
        if (phy_full_duplex_) {
            eth_wait(wire);
        } else {
            const sc_time start = std::max(sc_time_stamp(), medium_free_);
            medium_free_ = start + wire + ifg_time();
            eth_wait(start + wire - sc_time_stamp());
        }
    }
    if (!(mac_cr_ & MAC_RXEN) || suspended_ || in_reset_ || !cfg_done_) {
        ++stats_.rx_dropped_down;
    } else if (f.size() < min_frame_ || f.size() > max_frame_) {
        ++stats_.rx_length_errors;
    } else if (crc32_fcs(f.data(), f.size() - 4) != le32(f.data() + f.size() - 4)) {
        ++stats_.rx_crc_errors;
    } else {
        bool bc = false, mc = false;
        if (!accept_frame(f, bc, mc)) {
            ++stats_.rx_filtered;
        } else {
            RxEntry r;
            r.rxdoff = (hw_cfg_ >> HW_RXDOFF_SHIFT) & 3;
            r.bytes = (4 + r.rxdoff + f.size() + 3) & ~std::size_t(3);
            r.status = (uint32_t(f.size()) << 16) | (bc ? 0x2000u : 0) | (mc ? 0x400u : 0);
            if (rx_used_ + r.bytes > rx_fifo_bytes_) {
                ++stats_.rx_fifo_overflow;
                int_sts_ |= INT_RXDF;
            } else {
                rx_used_ += r.bytes;
                r.frame = f;
                rx_q_.push_back(std::move(r));
                ++stats_.rx_frames;
            }
        }
    }
    if (frame_end) return;
    if (phy_full_duplex_) eth_wait(ifg_time());
    else eth_wait(medium_free_ - sc_time_stamp());
}

// eth_tx：从TX FIFO头部取已到齐的帧，线路时间（半双工时先等线路空闲）后帧末位离开，调用对端b_transport，再等待一个帧间隔；
// 帧在发送完成时才从TX FIFO释放。仅在TXEN置位、链路建立、未挂起且未复位时发送，其余时间帧留在FIFO中。
// 发送期间若FIFO被清空（FIFO_FLUSH、软复位），该帧作废。
void LAN9514::tx_thread() {
    for (;;) {
        if (tx_q_.empty() || !tx_q_.front()->ready || !(mac_cr_ & MAC_TXEN) || !link_ || suspended_ || in_reset_ || !cfg_done_) {
            wait(tx_ev_);
            continue;
        }
        std::vector<uint8_t> f = tx_q_.front()->frame;
        const unsigned gen = tx_gen_;
        const sc_time wire = eth_wire_time(f.size());
        if (phy_full_duplex_) {
            eth_wait(wire);
        } else {
            const sc_time start = std::max(sc_time_stamp(), medium_free_);
            medium_free_ = start + wire + ifg_time();
            eth_wait(start + wire - sc_time_stamp());
        }
        if (gen != tx_gen_) continue;
        interconnect::ethernet::deliver_at_frame_end(eth_tx, 0, f);
        ++stats_.tx_frames;
        tx_used_ -= f.size();
        tx_q_.pop_front();
        if (phy_full_duplex_) eth_wait(ifg_time());
        else eth_wait(medium_free_ - sc_time_stamp());
    }
}

// 一帧的线路时间：（帧字节数＋前导码SFD）×8 bit ÷ 链路速率（10或100 Mbit/s）。
sc_time LAN9514::eth_wire_time(std::size_t bytes) const {
    return sc_time(double((bytes + preamble_bytes_) * 8) / (phy_speed_ * 1e6), SC_SEC);
}

// 一个帧间隔：ifg_bits ÷ 链路速率（100 Mbit/s下960 ns）。
sc_time LAN9514::ifg_time() const { return sc_time(double(ifg_bits_) / (phy_speed_ * 1e6), SC_SEC); }

// 推进线路时间；timing_enabled为false时不推进。
void LAN9514::eth_wait(const sc_time& t) {
    if (timing_enabled_ && t > SC_ZERO_TIME) wait(t);
}

// ---- USB时间 ----
double LAN9514::bps_of(Speed s) const { return s == Speed::high ? hs_bps_ : s == Speed::full ? fs_bps_ : ls_bps_; }
unsigned LAN9514::overhead_of(Speed s) const { return s == Speed::high ? hs_overhead_ : s == Speed::full ? fs_overhead_ : ls_overhead_; }

// 每包最大数据字节（USB 2.0 §5）：控制HS／FS 64、LS 8；批量HS 512、FS 64；中断HS 1024、FS 64、LS 8。
// 设备的实际max packet size本模型不取，按上限分包（模型假设）。
unsigned LAN9514::max_packet(TransferType t, Speed s) const {
    if (s == Speed::low) return 8;
    if (s == Speed::full) return 64;
    return t == TransferType::bulk ? 512 : t == TransferType::interrupt ? 1024 : 64;
}

// 一次传输的线上时间：载荷字节 + 控制传输的8字节SETUP + 每个包的协议开销。
// 包数：控制传输为数据包数加SETUP和状态两包（无数据时只有两包）；批量与中断为数据包数（无数据或NAK时1个包）。
sc_time LAN9514::wire_time(unsigned n, TransferType t, double bps, unsigned mps, unsigned overhead) const {
    if (!timing_enabled_) return SC_ZERO_TIME;
    const bool control = t == TransferType::control;
    const unsigned data_packets = n ? (n + mps - 1) / mps : 0;
    const unsigned packets = control ? data_packets + 2 : std::max(1u, data_packets);
    const unsigned bytes = n + (control ? 8 : 0) + packets * overhead;
    return sc_time(bytes * 8.0 / bps, SC_SEC);
}

// 直接传输：上游占用一段线上时间；经中继到下游口时，下游口同时被占用，完成时刻含两次中继延迟。
// 集线器自身的请求（down_free为空）不经中继，不计中继延迟。
void LAN9514::direct_transfer(UsbExtension& e, unsigned n, TransferType t, sc_time* down_free, Speed s) {
    const sc_time d = wire_time(n, t, bps_of(s), max_packet(t, s), overhead_of(s));
    const sc_time relay = hub_delay_ + hub_delay_;
    interconnect::usb::reserve_link(e, upstream_free_, down_free, d, down_free ? relay : SC_ZERO_TIME);
}

// 全速／低速设备经高速集线器的分段事务（USB 2.0 §11.17–11.21）：上游 start-split（占用半段高速时间）→ 该口TT以设备速率执行
// → 上游 complete-split。多TT（接口备用设置1）时各口TT独立；单TT时所有口共用tt_free_[1]，传输串行（§11.23.1）。
void LAN9514::tt_transfer(UsbExtension& e, unsigned n, TransferType t, unsigned p, Speed s) {
    const sc_time hs = wire_time(n, t, hs_bps_, max_packet(t, Speed::high), hs_overhead_);
    const sc_time slow = wire_time(n, t, bps_of(s), max_packet(t, s), overhead_of(s));
    occupy(upstream_free_, hs * 0.5);
    interconnect::usb::reserve_link(e, tt_free_[alt_multi_ ? p : 1], nullptr, slow);
    occupy(upstream_free_, hs * 0.5);
    e.serialized = hs; // The next upstream hub sees the high-speed segment only.
}

// 占用资源：从资源空闲时刻或现在（取晚者）开始，持续duration，等待与占用时间都计入调用方的仿真时间。
void LAN9514::occupy(sc_time& free_at, sc_time duration) {
    free_at = std::max(sc_time_stamp(), free_at) + duration;
    spend(free_at - sc_time_stamp());
}

// 推进仿真时间；timing_enabled为false时不推进，功能运行中所有时间都为0。
void LAN9514::spend(sc_time t) {
    if (timing_enabled_ && t > SC_ZERO_TIME) wait(t);
}

// ---- 功耗 ----
// 单一3.3 V（p.38），功耗 = 3.3 V × 当前状态的电流（表4-1–4-4，典型值，“device only”）：
//   上游挂起：按PM_CTRL.SUS_MODE取SUSPEND0 74 mA／SUSPEND1 68 mA／SUSPEND2 4.2 mA（默认SUSPEND2，p.5）；
//   工作：100BASE-TX＋USB高速 288 mA；10BASE-T＋USB高速 243 mA；10BASE-T＋USB全速 180 mA；
//         100BASE-TX＋USB全速手册没有，按 288−(243−180)＝225 mA 推算（模型假设）；
//   链路断开时取10BASE-T行（手册没有无链路数据，模型假设）；nRESET有效取SUSPEND2（模型假设）。
// 手册的工作电流是“最大同时流量”下的测量值，模型不区分有无流量。
void LAN9514::set_power() {
    account();
    double icc;
    if (in_reset_) {
        icc = icc_susp2_;
    } else if (suspended_ && cfg_done_) {
        const unsigned m = suspend_mode();
        icc = m == 0 ? icc_susp0_ : m == 1 ? icc_susp1_ : icc_susp2_;
    } else {
        const bool fast = link_ && phy_speed_ == 100;
        icc = upstream_hs_ ? (fast ? icc_100_hs_ : icc_10_hs_) : (fast ? icc_100_fs_ : icc_10_fs_);
    }
    power_now_mw_ = vdd_ * icc;
}

// 能耗积分：从上次结算时刻到现在，按当前功率累加。mW×s×1e6 = nJ。
void LAN9514::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += power_now_mw_ * (now - power_since_).to_seconds() * 1e6;
    power_since_ = now;
}
