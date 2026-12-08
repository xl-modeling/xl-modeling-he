// USB2514B USB 2.0 四口集线器 —— 实现
//
// 结构：
//   上游口   b_transport：控制传输先看是否是集线器自身（含状态变化端点），否则广播到已使能的下游口，地址匹配者应答。
//   下游口   逐口调用下游设备的b_transport；无设备应答时TLM响应为ADDRESS_ERROR。
//   时间     direct_transfer／tt_transfer按包计算线上时间，用“占用至”时刻表示上游、各下游口和各TT的竞争。
//   生命周期 lifecycle：RESET_N释放 → 恢复500 µs → 读strap（或等待SMBus写USB_ATTACH）→ 连接上游。
//   端口     复位与恢复由每口一个后台线程完成（sc_spawn）；过流经OC_TIMER滤波后断电。
//   引脚     输出引脚只由drive_pins写，其他进程通过pins_ev_请求更新。
//   功耗     set_power按复位／挂起／未配置／已配置（口数）查表，account对时间积分得能耗。
// 手册页码均指USB251xB/xBi DS00001692E（印刷页码与PDF页码一致），见doc/USB251xB_USB251xBi.pdf。
// 手册没有的部分（集线器类请求、端口状态位、TT分段事务）取自USB 2.0规范第9、11章，在注释中标“USB 2.0”。
#include "usb2514b.h"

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

// 手册§5.1寄存器表中有定义的地址：00h–CFh、D0h、F6h、F8h、FAh、FBh、FCh、FFh（p.19–20）；其余地址SMBus无响应（§5.3.2.3）
bool valid_reg(unsigned a) {
    return a <= 0xD0 || a == 0xF6 || a == 0xF8 || a == 0xFA || a == 0xFB || a == 0xFC || a == 0xFF;
}
}  // namespace

// 构造：读json → 注册TLM回调 → 生成寄存器默认值 → 注册进程 → 启动每口一个后台线程
// 下游口的连接在仿真开始时由start_of_simulation探测，此时绑定关系已经完成。
USB2514B::USB2514B(sc_module_name name, const std::string& config_file)
    : sc_module(name), upstream("upstream"), smbus("smbus") {
    load_config(config_file);
    upstream.register_b_transport(this, &USB2514B::b_transport);
    smbus.register_b_transport(this, &USB2514B::smbus_b_transport);
    upstream_hs_ = upstream_hs_default_;
    load_defaults();
    for (unsigned p = 1; p <= kPorts; ++p) phys_of_logical_[p] = p;  // 配置完成前按4个口全部报告
    n_logical_ = kPorts;

    SC_METHOD(on_reset_n);  // 仿真开始时也运行一次，按RESET_N初始电平决定是否处于复位
    sensitive << reset_n;
    SC_THREAD(lifecycle);
    SC_METHOD(on_vbus);
    sensitive << vbus_det;
    dont_initialize();
    SC_METHOD(on_local_pwr);
    sensitive << local_pwr;
    dont_initialize();
    SC_METHOD(on_ocs);
    for (unsigned i = 0; i < kPorts; ++i) sensitive << ocs_n[i];
    sensitive << oc_ev_;
    dont_initialize();
    SC_METHOD(drive_pins);
    sensitive << pins_ev_;
    for (unsigned p = 1; p <= kPorts; ++p) sc_spawn(sc_bind(&USB2514B::port_proc, this, p), sc_gen_unique_name("port"));
    set_power();
}

// 读json：基本信息直接取值，功能配置与性能参数经param()检查范围
// timing_enabled为false时，所有时间参数直接置0，后面的代码不再区分
void USB2514B::load_config(const std::string& config_file) {
    std::ifstream f(config_file);
    if (!f) throw std::runtime_error("cannot open config file: " + config_file);
    const json cfg = json::parse(f);

    // 基本信息，供get_*接口读取
    name_ = cfg.at("name").at("value").get<std::string>();
    version_ = cfg.at("version").at("value").get<double>();
    latency_ns_ = cfg.at("latency").at("value").get<double>();
    typical_power_mw_ = cfg.at("power").at("value").get<double>();
    area_mm2_ = cfg.at("area").at("value").get<double>();

    // 功能配置参数（寄存器默认值，p.19–23）
    timing_enabled_ = cfg.at("timing_enabled").at("value").get<bool>();
    cfg_sel_ = unsigned(param<int>(cfg, "cfg_sel"));
    upstream_hs_default_ = cfg.at("upstream_hs_default").at("value").get<bool>();
    vid_ = uint16_t(param<int>(cfg, "vendor_id"));
    pid_ = uint16_t(param<int>(cfg, "product_id"));
    did_ = uint16_t(param<int>(cfg, "device_id"));
    self_powered_cfg_ = cfg.at("self_powered").at("value").get<bool>();
    hs_disable_cfg_ = cfg.at("hs_disable").at("value").get<bool>();
    mtt_enable_cfg_ = cfg.at("multi_tt_enable").at("value").get<bool>();
    eop_disable_cfg_ = cfg.at("eop_disable").at("value").get<bool>();
    current_sns_cfg_ = unsigned(param<int>(cfg, "over_current_sense"));
    port_pwr_cfg_ = param<int>(cfg, "port_power_switching") != 0;
    dynamic_cfg_ = cfg.at("dynamic_power").at("value").get<bool>();
    oc_timer_cfg_ = unsigned(param<int>(cfg, "oc_timer"));
    compound_cfg_ = cfg.at("compound_device").at("value").get<bool>();
    cfg3_cfg_ = uint8_t(param<int>(cfg, "cfg_data_byte3"));
    strap_non_removable_ = unsigned(param<int>(cfg, "strap_non_removable"));
    strap_port_disable_ = unsigned(param<int>(cfg, "strap_port_disable"));
    strap_battery_ = unsigned(param<int>(cfg, "strap_battery_charging"));
    max_power_sp_ = uint8_t(param<int>(cfg, "max_power_self"));
    max_power_bp_ = uint8_t(param<int>(cfg, "max_power_bus"));
    hc_max_sp_ = uint8_t(param<int>(cfg, "hc_max_current_self"));
    hc_max_bp_ = uint8_t(param<int>(cfg, "hc_max_current_bus"));
    power_on_time_ = uint8_t(param<int>(cfg, "power_on_time"));
    smbus_addr_ = unsigned(param<int>(cfg, "smbus_address"));

    // 性能参数：USB线上时间、中继与复位
    hs_bps_ = param<double>(cfg, "hs_bit_rate");
    fs_bps_ = param<double>(cfg, "fs_bit_rate");
    ls_bps_ = param<double>(cfg, "ls_bit_rate");
    hs_overhead_ = unsigned(param<int>(cfg, "hs_overhead_bytes"));
    fs_overhead_ = unsigned(param<int>(cfg, "fs_overhead_bytes"));
    ls_overhead_ = unsigned(param<int>(cfg, "ls_overhead_bytes"));
    hub_delay_ = timing_enabled_ ? sc_time(param<double>(cfg, "hub_delay"), SC_NS) : SC_ZERO_TIME;
    reset_time_ = timing_enabled_ ? sc_time(param<double>(cfg, "port_reset_time"), SC_MS) : SC_ZERO_TIME;
    resume_time_ = timing_enabled_ ? sc_time(param<double>(cfg, "port_resume_time"), SC_MS) : SC_ZERO_TIME;
    recovery_time_ = timing_enabled_ ? sc_time(param<double>(cfg, "hw_recovery_time"), SC_US) : SC_ZERO_TIME;
    strap_attach_ = timing_enabled_ ? sc_time(param<double>(cfg, "strap_attach_time"), SC_US) : SC_ZERO_TIME;

    // 性能参数：供电与功耗（表6-2–6-7，p.41–42）
    vdd_ = param<double>(cfg, "supply_vdd33");
    icc_unconf_hs_ = param<double>(cfg, "icc_unconfigured_hs");
    icc_unconf_fs_ = param<double>(cfg, "icc_unconfigured_fs");
    icc_conf_hs_base_ = param<double>(cfg, "icc_configured_hs_base");
    icc_conf_hs_add_ = param<double>(cfg, "icc_configured_hs_per_port");
    icc_conf_fs_base_ = param<double>(cfg, "icc_configured_fs_base");
    icc_conf_fs_add_ = param<double>(cfg, "icc_configured_fs_per_port");
    icc_suspend_ = param<double>(cfg, "icc_suspend");
    icc_reset_ = param<double>(cfg, "icc_reset");
}

// ---- 外部可读信息 ----
// 构造时已从json缓存，这里直接返回，不再重复读文件
std::string USB2514B::get_name() const { return name_; }
double USB2514B::get_version() const { return version_; }
double USB2514B::get_latency() const { return latency_ns_; }
double USB2514B::get_power() const { return typical_power_mw_; }
double USB2514B::get_area() const { return area_mm2_; }

bool USB2514B::online() const { return !in_reset_ && cfg_done_ && vbus_det.read(); }

double USB2514B::energy_nj() {
    account();
    return energy_nj_;
}

// 仿真开始：相当于上电后的连接检测。绑定了设备的下游口探测一次；未绑定的口视为无设备（4口可以空缺）。
void USB2514B::start_of_simulation() {
    for (unsigned p = 1; p <= kPorts; ++p)
        if (downstream[p - 1].size() > 0) probe(p, BusEvent::none, true);
    set_power();
}

// ---- 寄存器文件（§5.1，p.19–32）----
// 默认值取自json（对应手册表中USB2514B列）；CFG_SEL为0或2时strap有效（§5.0 p.19：SMBus与EEPROM模式下strap无效），
// strap改写非可拆卸（09h）、端口禁用（0Ah／0Bh）和电池充电（D0h）；NON_REM非0时集线器自动报告为复合设备（p.23）。
// CFG_SEL=2在默认配置上覆盖为总线供电（Table 5-1）。
void USB2514B::load_defaults() {
    std::fill(regs_, regs_ + 256, uint8_t(0));
    regs_[0x00] = uint8_t(vid_);
    regs_[0x01] = uint8_t(vid_ >> 8);
    regs_[0x02] = uint8_t(pid_);
    regs_[0x03] = uint8_t(pid_ >> 8);
    regs_[0x04] = uint8_t(did_);
    regs_[0x05] = uint8_t(did_ >> 8);
    regs_[0x06] = uint8_t((self_powered_cfg_ ? 0x80 : 0) | (hs_disable_cfg_ ? 0x20 : 0) | (mtt_enable_cfg_ ? 0x10 : 0) |
                          (eop_disable_cfg_ ? 0x08 : 0) | ((current_sns_cfg_ & 3) << 1) | (port_pwr_cfg_ ? 1 : 0));
    regs_[0x07] = uint8_t((dynamic_cfg_ ? 0x80 : 0) | ((oc_timer_cfg_ & 3) << 4) | (compound_cfg_ ? 0x08 : 0));
    regs_[0x08] = cfg3_cfg_;
    regs_[0x0C] = max_power_sp_;
    regs_[0x0D] = max_power_bp_;
    regs_[0x0E] = hc_max_sp_;
    regs_[0x0F] = hc_max_bp_;
    regs_[0x10] = power_on_time_;
    if (cfg_sel_ != 1) {
        for (unsigned p = 1; p <= strap_non_removable_; ++p) regs_[0x09] |= uint8_t(1u << p);
        if (strap_non_removable_ > 0) regs_[0x07] |= 0x08;
        regs_[0x0A] = regs_[0x0B] = uint8_t(strap_port_disable_ << 1);
        regs_[0xD0] = uint8_t(strap_battery_ << 1);
    }
    if (cfg_sel_ == 2) regs_[0x06] &= uint8_t(~0x80);
}

bool USB2514B::effective_self_powered() const {
    if (regs_[0x07] & 0x80) return local_pwr.read();  // 动态供电：由LOCAL_PWR决定，06h bit7被忽略，§5.1.7
    return (regs_[0x06] & 0x80) != 0;
}

// 配置完成时锁存端口配置：按供电方式选0Ah（自供电）或0Bh（总线供电）禁用口，扣除后其余口按顺序重新编号（§5.1.11，标准模式）。
// 电池充电口（D0h）在配置完成后立即上电，不需要集线器被枚举（§4.1）。PortMap映射模式（08h bit3）未建模。
void USB2514B::latch_config() {
    const uint8_t dis = effective_self_powered() ? regs_[0x0A] : regs_[0x0B];
    n_logical_ = 0;
    for (unsigned p = 1; p <= kPorts; ++p) {
        port_[p].disabled = ((dis >> p) & 1) != 0;
        if (!port_[p].disabled) phys_of_logical_[++n_logical_] = p;
    }
    if (regs_[0x08] & 0x08) SC_REPORT_WARNING("USB2514B", "PortMap mapping mode is not modelled; standard port numbering is used");
    for (unsigned p = 1; p <= kPorts; ++p) {
        PortState& ps = port_[p];
        if (((regs_[0xD0] >> p) & 1) && !ps.disabled && !ps.oc && !ps.power) {
            ps.power = true;
            if (ps.attached) ps.c_connection = true;
        }
    }
}

// ---- 复位 ----
// RESET_N有效（§5.5.1）：端口断电（电池充电口除外）、事务终止、寄存器回默认、SMBus接口恢复。
void USB2514B::hardware_reset() {
    in_reset_ = true;
    cfg_done_ = false;
    operational_ = false;
    usb_attach_ = false;
    intf_pw_dn_ = false;
    load_defaults();
    bus_reset_state();
    for (unsigned p = 1; p <= kPorts; ++p) port_[p].disabled = false;
    for (unsigned p = 1; p <= kPorts; ++p) phys_of_logical_[p] = p;
    n_logical_ = kPorts;
    set_power();
    notify_pins();
}

// 上游总线复位（§5.5.2）：地址0、未配置、端口断电（电池充电口除外）、清空TT缓冲、退出挂起。
// 不向下游设备传播复位；端口的复位、挂起、变化位一并清除。
void USB2514B::bus_reset_state() {
    hub_addr_ = 0;
    configured_ = false;
    alt_multi_ = false;
    suspended_ = false;
    remote_wakeup_ = false;
    c_hub_local_power_ = c_hub_oc_ = false;
    for (unsigned p = 1; p <= kPorts; ++p) {
        PortState& ps = port_[p];
        ++port_gen_[p];
        ps.busy = false;
        ps.enabled = ps.resetting = ps.suspended = false;
        ps.c_connection = ps.c_enable = ps.c_suspend = ps.c_oc = ps.c_reset = false;
        if (!((regs_[0xD0] >> p) & 1)) ps.power = false;
        tt_free_[p] = sc_time_stamp();
    }
    set_power();
    notify_pins();
}

void USB2514B::on_reset_n() {
    if (!reset_n.read()) {
        hardware_reset();
    } else {
        in_reset_ = false;
        set_power();
        notify_pins();
    }
}

// VBUS_DET下降沿：上游VBUS消失，相当于集线器与主机断开，复位集线器状态（p.12）。
void USB2514B::on_vbus() {
    if (!vbus_det.read()) bus_reset_state();
    set_power();
    notify_pins();
}

// LOCAL_PWR变化（p.14、§5.1.8）：动态供电时集线器立即断开上游并移除所有下游供电，再按新的供电方式重新连接；
// 否则只在自供电配置下置C_HUB_LOCAL_POWER。重新连接的时间手册未给，模型按0处理。
void USB2514B::on_local_pwr() {
    if (regs_[0x07] & 0x80) {
        if (cfg_done_ && !in_reset_) {
            bus_reset_state();
            for (unsigned p = 1; p <= kPorts; ++p) port_[p].power = false;
            latch_config();
            ++reattach_count_;
        }
    } else if (cfg_done_ && (regs_[0x06] & 0x80)) {
        c_hub_local_power_ = true;
    }
    set_power();
    notify_pins();
}

// 生命周期：RESET_N释放后经500 µs恢复（§5.5.1），然后按配置方式读strap（默认配置，t5 3 µs，图5-1）
// 或等待SMBus写USB_ATTACH（§5.3，“无限期等待”），完成后连接上游。期间RESET_N再次有效则重新开始。
void USB2514B::lifecycle() {
    for (;;) {
        if (!reset_n.read()) wait(reset_n.posedge_event());
        wait(recovery_time_, reset_n.negedge_event());
        if (!reset_n.read()) continue;
        operational_ = true;
        if (cfg_sel_ == 1) {
            while (!usb_attach_ && reset_n.read()) wait(attach_ev_ | reset_n.negedge_event());
        } else {
            wait(strap_attach_, reset_n.negedge_event());
        }
        if (!reset_n.read()) continue;
        cfg_done_ = true;
        latch_config();
        set_power();
        notify_pins();
        wait(reset_n.negedge_event());
    }
}

// ---- 引脚 ----
// 输出引脚的唯一写入者：PRTPWR跟随端口供电；SUSP_IND＝已配置且未挂起；HS_IND＝以高速连接上游。
void USB2514B::drive_pins() {
    upstream_attached_.write(online());
    for (unsigned p = 1; p <= kPorts; ++p) prtpwr[p - 1].write(port_[p].power);
    susp_ind.write(online() && configured_ && !suspended_);
    hs_ind.write(online() && upstream_hs_);
}

// ---- 过流（§5.1.8 OC_TIMER；§4.1.1；USB 2.0 §11.12.5）----
// CURRENT_SNS：00成组（所有OCS_N或在一起，状态记在口1）、01逐口、1x不检测（p.22）。
// OCS_N有效持续超过OC_TIMER才算过流；过流时端口断电并禁用，置PORT_OVER_CURRENT与C_PORT_OVER_CURRENT；
// 输入恢复后状态位清除，同样置变化位。过流期间PORT_POWER不能再置位。
sc_time USB2514B::oc_filter() const {
    static const double ms[4] = {0.1, 4.0, 8.0, 16.0};  // OC_TIMER编码，p.23
    return timing_enabled_ ? sc_time(ms[(regs_[0x07] >> 4) & 3], SC_MS) : SC_ZERO_TIME;
}

void USB2514B::on_ocs() {
    const unsigned mode = (regs_[0x06] >> 1) & 3;
    if (mode >= 2) return;
    const sc_time now = sc_time_stamp(), filter = oc_filter();
    sc_time next;
    bool have = false;
    const unsigned groups = mode == 0 ? 1 : kPorts;
    for (unsigned g = 1; g <= groups; ++g) {
        bool low = !ocs_n[g - 1].read();
        if (mode == 0)
            for (unsigned i = 0; i < kPorts; ++i) low = low || !ocs_n[i].read();
        PortState& ps = port_[g];
        if (low) {
            if (!ps.oc && !ps.oc_pending) {
                ps.oc_pending = true;
                ps.oc_since = now;
            }
            if (ps.oc_pending) {
                if (now - ps.oc_since >= filter) {
                    ps.oc_pending = false;
                    apply_oc(g, true);
                } else if (!have || ps.oc_since + filter < next) {
                    next = ps.oc_since + filter;
                    have = true;
                }
            }
        } else {
            ps.oc_pending = false;
            if (ps.oc) apply_oc(g, false);
        }
    }
    if (have) oc_ev_.notify(next - now);
}

// 过流状态改变：成组时四个口同时改变并置C_HUB_OVER_CURRENT，逐口时只改变口p。
void USB2514B::apply_oc(unsigned p, bool asserted) {
    const bool ganged = ((regs_[0x06] >> 1) & 3) == 0;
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
        }
    }
    if (ganged) {
        hub_oc_ = asserted;
        c_hub_oc_ = true;
    }
    set_power();
    notify_pins();
}

// 端口供电：PORT_PWR=0时成组，所有口同步；过流的口不能上电；断电使端口回到未使能。禁用的口不上电。
void USB2514B::set_port_power(unsigned p, bool on) {
    const bool ganged = (regs_[0x06] & 1) == 0;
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
        }
    }
    set_power();
    notify_pins();
}

// ---- 端口后台线程 ----
// 复位（USB 2.0 §11.24.2.13）：TDRST期间不使能，结束后使能、置C_PORT_RESET，并向设备发总线复位（设备回到地址0、重新确定速率）。
// 恢复（§11.24.2.7.1.3）：ClearPortFeature(PORT_SUSPEND)后集线器驱动恢复信号TDRSMDN，结束后清挂起位并置C_PORT_SUSPEND。
// 主机在后台操作期间可继续访问集线器；操作中途断电、过流或复位使代数改变，操作作废。
void USB2514B::port_proc(unsigned p) {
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
//   其余 → 广播到所有已使能、未挂起的下游口，地址匹配的设备应答（TLM_OK），该口的速率决定时间。
// 高速集线器下，全速／低速设备经该口的TT完成，高速设备经中继完成；全速集线器下所有设备直接以全速／低速完成。
// 无设备应答时仍占用上游，响应为TLM_ADDRESS_ERROR。控制传输的数据阶段长度取载荷的data_length，与setup.wLength一致。
void USB2514B::b_transport(tlm_generic_payload& trans, sc_time& delay) {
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
        interconnect::usb::forward(downstream[p - 1], trans);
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
    if (s == Speed::high) direct_transfer(e, m, e.type, &downstream_free_[owner], Speed::high);
    else if (upstream_hs_) tt_transfer(e, m, e.type, owner, s);
    else direct_transfer(e, m, e.type, &downstream_free_[owner], s);
}

// 上游总线事件（TLM_IGNORE_COMMAND）：
//   reset  总线复位（§5.5.2）；ext.speed为主机速率能力，决定集线器工作为高速或全速集线器（HS_DISABLE=1时只能全速）；
//   suspend／resume 上游总线挂起／恢复（电流取表6-6）。
void USB2514B::bus_event(UsbExtension& e) {
    switch (e.event()) {
    case BusEvent::reset:
        bus_reset_state();
        upstream_hs_ = e.speed == Speed::high && (regs_[0x06] & 0x20) == 0;
        break;
    case BusEvent::suspend: suspended_ = true; break;
    case BusEvent::resume: suspended_ = false; break;
    case BusEvent::none: break;
    }
    set_power();
    notify_pins();
}

// 向下游口p发TLM_IGNORE_COMMAND。none／reset时设备应答TLM_OK并回写速率；reset置位时设备同时回到默认地址0，对应USB总线复位。
void USB2514B::probe(unsigned p, BusEvent ev, bool watch) {
    Speed speed = upstream_hs_ ? Speed::high : Speed::full;
    const sc_event* changed = nullptr;
    const bool present = interconnect::usb::send_event(downstream[p - 1], ev, speed, &changed);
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
void USB2514B::reply(tlm_generic_payload& trans, UsbExtension& e, const uint8_t* src, unsigned len) {
    const unsigned m = std::min<unsigned>(len, trans.get_data_length());
    std::copy(src, src + m, trans.get_data_ptr());
    e.actual_length = m;
}

// 端口p设备经本集线器的有效速率：全速集线器（上游为全速主机或HS_DISABLE）下，高速设备只能以全速工作（USB 2.0 §11.8）。
USB2514B::Speed USB2514B::eff_speed(unsigned p) const {
    const Speed s = port_[p].speed;
    return (!upstream_hs_ && s == Speed::high) ? Speed::full : s;
}

// ---- 集线器自身的请求（USB 2.0 §9.4、§11.24）----
// 标准请求按类型位（bit6:5）分流：0标准、1集线器类；厂商请求未建模，返回STALL。
USB2514B::Handshake USB2514B::hub_request(tlm_generic_payload& trans, UsbExtension& e) {
    const unsigned type = (e.setup.bmRequestType >> 5) & 3;
    if (type == 0) return hub_standard(trans, e);
    if (type == 1) return hub_class(trans, e);
    return Handshake::stall;
}

// 标准请求（只处理接收者为设备的请求，以及接口0）：
//   SET_ADDRESS、SET_CONFIGURATION（0或1）、GET_CONFIGURATION、GET_STATUS、SET/CLEAR_FEATURE（DEVICE_REMOTE_WAKEUP只存储）、
//   GET_DESCRIPTOR（设备、配置、字符串、设备限定符）、GET/SET_INTERFACE（备用设置1＝多TT，需MTT_ENABLE，USB 2.0 §11.23.1）。
//   TEST_MODE与SET_DESCRIPTOR未建模，警告并STALL。
USB2514B::Handshake USB2514B::hub_standard(tlm_generic_payload& trans, UsbExtension& e) {
    const SetupPacket& s = e.setup;
    const uint8_t rt = s.bmRequestType;
    uint8_t buf[96];
    switch (s.bRequest) {
    case 5:  // SET_ADDRESS
        if (rt != 0x00) break;
        hub_addr_ = uint8_t(s.wValue);
        return Handshake::ack;
    case 9:  // SET_CONFIGURATION：非0为已配置，影响功耗与SUSP_IND；配置时备用设置回到0（单TT）
        if (rt != 0x00 || s.wValue > 1) break;
        configured_ = s.wValue != 0;
        alt_multi_ = false;
        set_power();
        notify_pins();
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
        if (s.wValue == 2 && s.bRequest == 3) SC_REPORT_WARNING("USB2514B", "TEST_MODE is not modelled");
        break;
    case 6: {  // GET_DESCRIPTOR
        if (rt != 0x80) break;
        const unsigned dtype = s.wValue >> 8, idx = s.wValue & 0xFF;
        unsigned len = 0;
        if (dtype == 1 && idx == 0) {
            len = device_descriptor(buf);
        } else if (dtype == 2 && idx == 0) {
            len = config_descriptor(buf);
        } else if (dtype == 3) {
            len = string_descriptor(idx, buf);
        } else if (dtype == 6 && (regs_[0x06] & 0x20) == 0) {  // 设备限定符：支持高速的集线器必须提供，USB 2.0 §9.6.2
            const uint8_t q[10] = {10, 6, 0x00, 0x02, 9, 0, uint8_t((regs_[0x06] & 0x10) ? 2 : 1), 64, 1, 0};
            std::copy(q, q + 10, buf);
            len = 10;
        }
        if (len == 0) break;
        reply(trans, e, buf, len);
        return Handshake::ack;
    }
    case 7:  // SET_DESCRIPTOR
        SC_REPORT_WARNING("USB2514B", "SET_DESCRIPTOR is not modelled");
        break;
    case 10:  // GET_INTERFACE
        if (rt != 0x81 || s.wIndex != 0) break;
        buf[0] = alt_multi_ ? 1 : 0;
        reply(trans, e, buf, 1);
        return Handshake::ack;
    case 11:  // SET_INTERFACE：备用设置1选择多TT，仅在MTT_ENABLE=1时存在
        if (rt != 0x01 || s.wIndex != 0 || s.wValue > 1 || (s.wValue == 1 && (regs_[0x06] & 0x10) == 0)) break;
        alt_multi_ = s.wValue == 1;
        return Handshake::ack;
    default: break;
    }
    return Handshake::stall;
}

// 集线器类请求（USB 2.0 §11.24.2）：接收者为设备时是集线器本身，为其他（3）时是端口。
//   GET_STATUS(hub)：wHubStatus bit0本地电源丢失、bit1过流；wHubChange bit0、bit1为对应变化位。
//   CLEAR_FEATURE(hub)：C_HUB_LOCAL_POWER(0)、C_HUB_OVER_CURRENT(1)。集线器没有可设置的特性。
//   GET_DESCRIPTOR(hub)：wValue 0x2900。SET_DESCRIPTOR未建模，警告并STALL。
USB2514B::Handshake USB2514B::hub_class(tlm_generic_payload& trans, UsbExtension& e) {
    const SetupPacket& s = e.setup;
    if ((s.bmRequestType & 0x1F) == 3) return port_request(trans, e);
    if ((s.bmRequestType & 0x1F) != 0) return Handshake::stall;
    uint8_t buf[32];
    if (s.bmRequestType == 0xA0 && s.bRequest == 0) {  // GET_STATUS(hub)
        const bool lost = !local_pwr.read() && effective_self_powered();
        const uint16_t status = uint16_t((lost ? 1 : 0) | (hub_oc_ ? 2 : 0));
        const uint16_t change = uint16_t((c_hub_local_power_ ? 1 : 0) | (c_hub_oc_ ? 2 : 0));
        buf[0] = uint8_t(status);
        buf[1] = uint8_t(status >> 8);
        buf[2] = uint8_t(change);
        buf[3] = uint8_t(change >> 8);
        reply(trans, e, buf, 4);
        return Handshake::ack;
    }
    if (s.bmRequestType == 0x20 && s.bRequest == 1) {  // CLEAR_FEATURE(hub)
        if (s.wValue == 0) c_hub_local_power_ = false;
        else if (s.wValue == 1) c_hub_oc_ = false;
        else return Handshake::stall;
        return Handshake::ack;
    }
    if (s.bmRequestType == 0xA0 && s.bRequest == 6 && s.wValue == 0x2900) {  // GET_DESCRIPTOR(hub)
        reply(trans, e, buf, hub_descriptor(buf));
        return Handshake::ack;
    }
    if (s.bmRequestType == 0x20 && s.bRequest == 7) SC_REPORT_WARNING("USB2514B", "SET_DESCRIPTOR(hub) is not modelled");
    return Handshake::stall;
}

// 端口类请求，wIndex为逻辑口号（1–N，禁用的口已被扣除）：
//   GET_STATUS：wPortStatus bit0连接、1使能、2挂起、3过流、4复位、8供电、9低速、10高速；wPortChange bit0–4为C_PORT_*。
//   SET_FEATURE：PORT_RESET(4)、PORT_POWER(8)、PORT_SUSPEND(2)；PORT_ENABLE(1)只能由复位使能，按确认处理但无效果。
//   CLEAR_FEATURE：PORT_ENABLE、PORT_SUSPEND（启动恢复）、PORT_POWER、C_PORT_*(16–20)。
//   CLEAR_TT_BUFFER(8)、RESET_TT(9)：确认，RESET_TT使该TT空闲。其余（GET_STATE、GET_TT_STATE、STOP_TT、PORT_TEST、PORT_INDICATOR）未建模。
USB2514B::Handshake USB2514B::port_request(tlm_generic_payload& trans, UsbExtension& e) {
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
        case 22: SC_REPORT_WARNING("USB2514B", "PORT_TEST and PORT_INDICATOR are not modelled"); return Handshake::stall;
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
        case 22: SC_REPORT_WARNING("USB2514B", "PORT_INDICATOR is not modelled"); return Handshake::stall;
        default: return Handshake::stall;
        }
    }
    if (rt == 0x23 && s.bRequest == 8) return Handshake::ack;  // CLEAR_TT_BUFFER：TT缓冲只在复位时清空，这里确认即可
    if (rt == 0x23 && s.bRequest == 9) {                       // RESET_TT：该TT空闲
        tt_free_[alt_multi_ ? p : 1] = sc_time_stamp();
        return Handshake::ack;
    }
    if ((rt == 0xA3 && (s.bRequest == 2 || s.bRequest == 10)) || (rt == 0x23 && s.bRequest == 11))
        SC_REPORT_WARNING("USB2514B", "GET_STATE, GET_TT_STATE and STOP_TT are not modelled");
    return Handshake::stall;
}

// 状态变化端点（端点1，中断IN，USB 2.0 §11.12.3）：返回位图，bit0为集线器变化，bit n为逻辑口n有变化；没有变化时NAK。
USB2514B::Handshake USB2514B::hub_status_endpoint(tlm_generic_payload& trans, UsbExtension& e) {
    unsigned bitmap = (c_hub_local_power_ || c_hub_oc_) ? 1 : 0;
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

// ---- 描述符（USB 2.0 §9.6、§11.23；内容取自寄存器文件）----
// 设备描述符：bDeviceClass 9；bDeviceProtocol：全速集线器0、高速单TT 1、高速多TT 2（USB 2.0表11-8）。
unsigned USB2514B::device_descriptor(uint8_t* d) const {
    const bool strings = (regs_[0x08] & 1) != 0;
    const uint8_t proto = upstream_hs_ ? ((regs_[0x06] & 0x10) ? 2 : 1) : 0;
    const uint8_t dd[18] = {18, 1, 0x00, 0x02, 9, 0, proto, 64, regs_[0], regs_[1], regs_[2], regs_[3], regs_[4], regs_[5],
                            uint8_t(strings && regs_[0x13] ? 1 : 0), uint8_t(strings && regs_[0x14] ? 2 : 0),
                            uint8_t(strings && regs_[0x15] ? 3 : 0), 1};
    std::copy(dd, dd + 18, d);
    return 18;
}

// 配置描述符＋接口0备用设置0（单TT）＋状态变化端点；MTT_ENABLE=1时再加备用设置1（多TT）与端点（USB 2.0 §11.23.1）。
// bmAttributes：总线供电0x80，自供电0xC0；bMaxPower取寄存器0Ch（自供电）或0Dh（总线供电），2 mA单位。
unsigned USB2514B::config_descriptor(uint8_t* d) const {
    const bool self = effective_self_powered();
    const bool mtt = (regs_[0x06] & 0x10) != 0;
    const uint8_t ep[7] = {7, 5, 0x81, 3, 1, 0, uint8_t(upstream_hs_ ? 12 : 255)};  // 端点1 IN，中断，最大包1字节；bInterval 12（高速，256 µs）为模型假设
    unsigned n = 0;
    const unsigned total = 9 + 16 + (mtt ? 16 : 0);
    const uint8_t cd[9] = {9, 2, uint8_t(total), uint8_t(total >> 8), 1, 1, 0, uint8_t(self ? 0xC0 : 0x80),
                           uint8_t(self ? regs_[0x0C] : regs_[0x0D])};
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

// 集线器描述符（USB 2.0 §11.23.2.1）：wHubCharacteristics bit1:0供电方式（寄存器06h bit0：0成组、1逐口），bit2复合设备，
// bit4:3过流保护方式（CURRENT_SNS：0整体、1逐口、2无）；bPwrOn2PwrGood取寄存器10h（2 ms单位）；
// bHubContrCurrent取寄存器0Eh／0Fh（2 mA单位）换算为mA；DeviceRemovable按逻辑口号排列，PortPwrCtrlMask全1。
unsigned USB2514B::hub_descriptor(uint8_t* d) const {
    const bool self = effective_self_powered();
    const uint8_t pw = (regs_[0x06] & 1) ? 1 : 0;
    const bool compound = (regs_[0x07] & 0x08) != 0 || regs_[0x09] != 0;
    const unsigned chars = pw | (compound ? 4u : 0u) | (((regs_[0x06] >> 1) & 3u) << 3);
    uint8_t removable = 0;
    for (unsigned l = 1; l <= n_logical_; ++l)
        if ((regs_[0x09] >> phys_of_logical_[l]) & 1) removable |= uint8_t(1u << l);
    const unsigned cur = std::min<unsigned>(255, unsigned(self ? regs_[0x0E] : regs_[0x0F]) * 2);
    const uint8_t hd[9] = {9, 0x29, uint8_t(n_logical_), uint8_t(chars), uint8_t(chars >> 8), regs_[0x10], uint8_t(cur), removable, 0xFF};
    std::copy(hd, hd + 9, d);
    return 9;
}

// 字符串描述符（§5.1.18–5.1.25，p.26–27）：STRING_EN=1且长度非0时才存在；索引0为语言ID，1制造商，2产品，3序列号。
// 字符为UTF-16LE，每字符2字节，最多31个字符，直接取自寄存器。
unsigned USB2514B::string_descriptor(unsigned index, uint8_t* d) const {
    if ((regs_[0x08] & 1) == 0) return 0;
    if (index == 0) {
        const uint8_t l[4] = {4, 3, regs_[0x12], regs_[0x11]};
        std::copy(l, l + 4, d);
        return 4;
    }
    if (index > 3) return 0;
    const unsigned chars = std::min<unsigned>(31, regs_[0x12 + index]);
    if (chars == 0) return 0;
    const unsigned base = index == 1 ? 0x16 : index == 2 ? 0x54 : 0x92;
    d[0] = uint8_t(2 + 2 * chars);
    d[1] = 3;
    std::copy(regs_ + base, regs_ + base + 2 * chars, d + 2);
    return 2 + 2 * chars;
}

// ---- SMBus从机（§5.3，p.33–34）----
// 仅CFG_SEL=01、已过恢复时间且接口未掉电时有响应；地址须为0x2C。约定见头文件开头。
// 写保护：USB_ATTACH置位后00h–FEh不再被写入（命令仍被应答）；FFh的RESET位把寄存器恢复默认；
// INTF_PW_DN置位后接口不再应答，直到下次RESET_N。块长度1–32，无效协议不更新寄存器（§5.3.2.3）。
void USB2514B::smbus_b_transport(tlm_generic_payload& trans, sc_time&) {
    if (cfg_sel_ != 1 || !operational_ || intf_pw_dn_ || trans.get_address() != smbus_addr_) {
        trans.set_response_status(TLM_ADDRESS_ERROR_RESPONSE);
        return;
    }
    unsigned char* d = trans.get_data_ptr();
    const unsigned n = trans.get_data_length();
    trans.set_response_status(TLM_GENERIC_ERROR_RESPONSE);
    if (trans.get_command() == TLM_WRITE_COMMAND) {
        if (n == 1) {  // 块读前半段：只设寄存器指针
            if (!valid_reg(d[0])) return;
            smbus_ptr_ = d[0];
            trans.set_response_status(TLM_OK_RESPONSE);
            return;
        }
        const unsigned count = n >= 2 ? d[1] : 0;
        if (n < 3 || count < 1 || count > 32 || count != n - 2) return;  // 无效协议
        for (unsigned i = 0; i < count; ++i) {
            const unsigned a = unsigned(d[0]) + i;
            if (a > 0xFF || !valid_reg(a)) return;  // 寄存器地址无应答
            if (a == 0xFF) {
                const uint8_t v = d[2 + i];
                if (v & 0x02) {  // RESET：寄存器与SMBus接口恢复RESET_N时的默认值
                    load_defaults();
                }
                if ((v & 0x01) && !usb_attach_) {  // USB_ATTACH：连接上游并写保护
                    usb_attach_ = true;
                    attach_ev_.notify();
                }
                if (v & 0x04) intf_pw_dn_ = true;  // INTF_PW_DN：应答完成后接口掉电
            } else if (!usb_attach_) {
                regs_[a] = d[2 + i];
            }
            regs_[0xFF] = uint8_t((usb_attach_ ? 1 : 0) | (intf_pw_dn_ ? 4 : 0));
        }
    } else {
        const unsigned count = n >= 2 ? n - 1 : 0;
        if (count < 1 || count > 32) return;
        for (unsigned i = 0; i < count; ++i)
            if (unsigned(smbus_ptr_) + i > 0xFF || !valid_reg(unsigned(smbus_ptr_) + i)) return;
        d[0] = uint8_t(count);
        for (unsigned i = 0; i < count; ++i) d[1 + i] = regs_[smbus_ptr_ + i];
        smbus_ptr_ = uint8_t(smbus_ptr_ + count);
    }
    trans.set_response_status(TLM_OK_RESPONSE);
}

// ---- 时间 ----
double USB2514B::bps_of(Speed s) const { return s == Speed::high ? hs_bps_ : s == Speed::full ? fs_bps_ : ls_bps_; }
unsigned USB2514B::overhead_of(Speed s) const { return s == Speed::high ? hs_overhead_ : s == Speed::full ? fs_overhead_ : ls_overhead_; }

// 每包最大数据字节（USB 2.0 §5）：控制HS／FS 64、LS 8；批量HS 512、FS 64；中断HS 1024、FS 64、LS 8。
// 设备的实际max packet size本模型不取，按上限分包（模型假设）。
unsigned USB2514B::max_packet(TransferType t, Speed s) const {
    if (s == Speed::low) return 8;
    if (s == Speed::full) return 64;
    return t == TransferType::bulk ? 512 : t == TransferType::interrupt ? 1024 : 64;
}

// 一次传输的线上时间：载荷字节 + 控制传输的8字节SETUP + 每个包的协议开销。
// 包数：控制传输为数据包数加SETUP和状态两包（无数据时只有两包）；批量与中断为数据包数（无数据或NAK时1个包）。
sc_time USB2514B::wire_time(unsigned n, TransferType t, double bps, unsigned mps, unsigned overhead) const {
    if (!timing_enabled_) return SC_ZERO_TIME;
    const bool control = t == TransferType::control;
    const unsigned data_packets = n ? (n + mps - 1) / mps : 0;
    const unsigned packets = control ? data_packets + 2 : std::max(1u, data_packets);
    const unsigned bytes = n + (control ? 8 : 0) + packets * overhead;
    return sc_time(bytes * 8.0 / bps, SC_SEC);
}

// 直接传输：上游占用一段线上时间；经中继到下游口时，下游口同时被占用，完成时刻含两次中继延迟。
// 集线器自身的请求（down_free为空）不经中继，不计中继延迟。
void USB2514B::direct_transfer(UsbExtension& e, unsigned n, TransferType t, sc_time* down_free, Speed s) {
    const sc_time d = wire_time(n, t, bps_of(s), max_packet(t, s), overhead_of(s));
    const sc_time relay = hub_delay_ + hub_delay_;
    interconnect::usb::reserve_link(e, upstream_free_, down_free, d, down_free ? relay : SC_ZERO_TIME);
}

// 全速／低速设备经高速集线器的分段事务（USB 2.0 §11.17–11.21）：上游 start-split（占用半段高速时间）→ 该口TT以设备速率执行
// → 上游 complete-split。多TT（接口备用设置1）时各口TT独立；单TT时所有口共用tt_free_[1]，传输串行（§11.23.1）。
void USB2514B::tt_transfer(UsbExtension& e, unsigned n, TransferType t, unsigned p, Speed s) {
    const sc_time hs = wire_time(n, t, hs_bps_, max_packet(t, Speed::high), hs_overhead_);
    const sc_time slow = wire_time(n, t, bps_of(s), max_packet(t, s), overhead_of(s));
    occupy(upstream_free_, hs * 0.5);
    interconnect::usb::reserve_link(e, tt_free_[alt_multi_ ? p : 1], nullptr, slow);
    occupy(upstream_free_, hs * 0.5);
    e.serialized = hs; // The next upstream hub sees the high-speed segment only.
}

// 占用资源：从资源空闲时刻或现在（取晚者）开始，持续duration，等待与占用时间都计入调用方的仿真时间。
void USB2514B::occupy(sc_time& free_at, sc_time duration) {
    free_at = std::max(sc_time_stamp(), free_at) + duration;
    spend(free_at - sc_time_stamp());
}

// 推进仿真时间；timing_enabled为false时不推进，功能运行中所有时间都为0。
void USB2514B::spend(sc_time t) {
    if (timing_enabled_ && t > SC_ZERO_TIME) wait(t);
}

// ---- 功耗 ----
// 单一3.3 V电源（p.1、p.39）。状态取自表6-2–6-7（USB2514B典型值，p.41–42）：
//   RESET_N有效 750 µA；上游挂起 550 µA；未配置 45 mA（高速主机）／35 mA（全速主机）；
//   已配置：1个下游口的基础电流 70 mA（高速主机）／50 mA（全速主机），每增加一个口加 25 mA／8 mA。
// “下游口数”取已使能、有设备且未挂起的口数，至少按1个口计（手册只写“each additional downstream port”，口数含义为模型解释）。
void USB2514B::set_power() {
    account();
    double icc;
    if (in_reset_) {
        icc = icc_reset_;
    } else if (suspended_ && cfg_done_) {
        icc = icc_suspend_;
    } else if (!configured_) {
        icc = upstream_hs_ ? icc_unconf_hs_ : icc_unconf_fs_;
    } else {
        unsigned n = 0;
        for (unsigned p = 1; p <= kPorts; ++p)
            if (port_[p].enabled && port_[p].attached && !port_[p].suspended) ++n;
        n = std::max(n, 1u);
        icc = upstream_hs_ ? icc_conf_hs_base_ + (n - 1) * icc_conf_hs_add_ : icc_conf_fs_base_ + (n - 1) * icc_conf_fs_add_;
    }
    power_now_mw_ = vdd_ * icc;
}

// 能耗积分：从上次结算时刻到现在，按当前功率累加。mW×s×1e6 = nJ。
void USB2514B::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += power_now_mw_ * (now - power_since_).to_seconds() * 1e6;
    power_since_ = now;
}
