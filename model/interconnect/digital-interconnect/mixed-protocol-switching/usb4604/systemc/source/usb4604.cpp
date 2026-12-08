#include "../../../../protocols/i2c.h"
// USB4604 USB 2.0四口集线器（含HFC的USB→I2C桥）—— 实现
//
// 结构：
//   上游口   b_transport：控制传输先看是否是集线器自身或HFC，否则广播到已使能的下游口，地址匹配者应答。
//   下游口   broadcast逐口调用下游设备的b_transport；无设备应答时TLM响应为ADDRESS_ERROR。
//   时间     hs_transfer／tt_transfer按包计算线上时间，用“占用至”时刻表示上游、各下游口和各TT的竞争。
//   HFC      厂商请求 → I2C报文。I2C字节时间由从机按其i2c_clock计算，本模型只加HFC固件时间。
//   功耗     set_power按已使能端口的设备数与速率查表，account对时间积分得能耗。
// 时间只在b_transport中由wait()推进，因此调用方须在SC_THREAD中调用。
// 手册页码：USB4604 DS00001716A（doc/USB4604.pdf）；AN1941 DS00001941B（doc/AN1941.pdf）。
#include "usb4604.h"
#include <mutex>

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
}  // namespace

// 构造：读json → 注册上游TLM回调 → 置HFC口为内部固定口 → 按未配置状态计算初始功率
// 下游口的连接在仿真开始时由start_of_simulation探测，此时绑定关系已经完成。
USB4604::USB4604(sc_module_name name, const std::string& config_file)
    : sc_module(name), upstream("upstream"), i2c("i2c") {
    load_config(config_file);
    upstream.register_b_transport(this, &USB4604::b_transport);
    port_[kHfcPort].attached = true;  // HFC为内部口，不能拔出，速率为高速
    port_[kHfcPort].power = true;     // 上电后HFC口即供电，p.2
    set_power();
}

// 读json：基本信息直接取值，功能配置与性能参数经param()检查范围
// timing_enabled为false时，所有时间参数直接置0，后面的代码不再区分
void USB4604::load_config(const std::string& config_file) {
    std::ifstream f(config_file);
    if (!f) throw std::runtime_error("cannot open config file: " + config_file);
    const json cfg = json::parse(f);

    // 基本信息，供get_*接口读取
    name_ = cfg.at("name").at("value").get<std::string>();
    version_ = cfg.at("version").at("value").get<double>();
    latency_ns_ = cfg.at("latency").at("value").get<double>();
    typical_power_mw_ = cfg.at("power").at("value").get<double>();
    area_mm2_ = cfg.at("area").at("value").get<double>();

    // 功能配置参数
    timing_enabled_ = cfg.at("timing_enabled").at("value").get<bool>();
    multi_tt_ = cfg.at("multi_tt").at("value").get<bool>();
    hfc_vid_ = uint16_t(param<int>(cfg, "hfc_vid"));
    hfc_pid_ = uint16_t(param<int>(cfg, "hfc_pid"));
    i2c_max_bytes_ = unsigned(param<int>(cfg, "i2c_max_bytes"));
    hfc_i2c_hz_ = param<double>(cfg, "hfc_i2c_clock");

    // 性能参数：USB线上时间与中继
    hs_bps_ = param<double>(cfg, "hs_bit_rate");
    fs_bps_ = param<double>(cfg, "fs_bit_rate");
    hs_overhead_ = unsigned(param<int>(cfg, "hs_overhead_bytes"));
    fs_overhead_ = unsigned(param<int>(cfg, "fs_overhead_bytes"));
    hub_delay_ = timing_enabled_ ? sc_time(param<double>(cfg, "hub_delay"), SC_NS) : SC_ZERO_TIME;
    reset_time_ = timing_enabled_ ? sc_time(param<double>(cfg, "port_reset_time"), SC_MS) : SC_ZERO_TIME;
    firmware_time_ = timing_enabled_ ? sc_time(param<double>(cfg, "hfc_firmware_time"), SC_US) : SC_ZERO_TIME;

    // 性能参数：供电与功耗（Table 9.2）
    vbat_ = param<double>(cfg, "supply_vbat");
    vcore_ = param<double>(cfg, "supply_vddcorereg");
    ibat_hs_[0] = param<double>(cfg, "ibat_hs_1dev");
    ibat_hs_[1] = param<double>(cfg, "ibat_hs_2dev");
    ibat_hs_[2] = param<double>(cfg, "ibat_hs_4dev");
    icore_hs_[0] = param<double>(cfg, "icore_hs_1dev");
    icore_hs_[1] = param<double>(cfg, "icore_hs_2dev");
    icore_hs_[2] = param<double>(cfg, "icore_hs_4dev");
    ibat_fs_[0] = param<double>(cfg, "ibat_fs_1dev");
    ibat_fs_[1] = param<double>(cfg, "ibat_fs_2dev");
    ibat_fs_[2] = param<double>(cfg, "ibat_fs_4dev");
    icore_fs_[0] = param<double>(cfg, "icore_fs_1dev");
    icore_fs_[1] = param<double>(cfg, "icore_fs_2dev");
    icore_fs_[2] = param<double>(cfg, "icore_fs_4dev");
    ibat_unconf_ = param<double>(cfg, "ibat_unconfigured");
    icore_unconf_ = param<double>(cfg, "icore_unconfigured");
}

// ---- 外部可读信息 ----
// 构造时已从json缓存，这里直接返回，不再重复读文件
double USB4604::energy_nj() {
    account();
    return energy_nj_;
}

// 仿真开始：相当于上电后的连接检测。绑定了设备的下游口探测一次；未绑定的口视为无设备（4口可以空缺）。
void USB4604::start_of_simulation() {
    for (unsigned p = 1; p <= kPorts; ++p)
        if (downstream[p - 1].size() > 0) probe(p, false, true);
    set_power();
}

// ---- 上游口 ----
// 一次调用 = 一次完整USB传输（AN1941 §4，USB 2.0 §8）。路由顺序：
//   地址为集线器自身（默认0，直到SET_ADDRESS）且为控制传输 → hub_request，不占用下游；
//   地址为HFC（内部第5口，已使能，AN1941 p.2）且为控制传输 → hfc_request；
//   其余 → 高速下行广播到所有已使能下游口，地址匹配的设备应答（TLM_OK），该口的速率决定时间。
// 全速设备经该口的TT完成，高速设备经中继完成。无设备应答时仍占用上游，响应为TLM_ADDRESS_ERROR。
// 控制传输的数据阶段长度取载荷的data_length，与setup.wLength一致。
void USB4604::b_transport(tlm_generic_payload& trans, sc_time& delay) {
    UsbExtension* extension = interconnect::usb::begin(trans, delay);
    if (!extension) return;
    UsbExtension& e = *extension;
    if (trans.get_command() == TLM_IGNORE_COMMAND) {
        if (e.event() == BusEvent::suspend || e.event() == BusEvent::resume ||
            (e.event() == BusEvent::reset && e.speed != Speed::high)) {
            trans.set_response_status(TLM_COMMAND_ERROR_RESPONSE);
            return;
        }
        if (e.event() == BusEvent::reset) {
            hub_addr_ = 0;
            configured_ = false;
            reset_hfc();
            for (auto& port : port_) {
                ++port.generation;
                port.enabled = port.resetting = port.c_reset = false;
            }
            set_power();
        }
        e.speed = Speed::high;
        answer(trans, e, Handshake::ack);
        return;
    }
    if (e.type == TransferType::interrupt) {
        trans.set_response_status(TLM_COMMAND_ERROR_RESPONSE);
        return;
    }
    const unsigned n = trans.get_data_length();
    const bool control = e.type == TransferType::control;
    if (control && e.device_address == hub_addr_) {
        hs_transfer(e, n, true, nullptr);
        answer(trans, e, hub_request(trans, e));
        return;
    }
    if (control && port_[kHfcPort].enabled && e.device_address == hfc_addr_) {
        const auto session = i2c_session_;
        hs_transfer(e, n, true, nullptr);
        answer(trans, e, session->cancelled ? Handshake::none : hfc_request(trans, e));
        return;
    }
    unsigned owner = 0;
    for (unsigned p = 1; p <= kPorts && owner == 0; ++p) {
        if (!port_[p].enabled || !port_[p].attached) continue;
        trans.set_response_status(TLM_INCOMPLETE_RESPONSE);
        interconnect::usb::forward(downstream[p - 1], trans);
        if (trans.get_response_status() == TLM_OK_RESPONSE) owner = p;
    }
    if (owner == 0) {
        if (!e.forwarded) {
            hs_transfer(e, interconnect::usb::unanswered_bytes(e, n), control, nullptr);
        }
        answer(trans, e, Handshake::none);
        return;
    }
    const unsigned wire_bytes = interconnect::usb::forwarded_bytes(e, n, port_[owner].speed);
    if (port_[owner].speed == Speed::full) {
        tt_transfer(e, wire_bytes, control, owner);
    } else {
        hs_transfer(e, wire_bytes, control, &downstream_free_[owner]);
    }
}

// 探测下游口p（USB 2.0连接检测，复位后的速率确认）：TLM_IGNORE_COMMAND，不传输数据。
// 设备应答TLM_OK并回写速率；bus_reset置位时设备同时回到默认地址0，对应USB总线复位。
void USB4604::probe(unsigned p, bool bus_reset, bool watch) {
    Speed speed = Speed::high;
    const sc_event* changed = nullptr;
    const bool present = interconnect::usb::send_event(
        downstream[p - 1], bus_reset ? BusEvent::reset : BusEvent::none, speed, &changed) && speed != Speed::low;
    if (watch) interconnect::usb::watch_attachment(changed, [this, p] { probe(p, false); });
    auto& port = port_[p];
    if (port.attached != present) {
        ++port.generation;
        port.attached = present;
        if (port.power) port.c_connection = true;
        if (!present) port.enabled = port.resetting = false;
        set_power();
    }
    port.speed = speed;
}

// ---- 集线器自身的请求（USB 2.0 §9.4、§11.24）----
// 支持SET_ADDRESS、SET_CONFIGURATION和端口特性（GET_STATUS、SET/CLEAR_FEATURE）。
// 集线器与设备描述符请求未建模，返回STALL。
USB4604::Handshake USB4604::hub_request(tlm_generic_payload& trans, UsbExtension& e) {
    const SetupPacket& s = e.setup;
    if (s.bmRequestType == 0x00 && s.bRequest == 5) {  // SET_ADDRESS
        hub_addr_ = uint8_t(s.wValue);
        return Handshake::ack;
    }
    if (s.bmRequestType == 0x00 && s.bRequest == 9) {  // SET_CONFIGURATION，非0为已配置，影响功耗行
        configured_ = s.wValue != 0;
        set_power();
        return Handshake::ack;
    }
    const unsigned p = s.wIndex;
    if ((s.bmRequestType & 0x1F) == 0x03 && p >= 1 && p <= kHfcPort) {  // 收件人为端口，§11.24
        PortState& ps = port_[p];
        if (s.bmRequestType == 0xA3 && s.bRequest == 0) {  // GET_STATUS，§11.24.2.7
            const bool conn = ps.power && ps.attached;
            const uint16_t status = uint16_t((conn ? 0x001 : 0) | (ps.enabled ? 0x002 : 0) | (ps.resetting ? 0x010 : 0) |
                                             (ps.power ? 0x100 : 0) | (conn && ps.speed == Speed::high ? 0x400 : 0));
            const uint16_t change = uint16_t((ps.c_connection ? 0x001 : 0) | (ps.c_reset ? 0x010 : 0));
            const uint8_t bytes[] = {uint8_t(status), uint8_t(status >> 8),
                                     uint8_t(change), uint8_t(change >> 8)};
            e.actual_length = std::min<unsigned>(sizeof(bytes), trans.get_data_length());
            std::copy_n(bytes, e.actual_length, trans.get_data_ptr());
            return Handshake::ack;
        }
        if (s.bmRequestType == 0x23 && s.bRequest == 3 && s.wValue == 8) {  // SET_FEATURE(PORT_POWER)
            if (ps.attached && !ps.power) ps.c_connection = true;
            ps.power = true;
            set_power();
            return Handshake::ack;
        }
        if (s.bmRequestType == 0x23 && s.bRequest == 3 && s.wValue == 4) {  // SET_FEATURE(PORT_RESET)
            if (!ps.power || !ps.attached || ps.resetting) return Handshake::stall;
            return port_reset(p) ? Handshake::ack : Handshake::stall;
        }
        if (s.bmRequestType == 0x23 && s.bRequest == 1) {  // CLEAR_FEATURE
            if (s.wValue == 1) ps.enabled = false;                              // PORT_ENABLE
            else if (s.wValue == 8 && ps.power) { // PORT_POWER
                ++ps.generation;
                ps.power = ps.enabled = ps.resetting = false;
                if (p == kHfcPort) reset_hfc();
            }
            else if (s.wValue == 16) ps.c_connection = false;                   // C_PORT_CONNECTION
            else if (s.wValue == 20) ps.c_reset = false;                        // C_PORT_RESET
            set_power();
            return Handshake::ack;
        }
    }
    return Handshake::stall;  // 其余请求未建模
}

// SET_FEATURE(PORT_RESET)（USB 2.0 §11.24.2.13）：TDRST期间端口不使能，结束后使能并置C_PORT_RESET。
// 总线复位使下游设备回到默认地址0，因此结束时用bus_reset探测；HFC口复位后HFC回到地址0。
bool USB4604::port_reset(unsigned p) {
    PortState& ps = port_[p];
    if (p == kHfcPort) reset_hfc();
    const unsigned generation = ps.generation;
    ps.resetting = true;
    ps.enabled = false;
    set_power();
    spend(reset_time_);
    if (generation != ps.generation) return false;
    ps.resetting = false;
    if (p != kHfcPort) probe(p, true);
    if (generation != ps.generation || !ps.attached) return false;
    ps.enabled = true;
    ps.c_reset = true;
    set_power();
    return true;
}

void USB4604::reset_hfc() {
    i2c_session_->cancelled = true;
    i2c_session_ = std::make_shared<interconnect::i2c::ControllerSession>();
    i2c_enabled_ = false;
    i2c_transfer_.reset();
    hfc_addr_ = 0;
}

// ---- HFC（内部第5口，AN1941 §1、§4）----
// 标准请求：SET_ADDRESS、SET_CONFIGURATION、设备描述符（VID／PID来自json，AN1941 p.2）。
// 厂商请求（bmRequestType 0x41，AN1941表4-1）：0x70进入I2C直通；0x71写；0x72读。
// 其余厂商请求与标准的描述符请求返回STALL。
USB4604::Handshake USB4604::hfc_request(tlm_generic_payload& trans, UsbExtension& e) {
    const SetupPacket& s = e.setup;
    const unsigned n = trans.get_data_length();
    if (s.bmRequestType == 0x00 && s.bRequest == 5) {  // SET_ADDRESS
        hfc_addr_ = uint8_t(s.wValue);
        return Handshake::ack;
    }
    if (s.bmRequestType == 0x00 && s.bRequest == 9) return Handshake::ack;  // SET_CONFIGURATION，HFC无配置影响
    if (s.bmRequestType == 0x80 && s.bRequest == 6 && (s.wValue >> 8) == 1) {  // GET_DESCRIPTOR(device)
        const uint8_t desc[18] = {18, 1, 0x00, 0x02, 0, 0, 0, 64, uint8_t(hfc_vid_), uint8_t(hfc_vid_ >> 8),
                                  uint8_t(hfc_pid_), uint8_t(hfc_pid_ >> 8), 0, 0, 0, 0, 0, 1};
        const unsigned m = std::min<unsigned>(18, n);
        std::copy(desc, desc + m, trans.get_data_ptr());
        e.actual_length = m;
        return Handshake::ack;
    }
    if ((s.bmRequestType & 0x7F) != 0x41) return Handshake::stall;  // 厂商请求，接收者为设备
    const uint8_t flags = uint8_t(s.wValue >> 8);       // 控制标志：bit0 STOP，bit1 START，bit2 NACK，表4-2
    const uint8_t addr_byte = uint8_t(s.wValue);        // 7位地址左移一位，最低位为R/W
    switch (s.bRequest) {
    case 0x70:  // CMD_I2C_ENTER_PASSTHRU，§4.1，无数据阶段
        i2c_enabled_ = true;
        return Handshake::ack;
    case 0x71:  // CMD_I2C_WRITE，§4.3，数据阶段OUT
    case 0x72:  // CMD_I2C_READ，§4.4，数据阶段IN
        // 未进入直通、超过255字节、或地址最低位与命令方向不一致时STALL。
        // 方向检查是模型假设：AN1941示例中写地址为0x62、读地址为0x63（§5.2、§5.3）。
        if (!i2c_enabled_ || ((addr_byte & 1) != 0) != (s.bRequest == 0x72) || n > i2c_max_bytes_)
            return Handshake::stall;
        return i2c_command(trans, e, s.bRequest == 0x72, addr_byte >> 1, flags);
    default:
        return Handshake::stall;
    }
}

// 一条I2C直通命令：HFC固件时间 → I2C从机（独占HFC的I2C主控）。
// 下游已计 SCL 时只补伸钟和延迟注释；抽象从机及空总线由 HFC 按实际应答的字节数计时。
// 从机未应答（地址或数据）或I2C口未连接时，状态阶段返回STALL（AN1941 §4.3.1）。
// 有地址的分段保留重复 START 和 STOP；不带 START 的字节续传返回 STALL。
USB4604::Handshake USB4604::i2c_command(tlm_generic_payload& trans, UsbExtension& e, bool read, uint8_t addr7,
                                        uint8_t flags) {
    const unsigned n = trans.get_data_length();

    const auto session = i2c_session_;
    if (!(flags & 2)) return Handshake::stall; // No representation for an unaddressed continuation.
    const std::lock_guard<sc_mutex> lock(hfc_lock_);
    if (session->cancelled) return Handshake::none;
    spend(firmware_time_);
    if (session->cancelled) return Handshake::none;
    tlm_generic_payload i2c_t;
    i2c_t.set_command(read ? TLM_READ_COMMAND : TLM_WRITE_COMMAND);
    i2c_t.set_address(addr7);
    i2c_t.set_data_ptr(trans.get_data_ptr());
    i2c_t.set_data_length(n);
    i2c_t.set_response_status(TLM_INCOMPLETE_RESPONSE);
    auto* segment = new interconnect::i2c::Extension;
    i2c_t.set_extension(segment); // Owned by the payload.
    segment->repeated_start = bool(i2c_transfer_);
    if (!i2c_transfer_) i2c_transfer_ = std::make_shared<interconnect::i2c::ControllerSession>(session);
    segment->session = i2c_transfer_;
    segment->clock_hz = hfc_i2c_hz_;
    segment->stop = (flags & 1) != 0;
    segment->last_ack = (flags & 4) == 0;
    sc_time d = SC_ZERO_TIME;
    if (i2c.size() > 0) i2c->b_transport(i2c_t, d);
    else i2c_t.set_response_status(TLM_ADDRESS_ERROR_RESPONSE);
    if (session->cancelled) return Handshake::none;
    if (timing_enabled_) {
        if (!segment->target_clocked) {
            unsigned bytes = 1 + n;
            if (segment->nack_at >= 0) bytes = std::min(bytes, unsigned(segment->nack_at) + 1);
            else if (i2c_t.get_response_status() == TLM_ADDRESS_ERROR_RESPONSE) bytes = 1;
            d += sc_time(9.0 * bytes / hfc_i2c_hz_, SC_SEC);
        }
        d += sc_time(segment->stretch_s, SC_SEC);
        if (d != SC_ZERO_TIME) wait(d);
    }
    if (session->cancelled) return Handshake::none;
    const bool acked = i2c_t.get_response_status() == TLM_OK_RESPONSE;
    if (!acked || segment->stop) {
        // HFC terminates a failed command with STALL; the next command is a fresh START.
        // A target that saw no wire STOP must discard its staged frame without committing it.
        i2c_transfer_->cancelled = true;
        i2c_transfer_.reset();
    }
    e.actual_length = acked ? n : 0;
    return acked ? Handshake::ack : Handshake::stall;
}

// ---- 时间 ----
// 一次传输的线上时间：载荷字节 + 控制传输的8字节SETUP + 每个包的协议开销。
// 包数：控制传输为数据包数加SETUP和状态两包（无数据时只有两包）；批量传输为数据包数（无数据时1个零长度包）。
sc_time USB4604::wire_time(unsigned n, bool control, double bps, unsigned mps, unsigned overhead) const {
    if (!timing_enabled_) return SC_ZERO_TIME;
    const unsigned data_packets = n ? (n + mps - 1) / mps : 0;
    const unsigned packets = control ? data_packets + 2 : std::max(1u, data_packets);
    const unsigned bytes = n + (control ? 8 : 0) + packets * overhead;
    return sc_time(bytes * 8.0 / bps, SC_SEC);
}

// 高速传输：上游占用一段线上时间；经中继到下游口时，下游口同时被占用，完成时刻含两次中继延迟。
// 集线器自身与HFC的请求（down_free为空）不经中继，不计中继延迟。
void USB4604::hs_transfer(UsbExtension& e, unsigned n, bool control, sc_time* down_free) {
    const sc_time d = wire_time(n, control, hs_bps_, control ? 64 : 512, hs_overhead_);
    const sc_time relay = hub_delay_ + hub_delay_;
    interconnect::usb::reserve_link(e, upstream_free_, down_free, d, down_free ? relay : SC_ZERO_TIME);
}

// 全速传输（USB 2.0 分段事务）：上游 start-split（占用半段高速时间）→ 该口TT以全速执行 → 上游 complete-split。
// 多TT时各口TT独立，可与其他口并行；单TT时所有口共用tt_free_[1]，全速传输串行。
void USB4604::tt_transfer(UsbExtension& e, unsigned n, bool control, unsigned p) {
    const sc_time hs = wire_time(n, control, hs_bps_, 64, hs_overhead_);
    const sc_time fs = wire_time(n, control, fs_bps_, 64, fs_overhead_);
    occupy(upstream_free_, hs * 0.5);
    interconnect::usb::reserve_link(e, tt_free_[multi_tt_ ? p : 1], nullptr, fs);
    occupy(upstream_free_, hs * 0.5);
    e.serialized = hs; // The next upstream hub sees the high-speed segment only.
}

// 占用资源：从资源空闲时刻或现在（取晚者）开始，持续duration，等待与占用时间都计入调用方的仿真时间。
void USB4604::occupy(sc_time& free_at, sc_time duration) {
    free_at = std::max(sc_time_stamp(), free_at) + duration;
    spend(free_at - sc_time_stamp());
}

// 推进仿真时间；timing_enabled为false时不推进，功能运行中所有时间都为0。
void USB4604::spend(sc_time t) {
    if (timing_enabled_ && t > SC_ZERO_TIME) wait(t);
}

// ---- 功耗 ----
// 按Table 9.2（USB上游，典型，p.50）：未配置或无设备时取未配置行；有高速设备时按高速行（设备数1、2、4），
// 否则取全速行。3个设备取2与4的平均（模型假设）。功耗 = VBAT×IBAT + VDDCOREREG×IVDDCOREREG（V×mA=mW）。
double USB4604::row_value(const double* v, unsigned devices) {
    if (devices <= 1) return v[0];
    if (devices == 2) return v[1];
    if (devices == 3) return (v[1] + v[2]) / 2;
    return v[2];
}

// 按已使能且有设备的下游口数与速率重新计算当前功率。先按旧功率结算到现在，再换成新功率。
void USB4604::set_power() {
    account();
    unsigned hs = 0, fs = 0;
    for (unsigned p = 1; p <= kPorts; ++p) {
        if (!port_[p].enabled || !port_[p].attached) continue;
        if (port_[p].speed == Speed::high) ++hs;
        else ++fs;
    }
    double ib = ibat_unconf_, ic = icore_unconf_;
    if (configured_ && hs > 0) {
        ib = row_value(ibat_hs_, hs);
        ic = row_value(icore_hs_, hs);
    } else if (configured_ && fs > 0) {
        ib = row_value(ibat_fs_, fs);
        ic = row_value(icore_fs_, fs);
    }
    power_now_mw_ = vbat_ * ib + vcore_ * ic;
}

// 能耗积分：从上次结算时刻到现在，按当前功率累加。mW×s×1e6 = nJ。
void USB4604::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += power_now_mw_ * (now - power_since_).to_seconds() * 1e6;
    power_since_ = now;
}
