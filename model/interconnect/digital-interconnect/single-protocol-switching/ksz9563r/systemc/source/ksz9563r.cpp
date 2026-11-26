// KSZ9563R 三端口千兆以太网交换器 —— 实现
//
// 结构：
//   入口      ingress_b_transport：线路时间 → forward()判决 → 等待帧间隔后返回
//   交换引擎  forward()：长度与控制帧检查、VLAN表查询与过滤、学习、查表、泛洪或本地过滤、缓存记账、入队
//   出口      egress_thread：每口一个，由sc_spawn启动，按WRR或严格优先级取帧并在帧末位离开时调用对端
//   能耗      空载功耗按时间积分；每帧收发另计动态能耗
// 手册页码均指KSZ9563R Data Sheet DS00002419F（印刷页码与PDF页码一致），见doc/KSZ9563R.pdf。
#include "ksz9563r.h"

#include <algorithm>
#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

using json = nlohmann::json;
using namespace sc_core;
using namespace tlm;

namespace {
// 读取一个数值参数；有valid_range时检查取值范围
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

// 读取一个枚举参数（字符串）；取值必须在valid_range列出的选项之中
std::string enum_param(const json& cfg, const char* key) {
    const json& p = cfg.at(key);
    const std::string v = p.at("value").get<std::string>();
    bool ok = false;
    for (const json& option : p.at("valid_range"))
        if (option.get<std::string>() == v) ok = true;
    if (!ok) throw std::runtime_error(std::string("parameter out of valid_range: ") + key);
    return v;
}

// 帧中从off开始的6字节MAC地址，第一个字节在高位，p.32
uint64_t mac_at(const std::vector<uint8_t>& f, std::size_t off) {
    uint64_t m = 0;
    for (std::size_t i = 0; i < 6; ++i) m = m << 8 | f[off + i];
    return m;
}

// 组播／广播位：地址第一个字节的最低位，即48位值的bit40，p.32（组播源地址默认转发但不学习，p.78、p.29）
bool is_group(uint64_t mac) { return (mac >> 40 & 1) != 0; }

// 带IEEE 802.1Q标签：TPID 0x8100位于第12–13字节，p.33、p.37（标签格式与TPID）
bool is_tagged(const std::vector<uint8_t>& f) { return f[12] == 0x81 && f[13] == 0x00; }

// 标签中的VID（12位）：第14字节低4位与第15字节，p.31
unsigned vid_of(const std::vector<uint8_t>& f) { return unsigned(f[14] & 0x0F) << 8 | f[15]; }

// 标签中的PCP（802.1p优先级，3位）：第14字节高3位，p.35（图4-4）
unsigned pcp_of(const std::vector<uint8_t>& f) { return f[14] >> 5; }

// EtherType／长度字段：不带标签位于第12–13字节，带标签位于第16–17字节，p.37（图4-5）
uint16_t ethertype_of(const std::vector<uint8_t>& f, bool tagged) {
    const std::size_t off = tagged ? 16 : 12;
    return uint16_t(f[off] << 8 | f[off + 1]);
}

// MAC控制帧（PAUSE等）的目的地址：01-80-C2-00-00-01，p.28 Table 4-6 group 1、p.84
constexpr uint64_t kPauseDa = 0x0180C2000001ULL;
// MAC控制帧的EtherType：0x8808，p.84
constexpr uint16_t kMacControlType = 0x8808;

// CRC-CCITT（多项式0x1021，初值0xFFFF，不反转）对6字节MAC地址计算，取16位结果；p.28 Table 4-5，初值与比特顺序为模型假设
uint16_t crc16_mac(uint64_t mac) {
    uint16_t crc = 0xFFFF;
    for (int i = 5; i >= 0; --i) {
        crc ^= uint16_t((mac >> (8 * i)) & 0xFF) << 8;
        for (int b = 0; b < 8; ++b) crc = (crc & 0x8000) ? uint16_t((crc << 1) ^ 0x1021) : uint16_t(crc << 1);
    }
    return crc;
}
}  // namespace

// 构造：读json → 初始化地址表与VLAN表 → 注册入口回调 → 为每口启动一个出口线程
//   出口线程用sc_spawn启动，在仿真开始时即进入等待，不依赖任何外部激励。
KSZ9563R::KSZ9563R(sc_module_name name, const std::string& config_file) : sc_module(name) {
    load_config(config_file);
    for (unsigned p = 0; p < kPorts; ++p) {
        ingress[p].register_b_transport(this, &KSZ9563R::ingress_b_transport, int(p));
        sc_spawn(sc_bind(&KSZ9563R::egress_thread, this, p), sc_gen_unique_name("egress"));
    }
}

// 读json：基本信息直接取值，功能配置与性能参数经param()/enum_param()检查范围。
// 上电状态：地址表空；VLAN表仅VID 1有效且端口映射为全部3口、FID为0，其余项无效，p.31、p.101–103。
// 端口3的接口与速率按strap默认：MII，100 Mb/s，p.16–17。
void KSZ9563R::load_config(const std::string& config_file) {
    std::ifstream f(config_file);
    if (!f) throw std::runtime_error("cannot open config file: " + config_file);
    const json cfg = json::parse(f);

    // 基本信息，供get_*接口读取
    name_ = cfg.at("name").at("value").get<std::string>();
    version_ = cfg.at("version").at("value").get<double>();
    latency_ns_ = cfg.at("latency").at("value").get<double>();
    power_mw_ = cfg.at("power").at("value").get<double>();
    area_mm2_ = cfg.at("area").at("value").get<double>();

    // 功能配置：端口速率与接口
    timing_enabled_ = cfg.at("timing_enabled").at("value").get<bool>();
    for (unsigned p = 0; p < kPorts; ++p) {
        const std::string key = "port_speed_" + std::to_string(p + 1);
        speed_mbps_[p] = unsigned(std::stoi(enum_param(cfg, key.c_str())));
    }
    port3_interface_ = enum_param(cfg, "port3_interface");
    if (port3_interface_ != "RGMII" && speed_mbps_[2] > 100)  // MII、RMII只支持10／100 Mb/s，p.58–60
        throw std::runtime_error("port 3 MII/RMII does not support 1000 Mb/s");

    // 功能配置：VLAN、地址表、缓存、队列、巨帧
    vlan_enable_ = cfg.at("vlan_enable").at("value").get<bool>();
    ingress_vlan_filter_ = cfg.at("ingress_vlan_filter").at("value").get<bool>();
    egress_vlan_filter_ = cfg.at("egress_vlan_filter").at("value").get<bool>();
    hash_crc_ = enum_param(cfg, "hash_option") == "crc";
    aging_enabled_ = cfg.at("aging_enable").at("value").get<bool>();
    const unsigned age_period = param<int>(cfg, "age_period");
    const unsigned age_count = param<int>(cfg, "age_count");
    aging_ = sc_time(double(age_period * age_count), SC_SEC);  // 300 s：75 s×4，p.80、p.77
    alu_size_ = param<int>(cfg, "address_table_size");
    ways_ = param<int>(cfg, "address_table_ways");
    buckets_ = alu_size_ / ways_;
    alu_.assign(alu_size_, AluEntry{false, 0, 0, 0, SC_ZERO_TIME});
    buffer_bytes_ = param<int>(cfg, "buffer_size");
    for (unsigned i = 0; i < 8; ++i) {
        const std::string key = "priority_to_queue_" + std::to_string(i);
        priority_to_queue_[i] = param<int>(cfg, key.c_str());
    }
    queues_ = unsigned(std::stoi(enum_param(cfg, "queues")));
    strict_ = enum_param(cfg, "scheduler_mode") == "strict";
    for (unsigned q = 0; q < kQueues; ++q) {
        const std::string key = "wrr_weight_" + std::to_string(q);
        weight_[q] = param<int>(cfg, key.c_str());
    }
    jumbo_enable_ = cfg.at("jumbo_enable").at("value").get<bool>();
    mtu_payload_ = param<int>(cfg, "mtu_payload");
    filter_pause_ = cfg.at("filter_pause_frames").at("value").get<bool>();

    vlan_.assign(kVlanIds, VlanEntry{});
    vlan_[1] = VlanEntry{true, false, 0x07, 0};  // 上电：VID 1有效，全部3口，FID 0，p.31、p.102

    // 性能参数：时间、帧格式
    processing_ = timing_enabled_ ? sc_time(param<double>(cfg, "forward_processing_time"), SC_NS) : SC_ZERO_TIME;
    preamble_bytes_ = param<int>(cfg, "preamble_sfd_bytes");
    ifg_bits_ = param<int>(cfg, "ifg_bits");
    min_frame_ = param<int>(cfg, "min_frame_bytes");
    max_untagged_ = param<int>(cfg, "max_frame_untagged");
    max_tagged_ = param<int>(cfg, "max_frame_tagged");

    // 性能参数：功耗。各供电轨电流×电压求和得满载与空载功率（V×mA＝mW）；本器件无SGMII轨
    struct Rail { const char *v, *full, *idle; };
    const Rail rails[] = {
        {"v_avdd_h", "i_avdd_h_full", "i_avdd_h_idle"},
        {"v_vddio", "i_vddio_full", "i_vddio_idle"},
        {"v_avdd_l", "i_avdd_l_full", "i_avdd_l_idle"},
        {"v_dvdd_l", "i_dvdd_l_full", "i_dvdd_l_idle"},
    };
    double p_full = 0;
    for (const Rail& r : rails) {
        const double v = param<double>(cfg, r.v);
        p_idle_mw_ += v * param<double>(cfg, r.idle);
        p_full += v * param<double>(cfg, r.full);
    }
    // 动态能耗：满载与空载之差（mW）÷（3口×收发2方向＝6个1 Gb/s通道），即每比特的能耗（nJ）。
    // 标定点固定为全部1000 Mb/s满载，与json中端口速率无关（模型假设，见说明文档）。
    nj_per_bit_ = (p_full - p_idle_mw_) * 1e-3 / (2.0 * kPorts);
}

// ---- 外部可读信息 ----
// 构造时已从json缓存，这里直接返回，不再重复读文件，p.1、p.196–197、p.219
std::string KSZ9563R::get_name() const { return name_; }
double KSZ9563R::get_version() const { return version_; }
double KSZ9563R::get_latency() const { return latency_ns_; }
double KSZ9563R::get_power() const { return power_mw_; }
double KSZ9563R::get_area() const { return area_mm2_; }

// 端口类型与配置：端口1–2为集成PHY，端口3为MAC（p.8、p.58）；速率与接口按json配置（p.16–17）
bool KSZ9563R::is_phy(unsigned port) const { return port >= 1 && port <= kPhyPorts; }
unsigned KSZ9563R::speed_mbps(unsigned port) const { return speed_mbps_[port - 1]; }
std::string KSZ9563R::port3_interface() const { return port3_interface_; }

// 写VLAN表项：等同于先写VLAN Table Entry 0–2寄存器再写访问控制寄存器，p.101–103、p.104。
// 表项须在802.1Q开启前设置，p.31；本模型允许随时写入，见说明文档。
void KSZ9563R::vlan_write(unsigned vid, bool valid, uint8_t members, unsigned fid, bool forward_option) {
    vlan_[vid % kVlanIds] = VlanEntry{valid, forward_option, uint8_t(members & 0x07), uint8_t(fid % kFidMax)};
}

// ---- 入口 ----
// 一次b_transport＝一帧从第一位到末位的接收过程（含前导码和SFD）：
//   1. 线路时间：帧末位到达时才处理，即存储转发，判决不依赖帧头；p.27
//   2. forward()做判决、学习、入缓存和入队，结果在帧末位时刻即已确定；
//   3. 等待一个帧间隔后返回，对端在此之后才发送下一帧，p.26。
// 端口不做背压：缓存不足只计数丢弃，响应仍为TLM_OK_RESPONSE（PAUSE流控未建模，见说明文档）。
// delay参数不使用，时间由wait()体现，因此调用方须在SC_THREAD中。
void KSZ9563R::ingress_b_transport(int port, tlm_generic_payload& trans, sc_time&) {
    const std::size_t len = trans.get_data_length();
    line_wait(wire_time(unsigned(port), len));
    auto frame = std::make_shared<std::vector<uint8_t>>(trans.get_data_ptr(), trans.get_data_ptr() + len);
    forward(unsigned(port), frame);
    line_wait(ifg_time(unsigned(port)));
    trans.set_response_status(TLM_OK_RESPONSE);
}

// 交换引擎：一帧已完整接收（帧末位时刻）后执行，依次为：
//   长度检查：不计VLAN标签时短于64 B，或超过合法最大长度（不带标签1518 B、带标签1522 B，开启巨帧时按载荷上限）的帧丢弃并计数，p.26、p.85；
//   控制帧：DA为01-80-C2-00-00-01或EtherType为0x8808的帧被过滤（不转发、不学习），p.84、p.29；
//   VLAN：802.1Q开启时VID取自标签（VID 0与无标签按端口默认VID 1），VID无效则丢弃且不学习，p.32；
//         入口VLAN过滤开启且入口不在该VID端口映射中则丢弃且不学习，p.175；
//   学习：合法单播源地址按（FID，SA）学习，包括之后被过滤的本地帧，p.29；
//   判决：组播／广播与未学到的单播按VLAN端口映射泛洪（p.32）；已学到的单播指向学到的端口，
//         目的端口即入口时为本地帧，丢弃（p.29）；FO位为1时按VLAN端口映射转发（p.101）；
//         动态表项出口VLAN过滤开启时取地址表端口映射与VLAN端口映射的交集（p.79）；
//   缓存：按帧长记账，共享缓存不足则丢弃（p.27）；
//   入队：每个目的端口一个副本，副本在处理时间之后可被出口取走；全部副本发完后才释放缓存。
void KSZ9563R::forward(unsigned in, std::shared_ptr<std::vector<uint8_t>> frame) {
    const std::vector<uint8_t>& f = *frame;
    const std::size_t len = f.size();
    ++stats_.rx_frames;
    account_frame(len);
    // 短于64 B的帧必然丢弃（带标签的帧需要更长，因此也不会误读标签字节）；p.26
    if (len < min_frame_) { ++stats_.rx_errors; return; }
    const bool tagged = is_tagged(f);
    // 最短长度不计VLAN标签、含FCS：带标签帧至少68 B；最长见max_len()，p.26、p.85
    if (len - (tagged ? 4 : 0) < min_frame_ || len > max_len(tagged)) { ++stats_.rx_errors; return; }
    // MAC控制帧（PAUSE等）被过滤，不转发也不学习；控制位默认开启，p.84、p.86
    if (filter_pause_ && (mac_at(f, 0) == kPauseDa || ethertype_of(f, tagged) == kMacControlType)) {
        ++stats_.flow_ctrl_drops;
        return;
    }

    // VID：802.1Q开启且带非零VID的标签时取标签VID；否则取端口默认VID 1（PVID），p.31、p.151
    unsigned vid = 1;
    if (vlan_enable_ && tagged && vid_of(f) != 0) vid = vid_of(f);
    const VlanEntry& ve = vlan_[vid];
    if (vlan_enable_ && !ve.valid) { ++stats_.vid_drops; return; }  // 无效VID丢弃，不学习，p.32
    if (vlan_enable_ && ingress_vlan_filter_ && !(ve.members >> in & 1)) { ++stats_.ingress_filtered; return; }  // p.175
    const unsigned fid = ve.fid;  // 802.1Q关闭时vid为1，即使用VID 1的FID（默认0），p.28

    learn(mac_at(f, 6), fid, in);

    // DA最低位为1为组播或广播地址，不查表，按VLAN端口映射泛洪（组播与广播不会被学习，p.29）
    const bool group = is_group(mac_at(f, 0));
    const int known = group ? -1 : lookup(mac_at(f, 0), fid);
    if (known >= 0 && unsigned(known) == in) { ++stats_.filtered; return; }  // 本地帧，p.29

    unsigned mask = 0;
    if (vlan_enable_ && ve.forward_option) {
        mask = ve.members;  // FO位：只按VLAN端口映射转发，p.101、p.32
    } else if (known >= 0) {
        mask = 1u << unsigned(known);
        if (vlan_enable_ && egress_vlan_filter_) mask &= ve.members;  // 动态项出口VLAN过滤，p.79
    } else {
        mask = ve.members;  // 未学到或组播：泛洪到VLAN端口映射，p.32 Table 4-8
        ++stats_.flooded;
    }
    mask &= ((1u << kPorts) - 1) & ~(1u << in);  // 不回送入口端口
    if (mask == 0) { ++stats_.filtered; return; }

    if (buffer_used_ + len > buffer_bytes_) { ++stats_.buffer_drops; return; }  // 缓存不足，p.27
    buffer_used_ += len;
    buffer_peak_ = std::max(buffer_peak_, buffer_used_);

    unsigned copies = 0;
    for (unsigned p = 0; p < kPorts; ++p) copies += mask >> p & 1;
    auto slot = std::make_shared<Slot>(Slot{len, copies});
    const unsigned q = queue_of(f);
    const sc_time ready = sc_time_stamp() + processing_;
    for (unsigned p = 0; p < kPorts; ++p)
        if (mask >> p & 1) {
            queue_[p][q].push_back({frame, slot, ready});
            work_[p].notify();
        }
}

// 源地址学习与迁移（p.29 §4.4.2.4–4.4.2.5；p.28 桶的组织）：
//   组播源地址不学习（p.29：学习条件为单播源地址；组播源地址转发由p.78控制）；先把桶中已老化的动态项视为删除（p.29 §4.4.2.6）；
//   已有（FID，SA）表项则更新端口与时间，即迁移；桶中有空位则写入；
//   桶已满（4项）时覆盖最久未见（时间戳最早）的动态项（p.29）。
//   本模型中地址表只含动态项，静态项不存在（见说明文档）。
void KSZ9563R::learn(uint64_t sa, unsigned fid, unsigned port) {
    if (is_group(sa)) return;
    const sc_time now = sc_time_stamp();
    AluEntry* base = &alu_[bucket_of(sa, fid) * ways_];
    for (unsigned w = 0; w < ways_; ++w)
        if (base[w].valid && aged(base[w], now)) base[w].valid = false;
    for (unsigned w = 0; w < ways_; ++w)
        if (base[w].valid && base[w].mac == sa && base[w].fid == fid) {
            base[w].port = port;
            base[w].seen = now;
            return;
        }
    for (unsigned w = 0; w < ways_; ++w)
        if (!base[w].valid) {
            base[w] = AluEntry{true, sa, fid, port, now};
            return;
        }
    unsigned victim = 0;
    for (unsigned w = 1; w < ways_; ++w)
        if (base[w].seen < base[victim].seen) victim = w;
    base[victim] = AluEntry{true, sa, fid, port, now};
    ++stats_.alu_evictions;
}

// 地址表查询（p.28 §4.4.2.1、p.29 §4.4.2.7）：只在对应桶内比较（FID，MAC）；超过老化时间的表项视为不存在（p.29 §4.4.2.6）。
int KSZ9563R::lookup(uint64_t mac, unsigned fid) const {
    const sc_time now = sc_time_stamp();
    const AluEntry* base = &alu_[bucket_of(mac, fid) * ways_];
    for (unsigned w = 0; w < ways_; ++w)
        if (base[w].valid && base[w].mac == mac && base[w].fid == fid && !aged(base[w], now))
            return int(base[w].port);
    return -1;
}

// 地址表桶号（p.28 Table 4-5）：直接寻址取MAC低10位，CRC取哈希值低10位；再与FID做二进制加法，模桶数。
//   XOR哈希（HASH_OPTION＝10b）未建模，见说明文档。
unsigned KSZ9563R::bucket_of(uint64_t mac, unsigned fid) const {
    const unsigned h = hash_crc_ ? (crc16_mac(mac) & 0x3FF) : unsigned(mac & 0x3FF);
    return unsigned((h + fid) % buckets_);
}

// 动态项老化判断（p.29 §4.4.2.6）：Aging Enable为1且距最近一次看到超过老化时间
bool KSZ9563R::aged(const AluEntry& e, sc_time now) const {
    return aging_enabled_ && now - e.seen > aging_;
}

// 合法最大帧长（p.26、p.76、p.85）：非巨帧时为1518／1522；巨帧时为MTU载荷上限加14 B帧头与4 B FCS，带标签再加4 B。
unsigned KSZ9563R::max_len(bool tagged) const {
    if (jumbo_enable_) return mtu_payload_ + 18 + (tagged ? 4 : 0);
    return tagged ? max_tagged_ : max_untagged_;
}

// 出口队列号（p.34 §4.4.4.2、p.170、p.99、p.134）：
//   带标签帧取PCP，无标签帧取默认优先级0（p.35）；802.1p再生映射默认为恒等（p.87–88），直接使用优先级；
//   经priority_to_queue映射得4队列下标（p.170）；2队列时按Priority_2Q＝10b取高位（regenerated 0、1进低队列，2、3进高队列，p.99）；1队列时全部为0（p.134）。
unsigned KSZ9563R::queue_of(const std::vector<uint8_t>& frame) const {
    const unsigned prio = is_tagged(frame) ? pcp_of(frame) : 0;
    const unsigned q4 = priority_to_queue_[prio];
    if (queues_ == 4) return q4;
    if (queues_ == 2) return q4 >> 1;
    return 0;
}

// 选出下一个发送的队列（p.40 §4.4.13、p.172–173）：
//   严格优先级：就绪的最高编号队列先发。
//   WRR：从当前队列开始，该队列连续发送weight帧后轮到下一队列；队首未就绪或为空的队列跳过。
//   就绪判断：队首的可发送时刻（帧末位＋处理时间）已到。
//   没有就绪队列时返回-1，并由earliest给出最早就绪时刻（any为false表示队列全空）。
int KSZ9563R::select_queue(unsigned port, sc_time& earliest, bool& any) {
    bool ready[kQueues] = {};
    for (unsigned q = 0; q < kQueues; ++q) {
        if (queue_[port][q].empty()) continue;
        const sc_time r = queue_[port][q].front().ready;
        if (r <= sc_time_stamp()) {
            ready[q] = true;
        } else {
            if (!any || r < earliest) earliest = r;
            any = true;
        }
    }
    if (strict_) {
        for (int q = int(kQueues) - 1; q >= 0; --q)
            if (ready[q]) return q;
        return -1;
    }
    for (unsigned k = 0; k < kQueues; ++k) {
        const unsigned q = wrr_cur_[port];
        if (!ready[q]) {  // 空队列或未就绪：跳过，本轮剩余数清零
            wrr_cur_[port] = (q + 1) % kQueues;
            wrr_left_[port] = 0;
            continue;
        }
        if (wrr_left_[port] == 0) wrr_left_[port] = weight_[q];  // 开始本队列的一轮
        --wrr_left_[port];
        if (wrr_left_[port] == 0) wrr_cur_[port] = (q + 1) % kQueues;  // 本轮用完，轮到下一队列
        return int(q);
    }
    return -1;
}

// 出口线程：每口一个，循环执行以下步骤。
//   取帧：按调度方式选队列（select_queue），没有就绪副本时等待到最早就绪时刻，或等待新副本入队。
//   发送：一帧开始发送后不被打断；线路时间之后即帧末位离开端口，此时调用对端的b_transport。
//   释放：副本计数减一，全部副本发完时释放缓存。
//   帧间隔：发送后等待一个帧间隔，再取下一帧，p.26。
// 对端不能背压：对端返回的时间与响应都不影响本口。
void KSZ9563R::egress_thread(unsigned port) {
    while (true) {
        sc_time earliest;
        bool any = false;
        const int pick = select_queue(port, earliest, any);
        if (pick < 0) {
            if (any) wait(earliest - sc_time_stamp(), work_[port]);
            else wait(work_[port]);
            continue;
        }

        Entry e = queue_[port][pick].front();
        queue_[port][pick].pop_front();
        const std::size_t len = e.frame->size();

        line_wait(wire_time(port, len));  // 帧末位离开端口
        tlm_generic_payload t;
        sc_time delay = SC_ZERO_TIME;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_address(port);
        t.set_data_ptr(e.frame->data());
        t.set_data_length(unsigned(len));
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        egress[port]->b_transport(t, delay);
        ++stats_.tx_frames;
        account_frame(len);
        if (--e.slot->copies == 0) buffer_used_ -= e.slot->bytes;  // 副本全部发完才释放，p.27
        line_wait(ifg_time(port));
    }
}

// 一帧的线路时间：（字节数＋前导码与SFD）×8 bit ÷ 该端口速率，p.26（速率按端口配置，p.17、p.58）
sc_time KSZ9563R::wire_time(unsigned port, std::size_t bytes) const {
    return sc_time(double((bytes + preamble_bytes_) * 8) / (speed_mbps_[port] * 1e6), SC_SEC);
}

// 一个帧间隔：ifg_bits ÷ 该端口速率（1 Gb/s下96 ns，100 Mb/s下960 ns），p.26
sc_time KSZ9563R::ifg_time(unsigned port) const { return sc_time(double(ifg_bits_) / (speed_mbps_[port] * 1e6), SC_SEC); }

// 推进线路时间；timing_enabled为false时不推进
void KSZ9563R::line_wait(const sc_time& t) {
    if (timing_enabled_) wait(t);
}

// 静态功耗：空载功率乘以经过的时间。空载功率为恒定值（Energy Detect，p.197），只在读数或发生帧事件时结算。
void KSZ9563R::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += p_idle_mw_ * (now - power_since_).to_seconds() * 1e6;  // mW×s×1e6＝nJ
    power_since_ = now;
}

// 动态能耗：一帧收或发完成时计入，按含前导码与帧间隔的比特数计，p.197（Table 6-1满载工况）
void KSZ9563R::account_frame(std::size_t bytes) {
    if (!timing_enabled_) return;
    account();
    energy_nj_ += nj_per_bit_ * double((bytes + preamble_bytes_) * 8 + ifg_bits_);
}

// 读累计能耗前先结算到当前时刻，保证读到的是最新值，p.197
double KSZ9563R::energy_nj() {
    account();
    return energy_nj_;
}
