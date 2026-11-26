// KSZ9477S 七端口千兆以太网交换器 —— 实现
//
// 结构：
//   入口      ingress_b_transport：线路时间 → forward()判决 → 等待帧间隔后返回
//   交换引擎  forward()：长度检查、学习、查表、本地过滤或泛洪、缓存记账、入队
//   出口      egress_thread：每口一个，由sc_spawn启动，按严格优先级取帧并在帧末位离开时调用对端
//   能耗      空载功耗按时间积分；每帧收发另计动态能耗
// 手册页码均指KSZ9477S Data Sheet DS00002392C（印刷页码与PDF页码一致），见doc/KSZ9477S.pdf。
#include "ksz9477.h"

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

// 帧中从off开始的6字节MAC地址，第一个字节在高位
uint64_t mac_at(const std::vector<uint8_t>& f, std::size_t off) {
    uint64_t m = 0;
    for (std::size_t i = 0; i < 6; ++i) m = m << 8 | f[off + i];
    return m;
}

// 带IEEE 802.1Q标签：TPID 0x8100位于第12–13字节，标签的PCP为第14字节的高3位
bool is_tagged(const std::vector<uint8_t>& f) { return f[12] == 0x81 && f[13] == 0x00; }
}  // namespace

// 构造：读json → 注册入口回调 → 为每口启动一个出口线程
//   出口线程用sc_spawn启动，在仿真开始时即进入等待，不依赖任何外部激励。
KSZ9477::KSZ9477(sc_module_name name, const std::string& config_file) : sc_module(name) {
    load_config(config_file);
    for (unsigned p = 0; p < kPorts; ++p) {
        ingress[p].register_b_transport(this, &KSZ9477::ingress_b_transport, int(p));
        sc_spawn(sc_bind(&KSZ9477::egress_thread, this, p), sc_gen_unique_name("egress"));
    }
}

// 读json：基本信息直接取值，功能配置与性能参数经param()/enum_param()检查范围。
// timing_enabled为false时，转发处理时间直接置0，线路时间由line_wait()跳过。
void KSZ9477::load_config(const std::string& config_file) {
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
    port_speed_mbps_ = unsigned(std::stoi(enum_param(cfg, "port_speed")));
    queues_ = unsigned(std::stoi(enum_param(cfg, "queues")));
    aging_ = sc_time(double(param<int>(cfg, "aging_time")), SC_SEC);
    alu_size_ = param<int>(cfg, "address_table_size");
    buffer_bytes_ = param<int>(cfg, "buffer_size");
    for (unsigned i = 0; i < 8; ++i) {
        const std::string key = "pcp_to_queue_" + std::to_string(i);
        pcp_to_queue_[i] = param<int>(cfg, key.c_str());
    }

    // 性能参数：时间、帧格式
    processing_ = timing_enabled_ ? sc_time(param<double>(cfg, "forward_processing_time"), SC_NS) : SC_ZERO_TIME;
    preamble_bytes_ = param<int>(cfg, "preamble_sfd_bytes");
    ifg_bits_ = param<int>(cfg, "ifg_bits");
    min_frame_ = param<int>(cfg, "min_frame_bytes");
    max_untagged_ = param<int>(cfg, "max_frame_untagged");
    max_tagged_ = param<int>(cfg, "max_frame_tagged");

    // 性能参数：功耗。各供电轨电流×电压求和得满载与空载功率（V×mA＝mW）
    struct Rail { const char *v, *full, *idle; };
    const Rail rails[] = {
        {"v_avdd_h", "i_avdd_h_full", "i_avdd_h_idle"},
        {"v_vddio", "i_vddio_full", "i_vddio_idle"},
        {"v_avdd_l", "i_avdd_l_full", "i_avdd_l_idle"},
        {"v_dvdd_l", "i_dvdd_l_full", "i_dvdd_l_idle"},
        {"v_vddhs", "i_vddhs_full", "i_vddhs_idle"},
        {"v_vddls", "i_vddls_full", "i_vddls_idle"},
    };
    double p_full = 0;
    for (const Rail& r : rails) {
        const double v = param<double>(cfg, r.v);
        p_idle_mw_ += v * param<double>(cfg, r.idle);
        p_full += v * param<double>(cfg, r.full);
    }
    // 动态能耗：满载与空载之差（mW）÷ 2×7口（收发两个方向，共14个1 Gb/s通道），即每比特的能耗（nJ）。
    // 标定点固定为1000 Mb/s满载，与json中port_speed无关（模型假设，见说明文档）。
    nj_per_bit_ = (p_full - p_idle_mw_) * 1e-3 / (2.0 * kPorts);
}

// ---- 外部可读信息 ----
// 构造时已从json缓存，这里直接返回，不再重复读文件
std::string KSZ9477::get_name() const { return name_; }
double KSZ9477::get_version() const { return version_; }
double KSZ9477::get_latency() const { return latency_ns_; }
double KSZ9477::get_power() const { return power_mw_; }
double KSZ9477::get_area() const { return area_mm2_; }

// ---- 入口 ----
// 一次b_transport＝一帧从第一位到末位的接收过程（含前导码和SFD）：
//   1. 线路时间：帧末位到达时才处理，即存储转发，判决不依赖帧头；
//   2. forward()做判决、学习、入缓存和入队，结果在帧末位时刻即已确定；
//   3. 等待一个帧间隔后返回，对端在此之后才发送下一帧。
// 端口不做背压：缓存不足只计数丢弃，响应仍为TLM_OK_RESPONSE（手册PAUSE流控未建模，见说明文档）。
// delay参数不使用，时间由wait()体现，因此调用方须在SC_THREAD中。
void KSZ9477::ingress_b_transport(int port, tlm_generic_payload& trans, sc_time&) {
    const std::size_t len = trans.get_data_length();
    line_wait(wire_time(len));
    auto frame = std::make_shared<std::vector<uint8_t>>(trans.get_data_ptr(), trans.get_data_ptr() + len);
    forward(unsigned(port), frame);
    line_wait(ifg_time());
    trans.set_response_status(TLM_OK_RESPONSE);
}

// 交换引擎：一帧已完整接收（帧末位时刻）后执行，依次为：
//   长度检查：短于64 B，或超过不带标签1518 B／带标签1522 B的帧丢弃并计数（p.97，未开启巨帧）；
//   学习：合法帧即学习源地址，包括之后被过滤的本地帧（p.32）；
//   判决：组播／广播与未知单播向除入口外的全部端口泛洪（p.45）；已知单播指向学到的端口，
//         目的端口即入口时为本地帧，丢弃（p.33）；
//   缓存：按帧长记账，共享缓存不足则丢弃（p.30）；
//   入队：每个目的端口一个副本，副本在处理时间之后可被出口取走；全部副本发完后才释放缓存。
void KSZ9477::forward(unsigned in, std::shared_ptr<std::vector<uint8_t>> frame) {
    const std::vector<uint8_t>& f = *frame;
    const std::size_t len = f.size();
    ++stats_.rx_frames;
    account_frame(len);
    if (len < min_frame_) { ++stats_.rx_errors; return; }
    if (len > (is_tagged(f) ? max_tagged_ : max_untagged_)) { ++stats_.rx_errors; return; }

    learn(mac_at(f, 6), in);

    // DA最低位为1为组播或广播地址，不查表，直接泛洪（广播不会被学习，表中也不会有组播项）
    const bool group = (f[0] & 1) != 0;
    const int known = group ? -1 : lookup(mac_at(f, 0));
    unsigned mask = 0;
    if (known >= 0) {
        if (unsigned(known) == in) { ++stats_.filtered; return; }
        mask = 1u << unsigned(known);
    } else {
        mask = ((1u << kPorts) - 1) & ~(1u << in);
        ++stats_.flooded;
    }

    if (buffer_used_ + len > buffer_bytes_) { ++stats_.buffer_drops; return; }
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

// 源地址学习与迁移（p.32 §4.4.2.4–4.4.2.5）：
//   组播源地址不学习；已有表项则更新端口和时间，即迁移；
//   新地址且表满时，先删除一个已老化的表项；仍满则不学习（模型假设：不模拟4路哈希，也不按年龄淘汰未老化的表项）。
void KSZ9477::learn(uint64_t sa, unsigned port) {
    if (sa >> 40 & 1) return;  // 组播源地址，p.32
    const sc_time now = sc_time_stamp();
    auto it = alu_.find(sa);
    if (it != alu_.end()) { it->second = {port, now}; return; }
    if (alu_.size() >= alu_size_) {
        for (auto e = alu_.begin(); e != alu_.end(); ++e)
            if (now - e->second.seen > aging_) { alu_.erase(e); break; }
        if (alu_.size() >= alu_size_) return;
    }
    alu_[sa] = {port, now};
}

// 地址表查询：超过老化时间未被再次看到的表项视为不存在（p.32 §4.4.2.6）。
int KSZ9477::lookup(uint64_t mac) const {
    auto it = alu_.find(mac);
    if (it == alu_.end() || sc_time_stamp() - it->second.seen > aging_) return -1;
    return int(it->second.port);
}

// 出口队列号（p.38、p.191）：带标签帧取VLAN的PCP，无标签帧取优先级0。
// 先经端口优先级到队列映射（默认{0,0,1,1,2,2,3,3}）得到4队列下标，再按配置的队列数折算：
//   4队列：直接使用；2队列：取高位，即优先级2、3进高优先级队列（Priority_2Q默认10b，p.111）；1队列：全部为0。
unsigned KSZ9477::queue_of(const std::vector<uint8_t>& frame) const {
    const unsigned prio = is_tagged(frame) ? unsigned(frame[14] >> 5) : 0;
    return pcp_to_queue_[prio] * queues_ / 4;
}

// 出口线程：每口一个，循环执行以下步骤。
//   取帧：从最高优先级队列起，取第一个队首已就绪（帧末位＋处理时间已到）的副本，队首未就绪的队列跳过；
//         没有就绪副本时等待到最早就绪时刻，或等待新副本入队。严格优先级，p.43 §4.4.13.1。
//   发送：一帧开始发送后不被打断；线路时间之后即帧末位离开端口，此时调用对端的b_transport。
//   释放：副本计数减一，全部副本发完时释放缓存。
//   帧间隔：发送后等待一个帧间隔，再取下一帧。
// 对端不能背压：对端返回的时间与响应都不影响本口。
void KSZ9477::egress_thread(unsigned port) {
    while (true) {
        int pick = -1;
        bool any = false;
        sc_time earliest;
        for (int q = 3; q >= 0; --q) {
            if (queue_[port][q].empty()) continue;
            const sc_time r = queue_[port][q].front().ready;
            if (r <= sc_time_stamp()) { pick = q; break; }
            if (!any || r < earliest) earliest = r;
            any = true;
        }
        if (pick < 0) {
            if (any) wait(earliest - sc_time_stamp(), work_[port]);
            else wait(work_[port]);
            continue;
        }

        Entry e = queue_[port][pick].front();
        queue_[port][pick].pop_front();
        const std::size_t len = e.frame->size();

        line_wait(wire_time(len));  // 帧末位离开端口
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
        if (--e.slot->copies == 0) buffer_used_ -= e.slot->bytes;
        line_wait(ifg_time());
    }
}

// 一帧的线路时间：（字节数＋前导码与SFD）×8 bit ÷ 端口速率
sc_time KSZ9477::wire_time(std::size_t bytes) const {
    return sc_time(double((bytes + preamble_bytes_) * 8) / (port_speed_mbps_ * 1e6), SC_SEC);
}

// 一个帧间隔：ifg_bits ÷ 端口速率（1 Gb/s下96 ns）
sc_time KSZ9477::ifg_time() const { return sc_time(double(ifg_bits_) / (port_speed_mbps_ * 1e6), SC_SEC); }

// 推进线路时间；timing_enabled为false时不推进
void KSZ9477::line_wait(const sc_time& t) {
    if (timing_enabled_) wait(t);
}

// 静态功耗：空载功率乘以经过的时间。空载功率为恒定值（Energy Detect），只在读数或发生帧事件时结算。
void KSZ9477::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += p_idle_mw_ * (now - power_since_).to_seconds() * 1e6;  // mW×s×1e6＝nJ
    power_since_ = now;
}

// 动态能耗：一帧收或发完成时计入，按含前导码与帧间隔的比特数计
void KSZ9477::account_frame(std::size_t bytes) {
    if (!timing_enabled_) return;
    account();
    energy_nj_ += nj_per_bit_ * double((bytes + preamble_bytes_) * 8 + ifg_bits_);
}

// 读累计能耗前先结算到当前时刻，保证读到的是最新值
double KSZ9477::energy_nj() {
    account();
    return energy_nj_;
}
