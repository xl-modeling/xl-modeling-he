// IDT CPS-1848 RapidIO Gen2 交换器 —— 实现（简化版）
//
// 结构：
//   入口      ingress_b_transport：解码、CRC校验、维护包本地处理、路由判决、输入队列准入、交换延迟、pump()
//   交换      pump()：零时间内把包从输入队列搬入目的口的输出队列（优先级高先、最老、入口轮询）
//   出口      egress_thread：每口一个，由 sc_spawn 启动；维护响应优先，其次输出队列中最高优先级的最老包
//   维护      maintenance()、csr_read／csr_write：见 source/cps1848_maint.cpp
//   能耗      静态功耗按时间积分（DS Table 6），无负载相关项
// 其他文件：SRIO 包编解码见 include/srio_packet.h、source/srio_packet.cpp；手册数据表见 include/cps1848_tables.h。
// 手册页码：UM 为 CPS-1848 User Manual（CPS-1848_UM.pdf）印刷页码；DS 为 CPS-1848 Datasheet（CPS-1848.pdf）。
#include "cps1848.h"
#include "cps1848_tables.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

using json = nlohmann::json;
using namespace sc_core;
using namespace tlm;
using namespace cps1848_tables;

namespace {
// 读取数值参数；有valid_range时检查范围，越界即抛异常，不做修正
template <class T>
T param(const json& cfg, const char* key) {
    const json& p = cfg.at(key);
    const T v = p.at("value").get<T>();
    if (p.contains("valid_range") && p["valid_range"].is_array() && p["valid_range"].size() == 2 &&
        p["valid_range"][0].is_number()) {
        const double lo = p["valid_range"][0].get<double>(), hi = p["valid_range"][1].get<double>();
        if (double(v) < lo || double(v) > hi) throw std::runtime_error(std::string("parameter out of valid_range: ") + key);
    }
    return v;
}

// 读取枚举参数（字符串）；取值必须在valid_range列出的选项之中
std::string enum_param(const json& cfg, const char* key) {
    const json& p = cfg.at(key);
    const std::string v = p.at("value").get<std::string>();
    bool ok = false;
    for (const json& option : p.at("valid_range"))
        if (option.get<std::string>() == v) ok = true;
    if (!ok) throw std::runtime_error(std::string("parameter out of valid_range: ") + key);
    return v;
}

}  // namespace

// ---- 构造与配置 ----

// 构造：读json → 寄存器复位值 → 注册入口回调 → 为每口启动一个出口线程（sc_spawn，仿真开始即进入等待）
CPS1848::CPS1848(sc_module_name name, const std::string& config_file) : sc_module(name) {
    load_config(config_file);
    for (unsigned i = 0; i < 256; ++i) dev_[i] = 0xDE;  // UM p.308 §10.12.4 复位值：全部目的地走默认端口
    for (unsigned p = 0; p < kPorts; ++p) {
        ingress[p].register_b_transport(this, &CPS1848::ingress_b_transport, int(p));
        sc_spawn(sc_bind(&CPS1848::egress_thread, this, p), sc_gen_unique_name("egress"));
    }
}

// 读json：基本信息直接取值，功能配置与性能参数经 param()／enum_param() 检查范围
void CPS1848::load_config(const std::string& config_file) {
    std::ifstream f(config_file);
    if (!f) throw std::runtime_error("cannot open config file: " + config_file);
    const json cfg = json::parse(f);

    name_ = cfg.at("name").at("value").get<std::string>();
    version_ = cfg.at("version").at("value").get<double>();
    latency_ns_ = cfg.at("latency").at("value").get<double>();
    power_typ_mw_ = cfg.at("power").at("value").get<double>();
    area_mm2_ = cfg.at("area").at("value").get<double>();

    timing_enabled_ = cfg.at("timing_enabled").at("value").get<bool>();
    for (unsigned q = 0; q < 4; ++q) qcfg_[q] = param<int>(cfg, ("qcfg_quad" + std::to_string(q)).c_str());
    baud_ = std::stod(enum_param(cfg, "lane_rate"));
    cut_through_ = cfg.at("cut_through").at("value").get<bool>();
    default_port_ = param<int>(cfg, "default_port");
    backoff_ = sc_time(param<double>(cfg, "retry_backoff"), SC_NS);
    in_cap_ = param<int>(cfg, "input_buffer_packets");   // UM p.88 §4.3
    out_cap_ = param<int>(cfg, "final_buffer_packets");  // UM p.92 §4.8

    static const char* const kBands[5] = {"625", "500", "3125", "250", "125"};
    for (unsigned i = 0; i < 5; ++i) {
        pw_core_[i] = param<double>(cfg, (std::string("pw_core_") + kBands[i]).c_str());
        pw_vdds_[i] = param<double>(cfg, (std::string("pw_vdds_") + kBands[i]).c_str());
        pw_vdda_[i] = param<double>(cfg, (std::string("pw_vdda_") + kBands[i]).c_str());
    }
    pw_vddt_ = param<double>(cfg, "pw_vddt");
    pw_vdd3_ = param<double>(cfg, "pw_vdd3");
    pw_round_ = param<double>(cfg, "pw_round");

    build_ports();
    p_mw_ = power_now_mw();
}

// 由 QUADx_CFG 推出每口通道数与PLL数（UM Table 20）。未定义的配置码（Q2、Q3 的2、3）抛异常。
void CPS1848::build_ports() {
    bool pll_seen[12] = {};
    for (unsigned q = 0; q < 4; ++q) {
        const unsigned code = qcfg_[q];
        if (kMap[q][code][0].lanes == 0) throw std::runtime_error("undefined quadrant configuration QUAD" + std::to_string(q));
        for (const PortMap& e : kMap[q][code]) {
            if (e.lanes == 0) break;
            lanes_[e.port] = e.lanes;
            lanes_used_ += e.lanes;
            ports_mask_ |= 1u << e.port;
            pll_seen[e.pll] = true;
        }
    }
    for (bool s : pll_seen) pll_used_ += s ? 1 : 0;
}

// 静态功耗（DS Table 6，mW）：
//   VDD（核心）与 VDD3（I/O）恒定；VDDS、VDDT 随使能通道数／48 缩放；VDDA（PLL）随使能PLL数／12 缩放。
//   pw_round 为 DS Table 6 合计与各轨之和的四舍五入差（－3 mW，每行一致），使默认配置恰为 9720 mW。
double CPS1848::power_now_mw() const {
    const unsigned b = baud_index(baud_);
    const double fl = lanes_used_ / 48.0, fp = pll_used_ / 12.0;
    return pw_core_[b] + (pw_vdds_[b] + pw_vddt_) * fl + pw_vdda_[b] * fp + pw_vdd3_ + pw_round_;
}

// ---- 外部可读信息 ----
std::string CPS1848::get_name() const { return name_; }
double CPS1848::get_version() const { return version_; }
double CPS1848::get_latency() const { return latency_ns_; }
double CPS1848::get_power() const { return power_typ_mw_; }
double CPS1848::get_area() const { return area_mm2_; }
double CPS1848::model_power_mw() const { return p_mw_; }
unsigned CPS1848::lanes(unsigned port) const { return lanes_[port]; }
bool CPS1848::cut_through() const { return cut_through_; }
std::size_t CPS1848::input_used(unsigned port) const { return in_q_[port].size(); }
std::size_t CPS1848::output_used(unsigned port) const { return out_q_[port].size(); }

// ---- 时间 ----
// 线路时间：（字节数＋4字符的分隔控制符）×10 bit ÷（通道数×速率）。8b/10b 每字节10 bit。单位 ns。
sc_time CPS1848::wire_time(unsigned n_lanes, std::size_t bytes) const {
    if (!timing_enabled_) return SC_ZERO_TIME;
    return sc_time(double((bytes + 4) * 10) / (n_lanes * baud_), SC_NS);
}

// 重试响应的线路时间：SOP＋重试控制符，共8个字符（UM §5.3.3.2 receiver-controlled flow control，p.98）
sc_time CPS1848::retry_time(unsigned n_lanes) const {
    if (!timing_enabled_) return SC_ZERO_TIME;
    return sc_time(80.0 / (n_lanes * baud_), SC_NS);
}

// 交换延迟：UM Table 30，首位进入到首位离开的最小延迟。入口与出口宽度不同时取较大者（模型假设）。
sc_time CPS1848::latency(unsigned in_w, unsigned out_w) const {
    if (!timing_enabled_) return SC_ZERO_TIME;
    const unsigned b = baud_index(baud_);
    return sc_time(std::max(kLatency[width_index(in_w)][b], kLatency[width_index(out_w)][b]), SC_NS);
}

// 推进时间；timing_enabled为false时不推进
void CPS1848::line_wait(const sc_time& t) {
    if (timing_enabled_) wait(t);
}

// ---- 入口 ----
// 一次b_transport＝一个包：
//   1. 以发送方在包首位时的时刻 t_sop 为准；解码并校验CRC，失败返回 GENERIC_ERROR，不转发（UM 未规定，见说明）；
//   2. hop_count＝0 的维护包在本地处理，不占用输入队列；
//   3. 路由判决：无出口（0xDF、保留值、无线路端口）则丢弃，已接受；
//   4. 输入队列准入（UM Table 26）：不满足阈值返回 INCOMPLETE（包重试），重试响应在8个字符时间后返回；
//   5. 接受：计算每个出口的可发送时刻，放入输入队列，pump() 零时间搬运，最后在包末位时返回 OK。
// 返回时刻为包末位，即接收方在 b_transport 内等待了整个线路时间（与对端的对称约定）。
void CPS1848::ingress_b_transport(int port, tlm_generic_payload& trans, sc_time&) {
    const unsigned in = unsigned(port);
    const sc_time t_sop = sc_time_stamp();
    const uint8_t* d = trans.get_data_ptr();
    const std::size_t n = trans.get_data_length();
    const std::vector<uint8_t> raw(d, d + n);
    const sc_time t_in = wire_time(lanes_[in], n);
    const sc_time t_eop = t_sop + t_in;
    ++stats_.rx_packets;

    Packet p;
    if (!Packet::decode(raw, p)) {  // CRC或格式错误：包不接受
        ++stats_.rx_error;
        line_wait(t_in);
        trans.set_response_status(TLM_GENERIC_ERROR_RESPONSE);
        return;
    }
    if (p.ftype == 8 && p.hop == 0) {  // 维护包本地处理（UM §4.7）
        maintenance(in, p, t_eop);
        line_wait(t_in);
        trans.set_response_status(TLM_OK_RESPONSE);
        return;
    }
    if (p.ftype == 8) --p.hop;  // hop_count 非零：减一后按 destID 路由，CRC 在发送时重算

    const unsigned mask = route(in, p);
    if (mask == 0) {  // 无出口：已接受但丢弃（UM p.31 Table 1）
        ++stats_.dropped;
        line_wait(t_in);
        trans.set_response_status(TLM_OK_RESPONSE);
        return;
    }
    if (!accept(in_q_[in].size(), in_cap_, kInThr[p.prio])) {  // 输入队列不准入该优先级：包重试（UM Table 26）
        ++stats_.rx_retry;
        line_wait(retry_time(lanes_[in]));
        trans.set_response_status(TLM_INCOMPLETE_RESPONSE);
        return;
    }

    auto pk = std::make_shared<Pkt>();
    pk->p = p;
    pk->in = in;
    pk->pending = mask;
    pk->seq = seq_++;
    const std::size_t out_bytes = Packet::encode(p).size();
    for (unsigned out = 0; out < kPorts; ++out) {
        if (!(mask >> out & 1)) continue;
        const sc_time t_out = wire_time(lanes_[out], out_bytes);
        const sc_time L = latency(lanes_[in], lanes_[out]);
        if (cut_through_) {  // 直通（UM p.89 §4.4）：首位进入后 L 开始发送，但不早于包末位＋L－发送时间（不欠载）
            const sc_time alt = (t_eop + L > t_out) ? (t_eop + L - t_out) : SC_ZERO_TIME;
            pk->ready[out] = std::max(t_sop + L, alt);
        } else {  // 存储转发（复位默认）：包末位后经过 L 才开始发送
            pk->ready[out] = t_eop + L;
        }
    }
    in_q_[in].push_back(pk);
    pump();
    line_wait(t_in);
    trans.set_response_status(TLM_OK_RESPONSE);
}

// ---- 路由（UM §2.3.1 Figure 7 p.30、Table 1 p.31） ----
// 本模型只有一张全局设备路由表，所有入口共用。
//   8位 destID，或16位且高字节为0：查设备表，索引为 destID[7:0]。
//   16位且高字节非0：应查域表。域表不建模，按其未编程的复位值 0xDE（UM p.309 §10.12.5）处理，即默认端口。
//   RapidIO Domain 寄存器不建模，其复位值为0，因此高字节为0的16位 destID 仍查设备表（见说明假设 22）。
unsigned CPS1848::route(unsigned in, const Packet& p) const {
    if (p.tt == 1 && (p.dest >> 8) != 0) return value_ports(in, 0xDE);
    return value_ports(in, dev_[p.dest & 0xFF]);
}

// 路由表值到出口位图（UM Table 1）：
//   0x00–0x11 端口号（该口无线路则丢弃）；0xDE 默认端口（RTE_DEFAULT_PORT_CSR）；
//   0x40–0x67 组播掩码（不回送入口，SELF_MCAST_EN 未建模，UM p.373 §10.16.2）；
//   其余（0xDF、保留值）丢弃。
unsigned CPS1848::value_ports(unsigned in, uint8_t v) const {
    auto port_bit = [this](unsigned p) { return (p < kPorts && (ports_mask_ >> p & 1)) ? 1u << p : 0u; };
    if (v <= 0x11) return port_bit(v);
    if (v == 0xDE) return port_bit(default_port_);
    if (v >= 0x40 && v <= 0x67) return mask_[v - 0x40] & ports_mask_ & ~(1u << in);
    return 0;
}

// ---- 交换结构（UM §4.3–4.8） ----

// 准入：剩余空闲包数大于该优先级阈值才接受（UM §4.3，如两缓冲模式下优先级1的阈值为4，剩余5个时可接受）
bool CPS1848::accept(std::size_t used, unsigned cap, unsigned thr) const { return cap > used && (cap - used) > thr; }

// 零时间搬运（UM §4.4、§4.6）：每个输出口反复取一个包搬入其输出队列，直到不再准入。
//   候选：所有输入队列中待搬往该口的包。优先级高者先；同级按入口轮询，入口内取最老（靠前者）。
//   最高优先级的候选不被准入时，更低优先级也不会被准入（阈值随优先级降低而增大），本口停止搬运。
// 组播包在每个目的口各搬一次，全部搬完后才离开输入队列。搬运不耗时，交换延迟体现在 ready 上。
void CPS1848::pump() {
    for (unsigned out = 0; out < kPorts; ++out) {
        while (true) {
            int best_prio = -1;
            unsigned best_in = 0;
            std::size_t best_i = 0;
            for (unsigned j = 0; j < kPorts; ++j) {
                const unsigned in = (rr_[out] + j) % kPorts;
                const auto& q = in_q_[in];
                int in_prio = -1;  // 该入口队列中去往 out 的最高优先级
                std::size_t in_i = 0;
                for (std::size_t i = 0; i < q.size(); ++i)
                    if ((q[i]->pending >> out & 1) && int(q[i]->p.prio) > in_prio) {
                        in_prio = int(q[i]->p.prio);
                        in_i = i;
                    }
                if (in_prio > best_prio) {
                    best_prio = in_prio;
                    best_in = in;
                    best_i = in_i;
                }
            }
            if (best_prio < 0) break;
            if (!accept(out_q_[out].size(), out_cap_, kOutThr[unsigned(best_prio)])) break;
            auto& q = in_q_[best_in];
            const std::shared_ptr<Pkt> k = q[best_i];
            k->pending &= ~(1u << out);
            if (k->pending == 0) q.erase(q.begin() + std::ptrdiff_t(best_i));
            out_q_[out].push_back(k);
            rr_[out] = (best_in + 1) % kPorts;
            ev_[out].notify();
        }
    }
}

// ---- 出口 ----

// 出口线程：每口一个，循环执行以下步骤。
//   取包：维护响应队列的队首已就绪则先发；否则在输出队列中取已就绪（ready≤now）的最高优先级、最老的包。
//         没有可发的包时，等待最早就绪时刻或新包进入（ev_）。
//   发送：encode 时写入本口下一个 ackID（ackID 不参与 CRC）；b_transport 在接收方等待线路时间后返回。
//   结果：OK 则从队列释放（输出队列释放后搬运输入队列）；INCOMPLETE 或 GENERIC_ERROR 则包留在队列，
//         按 retry_backoff 之后再发，期间可以发更高优先级的包（UM §5.3.3.2）。
// 出口未绑定时包被计数后直接释放（tx_unbound）。
void CPS1848::egress_thread(unsigned out) {
    while (true) {
        const sc_time now = sc_time_stamp();
        std::shared_ptr<Pkt> pk;
        bool is_resp = false;
        bool waiting = false;  // 有包尚未就绪
        sc_time next;         // 最早就绪时刻
        auto note = [&](const sc_time& t) {
            if (!waiting || t < next) next = t;
            waiting = true;
        };
        if (!resp_[out].empty()) {
            if (resp_[out].front()->ready[out] <= now) {
                pk = resp_[out].front();
                is_resp = true;
            } else {
                note(resp_[out].front()->ready[out]);
            }
        }
        if (!pk) {
            int best = -1;
            uint64_t best_seq = 0;
            for (const auto& k : out_q_[out]) {
                if (k->ready[out] > now) {
                    note(k->ready[out]);
                    continue;
                }
                const int pr = int(k->p.prio);
                if (pr > best || (pr == best && k->seq < best_seq)) {
                    best = pr;
                    best_seq = k->seq;
                    pk = k;
                }
            }
        }
        if (!pk) {
            if (waiting) wait(next - now, ev_[out]);
            else wait(ev_[out]);
            continue;
        }

        Packet snd = pk->p;
        snd.ackid = next_ackid_[out];
        next_ackid_[out] = uint8_t((next_ackid_[out] + 1) & 0x3F);
        std::vector<uint8_t> raw = Packet::encode(snd);
        tlm_generic_payload t;
        t.set_command(TLM_WRITE_COMMAND);
        t.set_address(out);
        t.set_data_ptr(raw.data());
        t.set_data_length(raw.size());
        t.set_response_status(TLM_INCOMPLETE_RESPONSE);
        if (egress[out].size() == 0) {
            ++stats_.tx_unbound;
            t.set_response_status(TLM_OK_RESPONSE);
        } else {
            sc_time delay = SC_ZERO_TIME;
            egress[out]->b_transport(t, delay);
        }

        if (t.get_response_status() == TLM_OK_RESPONSE) {
            ++stats_.tx_packets;
            if (is_resp) {
                resp_[out].pop_front();
            } else {
                out_q_[out].erase(std::find(out_q_[out].begin(), out_q_[out].end(), pk));
                pump();
            }
        } else {
            if (t.get_response_status() == TLM_INCOMPLETE_RESPONSE) ++stats_.tx_retry;
            else ++stats_.tx_error;
            pk->ready[out] = sc_time_stamp() + backoff_;
        }
    }
}

// ---- 能耗 ----
// 静态功耗乘以经过的时间：mW×s＝mJ，×1e6＝nJ。只在读数时结算。
void CPS1848::account() {
    const sc_time now = sc_time_stamp();
    if (timing_enabled_) energy_nj_ += p_mw_ * (now - power_since_).to_seconds() * 1e6;
    power_since_ = now;
}

// 读累计能耗前先结算到当前时刻，保证读到的是最新值
double CPS1848::energy_nj() {
    account();
    return energy_nj_;
}
