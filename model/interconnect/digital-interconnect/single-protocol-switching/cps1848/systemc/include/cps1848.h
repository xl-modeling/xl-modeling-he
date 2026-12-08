// IDT CPS-1848 RapidIO Gen2 交换器 —— 数据包级 SystemC 模型（简化版）
// 依据：CPS-1848 Datasheet（doc/CPS-1848.pdf）、CPS-1848 User Manual（doc/CPS-1848_UM.pdf）；
//       RapidIO Specification Rev 2.2 Part 1、3、6，Part 11（多播）。
// 结构：18个端口，ingress[i]（TLM目标）与 egress[i]（TLM发起）。每口一个输入队列（12包）、一个输出队列（34包）。
//       入口收包、判决、准入输入队列；包零时间搬入目的口的输出队列；每个出口一个发送线程。
// 数据单元：一次 b_transport＝一个 RapidIO 数据包的线上字节（Part 6 §2.3–2.4）。无 tlm_extension。
// 时间：发送方在包首位调用 b_transport；接收方等待线路时间后于包末位返回（可级联）。须在 SC_THREAD 中调用。
//   响应：OK＝接受；INCOMPLETE＝包重试（接收方流控，重试响应在8个字符时间后返回）；GENERIC_ERROR＝CRC或格式错误。
// 不包含：三级交换结构、直接路由表与每口路由表、域表、组播关联、广播寄存器与其余寄存器，链路层、包TTL、
//         错误管理与port-write、trace/filter、PGC、MECS、热插拔、PRBS、I2C／JTAG。见 doc/cps1848_说明.md。
// 参数全部来自 json/cps1848.json。
// 文件：本文件为顶层入口；SRIO 包编解码在 srio_packet.h／.cpp，手册数据表在 cps1848_tables.h，
//       维护包与寄存器在 source/cps1848_maint.cpp，其余在 source/cps1848.cpp。
#ifndef CPS1848_H
#define CPS1848_H

#include "srio_packet.h"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>
#include <vector>

class CPS1848 : public sc_core::sc_module {
public:
    static const unsigned kPorts = 18;  // 端口数：端口号0–17，UM p.69 Table 20 与 Table 75（TOTAL＝0x12）

    using Packet = SrioPacket;  // 一个RapidIO数据包及其编解码，定义在 include/srio_packet.h（与器件无关，可被其他SRIO模型共用）

    tlm_utils::simple_target_socket_tagged_optional<CPS1848> ingress[kPorts];  // 入口，下标即端口号；可不绑定；须在SC_THREAD中调用
    tlm_utils::simple_initiator_socket_optional<CPS1848> egress[kPorts];       // 出口，下标即端口号；未绑定时包被计数后释放

    // 统计量：只增不减，测试平台用差值判断某一段时间内发生的事件
    struct Stats {
        uint64_t rx_packets = 0;   // 入口收到的包数（含被重试、丢弃、出错的包）
        uint64_t rx_retry = 0;     // 输入队列对该优先级不准入，返回 INCOMPLETE（包重试）的次数
        uint64_t rx_error = 0;     // CRC或格式错误，返回 GENERIC_ERROR、不转发的包数
        uint64_t dropped = 0;      // 路由结果为丢弃（0xDF、保留值、无线路端口）的包数，已接受但不转发
        uint64_t tx_packets = 0;   // 出口发送成功（对端返回 OK）的包数
        uint64_t tx_retry = 0;     // 出口收到 INCOMPLETE 的次数（之后按 retry_backoff 重发）
        uint64_t tx_error = 0;     // 出口收到 GENERIC_ERROR 的次数（之后按 retry_backoff 重发）
        uint64_t tx_unbound = 0;   // 出口未绑定时直接释放的包数
        uint64_t maint_local = 0;  // 本地处理的 hop_count＝0 维护请求数
        uint64_t maint_error = 0;  // 非4字节维护请求，返回 ERROR 响应的次数 (UM p.91 §4.7)
        uint64_t unmodelled = 0;   // 访问未建模寄存器或写只读寄存器的次数：读返回0，写被忽略（首次警告）
    };

    SC_HAS_PROCESS(CPS1848);
    CPS1848(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    // 入口回调：port为端口号0–17
    void ingress_b_transport(int port, tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);

    // 外部可读信息（取自json，构造时缓存）
    std::string get_name() const;  // 器件名称
    double get_version() const;    // 模型版本，未发布版本为0.x
    double get_latency() const;    // 典型延迟，ns：4x、6.25 Gbaud、无争用，直通，UM Table 30
    double get_power() const;      // 典型工作功耗，mW：DS Table 6 典型值，6.25 Gbaud，全部端口使能
    double get_area() const;       // 封装占板面积，mm²，不是裸片面积

    // 可测性接口
    double model_power_mw() const;                // 按当前配置计算的静态功耗，mW（随使能通道和PLL数变化）
    unsigned lanes(unsigned port) const;          // 端口使用的通道数（4、2、1；0表示端口无线路）
    bool cut_through() const;                     // 是否为直通模式（json cut_through；模型中不由寄存器改变）
    std::size_t input_used(unsigned port) const;  // 输入队列当前包数（最多12）
    std::size_t output_used(unsigned port) const; // 输出队列当前包数（最多34）
    const Stats& stats() const { return stats_; }
    double energy_nj();                           // 累计静态能耗，nJ；先结算到当前时刻；timing_enabled为false时恒为0

private:
    // ---- 基本信息（json）----
    std::string name_;            // 器件名称
    double version_ = 0;          // 模型版本
    double latency_ns_ = 0;       // 典型延迟，ns
    double power_typ_mw_ = 0;     // 典型工作功耗，mW
    double area_mm2_ = 0;         // 封装占板面积，mm²

    // ---- 功能配置（json）----
    bool timing_enabled_ = true;        // false时线路时间、交换延迟和能耗全部为0
    unsigned qcfg_[4] = {};             // 四个象限的配置码 QUADx_CFG，0–3；Q2、Q3 的2、3未定义 (UM Table 20)
    double baud_ = 6.25;                // 通道速率，Gbaud；全部端口相同（模型假设）
    bool cut_through_ = false;          // 直通（true）或存储转发（false）；器件复位值为存储转发 (UM p.89 §4.4)
    unsigned default_port_ = 0;         // RTE_DEFAULT_PORT_CSR 复位值，0xDE 路由到此口 (UM p.225 §10.4.5)
    sc_core::sc_time backoff_;          // 出口收到重试或错误后，重发前的等待时间（模型假设），untimed时也生效
    unsigned in_cap_ = 0;               // 输入队列容量，包，UM p.88 §4.3
    unsigned out_cap_ = 0;              // 输出队列容量，包，UM p.92 §4.8（即UM的 Final Buffer）

    // ---- 功耗参数（json，DS Table 6）----
    double pw_core_[5] = {};            // 各速率的 VDD（核心）功耗，mW：6.25、5.0、3.125、2.5、1.25 Gbaud 行
    double pw_vdds_[5] = {};            // 各速率的 VDDS（SerDes接收）功耗，mW，随使能通道数缩放
    double pw_vdda_[5] = {};            // 各速率的 VDDA（PLL）功耗，mW，随使能PLL数缩放
    double pw_vddt_ = 0;                // VDDT（SerDes发送）功耗，mW，随使能通道数缩放
    double pw_vdd3_ = 0;                // VDD3（I/O）功耗，mW，恒定
    double pw_round_ = 0;               // 四舍五入修正，mW：DS Table 6 合计与各轨之和之差
    double p_mw_ = 0;                   // 按当前配置计算的静态功耗，mW
    double energy_nj_ = 0;              // 累计静态能耗，nJ
    sc_core::sc_time power_since_ = sc_core::SC_ZERO_TIME;  // 静态功耗从何时开始积分

    // ---- 由配置推出的端口布局 ----
    unsigned lanes_[kPorts] = {};       // 每口通道数，0表示无线路
    unsigned pll_used_ = 0;             // 使能的PLL数
    unsigned lanes_used_ = 0;           // 使能的通道总数
    unsigned ports_mask_ = 0;           // 有线路端口的位图（位p＝端口p）

    // ---- 器件状态：寄存器与路由表 ----
    uint8_t dev_[256] = {};             // 全局设备路由表，所有入口共用；复位0xDE (UM p.308 §10.12.4)
    uint32_t mask_[40] = {};            // 组播掩码0–39（表值0x40–0x67），位p＝端口p在掩码内；复位0 (UM p.371 §10.15.3)
    uint32_t rte_destid_ = 0;           // RTE_DESTID_CSR：DESTID_MSB（位15:8）、DESTID_LSB（位7:0）；EXTD_EN 未建模 (UM p.223 §10.4.3)
    uint32_t mcast_csr_ = 0;            // MCAST_MASK_PORT_CSR 最近一次写入的值（PORT_STATUS 位除外） (UM p.226 §10.4.6)
    bool mcast_status_ = false;         // MCAST_MASK_PORT_CSR 的 PORT_STATUS：最近一次 Write_to_Verify 的结果
    bool unmodelled_warned_ = false;    // 未建模寄存器的警告只打印一次

    // ---- 交换结构 ----
    struct Pkt {                                    // 一个已接受的包；组播时多个出口共用一个 Pkt
        Packet p;                                   // 解析后的包；发送时重新编码并改写ackID
        unsigned in = 0;                            // 入口端口号
        unsigned pending = 0;                       // 尚未搬入输出队列的出口位图
        uint64_t seq = 0;                           // 接受顺序，用于“最老”判断
        sc_core::sc_time ready[kPorts];             // 每个出口可开始发送的时刻；交换延迟体现在这里
    };
    std::deque<std::shared_ptr<Pkt>> in_q_[kPorts];    // 输入队列，按入口口
    std::deque<std::shared_ptr<Pkt>> out_q_[kPorts];   // 输出队列，按出口口
    std::deque<std::shared_ptr<Pkt>> resp_[kPorts];    // 维护响应队列，按响应发出的口；优先于输出队列
    sc_core::sc_event ev_[kPorts];                     // 新包进入输出队列或响应队列时通知出口线程
    unsigned rr_[kPorts] = {};                         // 每个输出队列对入口的轮询指针
    uint8_t next_ackid_[kPorts] = {};                  // 每口发送ackID计数
    uint64_t seq_ = 0;                                 // 接受顺序计数
    Stats stats_;                                      // 统计量

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);  // 读json并检查valid_range，缺字段或越界抛异常
    void build_ports();                                // 由QUADx_CFG推出每口通道数与PLL数
    double power_now_mw() const;                       // 由通道数和PLL数计算静态功耗，mW
    sc_core::sc_time wire_time(unsigned n_lanes, std::size_t bytes) const;  // 线路时间：（字节数＋4字符）×10 bit ÷（通道数×速率）
    sc_core::sc_time retry_time(unsigned n_lanes) const;   // 重试响应的线路时间：8个字符时间
    sc_core::sc_time latency(unsigned in_w, unsigned out_w) const;  // 交换延迟，Table 30 取两端较大者
    unsigned route(unsigned in, const Packet& p) const;     // 路由判决：返回出口位图，0为丢弃
    unsigned value_ports(unsigned in, uint8_t v) const;     // 路由表值到出口位图
    bool accept(std::size_t used, unsigned cap, unsigned thr) const;  // 准入：剩余空闲包数大于该优先级阈值才接受
    void pump();                                            // 零时间搬运：输入队列 → 输出队列
    void maintenance(unsigned in, const Packet& req, sc_core::sc_time t_eop);  // 本地处理 hop_count＝0 的维护请求
    uint32_t csr_read(uint32_t addr, unsigned in);          // 维护读：未建模地址返回0
    void csr_write(uint32_t addr, uint32_t value);          // 维护写：未建模地址与只读寄存器忽略
    void unmodelled(bool write);                            // 计数并首次警告
    void egress_thread(unsigned port);                      // SC_THREAD（由sc_spawn启动）：维护响应优先，其后按优先级、最老包发送
    void line_wait(const sc_core::sc_time& t);              // 推进时间；timing_enabled为false时不推进
    void account();                                         // 把静态功耗对经过的时间积分进energy_nj_
};

#endif
