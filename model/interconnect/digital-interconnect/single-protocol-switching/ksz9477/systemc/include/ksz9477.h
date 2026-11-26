// KSZ9477S 七端口千兆以太网交换器 —— 帧级事务SystemC模型
//
// 依据：Microchip KSZ9477S Data Sheet DS00002392C（2017–2019），doc/KSZ9477S.pdf。
// 结构：入口ingress[0..6]为TLM-2.0目标套接字，出口egress[0..6]为TLM-2.0发起套接字，端口号1–7对应下标0–6。
//       共享交换引擎完成源地址学习与老化、目的地址查表、泛洪与本地过滤、256 KB共享帧缓存；
//       每个出口一个发送线程，按严格优先级从队列取帧发送。默认存储转发。
// 数据单元：一次b_transport＝一个以太网帧，data＝DA起至FCS（含FCS，不含前导码、SFD和帧间隔）。
//   入口：b_transport在帧末位到达、转发判决之后返回，并在返回前等待一个帧间隔，即端口可接收下一帧的时刻。
//   出口：帧末位离开端口时调用对端egress[i]->b_transport；对端不能背压，其delay与response被忽略。
//   address：入口不使用；出口为端口下标。无tlm_extension，所需信息（VLAN PCP、长度）都从帧字节解析。
// 时间：本模型按端口速率计算接收和发送时间，并在b_transport与出口线程内用wait()推进，
//       因此入口b_transport须在SC_THREAD中调用；对端不再加线路时间。
//       json中timing_enabled为false时，线路时间、处理时间和能耗全部为0。
// 不包含：管理接口（SPI/I2C/MDIO）、复位引脚、VLAN过滤、静态表、PAUSE流控、WRR、cut-through、PTP、PHY链路建立。
// 参数：全部来自json/ksz9477.json。
#ifndef KSZ9477_H
#define KSZ9477_H

#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>
#include <vector>

class KSZ9477 : public sc_core::sc_module {
public:
    static const unsigned kPorts = 7;  // 端口数：5个集成PHY口加2个MAC口，p.1

    tlm_utils::simple_target_socket_tagged<KSZ9477> ingress[kPorts];  // 入口，下标i为端口i+1；一次b_transport＝一帧，须在SC_THREAD中调用（内部会wait）
    tlm_utils::simple_initiator_socket<KSZ9477> egress[kPorts];       // 出口，下标i为端口i+1；帧末位离开时调用，对端须在返回前不wait，其delay与response被忽略

    // 统计量：只增不减，测试平台用差值判断某一段时间内发生的事件
    struct Stats {
        uint64_t rx_frames = 0;    // 帧末位到达的帧数，含之后被丢弃的帧
        uint64_t rx_errors = 0;    // 长度非法（短于64 B，或超过不带标签1518 B／带标签1522 B）而丢弃的帧数
        uint64_t filtered = 0;     // 目的端口与入口相同的本地帧，不转发
        uint64_t flooded = 0;      // 广播、组播或未知单播，向除入口外的全部端口泛洪的帧数
        uint64_t buffer_drops = 0; // 共享缓存不足而丢弃的帧数，不计入任何出口
        uint64_t tx_frames = 0;    // 出口发送完成的副本数，一帧泛洪到6口计6次
    };

    SC_HAS_PROCESS(KSZ9477);
    KSZ9477(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    // 入口回调：port为入口下标0–6；delay参数不使用，时间由内部wait体现
    void ingress_b_transport(int port, tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);

    // 外部可读信息（取自json，构造时缓存，不再重复读文件）
    std::string get_name() const;  // 器件名称
    double get_version() const;    // 模型版本，未发布版本为0.x
    double get_latency() const;    // 典型延迟，ns：1 Gb/s下64 B已知单播，存储转发，不含对端线路时间
    double get_power() const;      // 典型工作功耗，mW：全1000 Mbps、100%利用率
    double get_area() const;       // 封装占板面积，mm²，不是裸片面积

    // 可测性接口
    int lookup(uint64_t mac) const;       // 地址表查询：返回端口下标0–6；未学到或已老化返回-1
    std::size_t buffer_used() const { return buffer_used_; }   // 共享缓存当前占用字节数
    std::size_t buffer_peak() const { return buffer_peak_; }   // 共享缓存峰值占用字节数
    const Stats& stats() const { return stats_; }              // 统计量
    double energy_nj();  // 累计能耗，nJ；先结算到当前时刻；timing_enabled为false时恒为0

private:
    // ---- 基本信息（json）----
    std::string name_;      // 器件名称
    double version_ = 0;    // 模型版本
    double latency_ns_ = 0; // 典型延迟，ns
    double power_mw_ = 0;   // 典型工作功耗，mW
    double area_mm2_ = 0;   // 封装占板面积，mm²

    // ---- 功能配置（json）----
    bool timing_enabled_ = true;      // false时线路时间、处理时间和能耗全部为0，用于只检查功能
    unsigned port_speed_mbps_ = 0;    // 全部端口的速率，Mbps；只取10、100、1000
    unsigned queues_ = 1;             // 每口出口队列数，1、2或4；1时所有帧共用队列0
    sc_core::sc_time aging_;          // 地址表项老化时间；超过该时间未被再次看到的动态表项失效
    std::size_t alu_size_ = 0;        // 地址表容量，表项数；表满且无老化项时新地址不学习
    std::size_t buffer_bytes_ = 0;    // 共享帧缓存容量，字节；按帧长记账
    unsigned pcp_to_queue_[8] = {};   // 802.1p优先级（PCP）到队列号的映射，取值0–3，作用于4队列配置；2队列时取其高位

    // ---- 性能参数（json）----
    sc_core::sc_time processing_;     // 转发处理时间（查表、入队）；帧末位到达后经此时间才可被出口取走；untimed时为0
    unsigned preamble_bytes_ = 0;     // 前导码加SFD字节数，计入线路时间
    unsigned ifg_bits_ = 0;           // 帧间隔，bit；每帧发送后及接收后各占一个间隔
    unsigned min_frame_ = 0;          // 最短合法帧长，字节，含FCS
    unsigned max_untagged_ = 0;       // 不带标签帧的最长合法帧长，字节，含FCS
    unsigned max_tagged_ = 0;         // 带802.1Q标签帧的最长合法帧长，字节，含FCS
    double p_idle_mw_ = 0;            // 空载功耗，mW；由表6-1 Energy Detect各轨电流算出，按恒定功率积分
    double nj_per_bit_ = 0;           // 动态能耗，nJ/bit；由满载与空载之差除以1000 Mb/s×7口×2方向标定，与配置速率无关

    // ---- 器件状态 ----
    struct AluEntry { unsigned port; sc_core::sc_time seen; };  // 地址表项：所在端口下标，最近一次看到该源地址的时刻
    std::map<uint64_t, AluEntry> alu_;  // 地址表，键为48位MAC；学习、迁移和老化都在这里发生
    struct Slot { std::size_t bytes; unsigned copies; };        // 缓存中的一帧：占用字节数，尚未发完的副本数；副本全部发完才释放
    struct Entry {                                              // 出口队列中的一个副本
        std::shared_ptr<std::vector<uint8_t>> frame;  // 帧内容，同一帧的多个副本共享
        std::shared_ptr<Slot> slot;                   // 所属缓存记账
        sc_core::sc_time ready;                       // 可被出口取走的时刻＝帧末位到达＋处理时间
    };
    std::deque<Entry> queue_[kPorts][4];      // 每口4个出口队列，编号越大优先级越高；队列数少于4时只用前面的几个
    sc_core::sc_event work_[kPorts];          // 有新副本入队时通知对应出口线程
    std::size_t buffer_used_ = 0;             // 共享缓存当前占用字节数
    std::size_t buffer_peak_ = 0;             // 共享缓存峰值占用字节数
    Stats stats_;                             // 统计量
    double energy_nj_ = 0;                    // 累计能耗，nJ
    sc_core::sc_time power_since_ = sc_core::SC_ZERO_TIME;  // 静态功耗从何时开始积分

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);      // 读json并检查valid_range，缺字段或越界抛异常
    void forward(unsigned in, std::shared_ptr<std::vector<uint8_t>> frame);  // 一帧已完整接收：判决、学习、查表、入缓存与出口队列
    void learn(uint64_t sa, unsigned port);                // 源地址学习与迁移；表满且无老化项时不学习
    unsigned queue_of(const std::vector<uint8_t>& frame) const;  // 帧的出口队列号，由带标签帧的PCP或无标签时的默认优先级决定
    void egress_thread(unsigned port);                     // SC_THREAD（由sc_spawn启动）：按严格优先级发送本口队列中已就绪的帧
    sc_core::sc_time wire_time(std::size_t bytes) const;   // 一帧的线路时间：（字节数＋前导码）×8 bit÷端口速率
    sc_core::sc_time ifg_time() const;                     // 一个帧间隔的时间
    void line_wait(const sc_core::sc_time& t);             // 推进线路时间；timing_enabled为false时不推进
    void account();                                        // 把静态功耗对经过的时间积分进energy_nj_
    void account_frame(std::size_t bytes);                 // 一帧收或发完成时计入动态能耗（含前导码与帧间隔）
};

#endif
