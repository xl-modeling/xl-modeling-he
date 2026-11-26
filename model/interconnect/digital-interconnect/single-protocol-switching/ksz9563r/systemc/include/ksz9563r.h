// KSZ9563R 三端口千兆以太网交换器 —— 帧级事务SystemC模型
//
// 依据：Microchip KSZ9563R Data Sheet DS00002419F（2025），doc/KSZ9563R.pdf。印刷页码与PDF页码一致，注释中“p.”即手册页码。
// 结构：入口ingress[0..2]为TLM-2.0目标套接字，出口egress[0..2]为TLM-2.0发起套接字，端口号1–3对应下标0–2。
//       端口1、2为集成10/100/1000BASE-T PHY，端口3为RGMII／MII／RMII之一的MAC口，p.1、p.8、p.58。
//       共享交换引擎完成VLAN表查询、源地址学习与老化、目的地址查表、泛洪与本地过滤、共享帧缓存；
//       每个出口一个发送线程，按WRR（默认）或严格优先级从队列取帧发送。存储转发，p.27。
// 数据单元：一次b_transport＝一个以太网帧，data＝DA起至FCS（含FCS，不含前导码、SFD和帧间隔）。
//   入口：b_transport在帧末位到达、转发判决之后返回，并在返回前等待一个帧间隔，即端口可接收下一帧的时刻。
//   出口：帧末位离开端口时调用对端egress[i]->b_transport；对端不能背压，其delay与response被忽略。
//   address：入口不使用；出口为端口下标。无tlm_extension，所需信息（VLAN标签、PCP、长度、EtherType）都从帧字节解析。
// 时间：本模型按端口速率计算接收和发送时间，并在b_transport与出口线程内用wait()推进，
//       因此入口b_transport须在SC_THREAD中调用；对端不再加线路时间。
//       json中timing_enabled为false时，线路时间、处理时间和能耗全部为0。
// 不包含：管理接口（SPI／I²C／MIIM）、复位引脚、静态地址表、保留组播表、端口基于VLAN的端口映射、
//         WRR权重的动态改写、速率限制、标签插入与删除、尾标签、镜像、ACL、802.1X、PAUSE流控的发送、
//         PTP（IEEE 1588）、PHY链路建立。见doc/ksz9563r_说明.md。
// 参数：全部来自json/ksz9563r.json。
#ifndef KSZ9563R_H
#define KSZ9563R_H

#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>
#include <vector>

class KSZ9563R : public sc_core::sc_module {
public:
    static const unsigned kPorts = 3;       // 端口数：2个集成PHY口（1–2）、1个RGMII／MII／RMII MAC口（3），p.1、p.8
    static const unsigned kPhyPorts = 2;    // 集成PHY口数（端口1–2），p.8
    static const unsigned kQueues = 4;      // 每口出口队列数上限，1、2或4个可用，p.34
    static const unsigned kVlanIds = 4096;  // VLAN表项数，VID 0–4095，p.1、p.31
    static const unsigned kFidMax = 128;    // 活动VLAN组（FID）数，7位FID，p.1、p.101

    tlm_utils::simple_target_socket_tagged<KSZ9563R> ingress[kPorts];  // 入口，下标i为端口i+1；一次b_transport＝一帧，须在SC_THREAD中调用（内部会wait）
    tlm_utils::simple_initiator_socket<KSZ9563R> egress[kPorts];       // 出口，下标i为端口i+1；帧末位离开时调用，对端须在返回前不wait，其delay与response被忽略

    // 统计量：只增不减，测试平台用差值判断某一段时间内发生的事件
    struct Stats {
        uint64_t rx_frames = 0;         // 帧末位到达的帧数，含之后被丢弃的帧
        uint64_t rx_errors = 0;         // 长度非法（不计VLAN标签时短于64 B，或超过合法最大长度）而丢弃的帧数，p.26
        uint64_t flow_ctrl_drops = 0;   // MAC控制帧（EtherType 0x8808或DA为01-80-C2-00-00-01）被过滤的帧数，p.84、p.29
        uint64_t vid_drops = 0;         // 802.1Q开启时VID在VLAN表中无效而丢弃的帧数，p.32
        uint64_t ingress_filtered = 0;  // 入口VLAN过滤：VLAN表中该VID的端口映射不含入口端口而丢弃的帧数，p.175
        uint64_t filtered = 0;          // 目的端口与入口相同的本地帧，或VLAN过滤后无可发送端口，不转发，p.29
        uint64_t flooded = 0;           // 广播、组播或未学到的单播，按VLAN端口映射泛洪的帧数，p.32
        uint64_t alu_evictions = 0;     // 地址表某一桶已满时覆盖最久未见的动态表项的次数，p.29
        uint64_t buffer_drops = 0;      // 共享缓存不足而丢弃的帧数，不计入任何出口，p.27
        uint64_t tx_frames = 0;         // 出口发送完成的副本数，一帧泛洪到2口计2次
    };

    // VLAN表项，对应VLAN Table Entry 0–2寄存器中的VALID、FORWARD OPTION、PORT FORWARD、FID，p.101–103
    struct VlanEntry {
        bool valid = false;           // 表项有效位，p.101
        bool forward_option = false;  // FO位：1时转发端口仅由VLAN端口映射决定，p.101
        uint8_t members = 0;          // 端口映射（PORT FORWARD），bit0为端口1，bit2为端口3，p.102
        uint8_t fid = 0;              // 滤波标识符FID，参与地址表哈希，p.101
    };

    SC_HAS_PROCESS(KSZ9563R);
    KSZ9563R(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    // 入口回调：port为入口下标0–2；delay参数不使用，时间由内部wait体现
    void ingress_b_transport(int port, tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);

    // 外部可读信息（取自json，构造时缓存，不再重复读文件）
    std::string get_name() const;  // 器件名称
    double get_version() const;    // 模型版本，未发布版本为0.x
    double get_latency() const;    // 典型延迟，ns：1 Gb/s下64 B已知单播，存储转发，不含对端线路时间，处理时间按假设取0
    double get_power() const;      // 典型工作功耗，mW：全1000 Mbps、100%利用率，p.197
    double get_area() const;       // 封装占板面积，mm²（64-pin VQFN，8.00×8.00 mm塑封体），不是裸片面积，p.219

    // 端口与配置查询（测试平台用）
    bool is_phy(unsigned port) const;            // 端口1–2为集成PHY返回true，端口3为MAC返回false，p.8、p.58
    unsigned speed_mbps(unsigned port) const;    // 端口1–3的速率，Mb/s（port为1–3）
    std::string port3_interface() const;         // 端口3的接口：MII、RMII或RGMII，p.16–17

    // 可测性接口。以下接口代替管理接口的寄存器读写，见说明文档“模型限制”
    int lookup(uint64_t mac, unsigned fid = 0) const;   // 地址表查询：返回端口下标0–2；未学到、已老化或不在该FID返回-1
    void vlan_write(unsigned vid, bool valid, uint8_t members, unsigned fid, bool forward_option);  // 写VLAN表项，等同寄存器写入，p.101–103
    const VlanEntry& vlan(unsigned vid) const { return vlan_[vid % kVlanIds]; }  // 读VLAN表项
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
    bool timing_enabled_ = true;               // false时线路时间、处理时间和能耗全部为0，用于只检查功能
    unsigned speed_mbps_[kPorts] = {};         // 各端口速率，Mb/s；只取10、100、1000，端口3须与其接口匹配，p.17、p.58
    std::string port3_interface_;              // 端口3接口：RGMII（10／100／1000）、MII或RMII（10／100），p.16–17
    bool vlan_enable_ = false;                 // 802.1Q VLAN总开关，关闭时忽略标签、全部使用默认VID 1，p.77
    bool ingress_vlan_filter_ = false;         // 入口VLAN过滤（模型对全部端口统一设置），p.175
    bool egress_vlan_filter_ = false;          // 动态表项出口VLAN过滤：地址表端口映射与VLAN端口映射取交集，p.79
    bool hash_crc_ = true;                     // 地址表哈希：true为CRC-CCITT（01b），false为直接寻址（00b），p.77、p.28
    bool aging_enabled_ = true;                // 地址表老化使能，p.78
    sc_core::sc_time aging_;                   // 老化时间＝age_period×age_count，超过该时间未被再次看到的动态表项失效，p.80、p.77
    std::size_t alu_size_ = 0;                 // 地址表总项数，4096，p.28
    unsigned ways_ = 0;                        // 地址表每桶项数（4路），p.28
    std::size_t buckets_ = 0;                  // 地址表桶数＝总项数÷路数，1024，p.28
    std::size_t buffer_bytes_ = 0;             // 共享帧缓存容量，字节；按帧长记账，p.1、p.27（两处数值冲突，见说明）
    unsigned priority_to_queue_[8] = {};       // 优先级到出口队列号的映射（4队列下标），默认{0,0,1,1,2,2,3,3}，p.170
    unsigned queues_ = 1;                      // 每口出口队列数，1、2或4，p.134
    bool strict_ = false;                      // 调度方式：true为严格优先级，false为WRR，p.172
    unsigned weight_[kQueues] = {};            // WRR各队列权重，每次轮到该队列时可连续发送的帧数，p.173
    bool jumbo_enable_ = false;                // 巨帧支持，p.85
    unsigned mtu_payload_ = 0;                 // 巨帧时载荷上限，字节，不含帧头与FCS，p.76
    bool filter_pause_ = true;                 // 过滤MAC控制帧（EtherType 0x8808或DA 01-80-C2-00-00-01），p.84、p.86

    // ---- 性能参数（json）----
    sc_core::sc_time processing_;     // 转发处理时间（查表、入队）；帧末位到达后经此时间才可被出口取走；untimed时为0
    unsigned preamble_bytes_ = 0;     // 前导码加SFD字节数，计入线路时间
    unsigned ifg_bits_ = 0;           // 帧间隔，bit；每帧发送后及接收后各占一个间隔，p.26
    unsigned min_frame_ = 0;          // 最短合法帧长，字节，不计VLAN标签、含FCS，p.26
    unsigned max_untagged_ = 0;       // 不带标签帧的最长合法帧长，字节，含FCS，非巨帧，p.26
    unsigned max_tagged_ = 0;         // 带802.1Q标签帧的最长合法帧长，字节，含FCS，非巨帧，p.26
    double p_idle_mw_ = 0;            // 空载功耗，mW；由表6-1 Energy Detect各轨电流算出，按恒定功率积分，p.197
    double nj_per_bit_ = 0;           // 动态能耗，nJ/bit；由满载与空载之差除以1000 Mb/s×3口×2方向标定，与配置速率无关，p.197

    // ---- 器件状态 ----
    struct AluEntry {                 // 地址表项
        bool valid;                   // 有效位，无效项可被新地址覆盖
        uint64_t mac;                 // 48位MAC地址
        unsigned fid;                 // 所属FID
        unsigned port;                // 所在端口下标
        sc_core::sc_time seen;        // 最近一次看到该源地址的时刻，老化与LRU覆盖都以此为准
    };
    std::vector<AluEntry> alu_;       // 地址表，buckets_×ways_项；桶b占下标b×ways_起的ways_项，p.28
    std::vector<VlanEntry> vlan_;     // VLAN表，4096项，p.101
    struct Slot { std::size_t bytes; unsigned copies; };        // 缓存中的一帧：占用字节数，尚未发完的副本数；副本全部发完才释放
    struct Entry {                                              // 出口队列中的一个副本
        std::shared_ptr<std::vector<uint8_t>> frame;  // 帧内容，同一帧的多个副本共享
        std::shared_ptr<Slot> slot;                   // 所属缓存记账
        sc_core::sc_time ready;                       // 可被出口取走的时刻＝帧末位到达＋处理时间
    };
    std::deque<Entry> queue_[kPorts][kQueues];  // 每口4个出口队列，编号越大优先级越高；队列数少于4时只用前面的几个，p.34、p.40
    sc_core::sc_event work_[kPorts];            // 有新副本入队时通知对应出口线程
    unsigned wrr_cur_[kPorts] = {};             // WRR：当前服务的队列号，每口独立，p.40
    unsigned wrr_left_[kPorts] = {};            // WRR：当前队列本轮剩余可发送帧数，0表示尚未开始本轮，p.173
    std::size_t buffer_used_ = 0;             // 共享缓存当前占用字节数
    std::size_t buffer_peak_ = 0;             // 共享缓存峰值占用字节数
    Stats stats_;                             // 统计量
    double energy_nj_ = 0;                    // 累计能耗，nJ
    sc_core::sc_time power_since_ = sc_core::SC_ZERO_TIME;  // 静态功耗从何时开始积分

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);      // 读json并检查valid_range，缺字段或越界抛异常
    void forward(unsigned in, std::shared_ptr<std::vector<uint8_t>> frame);  // 一帧已完整接收：长度与控制帧检查、VLAN、学习、查表、判决、入缓存与出口队列
    void learn(uint64_t sa, unsigned fid, unsigned port);  // 源地址学习与迁移；桶满时覆盖最久未见的动态项
    unsigned bucket_of(uint64_t mac, unsigned fid) const;  // 地址表桶号：哈希（或直接寻址）低10位加FID，模桶数
    bool aged(const AluEntry& e, sc_core::sc_time now) const;  // 动态项是否已超过老化时间
    unsigned max_len(bool tagged) const;                   // 合法最大帧长，含FCS；巨帧时按载荷上限加帧头与FCS
    unsigned queue_of(const std::vector<uint8_t>& frame) const;  // 帧的出口队列号，由标签PCP或默认优先级0决定
    int select_queue(unsigned port, sc_core::sc_time& earliest, bool& any);  // 选出下一个发送的队列（严格优先级或WRR），-1表示均未就绪
    void egress_thread(unsigned port);                     // SC_THREAD（由sc_spawn启动）：按调度方式发送本口队列中已就绪的帧
    sc_core::sc_time wire_time(unsigned port, std::size_t bytes) const;  // 一帧在指定端口的线路时间：（字节数＋前导码）×8 bit÷端口速率
    sc_core::sc_time ifg_time(unsigned port) const;        // 一个帧间隔在指定端口的时间
    void line_wait(const sc_core::sc_time& t);             // 推进线路时间；timing_enabled为false时不推进
    void account();                                        // 把静态功耗对经过的时间积分进energy_nj_
    void account_frame(std::size_t bytes);                 // 一帧收或发完成时计入动态能耗（含前导码与帧间隔）
};

#endif
