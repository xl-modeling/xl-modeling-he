// LAN9514 USB 2.0 四口集线器 + 10/100以太网控制器 —— 事务级SystemC模型（混合协议：USB↔以太网）
//
// 依据：Microchip LAN9514/LAN9514i DS00002306A（2016，54页），doc/LAN9514_LAN9514i.pdf。
//       手册只给出硬件功能、引脚、EEPROM格式与集线器配置默认值、功耗和AC参数；以太网控制器的寄存器、USB厂商请求、
//       TX命令字、RX状态字、FIFO大小在手册中没有（在另一份数据册中），本模型取最小集并在doc/lan9514_说明.md“模型假设”中逐项列出。
// 结构：上游口（TLM目标）→ 路由 → 集线器端口1（内部以太网控制器，USB设备）与端口2–5（外部，TLM发起 downstream[0..3]）；
//       以太网控制器 = 控制端点＋批量OUT（TX帧）＋批量IN（RX帧）＋中断端点，经TX／RX FIFO连接MAC：eth_tx（TLM发起）、eth_rx（TLM目标）。
//       集线器部分由usb2514b改写：每口一个TT、端口供电与过流引脚、描述符与集线器类请求。
// 混合协议路径：主机的USB批量OUT传输经集线器转发到端口1的以太网控制器，变成eth_tx上的以太网帧；
//       eth_rx上到达的以太网帧经过滤进入RX FIFO，由主机的USB批量IN传输经集线器取走。USB与以太网之间有FIFO、过滤和命令字／状态字映射。
// USB：一次b_transport = 一次完整USB传输（控制：SETUP＋数据＋状态；批量／中断：数据阶段）。UsbExtension与usb2514b相同。
//      TLM响应：TLM_OK_RESPONSE表示有设备应答（握手为ACK、NAK或STALL）；TLM_ADDRESS_ERROR_RESPONSE表示无设备应答。
//      TLM_IGNORE_COMMAND不传数据：上游口表示总线事件（复位／挂起／恢复），下游口表示集线器对设备的探测或总线事件。
// 以太网：沿用ksz9477的帧约定。一次b_transport = 一个以太网帧，data = DA起至FCS（含FCS，不含前导码、SFD和帧间隔）。
//      eth_rx：b_transport在帧末位到达、过滤入FIFO之后，再等待一个帧间隔才返回（端口可接收下一帧的时刻）；
//      eth_tx：帧末位离开时调用对端的b_transport，对端不能背压，其delay与response被忽略，之后等待一个帧间隔。
//      address不使用，无tlm_extension。线路时间 = (帧字节数＋前导码SFD 8)×8÷链路速率（10或100 Mbit/s）。
// USB批量管道上的命令字（手册没有，模型约定，格式见doc）：
//      OUT（端点2）：TX_CMD_A(4字节，小端) TX_CMD_B(4字节，小端) 帧数据；一次传输一个单段帧。
//      IN（端点1）：每帧 RX状态字(4字节) [RXDOFF填充] 帧(DA…FCS) [补到4字节边界]；HW_CFG.MEF=1时一次传输可含多帧。
//      中断IN（端点3）：4字节 INT_STS & INT_EP_CTL。
// 寄存器：经USB厂商控制请求0xA0（写）／0xA1（读）访问，wIndex为偏移，数据4字节小端；偏移表见头文件枚举EthReg。
// 引脚：全部须绑定。nreset、vbus_det、ocs_n[4]、eth_link为输入；prtpwr[4]、led_*_n为输出，输出只由内部一个进程写，
//       状态改变后在下一个delta周期更新，测试平台读取前须wait(SC_ZERO_TIME)或更久。
// 时间：本模型在b_transport内用wait()计时，因此须在SC_THREAD中调用（USB上游口与eth_rx）。端口复位／恢复和以太网发送在后台线程中完成。
//       json中timing_enabled为false时，所有时间与能耗为0（功能运行）。
// 参数：全部来自json/lan9514.json。
// 不包含：EEPROM控制器与自动加载、PortMap映射模式、PortSwap、PHYBoost、JTAG、GPIO、LED闪烁、MII／PHY寄存器、流控、半双工冲突与退避、
//         以太网校验和卸载、唤醒（WoL／Magic Packet／GPIO）、反向过滤，详见doc/lan9514_说明.md。
#ifndef LAN9514_H
#define LAN9514_H

#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>
#include <vector>

class LAN9514 : public sc_core::sc_module {
public:
    static const unsigned kPorts = 5;     // 集线器端口数：端口1为内部以太网控制器，端口2–5为外部下游口（NRD默认bit1＝端口1非可拆卸，p.22；引脚USBDP/DM2–5，p.9–10）
    static const unsigned kExtPorts = 4;  // 外部下游口数量
    static const unsigned kEthPort = 1;   // 以太网控制器所在的集线器端口号

    enum class TransferType { control, bulk, interrupt };  // 传输类型：控制含SETUP、数据（可空）、状态；批量／中断只有数据阶段
    enum class Speed { high, full, low };                  // 设备速率，USB 2.0
    enum class Handshake { none, ack, nak, stall };        // 握手结果：none无设备应答；nak表示设备或集线器暂无数据；stall为协议STALL
    enum class BusEvent { none, reset, suspend, resume };  // 总线事件（仅TLM_IGNORE_COMMAND使用）：none＝探测；reset＝总线复位；suspend／resume＝挂起／恢复

    // 以太网控制器寄存器偏移（模型约定的最小集，手册没有；偏移与位已对照Linux内核drivers/net/usb/smsc95xx.h核对一致）
    enum EthReg : unsigned {
        ID_REV = 0x000,       // 只读：芯片ID（高16位EC00h）与版本
        INT_STS = 0x008,      // 中断状态，写1清除：bit15 PHY_INT（链路变化）、bit11 RXDF_INT（RX FIFO溢出丢帧）
        TX_CFG = 0x010,       // bit2 TX_ON（USB到TX FIFO的数据通路使能）、bit0 FIFO_FLUSH（写1清空TX FIFO，自清零）
        HW_CFG = 0x014,       // bit0 SRST（软复位，自清零）、bit5 MEF（一次批量IN可含多帧）、bit10:9 RXDOFF（RX状态字后的填充字节数0–3）
        RX_FIFO_INF = 0x018,  // 只读：bit15:0 RX FIFO已用字节，bit23:16 RX FIFO中的帧数（最大255）
        PM_CTRL = 0x020,      // bit6:5 SUS_MODE：0 SUSPEND0、1 SUSPEND1、2或3 SUSPEND2（默认，p.5）
        INT_EP_CTL = 0x068,   // 中断端点使能：bit n允许INT_STS的bit n出现在中断端点
        MAC_CR = 0x100,       // bit2 RXEN、bit3 TXEN、bit11 BCAST（禁止接收广播）、bit18 PRMS（混杂）、bit19 MCPAS（接收所有组播）
        ADDRH = 0x104,        // MAC地址高16位（字节5、4）
        ADDRL = 0x108,        // MAC地址低32位（字节3、2、1、0；字节0为首个发送的字节）
        HASHH = 0x10C,        // 组播哈希表高32位
        HASHL = 0x110         // 组播哈希表低32位
    };
    enum : uint32_t {  // 寄存器位
        INT_PHY = 1u << 15, INT_RXDF = 1u << 11, TXCFG_ON = 1u << 2, TXCFG_FLUSH = 1u << 0,
        HW_SRST = 1u << 0, HW_MEF = 1u << 5, HW_RXDOFF_SHIFT = 9,
        MAC_RXEN = 1u << 2, MAC_TXEN = 1u << 3, MAC_BCAST_DIS = 1u << 11, MAC_PRMS = 1u << 18, MAC_MCPAS = 1u << 19
    };

    struct SetupPacket {                  // USB SETUP包的8个字段，USB 2.0 §9.3
        uint8_t bmRequestType = 0;        // 请求类型；bit7为数据方向，bit6:5为类型（0标准、1类、2厂商），bit4:0为接收者（0设备、3其他即端口）
        uint8_t bRequest = 0;             // 请求号；厂商请求0xA0写寄存器、0xA1读寄存器
        uint16_t wValue = 0;              // 参数；特性请求中为特性选择符，描述符请求中高字节为描述符类型、低字节为索引
        uint16_t wIndex = 0;              // 参数；集线器端口请求中为逻辑端口号（从1开始）；厂商寄存器请求中为寄存器偏移
        uint16_t wLength = 0;             // 数据阶段长度，字节
    };

    // 每次USB传输附带的信息。输入字段由主机填写；输出字段由认领传输的设备或集线器回写
    struct UsbExtension : tlm::tlm_extension<UsbExtension> {
        uint8_t device_address = 0;                 // 输入：目标设备地址，0–127；0为默认地址（未分配）
        uint8_t endpoint = 0;                       // 输入：端点号；控制传输为0，集线器状态变化端点为1；以太网控制器：批量IN 1、批量OUT 2、中断IN 3
        TransferType type = TransferType::control;  // 输入：传输类型
        bool in = false;                            // 输入：数据方向，true=设备到主机；设备据此决定读写，集线器只用传输类型
        SetupPacket setup;                          // 输入：仅控制传输使用
        BusEvent bus_event = BusEvent::none;        // 输入：仅TLM_IGNORE_COMMAND使用，见BusEvent
        Speed speed = Speed::high;                  // 上游总线复位事件时为输入（主机能力，决定集线器工作为高速或全速集线器）；下游探测时为输出（设备回写速率）
        Handshake handshake = Handshake::none;      // 输出：握手结果，ack、nak或stall时有设备应答
        unsigned actual_length = 0;                 // 输出：实际传输的数据字节数；IN时为设备返回字节数，短包时小于数据长度

        tlm::tlm_extension_base* clone() const override { return new UsbExtension(*this); }
        void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const UsbExtension&>(e); }
    };

    // 统计量：只增不减，测试平台用差值判断某一段时间内发生的事件
    struct Stats {
        uint64_t tx_frames = 0;        // 已在eth_tx上发送的帧数
        uint64_t tx_fifo_naks = 0;     // TX FIFO无空间或TX_ON未使能而NAK批量OUT的次数
        uint64_t tx_oversize = 0;      // 长度超过max_frame_bytes而丢弃的发送帧数（USB传输仍被应答）
        uint64_t rx_frames = 0;        // 过滤通过并进入RX FIFO的帧数
        uint64_t rx_fifo_overflow = 0; // RX FIFO空间不足而丢弃的帧数
        uint64_t rx_filtered = 0;      // 地址过滤丢弃的帧数
        uint64_t rx_crc_errors = 0;    // FCS错误丢弃的帧数
        uint64_t rx_length_errors = 0; // 长度短于min_frame_bytes或超过max_frame_bytes而丢弃的帧数
        uint64_t rx_dropped_down = 0;  // 链路断开、RXEN为0或上游挂起时丢弃的帧数
    };

    tlm_utils::simple_target_socket<LAN9514> upstream;                       // 上游口，接主机；一次b_transport=一次完整USB传输，须在SC_THREAD中调用（内部会wait）
    tlm_utils::simple_initiator_socket_optional<LAN9514> downstream[kExtPorts];  // 外部下游口：下标0–3对应集线器端口2–5；未绑定的口视为无设备
    tlm_utils::simple_initiator_socket<LAN9514> eth_tx;                      // 以太网发送口，接对端（交换机或PHY模型）；一次b_transport=一帧，对端须在返回前不wait
    tlm_utils::simple_target_socket<LAN9514> eth_rx;                         // 以太网接收口；一次b_transport=一帧，须在SC_THREAD中调用（内部会wait线路时间）

    sc_core::sc_in<bool> nreset;                     // nRESET，低有效，至少1 µs（p.8、p.43）；拉低时端口断电、事务终止、寄存器与FIFO回复位值
    sc_core::sc_in<bool> vbus_det;                   // VBUS_DET，高=上游VBUS存在（p.9）；下降沿相当于上游断开
    sc_core::sc_in<bool> ocs_n[kExtPorts];           // PRTCTL[2..5]作输入时的过流指示，低有效（p.10、§2.2）；下标0–3对应端口2–5；经OC_TIMER滤波后生效
    sc_core::sc_in<bool> eth_link;                   // 以太网PHY链路状态，高=链路建立；速率与双工由json phy_speed、phy_full_duplex给出（自协商结果）
    sc_core::sc_out<bool> prtpwr[kExtPorts];         // PRTCTL[2..5]作输出时的端口供电使能，高=供电（p.10、§2.2）；下标0–3对应端口2–5；成组供电时同步
    sc_core::sc_out<bool> led_fdx_n;                 // nFDX_LED，低=链路为全双工（p.8）
    sc_core::sc_out<bool> led_lnk_n;                 // nLNKA_LED，低=链路建立（p.8）；活动闪烁未建模
    sc_core::sc_out<bool> led_spd_n;                 // nSPD_LED，低=速率为100 Mbit/s（p.8）；自协商期间也为低的行为未建模

    SC_HAS_PROCESS(LAN9514);
    LAN9514(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);      // 上游口入口；delay参数不使用，时间由内部wait体现
    void eth_b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);  // 以太网接收口入口；delay参数不使用
    void start_of_simulation() override;  // 仿真开始前探测已绑定的外部下游口，相当于上电后的连接检测

    // 外部可读信息（取自json，构造时缓存；实现在.cpp）
    std::string get_name() const;     // 器件名称
    double get_version() const;       // 模型版本，未发布版本为0.x
    double get_latency() const;       // 典型延迟，ns：高速事务经本集线器的往返中继（2×hub_delay），不含设备时间与以太网线路时间
    double get_power() const;         // 典型工作功耗，mW：100BASE-TX全双工、USB高速（Table 4-4）
    double get_area() const;          // 封装占板面积，mm²，64-QFN 9×9，不是裸片面积

    // 可测性接口（无副作用）
    uint8_t hub_reg(unsigned eeprom_offset) const { return hub_[eeprom_offset]; }   // 集线器配置字节，按EEPROM偏移20h–39h（Table 3-3）
    uint32_t eth_reg(unsigned offset) const;                                        // 以太网寄存器当前值（EthReg偏移）
    bool online() const;                                                            // 集线器已向上游连接：不在复位、启动完成且VBUS存在
    uint8_t hub_address() const { return hub_addr_; }                               // 集线器当前地址
    uint8_t eth_address() const { return eth_addr_; }                               // 以太网控制器当前USB地址
    bool eth_configured() const { return eth_config_; }                             // 以太网控制器已被SET_CONFIGURATION
    bool configured() const { return configured_; }                                 // 主机已对集线器SET_CONFIGURATION
    bool suspended() const { return suspended_; }                                   // 上游总线挂起
    bool upstream_high_speed() const { return upstream_hs_; }                       // 集线器工作为高速集线器
    bool multi_tt_active() const { return alt_multi_; }                             // 当前为多TT
    unsigned logical_ports() const { return n_logical_; }                           // 向主机报告的口数（扣除已禁用口）
    bool port_power(unsigned p) const { return port_[p].power; }                    // 物理口p（1–5）是否供电
    bool port_enabled(unsigned p) const { return port_[p].enabled; }                // 物理口p是否使能
    bool link_up() const { return link_; }                                          // 当前链路状态（已采样eth_link）
    std::size_t tx_fifo_used() const { return tx_used_; }                           // TX FIFO已用字节
    std::size_t rx_fifo_used() const { return rx_used_; }                           // RX FIFO已用字节
    std::size_t rx_fifo_frames() const { return rx_q_.size(); }                     // RX FIFO中的帧数
    const Stats& stats() const { return stats_; }                                   // 统计量
    double power_now_mw() const { return power_now_mw_; }                           // 当前状态的功率，mW
    double energy_nj();                                                             // 累计能耗，nJ；timing_enabled为false时恒为0

private:
    enum HubReg : unsigned {  // 集线器配置字节的EEPROM偏移，Table 3-3 p.21–27
        VIDL = 0x20, VIDM, PIDL, PIDM, DIDL, DIDM, CFG1, CFG2, CFG3, NRD, PDS, PDB, MAXPS, MAXPB, HCMCS, HCMCB,
        PWRT, BOOSTUP, BOOST5, BOOST42, RSV34, PRTSP, PRTR12, PRTR34, PRTR5, STCD, HUB_REGS
    };

    // ---- 基本信息（json）----
    std::string name_;             // 器件名称
    double version_ = 0;           // 模型版本
    double latency_ns_ = 0;        // 典型延迟，ns
    double typical_power_mw_ = 0;  // 典型工作功耗，mW；get_power()返回此值，与当前状态功率power_now_mw_分开保存
    double area_mm2_ = 0;          // 封装占板面积，mm²

    // ---- 功能配置（json）----
    bool timing_enabled_ = true;   // false时传输时间、线路时间、复位时间、启动时间和能耗全部为0，用于只检查功能
    uint16_t vid_ = 0, pid_ = 0, did_ = 0;  // 集线器VID、PID、DID（偏移20h–25h）
    bool self_powered_cfg_ = false;     // CFG1 bit7 SELF_BUS_PWR默认值
    bool hs_disable_cfg_ = false;       // CFG1 bit5 HS_DISABLE默认值
    bool mtt_enable_cfg_ = false;       // CFG1 bit4 MTT_ENABLE默认值
    bool eop_disable_cfg_ = false;      // CFG1 bit3 EOP_DISABLE默认值（只存入寄存器，模型不用）
    unsigned current_sns_cfg_ = 0;      // CFG1 bit2:1 CURRENT_SNS默认值：0成组、1逐口、2无过流检测
    bool port_pwr_cfg_ = false;         // CFG1 bit0 PORT_PWR默认值：true逐口供电，false成组供电
    unsigned oc_timer_cfg_ = 0;         // CFG2 bit5:4 OC_TIMER默认值：0–3对应50／100／200／400 ns
    bool compound_cfg_ = false;         // CFG2 bit3 COMPOUND默认值
    uint8_t cfg3_cfg_ = 0;              // CFG3整字节默认值（bit3 PRTMAP_EN）
    uint8_t nrd_cfg_ = 0, pds_cfg_ = 0, pdb_cfg_ = 0;  // NRD、PDS、PDB默认值：bit n对应端口n
    uint8_t max_power_sp_ = 0, max_power_bp_ = 0;      // MAXPS／MAXPB默认值，2 mA单位
    uint8_t hc_max_sp_ = 0, hc_max_bp_ = 0;            // HCMCS／HCMCB默认值，2 mA单位
    uint8_t power_on_time_ = 0;         // PWRT默认值，2 ms单位
    uint16_t eth_vid_ = 0, eth_pid_ = 0, eth_did_ = 0;  // 以太网控制器的VID、PID、DID
    uint8_t eth_flags_ = 0;             // 以太网控制器配置标志：bit0自供电、bit2支持远程唤醒，Table 3-2
    uint8_t eth_max_power_ = 0;         // 以太网控制器bMaxPower，2 mA单位
    uint8_t eth_fs_poll_ = 0, eth_hs_poll_ = 0;  // 中断端点轮询间隔（全速／高速），ms
    uint64_t mac_default_ = 0;          // 复位时MAC地址（ADDRH:ADDRL），无EEPROM时为全1，Table 3-11
    uint32_t id_rev_ = 0;               // ID_REV复位值
    std::size_t rx_fifo_bytes_ = 0;     // RX FIFO容量，字节；模型假设
    std::size_t tx_fifo_bytes_ = 0;     // TX FIFO容量，字节；模型假设
    unsigned phy_speed_ = 100;          // 自协商得到的链路速率，Mbit/s（10或100）
    bool phy_full_duplex_ = true;       // 自协商得到的双工；半双工时收发共用线路，不建冲突
    unsigned preamble_bytes_ = 0;       // 前导码加SFD字节数，计入线路时间
    unsigned ifg_bits_ = 0;             // 帧间隔，bit；每帧收发后各占一个间隔
    unsigned min_frame_ = 0;            // 最短合法帧长，字节，含FCS
    unsigned max_frame_ = 0;            // 最长合法帧长，字节，含FCS

    // ---- 性能参数（json）----
    double hs_bps_ = 0, fs_bps_ = 0, ls_bps_ = 0;  // USB线速，bit/s
    unsigned hs_overhead_ = 0, fs_overhead_ = 0, ls_overhead_ = 0;  // 每个数据包的协议开销，字节；模型假设
    sc_core::sc_time hub_delay_;        // 单向中继延迟；模型假设
    sc_core::sc_time reset_time_;       // 端口复位时间TDRST，10 ms
    sc_core::sc_time resume_time_;      // 端口恢复信号时间TDRSMDN，20 ms
    sc_core::sc_time startup_time_;     // nRESET释放到连接上游的时间（EEPROM探测）
    double vdd_ = 0;                    // 3.3 V电源电压，V
    double icc_susp0_ = 0, icc_susp1_ = 0, icc_susp2_ = 0;  // 挂起电流，mA，表4-1–4-3
    double icc_100_hs_ = 0, icc_10_hs_ = 0, icc_10_fs_ = 0, icc_100_fs_ = 0;  // 工作电流，mA：100M／10M × USB高速／全速，表4-4（100M＋全速为推算）

    // ---- 集线器状态 ----
    struct PortState {                  // 物理口状态，下标1–5（1为以太网控制器）
        bool attached = false;          // 有设备：端口1恒为真；外部口为绑定了TLM连接且设备应答探测
        Speed speed = Speed::high;      // 设备速率（原始速率；经本集线器的有效速率见eff_speed）
        bool disabled = false;          // 被PDS／PDB永久禁用，不向主机报告
        bool power = false;             // PORT_POWER；外部口同时驱动prtpwr引脚
        bool enabled = false;           // PORT_ENABLE；复位期间为假，复位结束置真
        bool resetting = false;         // 正在复位（TDRST期间）
        bool suspended = false;         // 端口已挂起（PORT_SUSPEND）
        bool oc = false;                // PORT_OVER_CURRENT：滤波后的过流状态
        bool c_connection = false;      // C_PORT_CONNECTION变化位，上电时若有设备置位
        bool c_enable = false;          // C_PORT_ENABLE变化位（本模型不置位）
        bool c_suspend = false;         // C_PORT_SUSPEND变化位，恢复完成时置位
        bool c_oc = false;              // C_PORT_OVER_CURRENT变化位，过流状态每次改变时置位
        bool c_reset = false;           // C_PORT_RESET变化位，复位结束置位
        sc_core::sc_time oc_since;      // 过流输入开始有效的时刻，用于OC_TIMER滤波
        bool oc_pending = false;        // 过流输入已有效、正在滤波
        bool busy = false;              // 后台线程正在执行该口的复位或恢复；期间新的复位／恢复请求被忽略
    };
    enum class PortOp { reset, resume };  // 交给端口后台线程的操作
    PortState port_[kPorts + 1];          // 下标1–5；下标0不用
    PortOp port_op_[kPorts + 1];          // 端口后台线程待执行的操作
    sc_core::sc_event port_req_[kPorts + 1];  // 通知端口后台线程有新操作
    unsigned n_logical_ = 0;              // 向主机报告的口数，禁用的口被扣除
    unsigned phys_of_logical_[kPorts + 1] = {};  // 逻辑口号（1起）到物理口号的映射；扣除禁用口后顺序排列，§3.3 CFG3 PRTMAP_EN=0
    uint8_t hub_[HUB_REGS] = {};          // 集线器配置字节，按EEPROM偏移索引（只用20h–39h）
    bool in_reset_ = false;               // nRESET有效
    bool cfg_done_ = false;               // 启动完成，集线器已连接上游（STCD默认USB_ATTACH=1，p.31）
    uint8_t hub_addr_ = 0;                // 集线器地址，SET_ADDRESS设置，上电与总线复位后为0
    bool configured_ = false;             // 主机对集线器SET_CONFIGURATION非0后为真
    bool alt_multi_ = false;              // 接口0备用设置：false单TT（默认），true多TT，USB 2.0 §11.23.1
    bool upstream_hs_ = true;             // 集线器当前为高速集线器
    bool suspended_ = false;              // 上游总线挂起
    bool remote_wakeup_ = false;          // 集线器DEVICE_REMOTE_WAKEUP特性，只存储
    bool c_hub_oc_ = false;               // C_HUB_OVER_CURRENT变化位
    bool hub_oc_ = false;                 // 成组过流检测时的集线器过流状态
    unsigned port_gen_[kPorts + 1] = {};  // 各口状态代数；断电、过流、总线／硬件复位时加1，使后台线程中正在进行的该口操作作废
    sc_core::sc_time upstream_free_;      // 上游口占用至此时刻
    sc_core::sc_time downstream_free_[kPorts + 1] = {};  // 各下游口（中继）占用至此时刻，下标1–5
    sc_core::sc_time tt_free_[kPorts + 1] = {};          // 各TT占用至此时刻，下标1–5；单TT时只用下标1
    sc_core::sc_event pins_ev_;           // 状态改变，通知drive_pins更新输出引脚
    sc_core::sc_event oc_ev_;             // OC_TIMER到时
    sc_core::sc_event tx_ev_;             // 通知发送线程：有新帧、TXEN置位或链路建立

    // ---- 以太网控制器状态 ----
    struct RxEntry {                      // RX FIFO中的一帧
        std::vector<uint8_t> frame;       // 帧内容，DA起至FCS
        uint32_t status = 0;              // RX状态字：bit29:16帧长（含FCS）、bit13广播、bit10组播
        std::size_t bytes = 0;            // 在FIFO和USB管道上占用的字节数：状态字4＋RXDOFF填充＋帧，补到4字节边界
        unsigned rxdoff = 0;              // 入队时的RXDOFF，保存下来使USB上的布局与占用一致
    };
    uint8_t eth_addr_ = 0;                // 以太网控制器USB地址，总线复位或端口1断电后为0
    bool eth_config_ = false;             // 以太网控制器已SET_CONFIGURATION，端点有效
    bool eth_rw_ = false;                 // 以太网控制器DEVICE_REMOTE_WAKEUP特性，只存储
    uint32_t int_sts_ = 0;                // INT_STS
    uint32_t int_ep_ctl_ = 0;             // INT_EP_CTL
    uint32_t tx_cfg_ = 0;                 // TX_CFG（只保留TX_ON）
    uint32_t hw_cfg_ = 0;                 // HW_CFG（保留MEF与RXDOFF）
    uint32_t pm_ctrl_ = 0;                // PM_CTRL，复位值SUSPEND2（bit6:5＝10b）
    uint32_t mac_cr_ = 0;                 // MAC_CR（保留RXEN、TXEN、BCAST、PRMS、MCPAS）
    uint64_t mac_ = 0;                    // MAC地址，48位，ADDRL的最低字节为首个发送的字节
    uint32_t hash_h_ = 0, hash_l_ = 0;    // 组播哈希表
    bool link_ = false;                   // 当前链路状态
    struct TxEntry {                      // TX FIFO中的一帧
        std::vector<uint8_t> frame;       // 待发送的完整帧，DA起至FCS
        bool ready = false;               // USB传输已结束：数据在传输结束时刻才全部到达，之前发送线程不取这一帧
    };
    std::deque<std::shared_ptr<TxEntry>> tx_q_;  // TX FIFO
    std::shared_ptr<TxEntry> tx_new_;     // 最近一次批量OUT刚放入TX FIFO的帧，由上游口在传输结束时置ready；取走后清空
    std::size_t tx_used_ = 0;             // TX FIFO已用字节（各帧长度之和）
    std::deque<RxEntry> rx_q_;            // RX FIFO
    std::size_t rx_used_ = 0;             // RX FIFO已用字节
    sc_core::sc_time medium_free_;        // 半双工时线路占用至此时刻；全双工不使用
    unsigned tx_gen_ = 0;                 // TX FIFO清空代数；清空时加1，使发送线程中正在发送的帧作废
    Stats stats_;                         // 统计量
    double power_now_mw_ = 0;             // 当前状态的功率，mW；状态改变时先按旧功率结算再更新
    double energy_nj_ = 0;                // 累计能耗，nJ
    sc_core::sc_time power_since_;        // 当前功率从何时开始，用于积分

    // ---- 内部函数：集线器 ----
    void load_config(const std::string& config_file);  // 读json并检查valid_range，缺字段或越界抛异常
    void load_defaults();                              // 由json参数生成集线器配置字节（Table 3-3默认值）
    void latch_config();                               // 启动完成时锁存：按PDS／PDB禁用口、生成逻辑口映射
    void hardware_reset();                             // nRESET有效：状态清空、集线器与以太网控制器回复位值
    void bus_reset_state();                            // 上游总线复位（或重新连接）：地址0、未配置、端口断电、TT清空
    void on_nreset();                                  // SC_METHOD：nRESET电平变化
    void on_vbus();                                    // SC_METHOD：VBUS_DET变化，下降沿等同上游断开
    void on_ocs();                                     // SC_METHOD：ocs_n变化或OC_TIMER到时；滤波后改变端口状态
    void on_link();                                    // SC_METHOD：eth_link变化：置PHY_INT，唤醒发送线程，更新功耗与LED
    void drive_pins();                                 // SC_METHOD：把端口供电与LED状态写到输出引脚（唯一写输出的进程）
    void lifecycle();                                  // SC_THREAD：nRESET释放后的启动→连接上游
    void port_proc(unsigned p);                        // 端口后台线程（sc_spawn启动）：执行端口复位和恢复
    void notify_pins() { pins_ev_.notify(sc_core::SC_ZERO_TIME); }  // 请求更新输出引脚
    void bus_event(UsbExtension& e);                   // 上游口收到的总线事件
    void probe(unsigned p, BusEvent ev);               // 向下游口p发探测或总线事件；端口1由内部以太网控制器处理
    void call_device(unsigned p, tlm::tlm_generic_payload& trans);  // 把传输交给端口p的设备：端口1为内部控制器，其余为外部下游口
    void answer(tlm::tlm_generic_payload& trans, UsbExtension& e, Handshake h);  // 按握手结果设置握手字段与TLM响应
    Handshake hub_request(tlm::tlm_generic_payload& trans, UsbExtension& e);     // 集线器自身的控制请求
    Handshake hub_standard(tlm::tlm_generic_payload& trans, UsbExtension& e);    // 标准请求：地址、配置、描述符、状态、特性、接口
    Handshake hub_class(tlm::tlm_generic_payload& trans, UsbExtension& e);       // 集线器类请求：集线器与端口的状态、特性、描述符、TT请求
    Handshake hub_status_endpoint(tlm::tlm_generic_payload& trans, UsbExtension& e);  // 状态变化端点（端点1）
    Handshake port_request(tlm::tlm_generic_payload& trans, UsbExtension& e);    // 端口类请求，wIndex为逻辑口号
    void set_port_power(unsigned p, bool on);          // 设置端口供电；成组供电时全部口同步，过流时不能上电
    void apply_oc(unsigned p, bool asserted);          // 端口过流状态变化：断电、置变化位
    void reply(tlm::tlm_generic_payload& trans, UsbExtension& e, const uint8_t* src, unsigned len);  // 按数据阶段长度截断后回写数据
    unsigned device_descriptor(uint8_t* d) const;      // 集线器设备描述符，返回长度
    unsigned config_descriptor(uint8_t* d) const;      // 集线器配置描述符（含接口与端点），返回长度
    unsigned hub_descriptor(uint8_t* d) const;         // 集线器描述符，USB 2.0 §11.23.2.1
    bool effective_self_powered() const { return (hub_[CFG1] & 0x80) != 0; }  // 自供电；LAN9514没有LOCAL_PWR引脚，只看CFG1 bit7
    Speed eff_speed(unsigned p) const;                 // 端口p设备经本集线器的有效速率：全速集线器下高速设备按全速
    sc_core::sc_time oc_filter() const;                // OC_TIMER滤波时间；timing_enabled为false时为0
    sc_core::sc_time wire_time(unsigned n, TransferType t, double bps, unsigned mps, unsigned overhead) const;  // 一次USB传输的线上时间
    unsigned max_packet(TransferType t, Speed s) const;  // 每包最大数据字节：控制HS／FS 64、LS 8；批量HS 512、FS 64；中断HS 1024、FS 64、LS 8
    double bps_of(Speed s) const;                      // 速率对应的线速，bit/s
    unsigned overhead_of(Speed s) const;               // 速率对应的每包协议开销，字节
    void direct_transfer(unsigned n, TransferType t, sc_core::sc_time* down_free, Speed s);  // 直接传输：占用上游，经中继时同时占用下游口
    void tt_transfer(unsigned n, TransferType t, unsigned p, Speed s);                      // 全速／低速设备经高速集线器：start-split、TT、complete-split
    void occupy(sc_core::sc_time& free_at, sc_core::sc_time duration);          // 占用资源直到free_at，等待时间计入
    void spend(sc_core::sc_time t);                    // 推进仿真时间t；timing_enabled为false时不推进
    void set_power();                                  // 按状态（复位／挂起模式／工作：链路速率×USB速率）查表，更新当前功率
    void account();                                    // 把当前功率对经过的时间积分进energy_nj_

    // ---- 内部函数：以太网控制器 ----
    void eth_usb(tlm::tlm_generic_payload& trans);     // 内部以太网控制器的USB端点入口（端口1）
    Handshake eth_control(tlm::tlm_generic_payload& trans, UsbExtension& e);   // 控制端点：标准请求与厂商寄存器请求
    Handshake eth_bulk_out(tlm::tlm_generic_payload& trans, UsbExtension& e);  // 批量OUT：TX命令字＋帧 → TX FIFO
    Handshake eth_bulk_in(tlm::tlm_generic_payload& trans, UsbExtension& e);   // 批量IN：RX FIFO → 状态字＋帧
    Handshake eth_interrupt(tlm::tlm_generic_payload& trans, UsbExtension& e); // 中断IN：INT_STS & INT_EP_CTL
    unsigned eth_device_descriptor(uint8_t* d) const;  // 以太网控制器设备描述符
    unsigned eth_config_descriptor(uint8_t* d) const;  // 以太网控制器配置描述符：配置＋接口＋3个端点，共39字节
    bool eth_reg_read(unsigned offset, uint32_t& v) const;  // 读寄存器；偏移不在最小集中返回false
    bool eth_reg_write(unsigned offset, uint32_t v);        // 写寄存器；偏移不在最小集中返回false
    void eth_usb_reset();                              // 总线复位或端口1断电：USB地址0、未配置
    void eth_soft_reset();                             // HW_CFG.SRST：寄存器回复位值，清空两个FIFO
    bool accept_frame(const std::vector<uint8_t>& f, bool& bcast, bool& mcast) const;  // 地址过滤：本机MAC、广播、组播哈希／全部组播、混杂
    void tx_thread();                                  // SC_THREAD（sc_spawn启动）：从TX FIFO取帧，经线路时间后调用eth_tx
    sc_core::sc_time eth_wire_time(std::size_t bytes) const;  // 一帧的线路时间：（字节数＋前导码）×8 bit÷链路速率
    sc_core::sc_time ifg_time() const;                 // 一个帧间隔的时间
    void eth_wait(const sc_core::sc_time& t);          // 推进线路时间；timing_enabled为false时不推进
    unsigned suspend_mode() const;                     // 当前挂起模式0–2，取PM_CTRL bit6:5（3按SUSPEND2）
};

#endif
