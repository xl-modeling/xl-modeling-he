// USB2514B USB 2.0 四口集线器（单一协议：USB↔USB）—— 事务级SystemC模型
//
// 依据：Microchip USB251xB/xBi DS00001692E（2023），doc/USB251xB_USB251xBi.pdf；本模型取USB2514B（4个下游口）。
//       数据手册只给出硬件功能、配置寄存器、复位时序和电流；集线器类请求、状态变化端点、端口状态位等
//       取自USB 2.0规范第9、11章（本地没有规范文本，见doc/usb2514b_说明.md的“模型假设”）。
// 结构：上游口（TLM目标）→ 路由（集线器自身／广播到下游）→ 下游4个口（TLM发起，每口一个TT，可退回单TT）；
//       SMBus从机配置口（TLM目标）读写手册§5.1的寄存器文件；引脚用sc_in/sc_out。本芯片没有任何桥接功能。
// USB：一次b_transport = 一次完整USB传输（控制：SETUP＋数据＋状态；批量／中断：数据阶段）。
//      UsbExtension携带设备地址、端点、传输类型、SETUP包，并回写速率、握手结果和实际长度。
//      TLM响应：TLM_OK_RESPONSE表示有设备应答（握手为ACK、NAK或STALL）；TLM_ADDRESS_ERROR_RESPONSE表示无设备应答。
//      TLM_IGNORE_COMMAND不传数据：上游口表示总线事件（复位／挂起／恢复），下游口表示集线器对设备的探测或总线事件。
// SMBus：一次b_transport = 一条SMBus块报文，address = 7位从机地址（0x2C，§5.3.1）：
//      块写（写命令）：data = {寄存器地址, 字节数N, 数据1…数据N}，N为1–32（§5.3.2.1）；
//      块读：先发一条1字节写命令{寄存器地址}（对应重复起始前的前半段），再发读命令，长度L≥2，
//            返回data[0] = 字节数（L-1），其后为从该寄存器起的L-1个字节；寄存器地址自动加1。
//      无应答（TLM_ADDRESS_ERROR_RESPONSE）：地址不是0x2C，或SMBus接口未启用／已掉电；
//      数据未应答（TLM_GENERIC_ERROR_RESPONSE）：无效协议或无效寄存器地址（§5.3.2.3），无效协议不更新寄存器。
//      SMBus字节时间由主机（SMBus主控）按其时钟计算，本模型不加时间。
// 引脚：全部须绑定。reset_n、vbus_det、local_pwr、ocs_n[4]为输入；prtpwr[4]、susp_ind、hs_ind为输出，
//       输出只由内部一个进程写，状态改变后在下一个delta周期更新，测试平台读取前须wait(SC_ZERO_TIME)或更久。
// 时间：本模型在b_transport内用wait()计时，因此须在SC_THREAD中调用。端口复位／恢复在后台线程中完成，
//       主机通过端口状态位与状态变化端点得知完成。json中timing_enabled为false时，所有时间与能耗为0（功能运行）。
// 参数：全部来自json/usb2514b.json。
// 不包含：EEPROM配置（CFG_SEL=11）、PortMap映射模式、PortSwap、PHYBoost、电池充电握手（BC 1.1的D+/D-协议）、
//         远程唤醒、USB测试模式、端口指示灯、TT状态请求（GET_TT_STATE／STOP_TT）、CRC与重试，详见doc/usb2514b_说明.md。
#ifndef USB2514B_H
#define USB2514B_H

#include <cstdint>
#include <string>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

class USB2514B : public sc_core::sc_module {
public:
    static const unsigned kPorts = 4;  // 下游口数量，USB2514B为4口，数据手册p.1、图3-3；其他USB251xB型号不在本模型范围

    enum class TransferType { control, bulk, interrupt };  // 传输类型：控制含SETUP、数据（可空）、状态；批量／中断只有数据阶段
    enum class Speed { high, full, low };                  // 设备速率，USB 2.0
    enum class Handshake { none, ack, nak, stall };        // 握手结果：none无设备应答；nak表示设备或集线器暂无数据；stall为协议STALL
    enum class BusEvent { none, reset, suspend, resume };  // 总线事件（仅TLM_IGNORE_COMMAND使用）：none＝探测；reset＝总线复位；suspend／resume＝挂起／恢复

    struct SetupPacket {                  // USB SETUP包的8个字段，USB 2.0 §9.3
        uint8_t bmRequestType = 0;        // 请求类型；bit7为数据方向，bit6:5为类型（0标准、1类），bit4:0为接收者（0设备、3其他即端口）
        uint8_t bRequest = 0;             // 请求号
        uint16_t wValue = 0;              // 参数；特性请求中为特性选择符，描述符请求中高字节为描述符类型、低字节为索引
        uint16_t wIndex = 0;              // 参数；端口请求中为逻辑端口号（从1开始）
        uint16_t wLength = 0;             // 数据阶段长度，字节
    };

    // 每次USB传输附带的信息。输入字段由主机填写；输出字段由认领传输的设备或集线器回写
    struct UsbExtension : tlm::tlm_extension<UsbExtension> {
        uint8_t device_address = 0;                 // 输入：目标设备地址，0–127；0为默认地址（未分配）
        uint8_t endpoint = 0;                       // 输入：端点号；控制传输为0，集线器状态变化端点为1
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

    tlm_utils::simple_target_socket<USB2514B> upstream;                       // 上游口，接主机；一次b_transport=一次完整USB传输，须在SC_THREAD中调用（内部会wait）
    tlm_utils::simple_initiator_socket_optional<USB2514B> downstream[kPorts]; // 下游口1–4（下标0–3，物理口）；未绑定的口视为无设备
    tlm_utils::simple_target_socket<USB2514B> smbus;                          // SMBus从机口（CFG_SEL=01时可用），约定见文件开头

    sc_core::sc_in<bool> reset_n;                    // RESET_N，低有效，至少1 µs（p.12）；拉低时所有端口断电（BC口除外）、寄存器回默认、事务终止（§5.5.1）
    sc_core::sc_in<bool> vbus_det;                   // VBUS_DET，高=上游VBUS存在，集线器据此连接上游（p.12）；下降沿相当于上游断开
    sc_core::sc_in<bool> local_pwr;                  // LOCAL_PWR，高=本地自供电源可用（p.14）；动态供电模式下决定自供电／总线供电，否则只影响集线器状态位
    sc_core::sc_in<bool> ocs_n[kPorts];              // OCS_N[4:1]，低有效，外部电流监视器的过流指示（p.12）；经OC_TIMER滤波后生效
    sc_core::sc_out<bool> prtpwr[kPorts];            // PRTPWR[4:1]，高=给下游设备供电（p.12）；成组供电时四路同步
    sc_core::sc_out<bool> susp_ind;                  // SUSP_IND，高=集线器已配置且未挂起（p.14）
    sc_core::sc_out<bool> hs_ind;                    // HS_IND，高=集线器以高速连接上游（p.13）

    SC_HAS_PROCESS(USB2514B);
    USB2514B(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);        // 上游口入口；delay参数不使用，时间由内部wait体现
    void smbus_b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);  // SMBus口入口；不加时间
    void start_of_simulation() override;  // 仿真开始前探测已绑定的下游口，相当于上电后的连接检测

    // 外部可读信息（取自json，构造时缓存；实现在.cpp）
    std::string get_name() const;     // 器件名称
    double get_version() const;       // 模型版本，未发布版本为0.x
    double get_latency() const;       // 典型延迟，ns：高速事务经本集线器的往返中继（2×hub_delay），不含设备时间
    double get_power() const;         // 典型工作功耗，mW：已配置、高速主机、1个下游口
    double get_area() const;          // 封装占板面积，mm²，36-SQFN 6×6，不是裸片面积

    // 可测性接口（无副作用）
    uint8_t reg(unsigned addr) const { return regs_[addr]; }            // 配置寄存器文件当前值（手册§5.1）
    bool online() const;                                                // 集线器已向上游连接：不在复位、配置完成且VBUS存在
    uint8_t hub_address() const { return hub_addr_; }                   // 集线器当前地址
    bool configured() const { return configured_; }                     // 主机已SET_CONFIGURATION
    bool suspended() const { return suspended_; }                       // 上游总线挂起
    bool upstream_high_speed() const { return upstream_hs_; }           // 集线器工作为高速集线器（主机支持高速且HS_DISABLE=0）
    bool multi_tt_active() const { return alt_multi_; }                 // 当前为多TT（主机已选择接口备用设置1）
    unsigned logical_ports() const { return n_logical_; }               // 向主机报告的下游口数量（扣除已禁用口）
    bool port_power(unsigned p) const { return port_[p].power; }        // 物理口p（1–4）是否供电
    bool port_enabled(unsigned p) const { return port_[p].enabled; }    // 物理口p是否使能
    bool port_suspended(unsigned p) const { return port_[p].suspended; }  // 物理口p是否挂起
    unsigned reattach_count() const { return reattach_count_; }         // 动态供电切换导致的重新连接次数
    double power_now_mw() const { return power_now_mw_; }               // 当前状态的功率，mW
    double energy_nj();                                                 // 累计能耗，nJ；timing_enabled为false时恒为0

private:
    // ---- 基本信息（json）----
    std::string name_;             // 器件名称
    double version_ = 0;           // 模型版本
    double latency_ns_ = 0;        // 典型延迟，ns
    double typical_power_mw_ = 0;  // 典型工作功耗，mW；get_power()返回此值，与当前状态功率power_now_mw_分开保存
    double area_mm2_ = 0;          // 封装占板面积，mm²

    // ---- 功能配置（json，构造时只用于生成寄存器默认值，之后以寄存器文件为准）----
    bool timing_enabled_ = true;   // false时传输时间、复位时间和能耗全部为0，用于只检查功能
    unsigned cfg_sel_ = 0;         // CFG_SEL[1:0]：0默认配置（引脚strap有效）；1 SMBus配置；2默认配置＋总线供电；3 EEPROM未建模，Table 5-1 p.19
    bool upstream_hs_default_ = true;  // 第一次总线复位事件之前集线器是否按高速主机工作；模型假设
    uint16_t vid_ = 0, pid_ = 0, did_ = 0;  // 寄存器00h–05h的默认值（VID、PID、DID），p.19–20
    bool self_powered_cfg_ = false;     // 寄存器06h bit7 SELF_BUS_PWR默认值，p.22
    bool hs_disable_cfg_ = false;       // 06h bit5 HS_DISABLE默认值
    bool mtt_enable_cfg_ = false;       // 06h bit4 MTT_ENABLE默认值
    bool eop_disable_cfg_ = false;      // 06h bit3 EOP_DISABLE默认值（只存入寄存器，模型不用）
    unsigned current_sns_cfg_ = 0;      // 06h bit2:1 CURRENT_SNS默认值：0成组、1逐口、2无过流检测
    bool port_pwr_cfg_ = false;         // 06h bit0 PORT_PWR默认值：true逐口供电，false成组供电
    bool dynamic_cfg_ = false;          // 07h bit7 DYNAMIC默认值，p.23
    unsigned oc_timer_cfg_ = 0;         // 07h bit5:4 OC_TIMER默认值：0–3对应0.1／4／8／16 ms
    bool compound_cfg_ = false;         // 07h bit3 COMPOUND默认值
    uint8_t cfg3_cfg_ = 0;              // 08h整字节默认值（bit3 PRTMAP_EN、bit0 STRING_EN），p.23
    unsigned strap_non_removable_ = 0;  // 引脚NON_REM[1:0]：0无，1为口1，2为口1–2，3为口1–3，仅CFG_SEL为0或2时有效，p.12
    unsigned strap_port_disable_ = 0;   // 引脚PRT_DIS：bit(i-1)为1表示口i禁用，仅CFG_SEL为0或2时有效
    unsigned strap_battery_ = 0;        // 引脚BC_EN：bit(i-1)为1表示口i使能电池充电，仅CFG_SEL为0或2时有效
    uint8_t max_power_sp_ = 0, max_power_bp_ = 0;  // 寄存器0Ch／0Dh默认值，2 mA单位
    uint8_t hc_max_sp_ = 0, hc_max_bp_ = 0;        // 寄存器0Eh／0Fh默认值，2 mA单位
    uint8_t power_on_time_ = 0;         // 寄存器10h默认值，2 ms单位
    unsigned smbus_addr_ = 0;           // SMBus从机地址，0x2C，§5.3.1

    // ---- 性能参数（json）----
    double hs_bps_ = 0;                 // 高速线速，bit/s
    double fs_bps_ = 0;                 // 全速线速，bit/s
    double ls_bps_ = 0;                 // 低速线速，bit/s
    unsigned hs_overhead_ = 0;          // 高速每个数据包的协议开销，字节（令牌、SYNC/PID/CRC/EOP、握手、包间隔）；模型假设
    unsigned fs_overhead_ = 0;          // 全速每个数据包的协议开销，字节；模型假设
    unsigned ls_overhead_ = 0;          // 低速每个数据包的协议开销，字节；模型假设
    sc_core::sc_time hub_delay_;        // 单向中继延迟；模型假设
    sc_core::sc_time reset_time_;       // 端口复位时间TDRST，10 ms
    sc_core::sc_time resume_time_;      // 端口恢复信号时间TDRSMDN，20 ms
    sc_core::sc_time recovery_time_;    // RESET_N释放后到集线器可工作的时间，500 µs，§5.5.1
    sc_core::sc_time strap_attach_;     // 默认配置下读完strap到连接上游的时间，3 µs，图5-1 t5
    double vdd_ = 0;                    // 3.3 V电源电压，V
    double icc_unconf_hs_ = 0, icc_unconf_fs_ = 0;  // 未配置电流，mA：高速主机／全速主机，表6-2、6-3
    double icc_conf_hs_base_ = 0, icc_conf_hs_add_ = 0;  // 已配置、高速主机：1个下游口的基础电流与每增加1口的电流，mA，表6-4
    double icc_conf_fs_base_ = 0, icc_conf_fs_add_ = 0;  // 已配置、全速主机：同上，表6-5
    double icc_suspend_ = 0;            // 挂起电流，mA，表6-6
    double icc_reset_ = 0;              // RESET_N有效时的电流，mA，表6-7

    // ---- 器件状态 ----
    struct PortState {                  // 物理下游口状态，下标1–4
        bool attached = false;          // 有设备：绑定了TLM连接且设备应答探测
        Speed speed = Speed::high;      // 设备速率，探测时由设备回写（原始速率；经本集线器的有效速率见eff_speed）
        bool disabled = false;          // 被寄存器0Ah／0Bh（或strap）永久禁用，不向主机报告
        bool power = false;             // PORT_POWER，同时驱动prtpwr引脚
        bool enabled = false;           // PORT_ENABLE；复位期间为假，复位结束置真
        bool resetting = false;         // 正在复位（TDRST期间）
        bool suspended = false;         // 端口已挂起（PORT_SUSPEND）
        bool oc = false;                // PORT_OVER_CURRENT：滤波后的过流状态
        bool c_connection = false;      // C_PORT_CONNECTION变化位，上电时若有设备置位
        bool c_enable = false;          // C_PORT_ENABLE变化位（本模型不置位：端口只因过流和主机操作而禁用）
        bool c_suspend = false;         // C_PORT_SUSPEND变化位，恢复完成时置位
        bool c_oc = false;              // C_PORT_OVER_CURRENT变化位，过流状态每次改变时置位
        bool c_reset = false;           // C_PORT_RESET变化位，复位结束置位
        sc_core::sc_time oc_since;      // 过流输入开始有效的时刻，用于OC_TIMER滤波
        bool oc_pending = false;        // 过流输入已有效、正在滤波
        bool busy = false;              // 后台线程正在执行该口的复位或恢复；期间新的复位／恢复请求被忽略
    };
    enum class PortOp { reset, resume };  // 交给端口后台线程的操作
    PortState port_[kPorts + 1];          // 下标1–4；下标0不用
    PortOp port_op_[kPorts + 1];          // 端口后台线程待执行的操作
    sc_core::sc_event port_req_[kPorts + 1];  // 通知端口后台线程有新操作
    unsigned n_logical_ = 0;              // 向主机报告的口数，禁用的口被扣除
    unsigned phys_of_logical_[kPorts + 1] = {};  // 逻辑口号（1起）到物理口号的映射；扣除禁用口后顺序排列，§5.1.11
    uint8_t regs_[256] = {};              // 配置寄存器文件，§5.1；SMBus写入，USB_ATTACH后写保护
    uint8_t smbus_ptr_ = 0;               // SMBus块读的寄存器指针，由1字节写命令设置
    bool in_reset_ = false;               // RESET_N有效
    bool operational_ = false;            // RESET_N释放后已过恢复时间，SMBus可访问
    bool cfg_done_ = false;               // 配置完成（默认配置读完strap，或SMBus写入USB_ATTACH），集线器已连接上游
    bool usb_attach_ = false;             // 寄存器FFh bit0；置位后寄存器00h–FEh写保护
    bool intf_pw_dn_ = false;             // 寄存器FFh bit2：SMBus接口已掉电，直到下次RESET_N
    uint8_t hub_addr_ = 0;                // 集线器地址，SET_ADDRESS设置，上电与总线复位后为0
    bool configured_ = false;             // SET_CONFIGURATION非0后为真
    bool alt_multi_ = false;              // 接口0备用设置：false单TT（默认），true多TT，USB 2.0 §11.23.1
    bool upstream_hs_ = true;             // 集线器当前为高速集线器
    bool suspended_ = false;              // 上游总线挂起
    bool remote_wakeup_ = false;          // DEVICE_REMOTE_WAKEUP特性，只存储，不产生唤醒
    bool c_hub_local_power_ = false;      // C_HUB_LOCAL_POWER变化位
    bool c_hub_oc_ = false;               // C_HUB_OVER_CURRENT变化位
    bool hub_oc_ = false;                 // 成组过流检测时的集线器过流状态
    unsigned reattach_count_ = 0;         // 动态供电切换导致的重新连接次数
    unsigned port_gen_[kPorts + 1] = {};  // 各口状态代数；断电、过流、总线／硬件复位时加1，使后台线程中正在进行的该口操作作废
    sc_core::sc_time upstream_free_;      // 上游口占用至此时刻
    sc_core::sc_time downstream_free_[kPorts + 1] = {};  // 各下游口（中继）占用至此时刻，下标1–4
    sc_core::sc_time tt_free_[kPorts + 1] = {};          // 各TT占用至此时刻，下标1–4；单TT时只用下标1
    sc_core::sc_event pins_ev_;           // 状态改变，通知drive_pins更新输出引脚
    sc_core::sc_event attach_ev_;         // SMBus写入了USB_ATTACH
    sc_core::sc_event oc_ev_;             // OC_TIMER到时
    double power_now_mw_ = 0;             // 当前状态的功率，mW；状态改变时先按旧功率结算再更新
    double energy_nj_ = 0;                // 累计能耗，nJ
    sc_core::sc_time power_since_;        // 当前功率从何时开始，用于积分

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);  // 读json并检查valid_range，缺字段或越界抛异常
    void load_defaults();                              // 由json参数生成寄存器默认值；CFG_SEL为0或2时叠加strap，§5.1、Table 5-1
    void latch_config();                               // 配置完成时锁存：禁用口、逻辑口映射、电池充电口上电，§5.1.11
    void hardware_reset();                             // RESET_N有效：状态清空、寄存器回默认，§5.5.1
    void bus_reset_state();                            // 上游总线复位（或重新连接）：地址0、未配置、端口断电（BC口除外）、TT清空，§5.5.2
    void on_reset_n();                                 // SC_METHOD：RESET_N电平变化
    void on_vbus();                                    // SC_METHOD：VBUS_DET变化，下降沿等同上游断开
    void on_local_pwr();                               // SC_METHOD：LOCAL_PWR变化；动态供电时重新连接，§5.1.8
    void on_ocs();                                     // SC_METHOD：OCS_N变化或OC_TIMER到时；滤波后改变端口状态，§5.1.8、§4.1.1
    void drive_pins();                                 // SC_METHOD：把端口供电与指示灯状态写到输出引脚（唯一写输出的进程）
    void lifecycle();                                  // SC_THREAD：RESET_N释放后的恢复→读配置→连接上游，§5.5.1
    void port_proc(unsigned p);                        // 端口后台线程（sc_spawn启动）：执行端口复位和恢复
    void notify_pins() { pins_ev_.notify(sc_core::SC_ZERO_TIME); }  // 请求更新输出引脚
    void bus_event(UsbExtension& e);                   // 上游口收到的总线事件
    void probe(unsigned p, BusEvent ev);               // 向下游口p发TLM_IGNORE_COMMAND；none／reset时设备回写速率并刷新连接状态，reset时设备恢复默认地址0；suspend／resume只通知设备
    void answer(tlm::tlm_generic_payload& trans, UsbExtension& e, Handshake h);  // 按握手结果设置握手字段与TLM响应
    Handshake hub_request(tlm::tlm_generic_payload& trans, UsbExtension& e);     // 集线器自身的控制请求：标准请求与集线器类请求
    Handshake hub_standard(tlm::tlm_generic_payload& trans, UsbExtension& e);    // 标准请求：地址、配置、描述符、状态、特性、接口
    Handshake hub_class(tlm::tlm_generic_payload& trans, UsbExtension& e);       // 集线器类请求：集线器与端口的状态、特性、描述符、TT请求
    Handshake hub_status_endpoint(tlm::tlm_generic_payload& trans, UsbExtension& e);  // 状态变化端点（端点1）：有变化返回位图，否则NAK
    Handshake port_request(tlm::tlm_generic_payload& trans, UsbExtension& e);    // 端口类请求，wIndex为逻辑口号
    void set_port_power(unsigned p, bool on);          // 设置端口供电；成组供电时四口同步，过流时不能上电
    void apply_oc(unsigned p, bool asserted);          // 端口过流状态变化：断电、置变化位
    void reply(tlm::tlm_generic_payload& trans, UsbExtension& e, const uint8_t* src, unsigned len);  // 按数据阶段长度截断后回写数据
    unsigned device_descriptor(uint8_t* d) const;      // 生成设备描述符，返回长度
    unsigned config_descriptor(uint8_t* d) const;      // 生成配置描述符（含接口与端点描述符），返回长度
    unsigned hub_descriptor(uint8_t* d) const;         // 生成集线器描述符，返回长度，USB 2.0 §11.23.2.1
    unsigned string_descriptor(unsigned index, uint8_t* d) const;  // 生成字符串描述符；未启用或长度为0返回0
    bool effective_self_powered() const;               // 当前为自供电：动态供电时看LOCAL_PWR，否则看寄存器06h bit7
    Speed eff_speed(unsigned p) const;                 // 端口p设备经本集线器的有效速率：全速集线器下高速设备按全速
    sc_core::sc_time oc_filter() const;                // OC_TIMER滤波时间；timing_enabled为false时为0
    sc_core::sc_time wire_time(unsigned n, TransferType t, double bps, unsigned mps, unsigned overhead) const;  // 一次传输的线上时间
    unsigned max_packet(TransferType t, Speed s) const;  // 每包最大数据字节：控制HS／FS 64、LS 8；批量HS 512、FS 64；中断HS 1024、FS 64、LS 8
    double bps_of(Speed s) const;                      // 速率对应的线速，bit/s
    unsigned overhead_of(Speed s) const;               // 速率对应的每包协议开销，字节
    void direct_transfer(unsigned n, TransferType t, sc_core::sc_time* down_free, Speed s);  // 直接传输：占用上游，经中继时同时占用下游口；速率s为线上速率（高速集线器的高速设备或集线器自身为高速，全速集线器下为全速／低速）
    void tt_transfer(unsigned n, TransferType t, unsigned p, Speed s);                      // 全速／低速设备经高速集线器：上游start-split、该口TT、上游complete-split
    void occupy(sc_core::sc_time& free_at, sc_core::sc_time duration);          // 占用资源直到free_at，等待时间计入
    void spend(sc_core::sc_time t);                    // 推进仿真时间t；timing_enabled为false时不推进
    void set_power();                                  // 按状态（复位／挂起／未配置／已配置口数）查表，更新当前功率
    void account();                                    // 把当前功率对经过的时间积分进energy_nj_
};

#endif
