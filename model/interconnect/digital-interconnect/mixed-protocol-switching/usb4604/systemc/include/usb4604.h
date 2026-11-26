// USB4604 USB 2.0四口集线器（含Hub Feature Controller的USB→I2C桥）—— 事务级SystemC模型
//
// 依据：Microchip USB4604 DS00001716A（2014），doc/USB4604.pdf；
//       应用笔记AN1941 DS00001941B（2015–2016），doc/AN1941.pdf。
// 结构：上游口（TLM目标）→ 路由（集线器自身／HFC／广播到下游）→ 下游4个口（TLM发起，每口一个TT）；
//       内部第5口为Hub Feature Controller（HFC），把厂商控制请求转为I2C主控访问（i2c口，TLM发起）。
// USB：一次b_transport = 一次完整USB传输（控制：SETUP＋数据＋状态；批量：数据阶段）。
//      UsbExtension携带设备地址、端点、传输类型、SETUP包，并回写速率、握手结果和实际长度。
//      TLM响应：TLM_OK_RESPONSE表示有设备应答（握手为ACK或STALL）；TLM_ADDRESS_ERROR_RESPONSE表示无设备应答。
// I2C：一次b_transport = 一条I2C报文（START…STOP），约定与pca9555／sc18is606相同：
//      address = 7位器件地址；写时data[0]为第一个字节；地址未应答 → TLM_ADDRESS_ERROR_RESPONSE；
//      数据未应答 → TLM_GENERIC_ERROR_RESPONSE。
//      I2C字节时间由从机模型按自己的i2c_clock计算，本模型只加HFC固件时间，不重复计算。
//      系统中从机的i2c_clock须设为hfc_i2c_clock（62.5 kHz，AN1941 p.3）。
// 时间：本模型在b_transport内用wait()计时，因此须在SC_THREAD中调用。
//       json中timing_enabled为false时，所有时间与能耗为0（功能运行）。
// 参数：全部来自json/usb4604.json。
// 不包含：低速设备、中断／同步传输、挂起与LPM、电池充电、PortMap／PortSwap、HFC的SPI／UART／GPIO桥接、OTP，
//         以及集线器描述符请求（返回STALL）；详见doc/usb4604_说明.md。
#ifndef USB4604_H
#define USB4604_H

#include <cstdint>
#include <string>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

class USB4604 : public sc_core::sc_module {
public:
    static const unsigned kPorts = 4;    // 下游口数量，接USB设备，USB4604 p.1
    static const unsigned kHfcPort = 5;  // 内部第5口，接HFC，AN1941 p.2

    enum class TransferType { control, bulk };  // 传输类型：控制传输含SETUP、数据（可空）、状态；批量传输只有数据阶段
    enum class Speed { high, full };            // 设备速率；低速设备未建模
    enum class Handshake { none, ack, stall };  // 握手结果：none表示无设备应答；stall为设备或集线器拒绝（协议STALL）

    struct SetupPacket {                  // USB SETUP包的8个字段，USB 2.0 §9.3
        uint8_t bmRequestType = 0;        // 请求类型；bit7为数据方向，1=设备到主机
        uint8_t bRequest = 0;             // 请求号；厂商请求0x70–0x72，见AN1941
        uint16_t wValue = 0;              // 参数；I2C命令中高字节为控制标志，低字节为7位地址左移一位后的字节（含R/W位）
        uint16_t wIndex = 0;              // 参数；端口特性请求中为端口号
        uint16_t wLength = 0;             // 数据阶段长度，字节
    };

    // 每次USB传输附带的信息。输入字段由主机填写；输出字段由认领传输的设备或集线器回写
    struct UsbExtension : tlm::tlm_extension<UsbExtension> {
        uint8_t device_address = 0;                 // 输入：目标设备地址，0–127；0为默认地址（未分配）
        uint8_t endpoint = 0;                       // 输入：端点号；控制传输为0
        TransferType type = TransferType::control;  // 输入：传输类型
        bool in = false;                            // 输入：数据方向，true=设备到主机；设备据此决定读写，集线器只用传输类型
        SetupPacket setup;                          // 输入：仅控制传输使用
        bool bus_reset = false;                     // 输入：仅探测（TLM_IGNORE_COMMAND）时使用；true表示总线复位，设备恢复默认地址0
        Speed speed = Speed::high;                  // 输出：探测时设备回写其速率；集线器据此建立端口速率
        Handshake handshake = Handshake::none;      // 输出：握手结果，ack或stall时有设备应答
        unsigned actual_length = 0;                 // 输出：实际传输的数据字节数；IN时为设备返回字节数，短包时小于数据长度

        tlm::tlm_extension_base* clone() const override { return new UsbExtension(*this); }
        void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const UsbExtension&>(e); }
    };

    tlm_utils::simple_target_socket<USB4604> upstream;                             // 上游口，接主机；一次b_transport=一次完整USB传输，须在SC_THREAD中调用（内部会wait）
    tlm_utils::simple_initiator_socket_optional<USB4604> downstream[kPorts];       // 下游口1–4（下标0–3）；未绑定的口视为无设备
    tlm_utils::simple_initiator_socket_optional<USB4604> i2c;                      // HFC的I2C主控口，接I2C从机；未绑定时I2C命令按从机未应答处理（STALL）

    SC_HAS_PROCESS(USB4604);
    USB4604(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);  // 上游口入口；delay参数不使用，时间由内部wait体现
    void start_of_simulation() override;  // 仿真开始前探测已绑定的下游口，相当于上电后的连接检测

    // 外部可读信息（取自json，构造时缓存）
    std::string get_name() const { return name_; }             // 器件名称
    double get_version() const { return version_; }            // 模型版本，未发布版本为0.x
    double get_latency() const { return latency_ns_; }         // 典型延迟，ns：高速事务经本集线器的往返中继（2×hub_delay），不含设备与I2C时间
    double get_power() const { return typical_power_mw_; }     // 典型工作功耗，mW：USB上游、1个高速设备
    double get_area() const { return area_mm2_; }              // 封装占板面积，mm²，48-SQFN 7×7，不是裸片面积
    double get_i2c_clock() const { return hfc_i2c_hz_; }       // HFC的I2C时钟，Hz；系统中从机的i2c_clock须与此一致

    // 可测性接口
    uint8_t hub_address() const { return hub_addr_; }                 // 集线器当前地址
    uint8_t hfc_address() const { return hfc_addr_; }                 // HFC当前地址，HFC口复位后为0
    bool port_enabled(unsigned p) const { return port_[p].enabled; }  // 端口p（1–5）是否使能
    double power_now_mw() const { return power_now_mw_; }             // 当前状态的功率，mW
    double energy_nj();                                               // 累计能耗，nJ；timing_enabled为false时恒为0

private:
    // ---- 基本信息（json）----
    std::string name_;             // 器件名称
    double version_ = 0;           // 模型版本
    double latency_ns_ = 0;        // 典型延迟，ns
    double typical_power_mw_ = 0;  // 典型工作功耗，mW；get_power()返回此值，与当前状态功率power_now_mw_分开保存
    double area_mm2_ = 0;          // 封装占板面积，mm²

    // ---- 功能配置（json）----
    bool timing_enabled_ = true;   // false时传输时间、固件时间、端口复位时间和能耗全部为0，用于只检查功能
    bool multi_tt_ = true;         // true=每个下游口一个TT（MultiTRAK）；false=全部下游口共用TT_1，仅用于对比
    uint16_t hfc_vid_ = 0;         // HFC的VID，0x0424，AN1941 p.2
    uint16_t hfc_pid_ = 0;         // HFC的PID，0x2530，AN1941 p.2
    unsigned i2c_max_bytes_ = 0;   // 一条I2C命令最多字节数，255，AN1941 p.3
    double hfc_i2c_hz_ = 0;        // HFC的I2C时钟，Hz，62.5 kHz，AN1941 p.3；只作为系统约定，本模型不用它计时

    // ---- 性能参数（json）----
    double hs_bps_ = 0;                     // 高速线速，bit/s
    double fs_bps_ = 0;                     // 全速线速，bit/s
    unsigned hs_overhead_ = 0;              // 高速每个数据包的协议开销，字节（令牌、SYNC/PID/CRC/EOP、握手、包间隔）；模型假设
    unsigned fs_overhead_ = 0;              // 全速每个数据包的协议开销，字节；模型假设
    sc_core::sc_time hub_delay_;            // 单向高速中继延迟；模型假设
    sc_core::sc_time reset_time_;           // 端口复位时间TDRST，10 ms
    sc_core::sc_time firmware_time_;        // HFC固件处理一条厂商命令的时间；模型假设
    double vbat_ = 0;                       // VBAT供电电压，V
    double vcore_ = 0;                      // VDDCOREREG供电电压，V
    double ibat_hs_[3] = {};                // VBAT电流，mA：1、2、4个高速设备（下标0–2）；Table 9.2
    double icore_hs_[3] = {};               // VDDCOREREG电流，mA：同上
    double ibat_fs_[3] = {};                // VBAT电流，mA：1、2、4个全速设备
    double icore_fs_[3] = {};               // VDDCOREREG电流，mA：同上
    double ibat_unconf_ = 0;                // VBAT电流，mA：未配置或无设备
    double icore_unconf_ = 0;               // VDDCOREREG电流，mA：未配置或无设备

    // ---- 器件状态 ----
    struct PortState {                      // 下游口状态，下标1–5（5为HFC）
        bool attached = false;              // 有设备：绑定了TLM连接且设备应答探测；HFC口恒为真
        Speed speed = Speed::high;          // 设备速率，探测时由设备回写；HFC为高速
        bool power = false;                 // PORT_POWER
        bool enabled = false;               // PORT_ENABLE；端口复位期间为假，复位结束置真
        bool resetting = false;             // 正在复位（TDRST期间）
        bool c_connection = false;          // C_PORT_CONNECTION变化位，上电时若有设备置位
        bool c_reset = false;               // C_PORT_RESET变化位，复位结束置位
    };
    PortState port_[kHfcPort + 1];          // 下标1–5；下标0不用
    uint8_t hub_addr_ = 0;                  // 集线器地址，SET_ADDRESS设置，上电为0
    uint8_t hfc_addr_ = 0;                  // HFC地址，SET_ADDRESS设置；HFC口复位后回到0
    bool configured_ = false;               // SET_CONFIGURATION非0后为真；未配置时功耗取未配置行
    bool i2c_enabled_ = false;              // CMD_I2C_ENTER_PASSTHRU后为真；之前的I2C命令按失败处理
    sc_core::sc_time upstream_free_;        // 上游口占用至此时刻
    sc_core::sc_time downstream_free_[kPorts + 1] = {};  // 各下游口（高速中继）占用至此时刻，下标1–4
    sc_core::sc_time tt_free_[kPorts + 1] = {};          // 各TT占用至此时刻，下标1–4；单TT时只用下标1
    sc_core::sc_mutex hfc_lock_;            // HFC一次只执行一条I2C命令，对应单一I2C主控
    double power_now_mw_ = 0;               // 当前状态的功率，mW；状态改变时先按旧功率结算再更新
    double energy_nj_ = 0;                  // 累计能耗，nJ
    sc_core::sc_time power_since_;          // 当前功率从何时开始，用于积分

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);  // 读json并检查valid_range，缺字段或越界抛异常
    void probe(unsigned p, bool bus_reset);            // 探测下游口p：TLM_IGNORE_COMMAND，设备回写速率；bus_reset时设备恢复默认地址
    void answer(tlm::tlm_generic_payload& trans, UsbExtension& e, Handshake h);  // 按握手结果设置握手字段与TLM响应
    Handshake hub_request(tlm::tlm_generic_payload& trans, UsbExtension& e);     // 集线器自身的控制请求：地址、配置、端口特性
    Handshake hfc_request(tlm::tlm_generic_payload& trans, UsbExtension& e);     // HFC的标准请求与I2C直通厂商请求
    void port_reset(unsigned p);                       // SET_FEATURE(PORT_RESET)：TDRST期间不使能，结束后使能并探测
    Handshake i2c_command(tlm::tlm_generic_payload& trans, UsbExtension& e, bool read, uint8_t addr7, uint8_t flags);  // 一条I2C直通命令，返回握手结果
    sc_core::sc_time wire_time(unsigned n, bool control, double bps, unsigned mps, unsigned overhead) const;  // 一次传输的线上时间
    void hs_transfer(unsigned n, bool control, sc_core::sc_time* down_free);  // 高速传输：占用上游，中继时同时占用下游口
    void tt_transfer(unsigned n, bool control, unsigned p);                   // 全速传输：上游start-split、TT、上游complete-split
    void occupy(sc_core::sc_time& free_at, sc_core::sc_time duration);        // 占用资源直到free_at，等待时间计入
    void spend(sc_core::sc_time t);                    // 推进仿真时间t；timing_enabled为false时不推进
    static double row_value(const double* v, unsigned devices);  // 功耗表查行：1、2、4个设备为下标0–2，3个设备取2与4的平均
    void set_power();                                  // 按已使能的下游设备数与速率查表，更新当前功率
    void account();                                    // 把当前功率对经过的时间积分进energy_nj_
};

#endif
