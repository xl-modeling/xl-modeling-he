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
//      从机已计字节时间时须置target_clocked；否则HFC按每字节9个SCL补足至最后一个应答或NACK。
//      公共I2C扩展携带hfc_i2c_clock（62.5 kHz，AN1941 p.3）；从机的伸钟与延迟注释另计。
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
#include "../../../../protocols/usb.h"
#include "../../../../protocols/i2c.h"
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

class USB4604 : public sc_core::sc_module {
public:
    static const unsigned kPorts = 4;    // 下游口数量，接USB设备，USB4604 p.1
    static const unsigned kHfcPort = 5;  // 内部第5口，接HFC，AN1941 p.2

    using TransferType = interconnect::usb::TransferType;
    using Speed = interconnect::usb::Speed;
    using Handshake = interconnect::usb::Handshake;
    using BusEvent = interconnect::usb::BusEvent;

    using SetupPacket = interconnect::usb::SetupPacket;

    // 每次USB传输附带的信息。输入字段由主机填写；输出字段由认领传输的设备或集线器回写
    using UsbExtension = interconnect::usb::UsbExtension;

    tlm_utils::simple_target_socket<USB4604> upstream;                             // 上游口，接主机；一次b_transport=一次完整USB传输，须在SC_THREAD中调用（内部会wait）
    tlm_utils::simple_initiator_socket_optional<USB4604> downstream[kPorts];       // 下游口1–4（下标0–3）；未绑定的口视为无设备
    tlm_utils::simple_initiator_socket_optional<USB4604> i2c;                      // HFC的I2C主控口，接I2C从机；未绑定时I2C命令按从机未应答处理（STALL）

    SC_HAS_PROCESS(USB4604);
    USB4604(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);  // 上游USB入口；先消耗并清零传入delay，再处理总线事件或完整传输
    void start_of_simulation() override;  // 仿真开始前探测已绑定的下游口，相当于上电后的连接检测

    // 外部可读信息（取自json，构造时缓存）
    std::string get_name() const { return name_; }             // 器件名称
    double get_version() const { return version_; }            // 模型版本，未发布版本为0.x
    double get_latency() const { return latency_ns_; }         // 典型延迟，ns：高速事务经本集线器的往返中继（2×hub_delay），不含设备与I2C时间
    double get_power() const { return typical_power_mw_; }     // 典型工作功耗，mW：USB上游、1个高速设备
    double get_area() const { return area_mm2_; }              // 封装占板面积，mm²，48-SQFN 7×7，不是裸片面积
    double get_i2c_clock() const { return hfc_i2c_hz_; }       // HFC的I2C时钟，Hz；通过I2C扩展传给下游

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
    double hfc_i2c_hz_ = 0;        // HFC的I2C时钟，Hz，62.5 kHz，AN1941 p.3；用于未计时目标的线上时间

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
        unsigned generation = 0; // Changes on detach, upstream reset or loss of port power.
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
    std::shared_ptr<interconnect::i2c::ControllerSession> i2c_session_ =
        std::make_shared<interconnect::i2c::ControllerSession>();
    void reset_hfc();
    // Active wire sequence. Aborting it does not reset the HFC or its other USB requests.
    std::shared_ptr<interconnect::i2c::ControllerSession> i2c_transfer_;
    sc_core::sc_mutex hfc_lock_;            // HFC一次只执行一条I2C命令，对应单一I2C主控
    double power_now_mw_ = 0;               // 当前状态的功率，mW；状态改变时先按旧功率结算再更新
    double energy_nj_ = 0;                  // 累计能耗，nJ
    sc_core::sc_time power_since_;          // 当前功率从何时开始，用于积分

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);  // 读json并检查valid_range，缺字段或越界抛异常
    void probe(unsigned p, bool bus_reset, bool watch = false);            // 探测下游口p：TLM_IGNORE_COMMAND，设备回写速率；bus_reset时设备恢复默认地址

    Handshake hub_request(tlm::tlm_generic_payload& trans, UsbExtension& e);     // 集线器自身的控制请求：地址、配置、端口特性
    Handshake hfc_request(tlm::tlm_generic_payload& trans, UsbExtension& e);     // HFC的标准请求与I2C直通厂商请求
    bool port_reset(unsigned p);                       // SET_FEATURE(PORT_RESET)：TDRST期间不使能，结束后使能并探测
    Handshake i2c_command(tlm::tlm_generic_payload& trans, UsbExtension& e, bool read, uint8_t addr7, uint8_t flags);  // 一条I2C直通命令，返回握手结果
    sc_core::sc_time wire_time(unsigned n, bool control, double bps, unsigned mps, unsigned overhead) const;  // 一次传输的线上时间
    void hs_transfer(UsbExtension& e, unsigned n, bool control, sc_core::sc_time* down_free);  // 高速传输：占用上游，中继时同时占用下游口
    void tt_transfer(UsbExtension& e, unsigned n, bool control, unsigned p);                   // 全速传输：上游start-split、TT、上游complete-split
    void occupy(sc_core::sc_time& free_at, sc_core::sc_time duration);        // 占用资源直到free_at，等待时间计入
    void spend(sc_core::sc_time t);                    // 推进仿真时间t；timing_enabled为false时不推进
    static double row_value(const double* v, unsigned devices);  // 功耗表查行：1、2、4个设备为下标0–2，3个设备取2与4的平均
    void set_power();                                  // 按已使能的下游设备数与速率查表，更新当前功率
    void account();                                    // 把当前功率对经过的时间积分进energy_nj_
};

#endif
