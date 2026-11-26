// SC18IS606 I2C→SPI桥 —— 事务级SystemC模型
//
// 依据：NXP SC18IS606 Rev.1.1（2026-05-27），doc/SC18IS606.pdf。
// 结构：I2C从机接口 → 1024字节数据缓冲 → 一个SPI主控引擎；CS0–CS2共用一组SPI线，也可逐个改作GPIO。
// I2C总线：TLM-2.0目标套接字，一次b_transport = 一条完整报文（START…STOP）。
//   通用载荷：address = 7位器件地址；command = 读或写；data = 字节。写时data[0]为Function ID。
//   响应：地址字节未应答 → TLM_ADDRESS_ERROR_RESPONSE；数据字节未应答（报文不执行）→ TLM_GENERIC_ERROR_RESPONSE；
//         其余 → TLM_OK_RESPONSE。
// SPI总线：TLM-2.0发起套接字，一次b_transport = 一次片选有效期间的全双工传输，在片选撤销时刻调用。
//   通用载荷：address = 片选掩码（bit0–2对应CS0–CS2，已去掉被设为GPIO的位）；command = 写；data = COTI上发出的字节。
//   扩展SC18IS606::SpiExtension给出模式、位序和SCLK频率；目标把CITO上收到的字节填入扩展的miso。
// 片选与GPIO：CS0–CS2三个引脚用sc_signal表示，CS模式下片选有效期间输出低电平，GPIO模式下按F4h–F7h配置驱动。
// 时间：I2C与SPI两侧的传输时间都由本模型用wait()计算，因此b_transport须在SC_THREAD中调用。
//       json中timing_enabled为false时，传输时间和能耗全部为0。
// 参数：全部来自json/sc18is606.json。
#ifndef SC18IS606_H
#define SC18IS606_H

#include <cstdint>
#include <string>
#include <vector>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

class SC18IS606 : public sc_core::sc_module {
public:
    // SPI传输的附加信息；SPI目标从这里读取模式等设置，并把收到的CITO字节写回miso
    struct SpiExtension : tlm::tlm_extension<SpiExtension> {
        unsigned mode = 0;        // SPI模式0–3，即CPOL:CPHA；来自F0h的MODE1:MODE0
        bool lsb_first = false;   // true=先发最低位；来自F0h的ORDER位
        double sclk_hz = 0;       // 本次传输的SPICLK频率，Hz；功能运行时仍给出档位值
        std::vector<uint8_t> miso;  // 目标填写：与data等长的CITO字节；长度不符或目标未应答时，桥按全1处理

        tlm::tlm_extension_base* clone() const override { return new SpiExtension(*this); }
        void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const SpiExtension&>(e); }
    };

    tlm_utils::simple_target_socket<SC18IS606> i2c;     // I2C从机接口；一次b_transport=一条完整报文，须在SC_THREAD中调用（内部会wait）
    tlm_utils::simple_initiator_socket<SC18IS606> spi;  // SPI主控接口；连接SPI总线或单个SPI从机，多片选同时有效时由总线一侧合成CITO
    sc_core::sc_out<bool> int_n;                  // 中断输出，低有效；每次SPI传输完成后拉低，读缓冲或F1h清除
    sc_core::sc_in<bool> reset_n;                 // 复位输入，低有效；为低期间地址不应答，下降沿打断正在进行的报文与SPI传输
    sc_core::sc_in<sc_dt::sc_uint<3>> cs_in;      // CS0–CS2引脚的外部电平（bit0=CS0）；只在GPIO输入或开漏输出为1时被读取
    sc_core::sc_out<sc_dt::sc_uint<3>> cs_out;    // CS0–CS2引脚的器件驱动电平；只有cs_oe对应位为1的位有效
    sc_core::sc_out<sc_dt::sc_uint<3>> cs_oe;     // 1=器件驱动该引脚；CS模式恒为1，GPIO模式由类型和锁存决定

    SC_HAS_PROCESS(SC18IS606);
    SC18IS606(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);  // I2C侧入口；delay参数不使用，时间由内部wait体现

    // 外部可读信息（取自json，构造时缓存）
    std::string get_name() const { return name_; }       // 器件名称
    double get_version() const { return version_; }      // 模型版本，未发布版本为0.x
    double get_latency() const { return latency_ns_; }   // 典型延迟，ns；此处为STOP到1字节SPI传输结束，不含I2C时间
    double get_power() const { return power_mw_; }       // 典型工作功耗，mW
    double get_area() const { return area_mm2_; }        // 封装占板面积，mm²，不是裸片面积

    // 可测性接口
    uint8_t address() const { return uint8_t(0x28 | address_pins_); }  // 器件7位地址=0x28+A2:A0
    bool busy() const { return busy_; }                   // SPI传输尚未完成；此时本器件地址不应答
    bool idle_mode() const { return idle_; }              // 处于F2h进入的Idle低功耗状态
    uint8_t spi_config() const { return spi_config_; }    // F0h配置寄存器当前值
    uint8_t buffer_byte(unsigned i) const { return buffer_[i % buffer_.size()]; }  // 数据缓冲第i字节
    double energy_nj();  // 累计能耗，nJ；timing_enabled为false时恒为0

private:
    // ---- 基本信息（json）----
    std::string name_;      // 器件名称
    double version_ = 0;    // 模型版本
    double latency_ns_ = 0; // 典型延迟，ns
    double power_mw_ = 0;   // 典型工作功耗，mW
    double area_mm2_ = 0;   // 封装占板面积，mm²

    // ---- 功能配置与性能参数（json）----
    unsigned address_pins_ = 0;   // A2:A0引脚取值0–7；真实器件在复位时锁存，这里构造后不再变化
    bool timing_enabled_ = true;  // false时传输时间和能耗全部为0，用于只检查功能
    double i2c_hz_ = 0;           // I2C总线时钟，Hz；每字节按9个SCL计时（8位数据+应答位）
    double spi_hz_[4] = {};       // F0h速率档位F1:F0=00/01/10/11对应的SPICLK频率，Hz；每字节按8个SPICLK计时
    double vdd_ = 0;              // 供电电压，V；与下面两个电流的测试条件一致
    double idd_oper_ma_ = 0;      // 工作电流，mA；Idle以外的所有状态都取此值（手册未按活动细分）
    double idd_idle_ma_ = 0;      // Idle电流，mA

    // ---- 器件状态 ----
    std::vector<uint8_t> buffer_;  // 数据缓冲，大小取自json；写报文的数据字节、SPI收到的CITO字节、GPIO读结果和版本串都放在这里；上电内容未定义，模型取0
    uint8_t spi_config_ = 0;       // F0h配置：bit5 ORDER，bit3:2 MODE，bit1:0速率档；复位为0，即MSB先发、模式0、1875 kHz
    uint8_t gpio_enable_ = 0;      // F6h：bit=1的CS引脚改作GPIO；复位为0，即三个引脚都是片选
    uint8_t gpio_config_ = 0;      // F7h：每个引脚2位，00/10输入，01推挽，11开漏；F6h会把新设为GPIO的引脚重置为输入
    uint8_t gpio_latch_ = 0;       // F4h写入的GPIO输出锁存，bit0–2对应CS0–CS2；复位为0
    std::vector<uint8_t> pending_; // 等待SPI引擎发出的字节，即上一条01h–07h写报文的数据部分
    unsigned pending_cs_ = 0;      // 等待中的传输所用片选掩码，已去掉被设为GPIO的位
    unsigned active_cs_ = 0;       // 当前拉低的片选（CS模式的引脚），只在SPI传输期间非0
    bool busy_ = false;            // SPI传输尚未完成；STOP提交01h–07h后置位，传输完成或复位后清除
    bool idle_ = false;            // Idle低功耗状态；F2h进入，本器件地址被识别时退出
    bool int_active_ = false;      // 中断请求；SPI传输完成置位，读缓冲、F1h或复位清除
    unsigned epoch_ = 0;           // 复位计数；进行中的报文或传输在等待后发现它变化，即知已被复位打断
    sc_core::sc_event start_ev_;   // 唤醒SPI引擎：STOP提交了01h–07h写报文
    sc_core::sc_event reset_ev_;   // 复位下降沿；用来提前结束正在进行的等待
    sc_core::sc_event pins_ev_;    // 触发drive_pins：片选或GPIO状态改变
    sc_core::sc_event int_ev_;     // 触发drive_int：中断请求改变
    double power_now_mw_ = 0;      // 当前状态的功率，mW
    double energy_nj_ = 0;         // 累计能耗，nJ
    sc_core::sc_time power_since_ = sc_core::SC_ZERO_TIME;  // 当前功率从何时开始，用于积分

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);  // 读json并检查valid_range，缺字段或越界抛异常
    tlm::tlm_response_status do_write(const unsigned char* data, unsigned len, unsigned epoch);  // 接收写报文，STOP后按Function ID执行
    tlm::tlm_response_status do_read(unsigned char* data, unsigned len, unsigned epoch);         // 从缓冲起始处读出len字节，读后清中断
    void execute(uint8_t id, const unsigned char* arg, unsigned n);  // STOP后执行一条命令；arg为Function ID之后的n个字节
    bool address_phase(uint8_t addr7);   // 地址字节阶段：计9个SCL；地址不符、复位中或忙时返回false（不应答）
    bool bus_wait(double cycles, double hz, unsigned epoch);  // 推进cycles个时钟；期间发生复位则返回false
    void pin_state(unsigned& out, unsigned& oe) const;  // 由片选与GPIO状态算出三个引脚的驱动电平和输出使能
    uint8_t gpio_pin_levels() const;     // 三个引脚当前的实际电平：器件驱动的位取驱动电平，其余取cs_in
    void spi_engine();                   // SC_THREAD：执行SPI传输，结束时调用SPI目标、写回缓冲并产生中断
    void on_reset();                     // SC_METHOD：reset_n下降沿时打断进行中的操作，并把寄存器恢复为复位值
    void drive_pins();                   // SC_METHOD：按片选与GPIO状态写cs_out/cs_oe
    void drive_int();                    // SC_METHOD：按int_active_写int_n
    void set_power();                    // 按是否处于Idle重新计算当前功率
    void account();                      // 把当前功率对经过的时间积分进energy_nj_
};

#endif
