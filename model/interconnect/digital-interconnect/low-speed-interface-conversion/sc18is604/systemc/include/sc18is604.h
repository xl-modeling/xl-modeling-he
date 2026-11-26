// SC18IS604 SPI→I2C总线桥 —— 事务级SystemC模型
//
// 依据：NXP SC18IS604 Rev.1.0（2021-09-22），doc/SC18IS604.pdf。
// 结构：SPI从机接口 → 命令解析 → 255字节发送缓冲与255字节接收缓冲 → 一个I2C主控引擎；
//       内部寄存器0x00–0x05；GPIO0–GPIO4；INT（低有效，开漏）；RESET（低有效）。
// SPI总线：TLM-2.0目标套接字，一次b_transport = 一帧，即CS拉低到拉高之间的全部字节。
//   通用载荷：data = 主机发出的MOSI字节；扩展SpiExtension给出主机位序、模式和SCLK频率，
//   目标把MISO字节写入扩展的miso。帧时间 = 每字节8个SCLK加字节间最小间隔8 µs（p.16）。
//   命令在帧结束（CS拉高）时执行。CS引脚用于唤醒深度掉电（cs_n）。
// I2C总线：TLM-2.0发起套接字，一次b_transport = 一条完整报文（START…STOP）。
//   写报文：TLM_WRITE_COMMAND，address = 7位地址（已去掉R/W位，p.9），data = 写阶段字节。
//   读报文：TLM_READ_COMMAND，data = 目标填入的读字节。
//   写后读：TLM_WRITE_COMMAND，data = 写阶段字节，扩展I2cExtension::read_len给出读字节数，目标填写rx。
//   响应：地址未应答 → TLM_ADDRESS_ERROR_RESPONSE；写数据未应答 → TLM_GENERIC_ERROR_RESPONSE；其余 → TLM_OK_RESPONSE。
//   扩展nack_at给出未应答字节的位置，决定主控占用的SCL数。
// 时间：SPI帧时间、td、I2C每字节9个SCL、超时，都在模型内用wait()计算，因此b_transport须在SC_THREAD中调用。
//   json中timing_enabled为false时，所有时间与能耗为0，超时不判定。
// 参数：全部来自json/sc18is604.json。
#ifndef SC18IS604_H
#define SC18IS604_H

#include <cstdint>
#include <string>
#include <vector>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

class SC18IS604 : public sc_core::sc_module {
public:
    // SPI帧的附加信息。主机填写模式、位序、SCLK频率；目标把MISO字节写回miso
    struct SpiExtension : tlm::tlm_extension<SpiExtension> {
        unsigned mode = 3;          // SPI模式，器件只支持模式3（CPOL=1、CPHA=1，p.1）；模型不检查此字段
        bool lsb_first = false;     // 主机发送位序：true=先发最低位；与器件0x18设置不同时，器件按位反转后解释（p.11）
        double sclk_hz = 0;         // 主机SCLK频率，Hz，手册最高1.2 MHz（p.1）；每字节8个SCLK
        std::vector<uint8_t> miso;  // 目标填写：与data等长，已按主机位序换算

        tlm::tlm_extension_base* clone() const override { return new SpiExtension(*this); }
        void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const SpiExtension&>(e); }
    };

    // I2C报文的附加信息。主控填写read_len并预先给rx定长；目标填写rx、stretch_s、nack_at
    struct I2cExtension : tlm::tlm_extension<I2cExtension> {
        unsigned read_len = 0;      // 写后读：Sr之后要读的字节数（主控填写，p.10）；0表示报文没有读阶段
        std::vector<uint8_t> rx;    // 写后读：目标填写read_len个读数据字节（主控预先定长）
        double stretch_s = 0;       // 目标拉低SCL（时钟延展）的时间，s（目标填写）；计入报文时间，超过超时时间时产生超时（p.7）
        int nack_at = -1;           // 未应答字节位置（目标填写）：0=第一个地址字节，1..N=第k个写数据字节，N+1=写后读的读地址；-1=全部应答

        tlm::tlm_extension_base* clone() const override { return new I2cExtension(*this); }
        void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const I2cExtension&>(e); }
    };

    tlm_utils::simple_target_socket<SC18IS604> spi;      // SPI从机接口；一次b_transport=一帧，须在SC_THREAD中调用（内部会wait）
    tlm_utils::simple_initiator_socket<SC18IS604> i2c;   // I2C主控接口；一次b_transport=一条完整报文，须在SC_THREAD中调用
    sc_core::sc_out<bool> int_n;                         // 中断输出，低有效，开漏；读I2CStat或复位时撤销（p.3）
    sc_core::sc_in<bool> reset_n;                        // 复位输入，低有效；为低期间寄存器为复位值，SPI帧不响应（p.3）
    sc_core::sc_in<bool> cs_n;                           // CS引脚外部电平；深度掉电时CS下降沿唤醒器件（p.13）
    sc_core::sc_in<sc_dt::sc_uint<5>> gpio_in;           // GPIO0–GPIO4外部电平，bit0=GPIO0；未驱动的引脚由外部上拉为1（p.4）
    sc_core::sc_out<sc_dt::sc_uint<5>> gpio_out;         // 器件驱动的电平，只有gpio_oe对应位为1时有效（p.4–5）
    sc_core::sc_out<sc_dt::sc_uint<5>> gpio_oe;          // 1=器件驱动该引脚（推挽，或开漏且锁存为0），0=输入（p.4–5）

    SC_HAS_PROCESS(SC18IS604);
    SC18IS604(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常；上电寄存器为复位值，p.4–7

    void spi_b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);  // SPI侧入口，一次=一帧，p.8–9；delay不使用，时间由内部wait体现

    // 外部可读信息（取自json，构造时缓存）
    std::string get_name() const;     // 器件名称，取自json
    double get_version() const;       // 模型版本，取自json，未发布版本为0.x
    double get_latency() const;       // 典型延迟，ns：SPI帧最后一个SCLK到I2C START的td（最小值，p.16），不含I2C报文时间
    double get_power() const;         // 典型工作功耗，mW，取自json（工作电流，p.14）
    double get_area() const;          // 封装占板面积，mm²，TSSOP16（SOT403-1，p.18），不是裸片面积

    // 可测性接口（不产生副作用，读取时不清除中断）
    bool busy() const;                // I2C报文序列进行中（从命令接受到完成）；I2CStat读出F3h（p.7）
    uint8_t reg(unsigned r) const;    // 内部寄存器r的当前值，p.4–7；I2CStat给出当前状态，IOState给出实际引脚状态（p.5）
    uint8_t i2c_stat() const;         // I2CStat的当前值（同reg(0x04)，不清中断），p.7
    double i2c_clock_hz() const;      // 由I2CClk按式1算出的I2C时钟，Hz（p.6）
    double i2c_timeout_s() const;     // 由I2CClk与I2CTO按超时式算出的超时时间，s（p.7）；仅TE=1时起作用
    bool power_down() const;          // 处于深度掉电（p.13）
    bool lsb_first() const;           // 器件当前SPI位序：true=LSB先发（0x18设置，p.11）
    uint8_t buffer_byte(unsigned i) const;  // 接收缓冲第i字节（读报文结果或版本串），p.10–11、p.13
    double energy_nj();               // 累计能耗，nJ；timing_enabled为false时恒为0，功耗见p.14

private:
    // 一条I2C报文：地址字节、写阶段数据、读阶段字节数；写后读同时有写阶段与读阶段（p.9–10）
    struct I2cMsg {
        uint8_t addr7;                // 7位地址，已去掉R/W位（p.9）
        std::vector<uint8_t> wdata;   // 写阶段数据字节，不含地址
        unsigned rlen;                // 读阶段字节数
        bool has_write;               // 报文有写阶段
        bool has_read;                // 报文有读阶段（纯读或写后读）
    };

    // ---- 基本信息（json）----
    std::string name_;         // 器件名称
    double version_ = 0;       // 模型版本
    double latency_ns_ = 0;    // 典型延迟，ns（td的最小值，p.16）
    double power_mw_ = 0;      // 典型工作功耗，mW
    double area_mm2_ = 0;      // 封装占板面积，mm²

    // ---- 功能配置与性能参数（json）----
    bool timing_enabled_ = true;      // false时时间和能耗全部为0，超时不判定
    double osc_hz_ = 0;               // 内部振荡器频率，Hz；式1的分子与超时式的分母（p.6–7）
    uint8_t i2c_clk_default_ = 0;     // I2CClk的复位值，0x19=25（p.4）
    unsigned tx_buffer_size_ = 0;     // 发送缓冲字节数，255（p.1）；写后写的两段数据合计超过此值时该命令不执行并给出F9h（模型假设）
    unsigned rx_buffer_size_ = 0;     // 接收缓冲字节数，255（p.1）；读缓冲超过此长度时回绕（模型假设）
    double spi_gap_s_ = 0;            // 字节间最小间隔，s，8 µs（p.16）；帧时间中每个字节间隔计一次
    double td_s_ = 0;                 // td：SPI帧最后一个SCLK到I2C START的延迟，最小35 µs（p.16）
    double vdd_ = 0;                  // 供电电压，V，与下面三个电流的测试条件一致（p.14）
    double idd_oper_ma_ = 0;          // 工作电流，mA：SPI帧或I2C报文进行中（p.14；手册未按活动细分）
    double idd_idle_ma_ = 0;          // 空闲电流，mA：SPI与I2C都不活动时（p.14；手册未给出进入条件，模型假设）
    double idd_pd_ma_ = 0;            // 深度掉电电流，mA（p.14）

    // ---- 器件状态 ----
    uint8_t io_cfg_ = 0;              // IOConfig(0x00)：GPIO0–3每引脚2位，00/01输入，10推挽，11开漏；复位为0（p.4–5）
    uint8_t io_latch_ = 0;            // IOState(0x01)写入的输出锁存，bit0–3对应GPIO0–3；bit4（GPIO4）只读，写无效（p.5–6）
    uint8_t i2c_clk_ = 0;             // I2CClk(0x02)：I2C时钟 = 15 MHz/(8×I2CClk)；复位为0x19（p.4、p.6）
    uint8_t i2c_to_ = 0;              // I2CTO(0x03)：bit7:1为TO[7:1]，bit0为TE超时使能；复位为0（p.6–7）
    uint8_t i2c_adr_ = 0;             // I2CAdr(0x05)：只保存，器件工作不使用；复位为0（p.6，模型假设）
    uint8_t i2c_stat_ = 0;            // I2CStat(0x04)：复位后为F0h（p.7），F3h忙，F1h/F2h未应答，F8h超时，F9h计数错误
    std::vector<uint8_t> rx_buffer_;  // 接收缓冲：读报文的结果或版本串；读缓冲不消耗数据（p.10–11）
    std::vector<I2cMsg> pending_;     // 已接受、等待I2C引擎执行的报文序列（写后写为两条）
    bool spi_lsb_ = false;            // 器件当前位序：false=MSB先发（复位值，p.11），true=LSB先发
    bool busy_ = false;               // I2C报文序列进行中；忙时新的I2C命令被忽略（p.7 F3h，模型假设）
    bool spi_active_ = false;         // SPI帧进行中，只用于功耗
    bool int_active_ = false;         // INT请求：I2C完成或失败、版本串写入后置位；读I2CStat或复位清除（p.3）
    bool power_down_ = false;         // 深度掉电；CS下降沿唤醒，唤醒后的帧正常执行（p.13，唤醒时间为模型假设）
    unsigned epoch_ = 0;              // 复位计数；进行中的等待在醒来后发现它变化，即知已被复位打断
    sc_core::sc_event start_ev_;      // 唤醒I2C引擎：命令已接受
    sc_core::sc_event reset_ev_;      // 复位下降沿；用来提前结束正在进行的等待
    sc_core::sc_event gpio_ev_;       // 触发drive_gpio：IOConfig、IOState或复位改变了引脚状态
    sc_core::sc_event int_ev_;        // 触发drive_int：中断请求改变
    double power_now_mw_ = 0;         // 当前状态的功率，mW
    double energy_nj_ = 0;            // 累计能耗，nJ
    sc_core::sc_time power_since_ = sc_core::SC_ZERO_TIME;  // 当前功率从何时开始，用于积分

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);        // 读json并检查valid_range，缺字段或越界抛异常（参数来源见json，p.4–18）
    void spi_frame(const std::vector<uint8_t>& m, std::vector<uint8_t>& miso);  // 按Function ID解析一帧并执行命令，p.9–13
    void i2c_command(const std::vector<uint8_t>& m);         // 0x00–0x03：解析I2C命令，字节数不足给出F9h，否则接受并启动引擎，p.9–11
    void start_i2c(std::vector<I2cMsg> msgs);                // 接受I2C命令：置忙、I2CStat=F3h、唤醒引擎，p.7
    void enter_power_down();                                 // 0x30 5A A5：进入深度掉电；I2C进行中忽略（模型假设），p.13
    void version_string();                                   // 0xFE：版本串写入接收缓冲并置INT，p.13
    void write_reg(unsigned r, uint8_t v);                   // 0x20：写内部寄存器，p.4–7
    uint8_t read_reg(unsigned r);                            // 0x21：读内部寄存器；读I2CStat清INT，p.4、p.12
    uint8_t run_message(const I2cMsg& m, unsigned epoch);    // 执行一条报文：调用目标、计时、超时，返回状态F0h/F1h/F2h/F8h，p.7–11
    bool bus_wait(double seconds, unsigned epoch);           // 推进seconds秒（帧时间p.9、p.16；报文时间p.6–7）；期间复位则返回false，p.3
    void pin_state(unsigned& out, unsigned& oe) const;       // 由IOConfig与锁存算出五个GPIO的驱动电平和输出使能，p.4–5
    uint8_t pin_levels() const;                              // 五个GPIO的实际电平：驱动的位取驱动电平，其余取gpio_in，p.5
    void i2c_engine();                                       // SC_THREAD：等td，依次执行报文，写状态与中断，p.7–11
    void on_reset();                                         // SC_METHOD：reset_n下降沿时打断进行中的操作，寄存器回复位值，p.3、p.4–7
    void reset_registers();                                  // 寄存器与状态回复位值（上电与复位共用），p.4–7
    void on_cs();                                            // SC_METHOD：cs_n下降沿唤醒深度掉电，p.13
    void drive_gpio();                                       // SC_METHOD：按IOConfig与锁存写gpio_out/gpio_oe，p.4–5
    void drive_int();                                        // SC_METHOD：按int_active_写int_n，p.3
    double frame_time_s(unsigned n, double sclk_hz) const;   // SPI帧时间：n×8/SCLK＋(n−1)×字节间隔，p.9、p.16
    void set_power();                                        // 按工作、空闲、深度掉电重新计算当前功率，p.14
    void account();                                          // 把当前功率对经过的时间积分进energy_nj_（功耗积分，p.14）
};

#endif
