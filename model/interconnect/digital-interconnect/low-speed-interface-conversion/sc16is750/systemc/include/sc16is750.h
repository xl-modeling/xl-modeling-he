// SC16IS750 单路UART（I2C/SPI从机接口，64字节收发FIFO，8路GPIO）—— 寄存器级事务SystemC模型
//
// 依据：NXP SC16IS740/750/760 Rev.7.1（2025-02-06），doc/SC16IS740_SC16IS750_SC16IS760.pdf。
// 结构：I2C或SPI从机接口 → 寄存器组 → 64字节TX/RX FIFO → UART收发器（TLM流接口）；
//       RTS、CTS、IRQ和8路GPIO为信号端口。GPIO4–7 可由 IOControl[1] 改作 DSR、DTR、CD、RI 调制解调器引脚，
//       与 GPIO4–7 是同一根引脚，所以模型不另设端口。
// I2C（I2C模式）：TLM-2.0目标套接字，一次b_transport = 一条完整报文（START…STOP），p.33–38。
//   写报文：address = 7位地址（0x48+4×A1码+A0码）；data[0] = 子地址（位6:3为寄存器，位2:1为通道，须为0）；
//           其后各字节依次写入同一寄存器（例如连续写THR）。
//   读报文：写子地址阶段由 I2cReadExtension::subaddress 携带，data 为读回的字节，p.37–38。读报文必须附带该扩展。
//   未应答 → TLM_ADDRESS_ERROR_RESPONSE（地址不符、复位为低、复位释放后td15内）；
//   报文中途被复位，或写IOControl[3]软件复位（手册注8：器件对该写入回NACK）→ TLM_GENERIC_ERROR_RESPONSE。
// SPI（SPI模式）：TLM-2.0目标套接字，一次b_transport = 一次CS低电平期间的帧，p.39。
//   data[0] = 命令字节（位7为R/W，位6:3为寄存器，位2:1为通道，位0不用）；其后为SI字节（写）或SO字节（读）。
//   SpiExtension::sclk_hz 给出主机SCLK；目标把SO字节填入 SpiExtension::miso（与data等长，首字节无效）。
// UART：uart_tx 为发起套接字，uart_rx 为目标套接字。一次事务 = 一个字符帧（data长1，必须附带 UartExtension）。
//   发送方在帧结束时发出事务，并负责帧时间（p.18、p.23）；接收方收到即入FIFO，不再计帧时间。
//   接收方未接收（复位中、DLL/DLH全零、EFCR[1]=1）时返回 TLM_GENERIC_ERROR_RESPONSE，发送方忽略该响应。
// 时间：帧时间 = 帧位数 ÷ (XTAL ÷ (预分频 × 除数 × 16))，p.18、p.23；I2C每字节9个SCL，SPI每字节8个SCLK。
//       b_transport 内部用 wait()，因此须在 SC_THREAD 中调用。json 中 timing_enabled 为 false 时，
//       传输时间、RX超时（4字符时间）和能耗全部为0，只检查功能。
// 参数：全部来自 json/sc16is750.json。
#ifndef SC16IS750_H
#define SC16IS750_H

#include <cstdint>
#include <deque>
#include <string>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>
#include <vector>

class SC16IS750 : public sc_core::sc_module {
public:
    // UART字符帧扩展：TX侧填写帧参数；RX侧由发送方注入线路错误，p.18、p.23–25
    struct UartExtension : tlm::tlm_extension<UartExtension> {
        bool parity_error = false;       // RX注入：校验错误，仅LCR[3]=1时写入LSR[2]，p.24–25
        bool framing_error = false;      // RX注入：帧错误（停止位无效），写入LSR[3]，p.25
        bool break_condition = false;    // 间断字符（数据0x00）：TX由LCR[6]发出，RX写入LSR[4]，p.18、p.23、p.25
        double frame_bits = 0;           // TX填写：本帧位数=起始+数据+校验+停止（1.5位停止计1.5），p.23–24
        double baud_hz = 0;              // TX填写：本帧波特率，Hz，p.18

        tlm::tlm_extension_base* clone() const override { return new UartExtension(*this); }  // 扩展复制
        void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const UartExtension&>(e); }  // 扩展赋值
    };

    // I2C读报文的子地址：读报文 = 写子地址 → 重复START → 读数据，子地址不在TLM数据中，p.37–38
    struct I2cReadExtension : tlm::tlm_extension<I2cReadExtension> {
        uint8_t subaddress = 0;          // 子地址字节：位6:3为寄存器号，位2:1为通道（须为0），p.37–38

        tlm::tlm_extension_base* clone() const override { return new I2cReadExtension(*this); }  // 扩展复制
        void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const I2cReadExtension&>(e); }  // 扩展赋值
    };

    // SPI帧的时钟与回读数据，p.39、表39
    struct SpiExtension : tlm::tlm_extension<SpiExtension> {
        double sclk_hz = 0;              // 主机给出的SCLK频率，Hz；本器件最高4 MHz（表39，tCP≥250 ns），模型不检查上限
        std::vector<uint8_t> miso;       // 目标填写：与data等长的SO字节；data[0]（命令字节）对应的SO无效，填0

        tlm::tlm_extension_base* clone() const override { return new SpiExtension(*this); }  // 扩展复制
        void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const SpiExtension&>(e); }  // 扩展赋值
    };

    tlm_utils::simple_target_socket<SC16IS750> i2c;          // I2C从机接口；一次b_transport=一条报文；SPI模式下不应答，p.33
    tlm_utils::simple_target_socket<SC16IS750> spi;          // SPI从机接口；一次b_transport=一次CS帧；I2C模式下不响应，p.39
    tlm_utils::simple_initiator_socket<SC16IS750> uart_tx;   // UART发送流：每个字符帧一次事务，帧结束时发出，p.18
    tlm_utils::simple_target_socket<SC16IS750> uart_rx;      // UART接收流：每个字符帧一次事务，收到即入FIFO，p.13、p.24
    sc_core::sc_in<bool> reset_n;                            // 硬件复位，低有效；为低期间不应答、不收发，上升沿后td15才应答，p.14–15
    sc_core::sc_in<bool> cts_n;                              // CTS引脚，低有效；MSR[4]为其取反，自动CTS时控制发送，p.10、p.26
    sc_core::sc_out<bool> rts_n;                             // RTS引脚，低有效；由MCR[1]或自动RTS控制，复位后为高，p.10、p.15
    sc_core::sc_out<bool> irq_n;                             // 中断输出，低有效；外部上拉（1 kΩ），这里给逻辑电平，p.9、p.16
    sc_core::sc_in<sc_dt::sc_uint<8>> gpio_in;               // GPIO0–7外部电平；输入引脚内部有上拉（RPU约3.0–4.9 MΩ），p.9–10、表36
    sc_core::sc_out<sc_dt::sc_uint<8>> gpio_out;             // 器件驱动的电平；只有gpio_oe对应位为1的位有效，p.30
    sc_core::sc_out<sc_dt::sc_uint<8>> gpio_oe;              // 输出使能，1=器件驱动该引脚（IODir=1，或调制解调器模式下的DTR），p.30–31

    SC_HAS_PROCESS(SC16IS750);
    SC16IS750(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    // 外部可读信息（取自json，构造时缓存；在.cpp中实现）
    std::string get_name() const;       // 器件名称
    double get_version() const;         // 模型版本，未发布版本为0.x
    double get_latency() const;         // 典型延迟，ns；此处为I2C写入GPIO到输出有效的时间td1，不含I2C字节时间，p.42
    double get_power() const;           // 最大工作功耗，mW；VDD×IDD(oper)最大值，手册只给最大值，p.40
    double get_area() const;            // 封装占板面积，mm²，TSSOP24外形（最大外形尺寸），不是裸片面积，p.51

    // 可测性接口
    uint8_t address() const { return uint8_t(0x48 + address_index_); }  // 7位I2C地址=0x48+4×A1码+A0码（表32的8位地址0x90+2×索引，去掉R/W位），p.36
    sc_core::sc_time frame_time() const;  // 一个字符帧的时间；timing_enabled为false或除数为0时为0，p.18、p.23
    double baud_rate() const;             // 当前波特率，Hz；DLL/DLH全零时为0，p.18
    unsigned tx_level() const { return unsigned(tx_fifo_.size()); }   // TX FIFO中待发字节数（不含TSR），p.22
    unsigned rx_level() const { return unsigned(rx_fifo_.size()); }   // RX FIFO中的字符数，p.30
    bool sleeping() const { return sleep_; }                          // 处于睡眠模式（EFR[4]、IER[4]，p.17–18）
    double energy_nj();                                               // 累计能耗，nJ；timing_enabled为false时恒为0

private:
    // ---- 基本信息（json）----
    std::string name_;                 // 器件名称
    double version_ = 0;               // 模型版本
    double latency_ns_ = 0;            // 典型延迟，ns
    double power_mw_ = 0;              // 最大工作功耗，mW
    double area_mm2_ = 0;              // 封装占板面积，mm²

    // ---- 功能配置与性能参数（json）----
    unsigned address_index_ = 0;       // A1:A0四电平引脚取值0–15（4×A1码+A0码，VDD=0、VSS=1、SCL=2、SDA=3），表32
    bool spi_mode_ = false;            // true：I2C/SPI引脚选择为SPI（I2C/SPI脚为低），I2C接口不应答，p.9
    bool timing_enabled_ = true;       // false时帧时间、I2C/SPI字节时间、RX超时和能耗全部为0
    double xtal_hz_ = 0;               // XTAL1频率，Hz；晶振最高24 MHz（表38脚注1），p.18、p.44
    double i2c_hz_ = 0;                // I2C总线时钟，Hz；每字节按9个SCL计时（8位数据+应答），p.37、表37
    unsigned fifo_size_ = 64;          // TX与RX FIFO深度，字节，p.10、p.22
    double vdd_ = 0;                   // 供电电压，V；与下面两个电流的测试条件一致，表36
    double idd_oper_ma_ = 0;           // 工作电流最大值，mA；表36只给最大值（无典型值）
    double idd_sleep_ma_ = 0;          // 睡眠电流最大值，mA；表36 IDD(sleep)，p.41

    // ---- 寄存器（表10；复位值见表4、表5）----
    uint8_t lcr_ = 0x1D;               // LCR：字符格式与DLAB（LCR[7]）；复位0x1D，p.23–24、表4
    uint8_t ier_ = 0;                  // IER：中断使能；位7:4仅EFR[4]=1时可写，复位0，p.27
    bool fifo_en_ = false;             // FCR[0]：FIFO使能；复位为禁用，p.22
    unsigned fcr_rx_sel_ = 0;          // FCR[7:6]：RX触发级别，00=8、01=16、10=56、11=60字符，p.22
    unsigned fcr_tx_sel_ = 0;          // FCR[5:4]：TX触发级别（空位数），00=8、01=16、10=32、11=56；仅EFR[4]=1时可写，p.22
    uint8_t mcr_ = 0;                  // MCR：位7预分频、位6 IrDA（未建模）、位5 Xon Any、位4回环、位2 TCR/TLR使能、位1 RTS、位0 DTR；复位0，p.25–26
    uint8_t efr_ = 0;                  // EFR：位7自动CTS、位6自动RTS、位5特殊字符、位4增强位、位3:0软件流控；复位0，p.28
    uint8_t tcr_ = 0;                  // TCR：[7:4]恢复发送的RX级别、[3:0]停止发送的RX级别，单位4字符；复位0，p.29
    uint8_t tlr_ = 0;                  // TLR：[7:4]RX触发级别、[3:0]TX触发级别（空位），单位4；0表示使用FCR，复位0，p.29
    uint8_t spr_ = 0;                  // SPR：临时数据寄存器；复位不改变（表4脚注1），上电取0（假设）
    uint8_t dll_ = 0;                  // DLL：除数低字节；复位不改变（表4脚注1），上电取0（手册未规定）
    uint8_t dlh_ = 0;                  // DLH：除数高字节；复位不改变，上电取0（手册未规定）
    uint8_t xon1_ = 0;                 // XON1：软件流控Xon1字符；复位不改变，上电取0（假设）
    uint8_t xon2_ = 0;                 // XON2：软件流控Xon2字符；复位不改变，上电取0（假设）
    uint8_t xoff1_ = 0;                // XOFF1：软件流控Xoff1字符；复位不改变，上电取0（假设）
    uint8_t xoff2_ = 0;                // XOFF2：Xoff2字符，也是特殊字符；复位不改变，上电取0（假设）
    uint8_t efcr_ = 0;                 // EFCR：位1 RX禁用、位2 TX禁用有效；RS-485/IrDA位只存值，p.31–32
    uint8_t iodir_ = 0;                // IODir：GPIO方向，1=输出；复位0，p.30、表4
    uint8_t iolatch_ = 0;              // IOState写入的输出锁存值；表4未列出复位值，模型不复位（上电0，假设）
    uint8_t ioien_ = 0;                // IOIntEna：输入变化中断使能；复位0，p.30–31
    uint8_t ioctl_ = 0;                // IOControl：位1=GPIO4–7作调制解调器引脚，位0=IOLATCH；位3写1为软件复位，p.31

    // ---- 收发FIFO与状态 ----
    struct RxEntry {                   // RX FIFO的一个字符及其错误位；LSR[4:2]只反映队首字符，p.25
        uint8_t data;                  // 字符数据
        bool pe;                       // 奇偶校验错误（仅LCR[3]=1时有效）
        bool fe;                       // 帧错误
        bool bi;                       // 间断（数据为0x00）
    };
    std::deque<RxEntry> rx_fifo_;      // RX FIFO，FIFO禁用时容量为1字符，p.22
    std::deque<uint8_t> tx_fifo_;      // TX FIFO（THR），FIFO禁用时容量为1字节，TSR中的字节不计入，p.22
    std::deque<uint8_t> flow_q_;       // 软件流控待发的Xon/Xoff字符，优先于FIFO发送，p.13
    unsigned rx_err_count_ = 0;        // RX FIFO中带错误位（PE/FE/BI）的字符数，LSR[7]=其非零，p.25
    bool overrun_ = false;             // LSR[1]溢出错误：FIFO满时又收到字符；读LSR时清除，p.25
    bool rx_timeout_ = false;          // RX超时：队列有数据但未达触发级别且4字符时间无新活动；收到字符或读RHR时清除，p.18
    bool thr_pending_ = false;         // THR中断挂起：TX空位达到触发级别的上升沿产生，写THR时清除，p.16、p.27
    bool thr_above_ = false;           // 上一次检查时TX空位是否达到触发级别，用于检测上升沿
    bool tsr_busy_ = false;            // TSR正在发送一帧，LSR[6]=0，p.25
    bool brk_pending_ = false;         // LCR[6]上升沿后待发的间断字符；持续低电平时长不建模，见说明文档，p.18、p.23
    bool tx_halted_ = false;           // 收到Xoff后停止发送，收到Xon或Xon Any后恢复，p.13
    bool sw_xoff_sent_ = false;        // 本器件已向对方发出Xoff（RX超过halt级别），p.13
    bool xoff_int_ = false;            // 收到Xoff字符产生的中断请求；收到Xon时清除，p.16
    bool xoff_spec_ = false;           // 特殊字符（等于XOFF2）产生的中断请求；读IIR时清除，p.16
    bool cts_rise_ = false;            // CTS由有效变为无效的中断请求，IIR=100000，p.16、p.28；读MSR时清除（假设）
    bool rts_rise_ = false;            // RTS由有效变为无效的中断请求，同上（假设）
    bool rts_prev_ = false;            // 上一次RTS有效状态，用于检测有效→无效
    bool rts_auto_ = false;            // 自动RTS当前状态（有效=true），按halt/resume级别迟滞，p.11
    uint8_t msr_prev_ = 0;             // 上一次MSR状态位（位7:4，有效=1），用于检测变化，p.26
    uint8_t msr_dl_ = 0;               // MSR[3:0]变化位（ΔCD、ΔRI、ΔDSR、ΔCTS），读MSR清除，p.26
    bool synced_ = false;              // 仿真开始后首次采样引脚；此前不读端口，避免构造期间访问未绑定端口
    bool sleep_ = false;               // 当前处于睡眠模式，p.17–18

    // ---- GPIO与调制解调器 ----
    uint8_t io_ref_ = 0;               // 非锁存模式下的参考电平：上次读IOState或写IODir时的引脚电平，p.31
    uint8_t io_sticky_ = 0;            // IOLATCH=1时，已变化并待读IOState清除的输入位，p.31
    uint8_t io_latch_val_ = 0;         // IOLATCH=1时，引起中断那一刻的输入电平，IOState读回此值，p.31
    uint8_t gpio_prev_ = 0;            // 上一次采样的引脚电平（含输出），用于检测输入变化

    // ---- 控制与时间 ----
    unsigned epoch_ = 0;               // 复位计数；进行中的报文或帧在等待后发现它变化，即知被复位打断
    sc_core::sc_time ready_at_;        // 此时刻前不应答：上电3 µs，复位释放后td15，p.15、表37
    double power_now_mw_ = 0;          // 当前状态的功率，mW
    double energy_nj_ = 0;             // 累计能耗，nJ
    sc_core::sc_time power_since_;     // 当前功率从何时开始，用于积分
    sc_core::sc_event tx_wake_ev_;     // 唤醒TX线程：可能改变发送条件的状态变化后通知（refresh中）
    sc_core::sc_event rx_act_ev_;      // RX活动：收到字符或读RHR；超时线程据此重新计时，p.18
    sc_core::sc_event reset_ev_;       // 复位：打断正在进行的等待
    sc_core::sc_event out_ev_;         // 输出端口需要刷新：refresh后通知drive_outputs

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);  // 读json并检查valid_range，缺字段或越界抛异常
    void power_on();                   // 上电：寄存器复位值，DLL/DLH/SPR/XON/XOFF取0，上电后3 µs才应答，p.15
    void reset_regs();                 // 表4、表5的复位值；不改变DLL、DLH、SPR、XON1/2、XOFF1/2，p.14–15
    void resync_pins();                // 复位后以当前引脚电平为基准，避免复位产生虚假变化，p.25–26、p.30
    void apply_reset();                // 硬件复位下降沿或IOControl[3]软件复位：递增epoch，打断等待，复位寄存器，p.14
    void on_reset();                   // SC_METHOD：reset_n变化；低→复位，高→设置td15后才应答，p.14–15
    void pins_changed();               // SC_METHOD：CTS、GPIO输入变化，调用refresh，p.10、p.30
    void drive_outputs();              // SC_METHOD：GPIO输出、GPIO输出使能、RTS、IRQ的唯一驱动者，p.16、p.26、p.30
    void refresh();                    // 按当前状态刷新：FIFO触发、RTS、软件流控字符、GPIO、IRQ、睡眠与功耗，p.16–18
    void tx_thread();                  // SC_THREAD：逐帧发送，流控字符优先，p.13、p.18
    void rx_timeout_thread();          // SC_THREAD：RX超时计时，4字符时间，p.18
    void send_frame(uint8_t c, bool brk);  // 发送一帧：帧时间内TSR忙，帧结束后经uart_tx发出（回环时直接入RX），p.18、p.25
    bool tx_enabled() const;           // 发送允许：未复位、DLL/DLH非零、非TXDISABLE（EFCR[2]），p.18、p.32
    bool tx_can_send() const;          // 可以开始下一个数据字符：发送允许、未被Xoff停止、自动CTS时CTS有效，p.11–13
    bool rx_can_accept() const;        // 可以接收：未复位、波特率非零、未RXDISABLE（EFCR[1]），p.18、p.32
    bool cts_line() const;             // CTS的有效状态（回环时为MCR[1]），p.11、p.25
    bool rts_active() const;           // RTS引脚有效状态（自动RTS时为硬件状态，否则为MCR[1]），p.11、p.25
    unsigned divisor() const { return unsigned(dll_) | unsigned(dlh_) << 8; }  // 16位除数，p.18
    double frame_bits() const;         // 字符帧位数：起始+数据+校验+停止，p.23–24
    uint8_t word_mask() const { return uint8_t((1u << (5 + (lcr_ & 0x03))) - 1); }  // 字长掩码：5–8位，LCR[1:0]，表15、p.13
    unsigned rx_cap() const { return fifo_en_ ? fifo_size_ : 1u; }   // RX容量：FIFO禁用时为1字符，p.22
    unsigned tx_cap() const { return fifo_en_ ? fifo_size_ : 1u; }   // TX容量：FIFO禁用时为1字节，p.22
    unsigned rx_trig() const;          // RX中断触发级别（字符数），FIFO禁用时为1，p.16、p.22、p.29
    unsigned tx_trig() const;          // TX中断触发级别（空位数），FIFO禁用时为1，p.16、p.22、p.29
    unsigned halt_level() const;       // 停止发送的RX级别（字符数）：TCR[3:0]×4，无则用FCR，p.11、p.29
    unsigned resume_level() const;     // 恢复发送的RX级别（字符数）：TCR[7:4]×4，无则用FCR，p.11、p.29
    uint8_t in_mask() const;           // 可作输入的GPIO位（调制解调器模式下为GPIO0–3），p.30–31
    void gpio_drive(uint8_t& out, uint8_t& oe) const;  // 由IODir、IOState、IOControl、MCR算出引脚驱动电平与输出使能，p.30–31
    uint8_t pin_levels() const;        // GPIO引脚实际电平：输出位取驱动值，输入位取外部电平，p.30
    uint8_t msr_status() const;        // MSR[7:4]状态（CD、RI、DSR、CTS，有效=1），回环时CTS=MCR[1]、DSR=MCR[0]，p.25–26
    uint8_t lsr_value() const;         // LSR读出值（不含清除副作用），p.25
    uint8_t iir_code() const;          // 按优先级计算IIR[5:0]（01为无中断），p.16、表21
    bool io_pending() const;           // 有GPIO输入变化中断，p.30–31
    void set_power();                  // 按睡眠状态切换功率，并先对旧功率积分，p.41
    void account();                    // 把当前功率对经过时间积分进energy_nj_
    bool bus_wait(double clocks, double hz, unsigned epoch);  // 等待clocks个时钟；期间复位则返回false
    tlm::tlm_response_status i2c_write(const unsigned char* d, unsigned n, unsigned epoch);  // 写报文的数据阶段，p.37
    tlm::tlm_response_status i2c_read(tlm::tlm_generic_payload& t, unsigned epoch);          // 读报文的数据阶段，p.38
    void i2c_transport(tlm::tlm_generic_payload& t, sc_core::sc_time& delay);   // I2C从机入口，p.33–38
    void spi_transport(tlm::tlm_generic_payload& t, sc_core::sc_time& delay);   // SPI从机入口，p.39
    void uart_rx_transport(tlm::tlm_generic_payload& t, sc_core::sc_time& delay);  // UART接收入口，p.13、p.24
    void rx_accept(uint8_t b, bool pe, bool fe, bool bi);   // 字符进入接收路径：软件流控、特殊字符、溢出、入FIFO，p.12–13、p.16、p.24
    uint8_t reg_read(unsigned a);       // 按寄存器号（A3:A0）读，含读副作用，表10、p.20–31
    void reg_write(unsigned a, uint8_t v);  // 按寄存器号写，表10、p.20–31
    void lcr_write(uint8_t v);          // 写LCR：LCR[6]上升沿置间断待发标志，p.23
    void mcr_write(uint8_t v);          // 写MCR：只有EFR[4]=1时可写位7:5、位2，p.25–26
    void ier_write(uint8_t v);          // 写IER：只有EFR[4]=1时可写位7:4，p.27
    void fcr_write(uint8_t v);          // 写FCR：FIFO使能与复位、触发级别，p.22–23
    void iodir_write(uint8_t v);        // 写IODir：清除挂起的GPIO中断，p.30
    void ioctl_write(uint8_t v);        // 写IOControl：模式位，位3软件复位，p.31
    void thr_push(uint8_t v);           // 写THR：入TX FIFO，清THR中断，p.22、p.27
    uint8_t rhr_pop();                  // 读RHR：弹出队首字符，清超时，p.22
    uint8_t iir_read();                 // 读IIR：返回IIR，清除特殊字符中断，p.27–28
    uint8_t msr_read();                 // 读MSR：返回并清除变化位，p.26
    uint8_t lsr_read();                 // 读LSR：返回并清除溢出位，p.25
    uint8_t io_read();                  // 读IOState：返回引脚状态，清除GPIO中断，p.30–31
};

#endif
