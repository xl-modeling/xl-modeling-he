// MCP23S17 16位SPI GPIO扩展器 —— 寄存器／逻辑引脚级SystemC模型
//
// 依据：Microchip MCP23017/MCP23S17 Data Sheet DS20001952C（2016），doc/MCP23017_MCP23S17.pdf（SPI型MCP23S17）。
// SPI目标侧：TLM-2.0目标套接字，一次b_transport = 一次片选有效期间的全部传输（CS低→CS高），在片选撤销时刻由总线调用。
//   通用载荷：address = 片选掩码（本器件只有一个CS，总线选中后才调用，模型不比较）；command = 写（SPI数据总是在COTI上发出）；data = MOSI字节。
//   字节约定：data[0] = 操作码 0100 A2A1A0 R/W（A2:A0与IOCON.HAEN配合决定是否应答）；data[1] = 寄存器地址（每次传输都带，设置指针）；
//            data[2]起 = 写数据，或读时的哑字节（读出的数据在miso中）。
//   扩展SpiExtension给出SPI模式（只支持0,0与1,1）、位序（只支持MSB先发）和SCK频率；目标把读出的字节写入扩展的miso。
//   响应：操作码不符、模式或位序不支持、或RESET为低 → TLM_ADDRESS_ERROR_RESPONSE（不应答，miso留空，总线按全1处理）；否则 TLM_OK_RESPONSE。
// GPIO与中断：sc_in/sc_out引脚，与MCP23017相同。
// 时间：b_transport内用wait()计算SPI字节时间（每字节8个SCK），因此须在SC_THREAD中调用。
//       json中timing_enabled为false时，传输时间、器件延迟和能耗全部为0。
// 参数：全部来自json/mcp23s17.json。
#ifndef MCP23S17_H
#define MCP23S17_H

#include <cstdint>
#include <string>
#include <vector>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_target_socket.h>

class MCP23S17 : public sc_core::sc_module {
public:
    // SPI传输的附加信息（与sc18is606::SpiExtension同一约定）；目标从这里读取模式、位序、SCK，并把读出字节写回miso
    struct SpiExtension : tlm::tlm_extension<SpiExtension> {
        unsigned mode = 0;          // SPI模式，CPOL:CPHA编码0–3；本器件只接受0（0,0）与3（1,1）
        bool lsb_first = false;     // true=先发最低位；本器件只支持MSB先发，为true时不应答
        double sclk_hz = 0;         // 本次传输的SCK频率，Hz；每字节按8个SCK计时
        std::vector<uint8_t> miso;  // 目标填写：与data等长；操作码与地址字节位置为0xFF（不驱动）；未应答时留空，总线按全1处理

        tlm::tlm_extension_base* clone() const override { return new SpiExtension(*this); }
        void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const SpiExtension&>(e); }
    };

    tlm_utils::simple_target_socket<MCP23S17> spi;  // SPI从机接口；一次b_transport=一次片选期间的传输，须在SC_THREAD中调用（内部会wait）
    sc_core::sc_in<sc_dt::sc_uint<16>> io_in;       // 引脚外部电平，bit0–7=GPA0–7，bit8–15=GPB0–7；输入位取此值，输出位不取（见port_value）
    sc_core::sc_out<sc_dt::sc_uint<16>> io_out;     // 器件驱动的电平，只有io_oe对应位为1的位有效，输入位为0
    sc_core::sc_out<sc_dt::sc_uint<16>> io_oe;      // 输出使能，1=推挽输出，0=高阻输入；等于IODIR寄存器取反
    sc_core::sc_out<bool> int_a;                    // INTA（PORTA中断）逻辑电平；有效电平由IOCON.INTPOL决定，ODR=1时为开漏低有效，见drive_int
    sc_core::sc_out<bool> int_b;                    // INTB（PORTB中断）；IOCON.MIRROR=1时与INTA电平相同
    sc_core::sc_in<bool> reset_n;                   // 外部复位，低有效；为低时寄存器取复位值、引脚高阻、不应答

    SC_HAS_PROCESS(MCP23S17);
    MCP23S17(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);  // 一次片选传输；delay不使用，时间由wait体现

    // 外部可读信息（取自json，构造时缓存，在.cpp中实现）
    std::string get_name() const;  // 器件名称
    double get_version() const;    // 模型版本，未发布版本为0.x
    double get_latency() const;    // 延迟，ns；此处为TGPOV最大值（手册只给最大值），不含SPI传输时间
    double get_power() const;      // 功耗，mW；VDD×IDD最大值，传输期间
    double get_area() const;       // 封装占板面积，mm²，不是裸片面积

    // 可测性接口
    uint8_t address() const;       // 器件7位地址 = 0x20 + 有效A2:A0（HAEN=1时为引脚值，HAEN=0时为0）；操作码 = 0x40 | 地址<<1 | R/W
    uint8_t reg(unsigned a) const; // 按当前IOCON.BANK解码地址a后读出的值；无副作用，不清中断；无效地址返回0
    unsigned pointer() const;      // 命令指针（寄存器地址），每次传输结束时的位置
    double energy_nj();            // 累计能耗，nJ；timing_enabled为false时恒为0

private:
    // 寄存器种类，顺序与BANK=0时的成对地址一一对应（表3-5，p.17–18）
    enum Reg { kIODIR, kIPOL, kGPINTEN, kDEFVAL, kINTCON, kIOCON, kGPPU, kINTF, kINTCAP, kGPIO, kOLAT, kNone };
    struct Slot {  // 地址解码结果：寄存器种类与端口（0=A组，1=B组）；IOCON两组共用一个
        Reg kind;      // 寄存器种类，kNone为无效地址
        unsigned port; // 0=PORTA，1=PORTB
    };
    struct Port {                 // 一组8位端口（PORTA或PORTB）的寄存器与内部状态
        uint8_t iodir = 0xFF;     // IODIR：1=输入，0=输出；复位为全输入（寄存器3-1，p.18）
        uint8_t ipol = 0;         // IPOL：输入位极性反转，只影响GPIO读出值，不影响中断比较（寄存器3-2，p.18）
        uint8_t gpinten = 0;      // GPINTEN：1=该引脚允许中断（寄存器3-3，p.19）
        uint8_t defval = 0;       // DEFVAL：与引脚比较的基准电平，INTCON=1时使用（寄存器3-4，p.19）
        uint8_t intcon = 0;       // INTCON：1=与DEFVAL比较，0=与上一次引脚电平比较（寄存器3-5，p.20）
        uint8_t gppu = 0;         // GPPU：1=输入引脚接100 kΩ上拉；只影响功耗，不改变外部电平（寄存器3-7，p.22）
        uint8_t olat = 0;         // OLAT：输出锁存，GPIO写入即写这里（寄存器3-11，p.24）
        uint8_t pending = 0;      // 引脚变化中断标志，已锁存；读GPIO或INTCAP清除，DEFVAL比较型不在此锁存（p.25）
        uint8_t intcap = 0;       // INTCAP：中断出现时捕获的引脚电平，读INTCAP或GPIO前保持不变（寄存器3-9，p.23）
        bool active = false;      // 上次刷新时本组是否有中断，用于判断中断是否刚出现以便捕获INTCAP
    };

    // ---- 基本信息（json）----
    std::string name_;            // 器件名称
    double version_ = 0;          // 模型版本
    double latency_ns_ = 0;       // 延迟，ns；TGPOV最大值
    double power_mw_ = 0;         // 功耗，mW；VDD×IDD最大值
    double area_mm2_ = 0;         // 封装占板面积，mm²（QFN28 6×6 mm）

    // ---- 功能配置与性能参数（json）----
    unsigned address_pins_ = 0;   // A2:A0取值0–7；仅在IOCON.HAEN=1时参与地址匹配，构造后不变
    bool timing_enabled_ = true;  // false时传输时间、器件延迟和能耗全部为0，用于只检查功能
    double spi_max_hz_ = 0;       // FCLK最大值，Hz；参考值，模型不读取，SCK以SpiExtension::sclk_hz为准
    double vdd_ = 0;              // 供电电压，V；与下面三个电流的测试条件一致
    double idd_active_ua_ = 0;    // 传输期间（CS低）的工作电流，uA；D004只给最大值（SCK=1 MHz），不随sclk_hz变化（模型假设）
    double istb_ua_ = 0;          // 待机电流，uA；D005最大值，CS高时使用
    double ipu_ua_ = 0;           // 每个被拉低且GPPU上拉的输入引脚耗电，uA；D070典型值，VDD=5 V
    sc_core::sc_time t_out_;      // TGPOV最大值：数据字节最后一位（LSb）到输出引脚有效的时间，作为固定延迟；功能运行时为0
    sc_core::sc_time t_int_;      // TGPINT/TINTD最大值：引脚变化到INT有效或撤销的时间，作为固定延迟；功能运行时为0

    // ---- 器件状态 ----
    Port port_[2];                // PORTA（[0]）与PORTB（[1]）两组寄存器与状态
    uint8_t iocon_ = 0;           // IOCON：BANK、MIRROR、SEQOP、DISSLW、HAEN、ODR、INTPOL；bit0恒为0（寄存器3-6，p.21）
    uint8_t pointer_ = 0;         // 命令指针，每次传输的地址字节设置；上电和复位后为00h（手册未规定，模型假设）
    unsigned ext_prev_ = 0;       // 上次采样的外部引脚电平，用于判断引脚变化
    bool bus_active_ = false;     // 片选有效、传输进行中；决定功耗取工作电流还是待机电流
    bool cs_toggle_pending_ = true;  // 上电后尚未收到模式1,1的传输；此时第一个模式3传输只视为CS翻转（图1-5注1，p.8）
    sc_core::sc_event pins_ev_;   // 触发drive_pins：输出锁存或方向寄存器改变后，延迟t_out_通知
    sc_core::sc_event int_ev_;    // 触发drive_int：中断状态可能改变后，延迟t_int_通知
    double power_now_mw_ = 0;     // 当前状态的功率，mW；状态改变时先按旧功率积分再更新
    double energy_nj_ = 0;        // 累计能耗，nJ
    sc_core::sc_time power_since_ = sc_core::SC_ZERO_TIME;  // 当前功率从何时开始，用于积分

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);  // 读json并检查valid_range，缺字段或越界抛异常
    Slot decode(unsigned a) const;                     // 按IOCON.BANK把地址映射到寄存器与端口（表3-4、表3-5，p.17）
    uint8_t read_slot(Slot s) const;                   // 读寄存器值，不清中断
    void write_slot(Slot s, uint8_t v);                // 写寄存器；只读寄存器和无效地址写入被忽略（p.17）
    uint8_t read_at_pointer();                         // 读指针处的寄存器；GPIO/INTCAP读出后清除本组中断，然后推进指针（p.13、p.25）
    void write_at_pointer(uint8_t v);                  // 写指针处的寄存器，然后推进指针（p.13）
    void advance_pointer();                            // 按SEQOP与BANK推进指针：顺序、字节模式翻转、字节模式保持（p.13、p.20）
    uint8_t raw_in(unsigned p) const;                  // 本组输入引脚的外部电平
    uint8_t port_value(unsigned p, bool polarity) const;  // 本组引脚值：输入位取外部（polarity时再异或IPOL），输出位取OLAT
    uint8_t intf(unsigned p) const;                    // INTF：本组中断标志 = 已使能且锁存的引脚变化 | 与DEFVAL不符的已使能引脚（p.22、p.25）
    void clear_pending(unsigned p);                    // 读GPIO或INTCAP后清除本组锁存的引脚变化标志（p.25）
    void refresh_interrupts();                         // 重算两组中断，中断刚出现时捕获INTCAP，并安排drive_int（p.25）
    bool opcode_selects(uint8_t op) const;             // 操作码高4位0100，A2:A0与HAEN配合匹配（图3-5、图3-7，p.15–16；HAEN，p.20–21）
    bool spi_frame(const unsigned char* data, unsigned len, SpiExtension& ext);  // 一次片选传输：操作码、地址、数据字节（p.15–16）
    void spi_wait(unsigned sck_cycles, double hz);     // 按SCK推进时间：每个SCK为1/hz；timing_enabled为false时不推进（表1-4，p.8）
    void power_on();                                   // 仿真开始：采样引脚电平、驱动引脚与中断初值（上电复位，p.12）
    void on_reset();                                   // SC_METHOD：reset_n变化时，低电平期间寄存器取复位值，引脚与中断立即撤销（表1-2，p.5）
    void on_inputs();                                  // SC_METHOD：io_in变化时锁存已使能输入的引脚变化，重算中断与功耗（p.25）
    void drive_pins();                                 // SC_METHOD：把OLAT与IODIR写到io_out/io_oe（p.17、p.24）
    void drive_int();                                  // SC_METHOD：按INTF、MIRROR、ODR、INTPOL写int_a/int_b（p.21、p.24）
    void set_power();                                  // 按传输是否进行和被拉低并上拉的输入数重算当前功率（p.4）
    void account();                                    // 把当前功率对经过的时间积分进energy_nj_
};

#endif
