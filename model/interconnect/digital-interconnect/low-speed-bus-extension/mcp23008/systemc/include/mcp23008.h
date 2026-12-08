// MCP23008 8位I2C GPIO扩展器 —— 寄存器／逻辑引脚级SystemC模型
//
// 依据：Microchip MCP23008/MCP23S08 Data Sheet DS20001919G（2022），doc/MCP23008_MCP23S08.pdf。
// 只做I2C型MCP23008；SPI型MCP23S08（含HAEN硬件地址使能的功能）不在范围内。
// I2C总线：TLM-2.0目标套接字，一次b_transport = 一条完整报文（START…STOP）。
//   通用载荷：address = 7位器件地址（0100 A2A1A0，即0x20+A2:A0）；command = 读或写；data = 字节。
//   写：data[0]为寄存器地址（命令指针），其后为数据字节；读：data为从指针处连续读出的字节。
//   响应：地址不符或RESET为低 → TLM_ADDRESS_ERROR_RESPONSE（不应答）；否则 TLM_OK_RESPONSE。
// GPIO与中断：sc_in/sc_out引脚。io_in为外部电平，io_out/io_oe为器件驱动，int_out为唯一的中断输出。
// 时间：b_transport内用wait()计算I2C总线时间，因此须在SC_THREAD中调用。
//       json中timing_enabled为false时，总线时间、器件延迟和能耗全部为0。
// 参数：全部来自json/mcp23008.json。
#ifndef MCP23008_H
#define MCP23008_H

#include <cstdint>
#include <string>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_target_socket.h>

class MCP23008 : public sc_core::sc_module {
public:
    tlm_utils::simple_target_socket<MCP23008> i2c;  // I2C从机接口；一次b_transport=一条完整报文，须在SC_THREAD中调用（内部会wait）
    sc_core::sc_in<sc_dt::sc_uint<8>> io_in;        // 引脚外部电平，bit0–7=GP0–7；输入位取此值，输出位不取（见port_value）
    sc_core::sc_out<sc_dt::sc_uint<8>> io_out;      // 器件驱动的电平，只有io_oe对应位为1的位有效，输入位为0
    sc_core::sc_out<sc_dt::sc_uint<8>> io_oe;       // 输出使能，1=推挽输出，0=高阻输入；等于IODIR寄存器取反
    sc_core::sc_out<bool> int_out;                  // INT（唯一的中断输出）逻辑电平；有效电平由IOCON.INTPOL决定，ODR=1时为开漏低有效，见drive_int
    sc_core::sc_in<bool> reset_n;                   // 外部复位，低有效；为低时寄存器取复位值、引脚高阻、不应答

    SC_HAS_PROCESS(MCP23008);
    MCP23008(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);  // address=7位器件地址；写时data[0]为寄存器地址；delay不使用，时间由wait体现

    // 外部可读信息（取自json，构造时缓存，在.cpp中实现）
    std::string get_name() const;  // 器件名称
    double get_version() const;    // 模型版本，未发布版本为0.x
    double get_latency() const;    // 延迟，ns；此处为TGPOV最大值（手册只给最大值），不含I2C总线时间
    double get_power() const;      // 功耗，mW；VDD×IDD最大值，总线活动时
    double get_area() const;       // 封装占板面积，mm²，不是裸片面积

    // 可测性接口
    uint8_t address() const;       // 器件7位地址 = 0x20 + A2:A0
    uint8_t reg(unsigned a) const; // 读出地址a（00h–0Ah）寄存器的值；无副作用，不清中断；无效地址返回0
    unsigned pointer() const;      // 命令指针（寄存器地址）
    double energy_nj();            // 累计能耗，nJ；timing_enabled为false时恒为0

private:
    // 寄存器地址（表1-2、表1-3，p.5、p.8）
    enum Reg { kIODIR, kIPOL, kGPINTEN, kDEFVAL, kINTCON, kIOCON, kGPPU, kINTF, kINTCAP, kGPIO, kOLAT, kNone };

    // ---- 基本信息（json）----
    std::string name_;            // 器件名称
    double version_ = 0;          // 模型版本
    double latency_ns_ = 0;       // 延迟，ns；TGPOV最大值
    double power_mw_ = 0;         // 功耗，mW；VDD×IDD最大值
    double area_mm2_ = 0;         // 封装占板面积，mm²

    // ---- 功能配置与性能参数（json）----
    unsigned address_pins_ = 0;   // A2:A0取值0–7；构造后不变（引脚必须外部接电平，p.6）
    bool gp7_output_only_ = true; // 手册称MCP23008的GP7只能作输出（p.1、p.4、p.9）；true时GP7无输入通路：读GPIO.7为OLAT.7，不产生中断
    bool timing_enabled_ = true;  // false时总线时间、器件延迟和能耗全部为0，用于只检查功能
    double i2c_hz_ = 0;           // I2C总线时钟，Hz；每字节按9个SCL计时（8位数据+ACK）
    double vdd_ = 0;              // 供电电压，V；与下面三个电流的测试条件一致
    double idd_active_ua_ = 0;    // 总线有报文时的工作电流，uA；手册D004只给最大值（SCL=1 MHz），不随i2c_hz_变化（模型假设）
    double istb_ua_ = 0;          // 待机电流，uA；D005最大值，空闲时使用
    double ipu_ua_ = 0;           // 每个被拉低且GPPU上拉的输入引脚耗电，uA；D070典型值，VDD=5 V
    sc_core::sc_time t_out_;      // TGPOV最大值：数据字节ACK后到输出引脚有效的时间，作为固定延迟；功能运行时为0
    sc_core::sc_time t_int_;      // TGPINT/TINTD最大值：引脚变化到INT有效或撤销的时间，作为固定延迟；功能运行时为0

    // ---- 器件状态（单个8位端口）----
    uint8_t iodir_ = 0xFF;        // IODIR：1=输入，0=输出；复位为全输入（表1-3，p.8）
    uint8_t ipol_ = 0;            // IPOL：输入位极性反转，只影响GPIO读出值，不影响中断比较（p.10，假设见说明）
    uint8_t gpinten_ = 0;         // GPINTEN：1=该引脚允许中断（p.11）
    uint8_t defval_ = 0;          // DEFVAL：与引脚比较的基准电平，INTCON=1时使用（p.12）
    uint8_t intcon_ = 0;          // INTCON：1=与DEFVAL比较，0=与上一次引脚电平比较（引脚变化）（p.13）
    uint8_t iocon_ = 0;           // IOCON：SEQOP(5)、DISSLW(4)、HAEN(3，MCP23008不用，只存)、ODR(2)、INTPOL(1)；其余位读0（p.14）
    uint8_t gppu_ = 0;            // GPPU：1=输入引脚接100 kΩ上拉；只影响功耗，不改变外部电平（p.15）
    uint8_t olat_ = 0;            // OLAT：输出锁存，GPIO写入即写这里（p.19）
    uint8_t pending_ = 0;         // 引脚变化中断标志，已锁存；读GPIO或INTCAP清除，DEFVAL比较型不在此锁存（p.20）
    uint8_t intcap_ = 0;          // INTCAP：中断出现时捕获的引脚电平，读INTCAP或GPIO前保持不变（p.17、p.20）
    bool active_ = false;         // 上次刷新时是否有中断，用于判断中断是否刚出现以便捕获INTCAP
    uint8_t pointer_ = 0;         // 命令指针，决定读写哪个寄存器；上电和复位后为00h（手册未规定，模型假设）
    unsigned ext_prev_ = 0;       // 上次采样的外部引脚电平，用于判断引脚变化
    bool bus_active_ = false;     // 总线上正有报文（含地址不符的报文）；决定功耗取工作电流还是待机电流
    sc_core::sc_event pins_ev_;   // 触发drive_pins：输出锁存或方向寄存器改变后，延迟t_out_通知
    sc_core::sc_event int_ev_;    // 触发drive_int：中断状态可能改变后，延迟t_int_通知
    double power_now_mw_ = 0;     // 当前状态的功率，mW；状态改变时先按旧功率积分再更新
    double energy_nj_ = 0;        // 累计能耗，nJ
    sc_core::sc_time power_since_ = sc_core::SC_ZERO_TIME;  // 当前功率从何时开始，用于积分

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);  // 读json并检查valid_range，缺字段或越界抛异常
    uint8_t read_slot(unsigned a) const;               // 读地址a的寄存器值，不清中断；无效地址为0（p.8）
    void write_slot(unsigned a, uint8_t v);            // 写寄存器；只读寄存器和无效地址写入被忽略（p.8）
    uint8_t read_at_pointer();                         // 读指针处的寄存器；GPIO/INTCAP读出后清除中断，然后推进指针（p.5、p.20）
    void write_at_pointer(uint8_t v);                  // 写指针处的寄存器，然后推进指针（p.5）
    void advance_pointer();                            // 按SEQOP推进指针：顺序模式加1并在0Ah后回00h，字节模式保持（p.5、p.7）
    uint8_t in_mask() const;                           // 有输入通路的引脚：全部引脚，gp7_output_only_时去掉bit7
    uint8_t raw_in() const;                            // 引脚的外部电平（无输入通路的位为0）
    uint8_t port_value(bool polarity) const;           // 引脚值：输入位取外部（polarity时再异或IPOL），输出位取OLAT
    uint8_t intf() const;                              // INTF：中断标志 = 已使能且锁存的引脚变化 | 与DEFVAL不符的已使能引脚（p.16、p.20）
    void clear_pending();                              // 读GPIO或INTCAP后清除锁存的引脚变化标志（p.20）
    void refresh_interrupts();                         // 重算中断，中断刚出现时捕获INTCAP，并安排drive_int（p.20）
    tlm::tlm_response_status do_write(const unsigned char* data, unsigned len, double hz);  // 处理写报文：首字节设指针，其后写寄存器；每字节在其ACK时刻生效（p.5）
    tlm::tlm_response_status do_read(unsigned char* data, unsigned len, double hz);         // 处理读报文：从指针处连续读（p.5）
    bool address_phase(uint8_t addr7, double hz);                 // 地址字节：计9个SCL；地址不符或复位中返回false（不应答，p.7）
    void end_access();                                 // 报文结束（STOP），功耗回到待机
    void bus_wait(unsigned scl_cycles, double hz);                // 按i2c_hz_推进总线时间；timing_enabled为false时不推进
    void power_on();                                   // 仿真开始：采样引脚电平、驱动引脚与中断初值（上电复位，p.5）
    void on_reset();                                   // SC_METHOD：reset_n变化时，低电平期间寄存器取复位值，引脚与中断立即撤销
    void on_inputs();                                  // SC_METHOD：io_in变化时锁存已使能输入的引脚变化，重算中断与功耗（p.20）
    void drive_pins();                                 // SC_METHOD：把OLAT与IODIR写到io_out/io_oe（p.9、p.19）
    void drive_int();                                  // SC_METHOD：按INTF、ODR、INTPOL写int_out（p.14、p.20）
    void set_power();                                  // 按总线是否活动和被拉低并上拉的输入数重算当前功率（p.22）
    void account();                                    // 把当前功率对经过的时间积分进energy_nj_
};

#endif
