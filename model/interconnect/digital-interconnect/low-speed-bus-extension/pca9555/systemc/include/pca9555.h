// PCA9555 16位I2C GPIO扩展器 —— 寄存器／逻辑引脚级SystemC模型
//
// 依据：NXP PCA9555 Rev.10（2017-11-08），doc/PCA9555.pdf。
// I2C总线：TLM-2.0目标套接字，一次b_transport = 一条完整报文（START…STOP）。
//   通用载荷：address = 7位器件地址；command = 读或写；data = 字节。
//   写：data[0]为命令字节（寄存器指针），其后为数据字节；读：data为返回字节。
//   响应：地址不匹配 → TLM_ADDRESS_ERROR_RESPONSE（器件不应答）；否则 TLM_OK_RESPONSE。
// GPIO与中断：sc_signal引脚。io_in为引脚外部电平，io_out/io_oe为器件驱动。
// 时间：本模型在b_transport内用wait()计算I2C总线时间，因此须在SC_THREAD中调用。
//       json中timing_enabled为false时，总线时间、器件延迟和能耗全部为0。
// 参数：全部来自json/pca9555.json。
#ifndef PCA9555_H
#define PCA9555_H

#include <cstdint>
#include <string>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_target_socket.h>

class PCA9555 : public sc_core::sc_module {
public:
    tlm_utils::simple_target_socket<PCA9555> i2c;  // I2C从机接口；一次b_transport=一条完整报文，须在SC_THREAD中调用（内部会wait）
    sc_core::sc_in<sc_dt::sc_uint<16>> io_in;      // 引脚外部电平输入，bit0–7=IO0_0..7，bit8–15=IO1_0..7；未驱动的引脚应由外部给1（内部弱上拉）
    sc_core::sc_out<sc_dt::sc_uint<16>> io_out;    // 器件驱动的电平；只有io_oe对应位为1的位有效，其余位无意义
    sc_core::sc_out<sc_dt::sc_uint<16>> io_oe;     // 输出使能，1=该引脚为推挽输出，0=高阻输入；等于方向寄存器取反
    sc_core::sc_out<bool> int_n;                   // 中断输出，低有效；开漏，这里直接给逻辑电平

    SC_HAS_PROCESS(PCA9555);
    PCA9555(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);  // address=7位器件地址；写时data[0]为命令字节；delay参数不使用，时间由内部wait体现

    // 外部可读信息（取自json，构造时缓存，不再重复读文件）
    std::string get_name() const;  // 器件名称
    double get_version() const;    // 模型版本，未发布版本为0.x
    double get_latency() const;    // 延迟，ns；此处为tv(Q)最大值（手册未给典型值），不含总线时间
    double get_power() const;      // 典型工作功耗，mW；此处为总线活动时
    double get_area() const;       // 封装占板面积，mm²，不是裸片面积

    // 可测性接口
    uint8_t address() const { return uint8_t(0x20 | address_pins_); }  // 器件7位地址=0x20+A2:A0
    uint8_t reg(unsigned r) const { return r < 2 ? input_reg(r) : regs_[r & 7]; }  // 按寄存器号读当前值；0/1为实时引脚值，不触发中断清除
    double energy_nj();  // 累计能耗，nJ；timing_enabled为false时恒为0

private:
    // ---- 基本信息（json）----
    std::string name_;      // 器件名称
    double version_ = 0;    // 模型版本
    double latency_ns_ = 0; // 延迟，ns；tv(Q)最大值
    double power_mw_ = 0;   // 典型工作功耗，mW
    double area_mm2_ = 0;   // 封装占板面积，mm²

    // ---- 功能配置与性能参数（json）----
    unsigned address_pins_ = 0;   // A2:A0引脚取值0–7；真实器件在复位时锁存，这里构造后不再变化
    bool timing_enabled_ = true;  // false时总线时间、器件延迟和能耗全部为0，用于只检查功能
    double i2c_hz_ = 0;           // I2C总线时钟，Hz；用于计算每字节9个SCL的传输时间
    double vdd_ = 0;              // 供电电压，V；与下面三个电流的测试条件一致
    double idd_active_ua_ = 0;    // 总线上有报文时的工作电流，uA；手册在fSCL=100kHz下测得，不随i2c_hz_变化（模型假设）
    double istb_high_ua_ = 0;     // 空闲且输入全为高时的待机电流，uA
    double istb_low_ua_ = 0;      // 空闲且输入全为低时的待机电流，uA；输入拉低越多越接近此值（按拉低个数线性插值，依据Fig 21）
    sc_core::sc_time t_out_;      // tv(Q)最大值：数据字节ACK后到输出引脚有效的时间；功能运行时为0
    sc_core::sc_time t_int_;      // tv(INT_N)/trst(INT_N)最大值：引脚变化到中断引脚响应的时间，作为固定延迟；功能运行时为0

    // ---- 器件状态 ----
    uint8_t regs_[8] = {0, 0, 0xFF, 0xFF, 0x00, 0x00, 0xFF, 0xFF};  // 寄存器0–7；0/1输入寄存器不存值（实时取引脚），2/3输出锁存，4/5极性反转，6/7方向；这里是复位值
    uint8_t pointer_ = 0;         // 命令字节指针，决定后续读写哪个寄存器；每访问一字节在同一寄存器对内交替，STOP后保持
    uint8_t int_ref_[2] = {0xFF, 0xFF};  // 两组各自的中断基准值，即上次读该组输入寄存器时的引脚值；两组独立，读一组不清另一组
    bool bus_active_ = false;     // 总线上正有报文（含地址不符的报文）；决定功耗取工作电流还是待机电流
    sc_core::sc_event pins_ev_;   // 触发drive_pins：输出锁存或方向寄存器改变后，延迟t_out_通知
    sc_core::sc_event int_ev_;    // 触发drive_int：输入或寄存器变化后，延迟t_int_通知
    double power_now_mw_ = 0;     // 当前状态的功率，mW；状态改变时先按旧功率积分再更新
    double energy_nj_ = 0;        // 累计能耗，nJ
    sc_core::sc_time power_since_ = sc_core::SC_ZERO_TIME;  // 当前功率从何时开始，用于积分

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);  // 读json并检查valid_range，缺字段或越界抛异常
    tlm::tlm_response_status do_write(const unsigned char* data, unsigned len, double hz);  // 处理写报文：首字节设指针，其后写寄存器；每字节在其ACK时刻生效
    tlm::tlm_response_status do_read(unsigned char* data, unsigned len, double hz);         // 处理读报文：从指针处连续读；读输入寄存器时更新该组中断基准
    uint8_t pin_levels(unsigned bank) const;  // 一组8个引脚的实际电平：输入位取外部电平，输出位取输出锁存；bank=0/1
    uint8_t input_reg(unsigned bank) const { return uint8_t(pin_levels(bank) ^ regs_[4 + bank]); }  // 输入寄存器值=引脚电平异或极性反转
    void write_reg(unsigned r, uint8_t v);    // 写寄存器；0/1只读被忽略；输出或方向变化延迟t_out_后体现在引脚
    bool address_phase(uint8_t addr7, double hz);        // 地址字节阶段：计9个SCL，匹配返回true；不匹配返回false且报文立即结束（不应答）
    void end_access();                        // 报文结束（STOP），功耗回到待机
    void bus_wait(unsigned scl_cycles, double hz);       // 按i2c_hz_推进总线时间；timing_enabled为false时不推进
    void power_on();                          // 上电：中断基准取当前引脚值（避免上电即误报中断），并通知一次引脚与中断更新
    void drive_pins();                        // SC_METHOD：把输出锁存与方向寄存器写到io_out/io_oe
    void drive_int();                         // SC_METHOD：输入位与基准不同则int_n拉低；输出位不触发中断
    void on_inputs();                         // SC_METHOD：io_in变化时重新判断中断并更新功耗
    void set_power();                         // 按总线是否活动和被拉低的输入数重新计算当前功率
    void account();                           // 把当前功率对经过的时间积分进energy_nj_
};

#endif
