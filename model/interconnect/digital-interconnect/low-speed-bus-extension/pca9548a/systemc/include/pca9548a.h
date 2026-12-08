// PCA9548A 8通道I2C总线开关（带复位）—— 寄存器／通道级SystemC模型
//
// 依据：NXP PCA9548A Rev.5.1（2015-10-01），doc/PCA9548A.pdf。
// 上游I2C：TLM-2.0目标套接字i2c，一次b_transport = 一条完整报文（START…STOP）。
//   通用载荷：address = 7位地址；command = 读或写；data = 字节。
//   地址 = 器件地址0x70+A2:A0：写时每个数据字节被ACK，最后一个字节存入控制寄存器，STOP后通道生效；
//          读时返回控制寄存器（通道状态）。
//   地址不是器件地址：报文原样转发给控制寄存器中已使能的下游通道，见forward()。
// 下游I2C：8个TLM-2.0发起套接字ch[0..7]（sc_vector），每个连到一个下游I2C目标。
// 复位：reset_n为sc_in<bool>，低有效，清控制寄存器（即取消全部通道选择）。
// 无中断：手册全文没有中断功能（已核对），因此模型不含INT端口。
// 时间：b_transport内用wait()计算I2C字节时间和穿通延迟tPD，须在SC_THREAD中调用。
//       json中timing_enabled为false时，总线时间、穿通延迟和能耗全部为0。
// 参数：全部来自json/pca9548a.json。
#ifndef PCA9548A_H
#define PCA9548A_H

#include <cstdint>
#include <string>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

class PCA9548A : public sc_core::sc_module {
public:
    tlm_utils::simple_target_socket<PCA9548A> i2c;  // 上游I2C从机接口；一次b_transport=一条完整报文，须在SC_THREAD中调用（内部会wait）
    sc_core::sc_vector<tlm_utils::simple_initiator_socket<PCA9548A>> ch;  // 8个下游通道SCx/SDx，发起套接字；使能的通道必须连接下游I2C目标
    sc_core::sc_in<bool> reset_n;                  // RESET#，低有效；为低时清控制寄存器、取消全部通道选择，器件不应答；仿真开始时的值即上电状态

    SC_HAS_PROCESS(PCA9548A);
    PCA9548A(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);  // address=7位地址；写时数据字节为报文内容；delay参数不使用，时间由内部wait体现

    // 外部可读信息（取自json，构造时缓存，不再重复读文件）
    std::string get_name() const;  // 器件名称
    double get_version() const;    // 模型版本，未发布版本为0.x
    double get_latency() const;    // 延迟，ns；此处为tPD最大值（手册未给典型值），不含总线时间
    double get_power() const;      // 典型工作功耗，mW；此处为总线活动时的IDD
    double get_area() const;       // 封装占板面积，mm²，不是裸片面积

    // 可测性接口
    uint8_t address() const;                // 器件7位地址=0x70+A2:A0
    uint8_t ctrl() const;                   // 控制寄存器当前值，bit n=1表示通道n使能
    double energy_nj();                     // 累计能耗，nJ；timing_enabled为false时恒为0

private:
    // ---- 基本信息（json）----
    std::string name_;      // 器件名称
    double version_ = 0;    // 模型版本
    double latency_ns_ = 0; // 延迟，ns；tPD最大值
    double power_mw_ = 0;   // 典型工作功耗，mW
    double area_mm2_ = 0;   // 封装占板面积，mm²

    // ---- 功能配置与性能参数（json）----
    unsigned address_pins_ = 0;   // A2:A0引脚取值0–7；手册无内部上拉（p.6），这里构造后不再变化
    bool timing_enabled_ = true;  // false时总线时间、穿通延迟和能耗全部为0，用于只检查功能
    double i2c_hz_ = 0;           // I2C总线时钟，Hz；用于计算每字节9个SCL的时间
    double vdd_ = 0;              // 供电电压，V；与下面两个电流的测试条件一致
    double idd_ua_ = 0;           // 总线上有报文时的工作电流，uA；手册在fSCL=100kHz下测得，不随i2c_hz_变化（模型假设）
    double istb_ua_ = 0;          // 无报文时的待机电流，uA
    sc_core::sc_time t_pd_;       // 穿通延迟tPD最大值，每个被转发的报文计一次；功能运行时为0

    // ---- 器件状态 ----
    unsigned reset_generation_ = 0;
    uint8_t ctrl_ = 0;            // 控制寄存器，bit n为通道n使能；上电为0，全部通道取消选择（p.7）
    bool bus_active_ = false;     // 总线上正有报文；决定功耗取工作电流还是待机电流
    double power_now_mw_ = 0;     // 当前状态的功率，mW；状态改变时先按旧功率积分再更新
    double energy_nj_ = 0;        // 累计能耗，nJ
    sc_core::sc_time power_since_ = sc_core::SC_ZERO_TIME;  // 当前功率从何时开始，用于积分

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);  // 读json并检查valid_range，缺字段或越界抛异常
    void on_reset();                                   // SC_METHOD：RESET#为低时清控制寄存器（p.7，6.3）
    tlm::tlm_response_status device_access(tlm::tlm_command cmd, unsigned char* data, unsigned len, double hz);  // 器件地址的读写（p.6–7）
    tlm::tlm_response_status forward(tlm::tlm_generic_payload& trans, double hz);  // 转发给已使能的通道（p.6–7）
    void bus_wait(unsigned scl_cycles, double hz);  // 按i2c_hz_推进总线时间；timing_enabled为false时不推进
    void set_power();                    // 按总线是否活动重新计算当前功率
    void account();                      // 把当前功率对经过的时间积分进energy_nj_
};

#endif
