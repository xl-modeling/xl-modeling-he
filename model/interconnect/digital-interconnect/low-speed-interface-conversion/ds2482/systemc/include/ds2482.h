// DS2482-100 单通道I2C→1-Wire主控桥 —— 事务级SystemC模型
//
// 依据：Analog Devices (Maxim) DS2482-100 Rev 11（2024-08），doc/DS2482-100.pdf；页码为PDF页脚“Analog Devices | n”。
// 结构：I2C从机接口 → 命令解释与寄存器（状态、读数据、配置）→ 一个1-Wire主控引擎；1-Wire线用发起套接字表示。
// I2C总线：TLM-2.0目标套接字，一次b_transport = 一条I2C报文（START…STOP，或Sr分隔的一段）。
//   通用载荷：address = 7位器件地址（0011 0 AD1 AD0，即0x18+AD1:AD0）；command = 读或写；data = 字节。
//   写：data[0]为命令码，需要参数的命令后跟一个参数字节；多出的字节器件不应答。无参数字节的报文只收命令码，不执行（有参数的命令）。
//   读：从读指针所指寄存器连续读出len字节，每字节重新取值（可用来轮询1WB）；读指针不因读而改变。
//   响应：地址字节未应答 → TLM_ADDRESS_ERROR_RESPONSE；命令码或参数字节未应答（无效命令码、忙时的命令、
//         无效指针码、配置字节高低半字节不互补、多余字节）→ TLM_GENERIC_ERROR_RESPONSE，该字节之前的字节已生效；
//         其余 → TLM_OK_RESPONSE。Sr与STOP+START对本器件没有区别，所以写后接读就是两次b_transport。
// 1-Wire侧：TLM-2.0发起套接字ow，一次b_transport = 一个时隙（或一次复位、一次线电平采样），
//   由引擎在该时隙的采样点调用（复位在tRSTL结束时调用）。扩展DS2482::OwExtension给出操作、位值、速度、低电平时间、
//   是否接强上拉，目标把结果写回扩展（presence、shorted、level）。写0、写1、读共用同一种时隙：
//   主控写1即释放线，同时就是读时隙（手册p.11“write-one time slot also functions as a read-data time slot”）。
//   多个1-Wire从机共用一根线时，由总线一侧把各自的拉低按线与合成后写回扩展。
// 控制引脚：pctlz（外接P-MOSFET的控制，低有效）用sc_out表示，强上拉有效期间输出低电平（p.5、p.7）。
// 时间：I2C和1-Wire两侧的时间都在本模型内用wait()推进，因此b_transport须在SC_THREAD中调用；
//       json中timing_enabled为false时，器件延迟、总线时间和能耗全部为0，1-Wire命令在命令字节内同步完成。
// 参数：全部来自json/ds2482.json。
#ifndef DS2482_H
#define DS2482_H

#include <cstdint>
#include <functional>
#include <string>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

class DS2482 : public sc_core::sc_module {
public:
    // 1-Wire线上的一次操作；本器件填写“主控”一栏，1-Wire目标（从机或总线）填写“目标”一栏
    struct OwExtension : tlm::tlm_extension<OwExtension> {
        enum Op { kReset, kSlot, kSample };  // 复位/存在检测周期（p.11 Fig 4）、一个时隙（p.12 Fig 5、6）、只采样线电平（LL位，p.8）
        Op op = kSlot;                   // 主控：操作类型
        bool bit = true;                 // 主控：kSlot时主控驱动的位；0=写0时隙（拉低tW0L），1=写1/读时隙（拉低tW1L后释放）
        bool overdrive = false;          // 主控：本次使用overdrive时序（1WS=1）
        sc_core::sc_time low_time;       // 主控：本次主控拉低的时间，kReset为tRSTL，kSlot为tW0L或tW1L；功能运行时为0
        bool strong_pullup = false;      // 主控：本时隙之后线被强上拉保持为高，直到下一条产生1-Wire通信的命令（p.7）
        bool presence = false;           // 目标：kReset时，tMSP处有从机拉低（存在脉冲）
        bool shorted = false;            // 目标：kReset时，tSI处线上仍为低（短路，或DS1994/DS2404的中断，p.8）
        bool level = true;               // 目标：kSlot时从机在tMSR处留给线的电平，有任一从机拉低则为0；kSample时为线当前电平

        tlm::tlm_extension_base* clone() const override { return new OwExtension(*this); }
        void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const OwExtension&>(e); }
    };

    tlm_utils::simple_target_socket<DS2482> i2c;     // I2C从机接口；一次b_transport=一条报文，须在SC_THREAD中调用（内部会wait）
    tlm_utils::simple_initiator_socket<DS2482> ow;   // 1-Wire接口（IO引脚）；一次b_transport=一个时隙、一次复位或一次采样，由引擎在SC线程中调用
    sc_core::sc_out<bool> pctlz;                     // PCTLZ引脚，低有效；强上拉有效期间为0，其余为1（p.5、p.7）

    SC_HAS_PROCESS(DS2482);
    DS2482(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);  // I2C侧入口；delay不使用，时间由内部wait体现

    // 外部可读信息（取自json，构造时缓存，在.cpp中实现）
    std::string get_name() const;  // 器件名称
    double get_version() const;    // 模型版本，未发布版本为0.x
    double get_latency() const;    // 典型延迟，ns；此处为1-Wire Single Bit命令时长tSLOT(typ)+262.5 ns，不含I2C时间
    double get_power() const;      // 典型工作功耗，mW；VCC×ICC
    double get_area() const;       // 封装占板面积，mm²，不是裸片面积

    // 可测性接口（无副作用）
    uint8_t address() const;        // 器件7位地址 = 0x18 + AD1:AD0
    uint8_t pointer() const;        // 读指针码：F0h状态、E1h读数据、C3h配置
    uint8_t status() const;         // 状态寄存器当前值；LL为最近一次读状态时采样的线电平
    uint8_t config() const;         // 配置寄存器读出值（高半字节恒为0）
    uint8_t read_data() const;      // 读数据寄存器
    bool busy() const;              // 1WB：1-Wire命令执行中
    bool strong_pullup() const;     // 强上拉正在导通（PCTLZ为低）
    double energy_nj();             // 累计能耗，nJ；timing_enabled为false时恒为0

private:
    // 1-Wire时序一组（标准或overdrive），取自json的典型值（表“1-Wire TIMING”，p.2–3）
    struct Timing {
        sc_core::sc_time w1l;    // tW1L：写1/读时隙主控拉低时间
        sc_core::sc_time msr;    // tMSR：读采样点（从时隙起点算）
        sc_core::sc_time slot;   // tSLOT：时隙总长
        sc_core::sc_time w0l;    // tW0L：写0时隙拉低时间
        sc_core::sc_time rstl;   // tRSTL：复位低电平时间
        sc_core::sc_time msp;    // tMSP：存在脉冲采样点（从复位释放起算）
        sc_core::sc_time si;     // tSI：短路检测采样点（从复位释放起算）
        sc_core::sc_time rsth;   // tRSTH：复位高电平时间
    };
    // 一条待执行的1-Wire命令，由b_transport在命令的起始时刻交给引擎
    struct Op {
        enum Kind { kReset, kSingle, kWrite, kRead, kTriplet } kind = kReset;  // 命令种类
        uint8_t arg = 0;       // 参数字节（单比特的bit byte、写字节的数据、三连的direction byte）
        bool spu = false;      // 本命令生效时SPU位为1（只对复位、单比特、写字节有意义，p.7）
        bool od = false;       // 本命令生效时1WS位为1
    };

    // ---- 基本信息（json）----
    std::string name_;            // 器件名称
    double version_ = 0;          // 模型版本
    double latency_ns_ = 0;       // 典型延迟，ns
    double power_mw_ = 0;         // 典型工作功耗，mW
    double area_mm2_ = 0;         // 封装占板面积，mm²

    // ---- 功能配置与性能参数（json）----
    unsigned address_pins_ = 0;   // AD1:AD0取值0–3；引脚外部接VCC或GND，构造后不变
    bool timing_enabled_ = true;  // false时器件延迟、总线时间和能耗全部为0，用于只检查功能
    double i2c_hz_ = 0;           // I2C总线时钟，Hz；每字节按9个SCL计时（8位+ACK）；手册最高400 kHz（p.4）
    Timing std_, od_;             // 标准速度与overdrive速度的1-Wire时序；功能运行时全为0
    sc_core::sc_time t_ow_start_; // 命令字节/参数字节的约定边沿到1-Wire活动开始的延迟，取最大值262.5 ns（p.9–14）；功能运行时为0
    sc_core::sc_time t_devrst_;   // Device Reset命令时长，取最大值525 ns（p.9）；功能运行时为0
    double vcc_ = 0;              // 供电电压，V
    double icc_ua_ = 0;           // 工作电流，uA；手册只给最大值0.75 mA（Note 1，p.4），没有待机/空闲值，所有状态都取此值
    double rwpu_ohm_ = 0;         // 1-Wire弱上拉电阻，Ω；主控拉低时VCC经它耗电（p.2）

    // ---- 器件状态 ----
    uint8_t pointer_ = 0xF0;      // 读指针码（表1，p.9）；上电和Device Reset后指向状态寄存器
    bool apu_ = false;            // 配置位APU：只记录，不影响时序或波形（模型假设，见说明）
    bool spu_ = false;            // 配置位SPU：下一条写字节/单比特/复位使用强上拉；强上拉结束后自动清0（p.7）
    bool ows_ = false;            // 配置位1WS：1=1-Wire命令按overdrive时序
    bool ppd_ = false;            // 状态PPD：最近一次复位检测到存在脉冲（p.8）
    bool sd_ = false;             // 状态SD：最近一次复位在tSI处线仍为低（p.8）
    bool ll_ = true;              // 状态LL：最近一次读状态时采样的线电平（p.8）；上电时线空闲为高，初值取1
    bool rst_ = true;             // 状态RST：上电或Device Reset后为1，成功的Write Configuration清0（p.8）
    bool sbr_ = false;            // 状态SBR：单比特或三连第1位在tMSR处的采样（p.8）
    bool tsb_ = false;            // 状态TSB：三连第2位在tMSR处的采样（p.8）
    bool dir_ = false;            // 状态DIR：三连第3位（搜索方向）的值（p.8）
    uint8_t read_data_ = 0;       // 读数据寄存器：Read Byte的结果，最先读到的位在bit0；复位值手册未规定，取0
    bool busy_ = false;           // 1WB：1-Wire命令从约定边沿起到时长结束为止为1（p.8）
    bool spu_active_ = false;     // 强上拉导通中：PCTLZ为低；下一条产生1-Wire通信的命令、SPU写0或Device Reset使其结束（p.7）
    bool line_low_ = false;       // 主控正在拉低1-Wire线（复位或时隙的低电平段），用于功耗
    bool strong_slot_ = false;    // 当前时隙之后要接强上拉
    sc_core::sc_time slot_t0_;    // 当前时隙或复位的起点
    sc_core::sc_time low_len_;    // 当前时隙或复位的主控低电平长度
    bool warned_apu_ = false;     // 已就APU只记录发过警告
    unsigned epoch_ = 0;          // Device Reset计数；进行中的1-Wire命令等待后发现它变化，即知已被打断
    Op op_;                       // 交给引擎的命令
    sc_core::sc_event start_ev_;   // 唤醒1-Wire引擎
    sc_core::sc_event reset_ev_;   // Device Reset；用来提前结束引擎的等待
    sc_core::sc_event pins_ev_;    // 触发drive_pctlz
    double power_now_mw_ = 0;      // 当前状态的功率，mW
    double energy_nj_ = 0;         // 累计能耗，nJ
    sc_core::sc_time power_since_ = sc_core::SC_ZERO_TIME;  // 当前功率从何时开始，用于积分

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);  // 读json并检查valid_range，缺字段或越界抛异常
    tlm::tlm_response_status do_write(tlm::tlm_generic_payload& tx, double hz);  // 写报文：命令码、参数、多余字节（p.9–14、p.17）
    tlm::tlm_response_status do_read(unsigned char* data, unsigned len, double hz);         // 读报文：从读指针寄存器逐字节取值（p.17）
    void bus_wait(double scl_cycles, double hz);                  // 按i2c_hz_推进I2C时间；timing_enabled为false时不推进
    void device_reset();                               // Device Reset的效果：状态、配置、读指针复位，终止1-Wire活动（p.9）
    void start_op(Op::Kind kind, uint8_t arg);         // 命令开始：结束旧强上拉，置1WB，交给引擎（或功能运行时同步执行）
    void ow_engine();                                  // SC_THREAD：执行1-Wire命令
    bool run_op(const Op& op, unsigned epoch);         // 执行一条1-Wire命令，期间被Device Reset打断返回false（p.10–14）
    bool ow_wait(sc_core::sc_time t, unsigned epoch);  // 推进1-Wire时间；timing_enabled为false时不推进；被Device Reset打断返回false
    bool do_reset_cycle(const Op& op, const Timing& t, unsigned epoch);  // 复位/存在检测周期（p.10–11）
    bool do_slot(const Timing& t, bool od, bool tx, bool strong, bool& sampled, const std::function<void(bool)>& on_sample,
                 unsigned epoch);                      // 一个时隙：拉低、tMSR处采样、补满tSLOT（p.11–12）
    bool slot_to(sc_core::sc_time rel, unsigned epoch);  // 等到时隙内相对时刻rel，途中低电平段结束时处理线电平与强上拉
    void slot_end();                                   // 时隙结束：补处理低电平段结束（功能运行时时间为0）
    bool line_sample();                                // 向1-Wire目标询问线电平，不发起通信（LL位，p.8）
    void end_strong_pullup();                          // 强上拉结束：SPU位清0，PCTLZ恢复为高（p.7）
    uint8_t status_byte() const;                       // 组装状态寄存器：DIR TSB SBR RST LL SD PPD 1WB（p.8）
    uint8_t config_byte() const;                       // 组装配置寄存器读出值：1WS SPU 0 APU，高半字节为0（p.6）
    void drive_pctlz();                                // SC_METHOD：按spu_active_写pctlz
    void set_power();                                  // 重算当前功率：VCC×ICC，主控拉低1-Wire线时另加VCC²/RWPU
    void account();                                    // 把当前功率对经过的时间积分进energy_nj_
};

#endif
