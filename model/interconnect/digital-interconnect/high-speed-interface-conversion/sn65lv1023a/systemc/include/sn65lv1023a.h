// SN65LV1023A 10:1 LVDS串行器 —— 事务级SystemC模型（高速接口转换）
//
// 依据：TI SLLS621E（Rev.E，2009-12），doc/SN65LV1023A.pdf。该文件与SN65LV1224B合订，页码以该PDF为准。
// 功能：并行侧每个TCLK采样沿锁存一个10位字；串行侧输出12位帧（起始1 + DIN0..DIN9 + 停止0），
//       嵌入式时钟位随数据一起发送，串行速率为12×TCLK，TCLK为10–66 MHz。
// 并行侧：TLM-2.0目标套接字din。一次b_transport = 一个数据突发，N = data_length/2 个10位字，
//         每个字2字节小端，DIN0..DIN9位于bit0..bit9；N个字依次在其后的N个TCLK采样沿被采样，
//         调用返回时刻为最后一个字被采样的时刻。
// 串行侧：TLM-2.0发起套接字dout。每个串行帧一次b_transport，在帧末位离开DO±的时刻调用。
//         data为2字节小端的12位帧，扩展FrameExtension给出是否为SYNC图样帧。
//         串行线不能反压，接收方返回错误时计为丢帧。
// 控制：DEN、PWRDN_n、SYNC1、SYNC2为sc_in<bool>；高低电平含义见各成员注释。
// 时间：TCLK由json的tclk_frequency给出，模型用一个SC_THREAD按采样沿推进，
//       因此SYNC图样、PLL锁定和突发采样不依赖主控是否在发数据。
//       b_transport内部用wait()，调用方须在SC_THREAD中调用。
//       json中timing_enabled为false时，器件延迟和能耗全部为0（见source/sn65lv1023a.cpp）。
// 参数：全部来自json/sn65lv1023a.json。
#ifndef SN65LV1023A_H
#define SN65LV1023A_H

#include <cstdint>
#include <deque>
#include <string>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

class SN65LV1023A : public sc_core::sc_module {
public:
    // 串行帧的附加信息；接收方据此区分SYNC图样与数据帧，无需自行解码
    struct FrameExtension : tlm::tlm_extension<FrameExtension> {
        bool sync = false;  // true=SYNC图样帧（先发6个1、后发6个0），false=数据帧

        tlm::tlm_extension_base* clone() const override { return new FrameExtension(*this); }
        void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const FrameExtension&>(e); }
    };

    tlm_utils::simple_target_socket<SN65LV1023A> din;      // 并行数据输入；一次b_transport=N个10位字，须在SC_THREAD中调用（内部会wait）
    tlm_utils::simple_initiator_socket<SN65LV1023A> dout;  // 串行帧输出；每帧一次b_transport，由内部线程在帧末位离开时调用
    sc_core::sc_in<bool> den;       // 输出使能，高有效；低时串行输出高阻，器件内部照常工作，帧计入frames_hiz
    sc_core::sc_in<bool> pwrdn_n;   // 掉电，低有效；低时PLL停止、输出高阻、功耗降到ICCXD，退出后需重新锁定
    sc_core::sc_in<bool> sync1;     // SYNC1，与SYNC2相或；高电平持续6个TCLK周期即送1026个SYNC图样，高电平期间DIN被忽略
    sc_core::sc_in<bool> sync2;     // SYNC2，与SYNC1相或

    SC_HAS_PROCESS(SN65LV1023A);
    SN65LV1023A(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);  // din侧入口；delay参数不使用，时间由采样线程体现

    // 外部可读信息（取自json，构造时缓存）
    std::string get_name() const;  // 器件名称
    double get_version() const;    // 模型版本，未发布版本为0.x
    double get_latency() const;    // 典型延迟，ns；66 MHz下采样沿到串行帧末位（2·tTCP+2 ns）
    double get_power() const;      // 典型工作功耗，mW；66 MHz、3.3 V、ICCD典型值
    double get_area() const;       // 封装占板面积，mm²，不是裸片面积

    // 可测性接口
    bool locked() const { return locked_; }                    // PLL已锁定；未锁定时突发中的字被忽略
    bool powered() const { return powered_; }                  // PWRDN_n为高，未掉电
    sc_core::sc_time tclk_period() const { return tclk_period_; }    // tTCP，由tclk_frequency得出
    sc_core::sc_time frame_latency() const { return frame_latency_; } // 采样沿到串行帧末位的时间；timing_enabled为false时为0
    unsigned long frames_sent() const { return frames_sent_; }        // dout侧返回OK的帧数
    unsigned long frames_lost() const { return frames_lost_; }        // dout侧返回错误的帧数，即接收方未接收
    unsigned long frames_hiz() const { return frames_hiz_; }          // 因高阻（DEN低或掉电）未送出的帧，含被切断的帧
    unsigned long words_latched() const { return words_latched_; }    // 被锁存并转换的字数
    unsigned long words_ignored() const { return words_ignored_; }    // 未锁定、掉电或SYNC期间被忽略的字数
    double power_now_mw() const { return power_now_mw_; }             // 当前状态的功率，mW
    double energy_nj();  // 累计能耗，nJ；timing_enabled为false时恒为0

private:
    // ---- 基本信息（json）----
    std::string name_;        // 器件名称
    double version_ = 0;      // 模型版本
    double latency_ns_ = 0;   // 典型延迟，ns
    double power_mw_ = 0;     // 典型工作功耗，mW
    double area_mm2_ = 0;     // 封装占板面积，mm²

    // ---- 功能配置与性能参数（json）----
    bool timing_enabled_ = true;      // false时器件延迟与能耗全部为0；TCLK仍是外部时钟，按tTCP推进
    double tclk_hz_ = 0;              // TCLK频率，Hz；10–66 MHz
    bool tclk_rf_ = true;             // true=上升沿采样，false=下降沿采样（采样沿位于TCLK周期中点）
    sc_core::sc_time tclk_period_;    // tTCP，由tclk_hz_得出
    sc_core::sc_time first_edge_;     // 第一个采样沿的时刻：上升沿为0，下降沿为tTCP/2
    sc_core::sc_time frame_latency_;  // 采样沿到串行帧末位：timing_enabled时为2·tTCP+td(S)偏置，否则0
    unsigned lock_cycles_ = 0;        // PLL锁定所需TCLK周期数，1026
    unsigned sync_min_pulse_ = 0;     // SYNC有效所需的最少高电平周期数，6
    unsigned sync_patterns_ = 0;      // 一次有效SYNC脉冲送出的SYNC图样数，1026，从第6个周期起计
    double vcc_ = 0;                  // 供电电压，V
    double iccd_10_ma_ = 0;           // 工作电流ICCD（最坏图样，RL=27 Ω），10 MHz，mA
    double iccd_66_ma_ = 0;           // 同上，66 MHz，mA；10–66 MHz之间按频率线性插值（模型假设）
    double iccxd_ma_ = 0;             // 掉电电流ICCXD，mA

    // ---- 器件状态 ----
    struct Word {
        sc_core::sc_time when;  // 调用b_transport的时刻；只在严格晚于此时刻的采样沿被采样
        uint16_t bits;          // 10位并行字，bit0=DIN0
    };
    struct Frame {
        uint16_t bits = 0;      // 12位帧，bit0先发（起始位），bit11为停止位
        bool sync = false;      // true=SYNC图样帧
    };
    bool powered_ = true;         // PWRDN_n为高，未掉电
    bool locked_ = false;         // PLL已锁定
    unsigned lock_count_ = 0;     // 已经过的TCLK周期数，锁定计数；掉电清零
    unsigned sync_high_ = 0;      // SYNC引脚连续高电平的采样沿数；引脚为低时清零
    unsigned sync_left_ = 0;      // 尚未送出的SYNC图样数；SYNC图样发送期间即使引脚变低也继续送完
    std::deque<Word> din_fifo_;   // 突发中待采样的字，按调用顺序排列
    unsigned words_pending_ = 0;  // 当前突发中尚未被采样的字数
    sc_core::sc_event din_done_ev_;  // 突发中最后一个字已被采样，唤醒b_transport
    std::deque<std::pair<sc_core::sc_time, Frame>> line_;  // 已采样、等待送出的帧，(送出时刻, 帧)，按送出时刻排列
    sc_core::sc_event line_ev_;   // 有新帧入队或线路被切断时通知line_thread
    unsigned long frames_sent_ = 0;     // 接收方接受的帧数
    unsigned long frames_lost_ = 0;     // 接收方返回错误的帧数
    unsigned long frames_hiz_ = 0;      // 高阻期间未送出的帧数
    unsigned long words_latched_ = 0;   // 被锁存并转换的字数
    unsigned long words_ignored_ = 0;   // 被忽略的字数
    double power_now_mw_ = 0;           // 当前状态的功率，mW
    double energy_nj_ = 0;              // 累计能耗，nJ
    sc_core::sc_time power_since_ = sc_core::SC_ZERO_TIME;  // 当前功率从何时开始，用于积分

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);  // 读json并检查valid_range，缺字段或越界抛异常
    void clock_thread();                // SC_THREAD：每个采样沿调用一次on_edge，间隔tTCP
    void on_edge();                     // 一个采样沿：计锁定，判断SYNC，取字，生成帧
    void consume_word(bool latched);    // 一个字被采样（锁存或忽略），计数并在突发结束时唤醒b_transport
    void line_thread();                 // SC_THREAD：帧末位离开DO±的时刻送给dout
    void on_control();                  // SC_METHOD：PWRDN_n或DEN变化
    void cut_line();                    // 切断线路（掉电或DEN低）：排队中和正在发送的帧都不再送出
    void set_power();                   // 按掉电状态与TCLK频率重新计算当前功率
    void account();                     // 把当前功率对经过的时间积分进energy_nj_
};

#endif
