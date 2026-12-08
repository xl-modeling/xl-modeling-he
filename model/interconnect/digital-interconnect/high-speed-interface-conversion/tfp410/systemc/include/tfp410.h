// TFP410 PanelBus DVI发送器（并行像素 → TMDS）—— 像素时钟级SystemC模型（高速接口转换）
//
// 依据：TI SLDS145D（2024-02），doc/TFP410.pdf，页码以印刷页码为准。
// 功能：并行像素总线（24位单沿或12位双沿）按DVI 1.0做T.M.D.S.编码：有效视频期（DE高）每通道8位数据经
//       “8→9位转换最小化跳变、9→10位直流平衡（按通道的运行差值）”编码；消隐期（DE低）发送四个控制字符，
//       通道0传HSYNC/VSYNC，通道1传CTL1，通道2传CTL2与CTL3（CTL3恒为0，CTL0无引脚按0）。时钟通道TXC隐含。
//
// 【pixel】TLM目标套接字，须在SC_THREAD中调用（内部会wait）。一次b_transport＝一个突发，data_length/4个元素，
//   每元素一个像素时钟（IDCK一个周期），32位小端：
//     bit23:0  D[23:0]引脚状态。24位模式（BSEL=1）：D[23:16]=红、D[15:8]=绿、D[7:0]=蓝（表6-3，p.14）；
//              12位模式（BSEL=0）：bit11:0＝第一个锁存沿的D[11:0]（P0L），bit23:12＝第二个锁存沿的D[11:0]（P0H），
//              两半按表6-2（p.14）拼成像素：蓝＝L[7:0]，绿＝H[3:0]·L[11:8]，红＝H[11:4]。
//     bit24 DE，bit25 HSYNC，bit26 VSYNC，bit27 CTL1，bit28 CTL2（CTL仅在ISEL=0时取自元素；ISEL=1时这两个引脚
//           是I2C地址位，CTL取自CTL_3_MODE寄存器）。12位模式下DE、HSYNC、VSYNC、CTL按整个像素取一个值。
//   元素在IDCK的锁存沿被采样：第一个元素取调用时刻之后第一个锁存沿（严格晚于调用时刻），其后每个周期一个；
//   b_transport在最后一个元素被采样时返回，所以突发占用N个IDCK周期。突发之间的空隙不编码，
//   连续数据流要求主机连续发送；运行差值在突发间保持。
//   响应：全部元素都被发送为TLM_OK_RESPONSE；有元素因掉电（PD）或TMDS禁用（TDIS）被丢弃为TLM_GENERIC_ERROR_RESPONSE。
// 【tmds】TLM发起套接字。一次b_transport＝一组连续发送的像素（通常整个突发；中途掉电则在掉电处截断），
//   在该组最后一个字符离开引脚的时刻调用。data：每像素6字节，ch0（蓝）、ch1（绿）、ch2（红）各一个10位字符，
//   每字符2字节小端，bit0最先发送。扩展TmdsExtension给出组的起点时间、字符周期、像素数。
//   TMDS不能反压，接收方返回错误计为丢组。
// 【i2c】TLM目标套接字，与pca9555同一约定：address＝7位器件地址（0x38＋A[3:1]），一次b_transport＝一条完整报文；
//   写：data[0]为子地址，其后为数据字节，子地址自增；读：从当前子地址起连续读，子地址在报文间保持。
//   ISEL为低（I2C禁用）时不应答，返回TLM_ADDRESS_ERROR_RESPONSE。
// 【引脚】pd_n：掉电，低有效，仅ISEL=0时有效（ISEL=1时PD由寄存器决定，引脚应接地）；isel：ISEL/RST，高＝I2C使能，
//   由低变高复位寄存器；htplg：热插拔检测输入（EDGE/HTPLG引脚在I2C模式下的功能）；rx_detect：接收端检测，
//   表示TXC±上接有已上电的接收端（模拟量，由外部给出）；cfg：D[23:16]引脚状态，读CFG寄存器；
//   msen：MSEN/PO1输出，开漏，这里直接给逻辑电平。
// 时间：json中timing_enabled为false时，流水线延迟与能耗为0；IDCK周期是外部时钟，仍然推进。
// 参数：全部来自json/tfp410.json。ISEL=0时的配置引脚（BSEL、EDGE、DSEL、DKEN、DK）由json给出。
#ifndef TFP410_H
#define TFP410_H

#include <cstdint>
#include <deque>
#include <string>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>
#include <vector>

class TFP410 : public sc_core::sc_module {
public:
    // 一组TMDS字符的附加信息
    struct TmdsExtension : tlm::tlm_extension<TmdsExtension> {
        sc_core::sc_time start;          // 第一个像素的字符开始离开引脚的时刻
        sc_core::sc_time pixel_period;   // 字符周期＝一个像素时钟（10位在此时间内串行发出）
        unsigned pixels = 0;             // 本组像素数，data长度＝6×pixels

        tlm::tlm_extension_base* clone() const override { return new TmdsExtension(*this); }
        void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const TmdsExtension&>(e); }
    };

    tlm_utils::simple_target_socket<TFP410> pixel;      // 并行像素输入；一次b_transport＝N个像素时钟，须在SC_THREAD中调用（内部会wait）
    tlm_utils::simple_initiator_socket<TFP410> tmds;    // TMDS输出；每组连续像素一次b_transport，由内部线程在组末调用
    tlm_utils::simple_target_socket<TFP410> i2c;        // 寄存器访问；一次b_transport＝一条完整I2C报文，须在SC_THREAD中调用
    sc_core::sc_in<bool> pd_n;       // PD引脚，低有效；仅ISEL=0时决定掉电，ISEL=1时被忽略
    sc_core::sc_in<bool> isel;       // ISEL/RST：高＝I2C使能，配置取自寄存器；低＝I2C禁用，配置取自json引脚；由低变高复位寄存器
    sc_core::sc_in<bool> htplg;      // 热插拔检测输入（I2C模式下EDGE/HTPLG引脚），读为CTL_2_MODE.HTPLG
    sc_core::sc_in<bool> rx_detect;  // 接收端检测：TXC±上有已上电的接收端；仅TMDS使能时才被RSEN位读到
    sc_core::sc_in<sc_dt::sc_uint<8>> cfg;  // D[23:16]引脚状态，读为CFG寄存器
    sc_core::sc_out<bool> msen;      // MSEN/PO1：ISEL=0时为RSEN，ISEL=1时由MSEL选择；开漏，高含上拉

    SC_HAS_PROCESS(TFP410);
    TFP410(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    // 外部可读信息（取自json，构造时缓存）
    std::string get_name() const;  // 器件名称
    double get_version() const;    // 模型版本，未发布版本为0.x
    double get_latency() const;    // 典型延迟，ns；3个像素时钟@148.5 MHz（模型假设）
    double get_power() const;      // 典型工作功耗，mW；3.3 V×IIDD典型值
    double get_area() const;       // 封装占板面积，mm²，不是裸片面积

    // DVI 1.0 T.M.D.S.编码（静态，无状态副作用）；测试平台用它们对照手算向量
    static uint16_t encode_data(uint8_t d, int& disparity);  // 8位数据→10位字符；disparity为该通道的运行差值（1比0多的个数），随之更新
    static uint16_t encode_control(unsigned c1c0);           // 控制字符，c1c0＝(c1<<1)|c0，对应0x354、0x0AB、0x154、0x2AB
    static uint8_t decode_data(uint16_t q);                  // 10位数据字符→8位（DVI解码），用于核对

    // 可测性接口（无副作用）
    uint8_t i2c_address() const { return uint8_t(0x38 | addr_pins_); }  // 7位地址0111A3A2A1
    uint8_t reg(unsigned a) const;                       // 按寄存器当前值读（含动态位）；不触发任何动作
    bool i2c_enabled() const { return isel.read(); }     // ISEL为高
    bool powered_down() const;                           // 掉电：ISEL=1取PD寄存器，ISEL=0取pd_n引脚
    bool tmds_on() const;                                // TMDS发送使能：未掉电且TDIS=0
    bool is_12bit() const;                               // 12位双沿输入（BSEL=0）
    bool latch_rising() const;                           // 在IDCK上升沿锁存（EDGE=1）
    int deskew_ps() const;                               // 去偏斜量t(CD)，ps；DKEN=0时为默认值0
    sc_core::sc_time pixel_period() const { return t_pix_; }  // IDCK周期
    sc_core::sc_time pipeline_delay() const { return t_pipe_; }  // 锁存沿到字符开始离开引脚；timing_enabled为false时为0
    unsigned long pixels_sent() const { return pixels_sent_; }      // 已编码并随组送出的像素数
    unsigned long pixels_dropped() const { return pixels_dropped_; } // 因掉电、禁用被丢弃的像素（含被切断的）
    unsigned long groups_sent() const { return groups_sent_; }      // tmds侧返回OK的组数
    unsigned long groups_lost() const { return groups_lost_; }      // tmds侧返回错误的组数
    unsigned h_res() const { return h_res_; }            // 最近一次测得的两个HSYNC有效沿之间的像素数
    unsigned v_res() const { return v_res_; }            // 最近一次测得的两个VSYNC有效沿之间的行数
    double power_now_mw() const { return power_now_mw_; }  // 当前状态的功率，mW
    double energy_nj();  // 累计能耗，nJ；timing_enabled为false时恒为0

private:
    // ---- 基本信息（json）----
    std::string name_;        // 器件名称
    double version_ = 0;      // 模型版本
    double latency_ns_ = 0;   // 典型延迟，ns
    double power_mw_ = 0;     // 典型工作功耗，mW
    double area_mm2_ = 0;     // 封装占板面积，mm²

    // ---- 功能配置与性能参数（json）----
    bool timing_enabled_ = true;      // false时器件延迟与能耗为0；IDCK仍是外部时钟，按周期推进
    unsigned addr_pins_ = 0;          // A[3:1]取值，决定I2C地址
    double pixel_hz_ = 0;             // IDCK频率，Hz；25–165 MHz
    double i2c_hz_ = 0;               // I2C时钟，Hz；每字节9个SCL
    bool vlow_ = false;               // VREF选低摆幅，读为CTL_2_MODE.VLOW
    bool pin_bsel_ = true;            // ISEL=0时BSEL引脚：true＝24位，false＝12位
    bool pin_edge_ = true;            // ISEL=0时EDGE引脚：true＝上升沿锁存
    bool pin_dsel_ = false;           // ISEL=0时DSEL引脚，只记录
    bool pin_dken_ = false;           // ISEL=0时DKEN引脚
    unsigned pin_dk_ = 4;             // ISEL=0时DK[3:1]引脚
    double deskew_step_ps_ = 0;       // t(STEP)，ps
    sc_core::sc_time t_pix_;          // IDCK周期，由pixel_hz_得出
    sc_core::sc_time t_pipe_;         // 锁存沿到字符开始：timing_enabled时为pipeline_delay个周期，否则0
    double vdd_ = 0;                  // 供电电压，V
    double idd_normal_ma_ = 0;        // 正常工作电流，mA
    double idd_pd_ma_ = 0;            // 掉电电流，mA

    // ---- 寄存器 ----
    uint8_t regs_[0x40] = {};         // 可写寄存器的存储：0x08 CTL_1、0x09 CTL_2（只存MSEL/TSEL）、0x0A CTL_3、0x0C–0x0E保留、0x32–0x39 DE发生器
    bool mdi_ = false;                // CTL_2_MODE.MDI：监测信号变化后置1，写1清除（按6.4.3节；表6-9的位描述相反，见说明）
    bool sel_prev_ = false;           // 监测信号（RSEN或HTPLG，由TSEL选）的上一个值，用于检测变化
    uint8_t ptr_ = 0;                 // I2C子地址指针，报文之间保持，复位清零

    // ---- 器件状态 ----
    bool state_init_ = true;          // on_state尚未执行过：第一次只建立各个基准，不产生边沿动作
    bool isel_prev_ = true;           // ISEL的上一个电平，检测上升沿复位寄存器
    bool on_prev_ = false;            // TMDS使能的上一个状态，检测掉电／禁用的下降沿
    sc_core::sc_time cut_at_ = sc_core::SC_ZERO_TIME;  // 最近一次TMDS关断的时刻，用于判断哪些字符已发完
    int disp_[3] = {0, 0, 0};         // 三个通道的运行差值（1的个数减0的个数），掉电和控制期清零
    unsigned pix_cnt_ = 0;            // 自最近一个HSYNC有效沿起的像素数（有效沿像素为0）
    unsigned line_cnt_ = 0;           // 自最近一个VSYNC有效沿起的HSYNC有效沿数（VSYNC有效沿所在行为0）
    bool seen_hs_ = false, seen_vs_ = false;  // 已见到过HSYNC／VSYNC有效沿，DE发生器才有定义
    bool hs_prev_ = false, vs_prev_ = false;  // 上一个像素的HSYNC／VSYNC是否有效，检测有效沿
    unsigned h_res_ = 0, v_res_ = 0;  // H_RES、V_RES寄存器值
    struct Group {                    // 一组等待在组末送出的TMDS字符
        sc_core::sc_time due;         // 送出时刻＝该组最后一个字符离开引脚
        TmdsExtension ext;            // 起点、周期、像素数
        std::vector<uint8_t> data;    // 6×pixels字节
    };
    std::deque<Group> out_q_;         // 待送出组，按due升序
    sc_core::sc_event out_ev_;        // 有新组入队或队列被切断时通知tmds_thread
    sc_core::sc_event cfg_ev_;        // 寄存器写入后通知on_state重新评估
    unsigned long pixels_sent_ = 0;     // 已编码的像素数
    unsigned long pixels_dropped_ = 0;  // 被丢弃的像素数
    unsigned long groups_sent_ = 0;     // 接收方接受的组数
    unsigned long groups_lost_ = 0;     // 接收方返回错误的组数
    double power_now_mw_ = 0;           // 当前状态的功率，mW
    double energy_nj_ = 0;              // 累计能耗，nJ
    sc_core::sc_time power_since_ = sc_core::SC_ZERO_TIME;  // 当前功率从何时开始，用于积分

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);  // 读json并检查valid_range，缺字段或越界抛异常
    void reset_regs();                  // 寄存器回到复位值（表6-8..6-17）
    bool bsel() const;                  // 当前BSEL：ISEL=1取寄存器，否则取引脚
    bool dken() const;                  // 当前DKEN
    unsigned dk() const;                // 当前DK[3:1]
    void pixel_transport(tlm::tlm_generic_payload& t, sc_core::sc_time& delay);  // pixel入口
    void i2c_transport(tlm::tlm_generic_payload& t, sc_core::sc_time& delay);    // i2c入口
    void bus_wait(unsigned scl_cycles, double hz); // 推进I2C时间；timing_enabled为false时不推进
    void write_reg(uint8_t a, uint8_t v);  // 写一个寄存器（表6-8..6-17）
    sc_core::sc_time next_edge(sc_core::sc_time t) const;  // 严格晚于t的第一个锁存沿
    bool track_sync(bool de_in, bool hs, bool vs);  // 更新HSYNC/VSYNC计数与H_RES/V_RES，返回DE（含DE发生器）
    void encode_pixel(uint32_t w, bool de, std::vector<uint8_t>& out);  // 一个元素（de为含DE发生器的有效DE）编码成6字节追加到out
    void close_group(std::vector<uint8_t>& buf, unsigned& m, sc_core::sc_time start, bool cut);  // 把一组放入队列；cut＝因关断而截断
    void tmds_thread();                 // SC_THREAD：组末送出
    void on_state();                    // SC_METHOD：pd_n、isel、rx_detect、htplg或寄存器变化
    void trim_group(Group& g, sc_core::sc_time t);  // 关断时刻t：只保留已发完的字符
    void set_power();                   // 按掉电状态重算当前功率
    void account();                     // 把当前功率对经过的时间积分进energy_nj_
};

#endif
