// SN65DSI83 MIPI DSI 到单路 FlatLink LVDS 桥 —— 包／行级SystemC模型（高速接口转换）
//
// 依据：TI SLLSEC1I（2020-10），doc/SN65DSI83.pdf，页码以印刷页码为准。
// 功能：DSI通道A（1–4条数据通道）收到的视频包（同步事件包、RGB像素包）经行缓冲转换成
//       单路LVDS（A_Y0..A_Y3＋A_CLK）的逐像素时钟符号；I2C访问CSR；EN复位；IRQ上报DSI错误与PLL失锁。
//       模型在包级／行级，不含DSI PHY位流和LVDS电气。
//
// 【dsi】TLM目标套接字，须在SC_THREAD中调用（内部会wait）。address选择事务种类：
//   address=0  一个DSI包（HS传输）。data为线上的完整字节：
//                短包：DI, WC_L, WC_H, ECC（4字节）；
//                长包：DI, WC_L, WC_H, ECC, 负载[WC], CRC_L, CRC_H。
//              DI = 虚拟通道(bit7:6) << 6 | 数据类型(bit5:0)。本器件不支持虚拟通道（p.22），VC被忽略。
//              数据类型：0x01 VSS、0x11 VSE、0x21 HSS、0x31 HSE（短包）；0x1E 18bpp紧凑、0x2E 18bpp松散、
//              0x3E 24bpp像素流（长包）；0x09 空包、0x19 消隐包、0x08 EoTp 被忽略；其余类型产生警告。
//              b_transport在包的最后一个字节到达时返回（时间＝ceil(字节数/通道数)×8位/(2×DSI时钟)），
//              响应OK＝已接收（包内容有误不改变响应，只记入IRQ状态寄存器）；
//              EN为低或ULPS中返回TLM_GENERIC_ERROR_RESPONSE（DSI输入被禁用，包不被接收）。
//   address=1  所有通道进入ULPS（p.14）；address=2  退出ULPS。data_length为0。
// 【lvds】TLM发起套接字。一次b_transport＝一条LVDS输出行，在该行最后一个像素时钟离开引脚的时刻
//   （即下一行HS起点）调用。一行从HS起点到下一行HS起点，共N个像素时钟。
//   data：N×5字节，data[5k+p]是第k个像素时钟、物理引脚p的7位符号，p＝0..3为A_Y0..A_Y3，p＝4为A_CLK
//         （已含CHA_REVERSE_LVDS引脚重排）。符号bit0＝CLK上升沿后第1个串行位置t0，bit6＝第7个位置t6，
//         即与手册图7-4..7-6从左到右的顺序一致。时钟引脚符号取0x0F（高电平4/7，tw＝4/7·tc，p.10）。
//         每个像素时钟中DE、VS、HS已按CSR极性放在A_Y2的bit0..bit2。
//   扩展LvdsLineExtension给出行的结构（起点时间、HS宽度、DE起点和长度、VS、欠载像素数等）。
//   LVDS不能反压，接收方返回错误计为丢行。
// 【i2c】TLM目标套接字，与pca9555同一约定：address＝7位器件地址（0x2C|ADDR），一次b_transport＝一条完整报文。
//   写：data[0]为CSR子地址，其后为数据字节，子地址逐字节自增；读：从当前子地址起连续读，自增，
//   子地址在报文之间保持（手册p.23：写后读从该子地址起；本模型再假设读也自增）。
//   地址不符或EN为低：TLM_ADDRESS_ERROR_RESPONSE（不应答）。
// 【引脚】en：sc_in<bool>，低＝关断／复位；irq：sc_out<bool>，高＝有使能的错误待处理（低含高阻，建模不区分）。
// 时间：json的timing_enabled为false时，PLL锁定时间、ULPS退出时间、流水线延迟、I2C总线时间和能耗为0；
//       DSI字节时间和LVDS像素时钟来自外部时钟，仍然推进（与sn65lv1023a的TCLK同理）。
// 参数：全部来自json/sn65dsi83.json。
#ifndef SN65DSI83_H
#define SN65DSI83_H

#include <cstdint>
#include <deque>
#include <string>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>
#include <vector>

class SN65DSI83 : public sc_core::sc_module {
public:
    // LVDS行的结构信息；接收方据此切分data，无需自行重建时序
    struct LvdsLineExtension : tlm::tlm_extension<LvdsLineExtension> {
        sc_core::sc_time start;       // 本行HS起点（第0个像素时钟的起始时刻）
        sc_core::sc_time pixel_period; // 像素时钟周期
        unsigned clocks = 0;          // 本行像素时钟数N，data长度＝5N
        unsigned hs_clocks = 0;       // HS有效的时钟数，从第0个时钟起
        unsigned de_start = 0;        // DE有效的第一个时钟（无像素时为0）
        unsigned de_clocks = 0;       // DE有效的时钟数，0＝本行无有效像素（垂直消隐行）
        unsigned underrun = 0;        // DE期间因像素未及时到达而输出零的像素数
        unsigned frame_index = 0;     // 帧序号，每个VSS加1，从1开始
        unsigned line_index = 0;      // 帧内行号，VSS所在行为0
        bool vs = false;              // 本行VS有效（VS在整行保持，按行变化）
        bool bpp24 = false;           // CHA_24BPP_MODE：A_Y3使能

        tlm::tlm_extension_base* clone() const override { return new LvdsLineExtension(*this); }
        void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const LvdsLineExtension&>(e); }
    };

    tlm_utils::simple_target_socket<SN65DSI83> dsi;      // DSI输入；address=0为包，1/2为ULPS进入／退出；须在SC_THREAD中调用（内部会wait）
    tlm_utils::simple_initiator_socket<SN65DSI83> lvds;  // LVDS行输出；每行一次b_transport，由内部线程在行末调用
    tlm_utils::simple_target_socket<SN65DSI83> i2c;      // CSR访问；一次b_transport＝一条完整I2C报文，须在SC_THREAD中调用（内部会wait）
    sc_core::sc_in<bool> en;     // EN，低有效复位：低时器件关断，CSR复位，输出高阻，DSI与I2C不响应
    sc_core::sc_out<bool> irq;   // IRQ：IRQ_EN为1且某个已使能的错误状态位为1时输出高

    SC_HAS_PROCESS(SN65DSI83);
    SN65DSI83(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    // 外部可读信息（取自json，构造时缓存）
    std::string get_name() const;  // 器件名称
    double get_version() const;    // 模型版本，未发布版本为0.x
    double get_latency() const;    // 典型延迟，ns；DSI同步包末尾到LVDS上HS，(32＋10)个像素时钟@83.33 MHz
    double get_power() const;      // 典型工作功耗，mW；1.8 V×ICC典型值
    double get_area() const;       // 封装占板面积，mm²，不是裸片面积

    // DSI包辅助函数（线上格式，p.20–21及MIPI DSI规范）；测试平台用它们生成包，已对照公开向量测试
    static uint8_t dsi_ecc(uint32_t header24);           // 24位包头(DI|WC<<8)的6位Hamming ECC
    static int dsi_ecc_error_bit(uint8_t syndrome);      // 校验子对应的包头单比特错误位置0..23，无对应返回-1
    static uint16_t dsi_crc(const uint8_t* p, unsigned n);  // 长包负载的CRC-16（x^16+x^12+x^5+1，初值0xFFFF，低位先行）

    // 可测性接口（无副作用）
    uint8_t i2c_address() const { return uint8_t(0x2C | addr_pin_); }  // 7位地址010110X
    uint8_t reg(unsigned a) const;                       // 按CSR当前值读，bit7状态位取实时值；不触发任何动作
    bool pll_enabled() const { return pll_en_; }         // PLL_EN已置位
    bool locked() const { return locked_; }              // PLL已锁定
    bool running() const;                                // 视频通路在运行：EN高、PLL锁定、已SOFT_RESET、非ULPS、非测试图样
    bool ulps() const { return ulps_; }                  // 处于ULPS
    sc_core::sc_time pixel_period() const { return t_pix_; }  // 当前（PLL使能时锁存的）LVDS像素时钟周期；PLL从未使能时为0
    unsigned dsi_lanes() const;                          // CSR 0x10.4:3指定的DSI数据通道数，1..4
    sc_core::sc_time packet_time(unsigned bytes) const;  // 接收一个bytes字节的DSI包所需时间，按当前通道数和DSI时钟
    unsigned long packets_received() const { return packets_rx_; }   // 经ECC处理后被接收的包数
    unsigned long packets_dropped() const { return packets_dropped_; } // 视频通路未运行时丢弃的包数
    unsigned long lines_sent() const { return lines_sent_; }         // lvds侧返回OK的行数
    unsigned long lines_lost() const { return lines_lost_; }         // lvds侧返回错误的行数
    unsigned long lines_dropped() const { return lines_dropped_; }   // 已排队但因复位／失锁／ULPS未送出的行数
    unsigned long lines_overlong() const { return lines_overlong_; } // 超过max_line_clocks被截断的行数
    unsigned long pixels_discarded() const { return pixels_discarded_; }  // 超出ACTIVE_LINE_LENGTH或无所属行而丢弃的像素数
    unsigned long frames() const { return frames_; }                 // 已收到的VSS数
    double power_now_mw() const { return power_now_mw_; }            // 当前状态的功率，mW
    double energy_nj();  // 累计能耗，nJ；timing_enabled为false时恒为0

private:
    // ---- 基本信息（json）----
    std::string name_;        // 器件名称
    double version_ = 0;      // 模型版本
    double latency_ns_ = 0;   // 典型延迟，ns
    double power_mw_ = 0;     // 典型工作功耗，mW
    double area_mm2_ = 0;     // 封装占板面积，mm²

    // ---- 功能配置与性能参数（json）----
    bool timing_enabled_ = true;      // false时器件延迟、I2C总线时间与能耗为0；外部时钟（DSI、REFCLK）仍推进
    unsigned addr_pin_ = 0;           // ADDR引脚取值，决定I2C地址最低位
    double dsi_clk_hz_ = 0;           // DSI HS时钟频率，Hz；DDR，数据通道比特率为其2倍
    double refclk_hz_ = 0;            // REFCLK频率，Hz；0＝未接
    double i2c_hz_ = 0;               // I2C时钟，Hz；每字节9个SCL
    unsigned max_line_clocks_ = 0;    // 单条LVDS行记录的最大像素时钟数（模型假设）
    sc_core::sc_time t_pll_;          // PLL_EN置位到锁定的时间；功能运行时为0
    sc_core::sc_time t_enable_;       // ULPS退出到重新锁定的时间；功能运行时为0
    sc_core::sc_time t_reset_min_;    // EN低电平的最短保持时间；仅用于警告
    unsigned pipe_clocks_ = 0;        // 固定流水线延迟（像素时钟）；功能运行时为0
    unsigned sync_delay_min_ = 0;     // 手册要求的CHA_SYNC_DELAY最小值，SOFT_RESET时检查并警告
    double vcc_ = 0;                  // 供电电压，V
    double icc_active_ma_ = 0;        // 工作电流，mA；EN高且非ULPS时使用
    double icc_ulps_ma_ = 0;          // ULPS待机电流，mA
    double icc_rst_ma_ = 0;           // 关断电流（EN低），mA

    // ---- CSR与引脚状态 ----
    uint8_t csr_[256] = {};           // CSR；只读／W/O／W1C位由读写函数处理，状态位bit7（0x0A）不存放在这里
    uint8_t csr_wmask_[256] = {};     // 每个CSR可由I2C写入的位；0＝该地址不存在或只读
    uint8_t ptr_ = 0;                 // I2C子地址指针，报文之间保持，复位清零
    bool en_ = false;                 // EN当前电平的内部镜像
    bool first_en_ = true;            // 尚未处理过EN的初值；初值不算下降沿
    bool have_fall_ = false;          // 已发生过EN下降沿，用于treset检查
    sc_core::sc_time t_fall_;         // 最近一次EN下降沿时刻
    bool ulps_ = false;               // 处于ULPS：PLL已停，CSR仍可访问
    bool pll_en_ = false;             // PLL_EN（CSR 0x0D.0）镜像
    bool pll_ok_ = false;             // PLL_EN置位时配置合法（时钟范围、分频、倍频与LVDS_CLK_RANGE一致），否则永不锁定
    bool locked_ = false;             // PLL已锁定，即CSR 0x0A.7读到的状态
    bool reset_done_ = false;         // PLL使能后（或ULPS退出后）已执行过SOFT_RESET
    sc_core::sc_time t_pix_;          // 像素时钟周期，PLL_EN置位时由CSR锁存；之后改0x0A/0x0B无效直到重新使能
    sc_core::sc_event lock_ev_;       // 锁定计时到期；失锁、关断、ULPS时cancel
    sc_core::sc_event irq_ev_;        // CSR状态／使能变化后通知drive_irq

    // ---- 视频通路状态 ----
    struct Segment {                  // 一个像素包提供的像素段
        unsigned first;               // 本段第一个像素在行内的序号
        unsigned count;               // 本段像素数
        sc_core::sc_time avail;       // 本段像素可输出的最早时刻：包末尾＋流水线延迟
    };
    struct OpenLine {                 // DSI侧正在累积的一行
        sc_core::sc_time start;       // 该行HS起点（已对齐像素时钟栅格）
        bool vs = false;              // 本行VS状态
        unsigned frame = 0, index = 0;  // 帧序号、帧内行号
        std::vector<uint32_t> pix;    // 已收到的像素，R<<16|G<<8|B，每色8位（18bpp数据低2位为0）
        std::vector<Segment> segs;    // 像素段及其可用时刻
    };
    struct LineRec {                  // 已关闭、等待在行末送出的一行
        sc_core::sc_time due;         // 送出时刻＝行末（start＋N·tpix）
        LvdsLineExtension ext;        // 行结构
        std::vector<uint8_t> data;    // 5N字节符号
    };
    bool cur_open_ = false;           // cur_有效
    OpenLine cur_;                    // 当前行
    std::deque<LineRec> out_q_;       // 待送出行，按due升序
    sc_core::sc_event wake_ev_;       // out_q_或cur_变化时唤醒lvds_thread
    unsigned vs_left_ = 0;            // VS还要覆盖的行数；VSS置为VSYNC_PULSE_WIDTH，之后每行减1
    unsigned line_idx_ = 0;           // 当前帧内行号（下一行的序号）
    unsigned long packets_rx_ = 0;        // 被接收的包数
    unsigned long packets_dropped_ = 0;   // 视频通路未运行时丢弃的包数
    unsigned long lines_sent_ = 0;        // 送出并被接收方接受的行数
    unsigned long lines_lost_ = 0;        // 接收方返回错误的行数
    unsigned long lines_dropped_ = 0;     // 排队中被丢弃的行数
    unsigned long lines_overlong_ = 0;    // 被截断的行数
    unsigned long pixels_discarded_ = 0;  // 被丢弃的像素数
    unsigned long frames_ = 0;            // VSS计数，也是当前帧序号；复位和SOFT_RESET不清零

    // ---- 功耗 ----
    double power_now_mw_ = 0;         // 当前状态的功率，mW
    double energy_nj_ = 0;            // 累计能耗，nJ
    sc_core::sc_time power_since_ = sc_core::SC_ZERO_TIME;  // 当前功率从何时开始，用于积分

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);  // 读json并检查valid_range，缺字段或越界抛异常
    void reset_csr();                   // CSR、指针和状态回到复位值（p.24–29），EN低时调用
    void dsi_transport(tlm::tlm_generic_payload& t, sc_core::sc_time& delay);  // dsi入口
    void i2c_transport(tlm::tlm_generic_payload& t, sc_core::sc_time& delay);  // i2c入口
    void bus_wait(unsigned scl_cycles, double hz); // 推进I2C时间；timing_enabled为false时不推进
    void write_csr(uint8_t a, uint8_t v);  // 写一个CSR，处理W1C、SOFT_RESET、PLL_EN等副作用
    void soft_reset();                  // SOFT_RESET：清视频通路，允许通路在锁定后运行（p.24）
    bool pll_config(double& f_hz) const;  // 按CSR算LVDS像素时钟并检查范围（p.14、p.24）
    void pll_start();                   // PLL_EN上升沿：锁存时钟并开始锁定计时
    void pll_stop();                    // PLL_EN下降沿：失锁，通路停止
    void drop_lock();                   // 失锁公共处理：置PLL_UNLOCK状态、取消计时、停通路
    void on_lock();                     // SC_METHOD：锁定计时到期
    void on_en();                       // SC_METHOD：EN变化
    void drive_irq();                   // SC_METHOD：按状态与使能更新IRQ引脚
    void set_irq_status(uint8_t bits);  // 置0xE5中的状态位并更新IRQ
    void handle_packet(const uint8_t* d, unsigned len);  // 处理一个DSI包：ECC、CRC、同步、像素
    void line_start(bool vss);          // 同步事件（VSS/HSS/VSE）：关闭上一行，开始新行；vss＝true时开始新帧
    void add_pixels(unsigned dt, const uint8_t* payload, unsigned wc);  // 像素包：解码并挂到当前行
    void close_line(unsigned n);        // 把cur_按n个像素时钟生成LineRec放入out_q_
    void discard_pipeline();            // 丢弃cur_和排队行
    void lvds_thread();                 // SC_THREAD：行末送出，并截断超长行
    void send_line(LineRec& r);         // 一次lvds b_transport
    void set_power();                   // 按EN与ULPS状态重算当前功率
    void account();                     // 把当前功率对经过的时间积分进energy_nj_
};

#endif
