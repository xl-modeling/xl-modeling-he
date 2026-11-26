// MCP2515 独立CAN控制器（SPI接口）—— 寄存器与帧级SystemC模型
//
// 依据：Microchip MCP2515 Data Sheet DS20001801J（2019），doc/MCP2515.pdf；页码为手册印刷页码。
// 结构：SPI从机接口 → 寄存器与3个发送缓冲、2个接收缓冲 → CAN协议引擎（按帧建模）；INT、RXnBF、TXnRTS为信号端口。
// SPI：TLM-2.0目标套接字，一次b_transport = 一次CS低电平期间的全部传输（CS低→CS高），在片选撤销时刻由总线调用，p.65–70。
//   通用载荷：address = 片选掩码（本器件只有一个CS，总线选中后才调用，模型不比较）；command = 写；data = MOSI字节。
//   data[0]为指令字节：RESET C0h、READ 03h、READ RX BUFFER 1001 0nm0、WRITE 02h、LOAD TX BUFFER 0100 0abc、
//   RTS 1000 0nnn、READ STATUS A0h、RX STATUS B0h、BIT MODIFY 05h；其后为地址、数据或哑字节，格式见各指令（p.65–70）。
//   扩展SpiExtension给出SPI模式（只支持0,0与1,1）、位序（只支持MSB先发）和SCK频率；目标把SO上的字节写入扩展的miso。
//   响应：复位中、振荡器起振定时器(OST)未结束、模式或位序不支持 → TLM_ADDRESS_ERROR_RESPONSE（不应答，miso留空，总线按全1处理）；否则 TLM_OK_RESPONSE。
// CAN：点对点，两个套接字，每次b_transport = 一整帧CAN 2.0B（标准或扩展、数据或远程），载荷无数据，帧内容在扩展CanExtension中。
//   can_tx（发起）：本器件发送。发送方负责帧时间：本器件在帧发完（EOF结束）时调用，目标（总线或对端）把应答结果写入扩展的ack。
//   can_rx（目标）：对端发来的帧，由发送方在帧结束时调用；本器件在可应答的模式下把ack置1（多个接收者对ack取或）。
//   ack=false即没有任何节点应答：发送方得到应答错误（p.47）。仲裁、多节点冲突由外部总线模型负责，本器件不建模。
// 引脚：int_n（低有效，开漏逻辑电平）、rxbf_n/rxbf_oe（RX0BF、RX1BF，按BFPCTRL为中断脚、数字输出或高阻）、
//       txrts_n（TX0RTS–TX2RTS输入，内部上拉；RTS模式下下降沿请求发送）、reset_n（RESET，低有效）。
// 时间：SPI每字节8个SCK；CAN帧时间 = 帧位数（含实际位填充）× 位时间，位时间 = (1+PRSEG+1+PHSEG1+1+PS2) × TQ，
//       TQ = 2×(BRP+1)/FOSC（p.40–45）；帧间隔3位。b_transport内用wait()推进时间，须在SC_THREAD中调用。
//       json中timing_enabled为false时，所有传输时间、起振时间和能耗为0，只检查功能。
// 参数：全部来自json/mcp2515.json。
#ifndef MCP2515_H
#define MCP2515_H

#include <cstdint>
#include <string>
#include <vector>
#include <systemc>
#include <tlm.h>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

class MCP2515 : public sc_core::sc_module {
public:
    // SPI传输的附加信息（与mcp23s17、sc18is606同一约定）；目标从这里读取模式、位序、SCK，并把SO字节写回miso
    struct SpiExtension : tlm::tlm_extension<SpiExtension> {
        unsigned mode = 0;          // SPI模式，CPOL:CPHA编码0–3；本器件只接受0（0,0）与3（1,1），p.65
        bool lsb_first = false;     // true=先发最低位；本器件只支持MSB先发，为true时不应答
        double sclk_hz = 0;         // 本次传输的SCK频率，Hz；每字节按8个SCK计时；手册最高10 MHz（表13-6，p.77）
        std::vector<uint8_t> miso;  // 目标填写：与data等长；指令与地址字节位置为0xFF（SO高阻）；未应答时留空，总线按全1处理

        tlm::tlm_extension_base* clone() const override { return new SpiExtension(*this); }
        void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const SpiExtension&>(e); }
    };

    // 一整帧CAN 2.0B，p.7–13；can_tx与can_rx共用
    struct CanExtension : tlm::tlm_extension<CanExtension> {
        bool extended = false;      // 扩展帧（29位标识符，IDE=1）；false为标准帧（11位）
        uint32_t id = 0;            // 标识符：标准帧11位；扩展帧29位 = 基本ID(11位)<<18 | 扩展ID(18位)
        bool rtr = false;           // 远程帧（RTR位隐性），无数据场
        uint8_t dlc = 0;            // 数据长度码0–15；大于8时只传8字节（寄存器3-7注，p.22）
        uint8_t data[8] = {};       // 数据字节，只有前min(dlc,8)个有效，远程帧无
        bool ack = false;           // 应答：接收方（可应答的模式）置1，发送方据此判断应答错误；多个接收方取或

        tlm::tlm_extension_base* clone() const override { return new CanExtension(*this); }
        void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const CanExtension&>(e); }
    };

    tlm_utils::simple_target_socket<MCP2515> spi;      // SPI从机接口；一次b_transport=一次CS低电平期间的传输，须在SC_THREAD中调用（内部会wait）
    tlm_utils::simple_initiator_socket<MCP2515> can_tx;  // CAN发送：每帧一次事务，在帧发完时由发送引擎调用，ack由目标写回
    tlm_utils::simple_target_socket<MCP2515> can_rx;   // CAN接收：对端每帧一次事务，收到即做验收滤波；不等待
    sc_core::sc_out<bool> int_n;                       // INT引脚，低有效；CANINTF与CANINTE相与非零时为0（p.51）；外部上拉，这里给逻辑电平
    sc_core::sc_out<sc_dt::sc_uint<2>> rxbf_n;         // RX0BF（bit0）、RX1BF（bit1）输出电平；中断模式低有效，数字输出模式取BnBFS（p.24–25，表4-1）
    sc_core::sc_out<sc_dt::sc_uint<2>> rxbf_oe;        // 1=该RXnBF引脚被驱动；BnBFE=0时为高阻（0）
    sc_core::sc_in<sc_dt::sc_uint<3>> txrts_n;         // TX0RTS–TX2RTS引脚电平（bit0–2），内部上拉100 kΩ，未驱动应给1；RTS模式下下降沿请求发送（p.16）
    sc_core::sc_in<bool> reset_n;                      // RESET引脚，低有效；为低时寄存器取复位值、进入配置模式、不应答，释放后再等OST（p.57）

    SC_HAS_PROCESS(MCP2515);
    MCP2515(sc_core::sc_module_name name, const std::string& config_file);  // 构造时读取并检查json，失败抛异常

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);  // SPI入口；delay不使用，时间由wait体现
    void can_rx_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);  // can_rx入口：对端的一帧；不等待，delay不使用

    // 外部可读信息（取自json，构造时缓存，在.cpp中实现）
    std::string get_name() const;  // 器件名称
    double get_version() const;    // 模型版本，未发布版本为0.x
    double get_latency() const;    // 典型延迟，ns；此处为振荡器起振定时器128个TOSC（默认16 MHz时为8 µs），p.55
    double get_power() const;      // 典型工作功耗，mW；VDD×IDD典型值
    double get_area() const;       // 封装占板面积，mm²，不是裸片面积

    // 可测性接口（无副作用）
    uint8_t reg(unsigned a) const;               // 按SPI READ的规则读寄存器（滤波器与屏蔽在非配置模式读0），不触发任何清除；a≥80h读0
    unsigned mode() const;                       // 当前工作模式，CANSTAT.OPMOD：0正常、1睡眠、2回环、3只听、4配置，p.59–60
    unsigned tec() const;                        // 发送错误计数
    sc_core::sc_time bit_time() const;           // 当前CNF1–3确定的名义位时间，p.39–45；功能运行时为0
    static unsigned frame_bits(const CanExtension& f);  // 一帧从SOF到EOF结束的位数，含按实际位填充的填充位，p.9–13、p.39
    bool tx_busy() const;                        // 有一帧正在发送（含等待帧间隔之前的帧时间）
    double energy_nj();                          // 累计能耗，nJ；timing_enabled为false时恒为0

private:
    enum Mode { kNormal = 0, kSleep = 1, kLoopback = 2, kListen = 3, kConfig = 4 };  // CANSTAT.OPMOD编码，p.61
    // 寄存器地址，表11-1，p.63；每行的xEh、xFh是CANSTAT、CANCTRL的镜像
    enum Addr : unsigned {
        kBfpctrl = 0x0C, kTxrtsctrl = 0x0D, kTec = 0x1C, kRec = 0x1D,
        kCnf3 = 0x28, kCnf2 = 0x29, kCnf1 = 0x2A, kCaninte = 0x2B, kCanintf = 0x2C, kEflg = 0x2D,
        kTxb0 = 0x30, kTxb1 = 0x40, kTxb2 = 0x50, kRxb0 = 0x60, kRxb1 = 0x70
    };
    // CANINTF/CANINTE各位，寄存器7-1、7-2，p.53–54
    enum IntBit : uint8_t { kRx0 = 0x01, kRx1 = 0x02, kTx0 = 0x04, kTx1 = 0x08, kTx2 = 0x10, kErr = 0x20, kWak = 0x40, kMerr = 0x80 };

    // ---- 基本信息（json）----
    std::string name_;            // 器件名称
    double version_ = 0;          // 模型版本
    double latency_ns_ = 0;       // 典型延迟，ns
    double power_mw_ = 0;         // 典型工作功耗，mW
    double area_mm2_ = 0;         // 封装占板面积，mm²

    // ---- 功能配置与性能参数（json）----
    bool timing_enabled_ = true;  // false时传输时间、起振时间和能耗全部为0，用于只检查功能
    double fosc_hz_ = 0;          // OSC1振荡器频率，Hz；位时间与OST由它决定，p.40、表13-2 p.75
    unsigned ost_cycles_ = 128;   // 起振定时器长度，OSC1周期数：上电、复位、从睡眠唤醒后保持复位，p.55、p.59
    unsigned ifs_bits_ = 3;       // 帧间隔（intermission）位数，p.8
    double vdd_ = 0;              // 供电电压，V；与下面两个电流的条件一致
    double idd_active_ua_ = 0;    // 非睡眠状态的工作电流，uA；首页给出典型值5 mA
    double idd_sleep_ua_ = 0;     // 睡眠电流，uA；首页给出典型值1 uA

    // ---- 器件状态 ----
    // 滤波器与屏蔽：每组SIDH、SIDL、EID8、EID0四个字节，只有配置模式可写、可读，p.33、p.35–38
    uint8_t filt_[6][4] = {};     // RXF0–RXF5，复位值手册为x，模型取0
    uint8_t mask_[2][4] = {};     // RXM0、RXM1，复位0
    // 发送缓冲：[n][0]=TXBnCTRL，[1..5]=SIDH SIDL EID8 EID0 DLC，[6..13]=D0–D7，p.18–22
    uint8_t txb_[3][14] = {};     // TXBnCTRL中只存TXREQ(bit3)与TXP(bit1:0)，ABTF/MLOA/TXERR存在txf_中
    uint8_t txf_[3] = {};         // 每个发送缓冲的ABTF(bit6)、MLOA(bit5)、TXERR(bit4)，p.18
    // 接收缓冲：[n][0]=RXBnCTRL中的RXM(bit6:5)与BUKT(bit2，仅RXB0)，[1..5]=SIDH SIDL EID8 EID0 DLC，[6..13]=D0–D7，p.27–32
    uint8_t rxb_[2][14] = {};     // 接收到的帧内容，只读
    uint8_t rxfilhit_[2] = {};    // 每个接收缓冲的滤波器命中号：RXB0为0/1，RXB1为0–5（回滚时为0/1），p.27–28
    bool rxrtr_[2] = {};          // RXBnCTRL.RXRTR：收到的是远程帧，p.27
    uint8_t bfpctrl_ = 0;         // BFPCTRL：B1BFS B0BFS B1BFE B0BFE B1BFM B0BFM，位5:0，p.29
    uint8_t txrtsctrl_ = 0;       // TXRTSCTRL中的B2RTSM:B0RTSM（位2:0），仅配置模式可写，p.19
    uint8_t cnf1_ = 0, cnf2_ = 0, cnf3_ = 0;  // 位时间配置，仅配置模式可写，p.44–45；CNF3只存SOF、WAKFIL、PHSEG2
    uint8_t canctrl_ = 0x87;      // CANCTRL：REQOP(7:5) ABAT(4) OSM(3) CLKEN(2) CLKPRE(1:0)；复位87h，p.60
    uint8_t caninte_ = 0;         // CANINTE：中断使能，p.53
    uint8_t canintf_ = 0;         // CANINTF：中断标志，p.54
    uint8_t eflg_ = 0;            // EFLG中的RX1OVR(bit7)、RX0OVR(bit6)，由MCU清除；其余位由tec_/rec_算出，p.50
    unsigned tec_ = 0, rec_ = 0;  // 发送、接收错误计数，p.49；进入配置或只听模式时清0
    uint8_t err_prev_ = 0;        // 上一次由计数器算出的EFLG位[5:0]，用于判断错误状态是否变化而置ERRIF，p.52
    Mode mode_ = kConfig;         // 实际工作模式；CANCTRL.REQOP是请求，实际切换在没有帧发送时才发生，p.59
    bool mode_pending_ = false;   // 有等待执行的模式请求（发送中）
    bool tx_busy_ = false;        // 一帧正在发送（引擎线程内）
    int tx_buf_ = -1;             // 正在发送的缓冲号
    bool tx_abort_ = false;       // 正在发送的帧被请求中止（清TXREQ或ABAT）：它若发送失败就不再重发，p.16
    bool abat_ = false;           // 等价canctrl_.ABAT，p.16
    uint8_t rts_prev_ = 7;        // 上一次采样的TXnRTS引脚电平，用于检测下降沿
    unsigned epoch_ = 0;          // 复位计数；进行中的发送等待后发现它变化，即知被复位打断
    sc_core::sc_time ready_at_;   // 此时刻之前处于复位（OST），不应答SPI与CAN；复位释放或唤醒后设为现在+OST，p.55
    sc_core::sc_event tx_ev_;     // 唤醒发送引擎：TXREQ、模式、ABAT变化，或功能运行中应答错误后的重试条件
    sc_core::sc_event reset_ev_;  // 复位：打断发送引擎的等待
    sc_core::sc_event pins_ev_;   // 触发drive_pins：中断、RXnBF状态可能改变
    double power_now_mw_ = 0;     // 当前状态的功率，mW
    double energy_nj_ = 0;        // 累计能耗，nJ
    sc_core::sc_time power_since_ = sc_core::SC_ZERO_TIME;  // 当前功率从何时开始，用于积分

    // ---- 内部函数 ----
    void load_config(const std::string& config_file);  // 读json并检查valid_range，缺字段或越界抛异常
    void do_reset();                                   // 硬件或SPI复位：寄存器取复位值，配置模式，打断发送，p.57、p.65
    void on_reset();                                   // SC_METHOD：reset_n变化；低→复位，高→重新计OST
    void on_rts_pins();                                // SC_METHOD：txrts_n变化；RTS模式下的下降沿置TXREQ，p.16
    void drive_pins();                                 // SC_METHOD：INT与RXnBF的唯一驱动者，p.24–25、p.51
    void tx_thread();                                  // SC_THREAD：发送引擎，按优先级逐帧发送，p.15–17
    void spi_wait(unsigned sck_cycles, double hz);     // 按SCK推进时间；timing_enabled为false时不推进
    bool spi_frame(const unsigned char* data, unsigned len, SpiExtension& ext);  // 一次CS低电平期间的传输，p.65–70
    uint8_t read_reg(unsigned a) const;                // 寄存器读（表11-1、各寄存器定义），无副作用
    void write_reg(unsigned a, uint8_t v, uint8_t m);  // 寄存器写；m为实际改变的位掩码（BIT MODIFY为掩码，WRITE为FFh）；只读位与配置模式限制在此处理
    uint8_t status_byte() const;                       // READ STATUS，p.70
    uint8_t rx_status_byte() const;                    // RX STATUS，p.70
    bool bit_modifiable(unsigned a) const;             // 表11-1中可BIT MODIFY的寄存器（阴影），p.63、p.66
    void request_mode(unsigned req);                   // CANCTRL.REQOP写入：没有帧在发就立即切换，否则等发送结束，p.59
    void enter_mode(Mode m);                           // 切换到模式m：清错误计数、睡眠与唤醒的处理，p.59–60
    void wake_up();                                    // 从睡眠唤醒：进入只听模式，起振定时器重新计时，p.59
    void request_tx(unsigned n);                       // 置TXBnCTRL.TXREQ（SPI写、RTS指令或TXnRTS引脚），清ABTF/MLOA/TXERR，p.15
    void abort_pending();                              // ABAT置位：中止所有尚未开始的待发缓冲，置ABTF，p.16
    int pick_tx() const;                               // 选下一个发送缓冲：TXREQ置位中TXP最高，同级编号大者先发，无则-1，p.15
    bool can_transmit_now() const;                     // 发送条件：正常或回环模式、非ABAT、OST已过
    CanExtension load_tx_frame(unsigned n) const;      // 把发送缓冲n的寄存器组装成帧，p.18–22
    void tx_finish(unsigned n, bool ok);               // 一帧发送完成：成功清TXREQ置TXnIF；失败置TXERR/MERRF，单次发送模式或中止时清TXREQ，p.15–16、p.47
    void rx_deliver(const CanExtension& f);            // 一帧进入接收路径：验收滤波、写接收缓冲、滚转、溢出、标志，p.23–26、p.33–34
    bool filter_match(const CanExtension& f, unsigned filt, unsigned mask, int& hit) const;  // 滤波器filt与屏蔽mask匹配，p.33、表4-2
    void set_flag(uint8_t bits);                       // 置CANINTF位并刷新引脚，p.51
    void update_error_flags();                         // 由tec_/rec_算EFLG警告与被动位，状态变化时置ERRIF，p.49–50
    uint8_t eflg_value() const;                        // EFLG读出值：存的溢出位 | 由计数器算出的位
    unsigned icod() const;                             // ICOD[2:0]：最高优先级的已使能中断，表7-1，p.51
    sc_core::sc_time tq() const;                       // 一个时间量子TQ = 2×(BRP+1)/FOSC，p.40
    sc_core::sc_time ost() const;                      // 起振定时器时间，OST周期数/FOSC，p.55
    bool config_mode() const { return mode_ == kConfig; }  // 配置模式：滤波器、屏蔽、CNF、TXRTSCTRL的读写条件，p.59
    void set_power();                                  // 按是否睡眠重算当前功率，p.1
    void account();                                    // 把当前功率对经过的时间积分进energy_nj_
    void tx_wait(sc_core::sc_time t, unsigned epoch, bool& interrupted);  // 发送引擎的等待；被复位打断时interrupted=true
};

#endif
