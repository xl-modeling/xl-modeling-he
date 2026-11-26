#ifndef RTC_DIVIDER_H
#define RTC_DIVIDER_H

#include <systemc>

#include "utils/traceable.h"
#include "RtcRegisters.h"

// ============================================================
// DS3231 分频链 + INT/SQW 与 32kHz 输出
//   - 时钟源：片内 32.768kHz 振荡器（TCXO，由顶层产生，频率偏差与温度补偿未建模）
//   - 15 位计数器：1Hz 取 bit14（下降沿推进日历），1.024kHz / 4.096kHz / 8.192kHz 取 bit4 / bit2 / bit1
//   - INT/SQW（开漏，释放时为 true）：
//       INTCN = 0：按 RS2:RS1 输出 1Hz / 1.024kHz / 4.096kHz / 8.192kHz 方波
//       INTCN = 1：(A1F & A1IE) | (A2F & A2IE) 时拉低（中断），否则释放
//   - 32kHz（开漏，释放时为 true）：EN32kHz = 1 时输出 32.768kHz，否则释放（高阻，外部上拉为高）
//   - 振荡器在 VCC 供电时始终运行（EOSC 仅在电池供电时生效，电池供电未建模），无 DS1307 的 CH 停振位
//
// 数据来源：Maxim Integrated, DS3231, 19-5170 Rev 8（doc/DS3231_cn.pdf）
//   - Control Register (0Eh)：RS2/RS1 方波频率、INTCN、A1IE/A2IE、EOSC
//   - Status Register (0Fh)：EN32kHz、A1F/A2F
//   - 写秒寄存器复位分频链：Clock and Calendar
// ============================================================
SC_MODULE(RtcDivider)
    , public TraceableSC
{
public:
    sc_core::sc_in<bool>    osc;        // 片内 32.768kHz 振荡器
    sc_core::sc_out<bool>   clk_1hz;    // 1Hz，下降沿触发秒更新
    sc_core::sc_out<bool>   int_sqw;    // INT/SQW 输出（开漏，释放时为 true）
    sc_core::sc_out<bool>   out32k;     // 32kHz 输出（开漏，释放时为 true）
    sc_core::sc_port<RtcRegFile::IF> inf;

    SC_HAS_PROCESS(RtcDivider);
    explicit RtcDivider(sc_core::sc_module_name nm)
        : osc("osc"), clk_1hz("clk_1hz"), int_sqw("int_sqw"), out32k("out32k"), inf("inf")
    {}

    void end_of_elaboration() override{
        SC_METHOD(posedge_osc_or_reset);
        sensitive << osc.posedge_event() << m_reset;

        SC_METHOD(any_cnt);
        sensitive << m_cnt.value_changed_event();

        SC_METHOD(any_out);
        sensitive << inf->default_event() << osc << clk_1hz.value_changed_event()
                  << m_clk_1_024khz.value_changed_event() << m_clk_4_096khz.value_changed_event() << m_clk_8_192khz.value_changed_event();
    }

    void trace_me(sc_core::sc_trace_file* tf) override{
        TRACE_SC_SIGNAL(clk_1hz);
        TRACE_SC_SIGNAL(int_sqw);
        TRACE_SC_SIGNAL(out32k);
        TRACE_SC_SIGNAL(m_cnt);
        TRACE_SC_SIGNAL(m_clk_1_024khz);
        TRACE_SC_SIGNAL(m_clk_4_096khz);
        TRACE_SC_SIGNAL(m_clk_8_192khz);
    }

    void reset(){ m_reset.notify(); }
private:
    void posedge_osc_or_reset(){
        if(m_reset.triggered())
            m_cnt = 0;
        else
            m_cnt = (m_cnt.read() + 1) & 0x7FFF;
    }

    void any_cnt(){
        const unsigned c = m_cnt.read();
        clk_1hz = (c >> 14) & 0x01;
        m_clk_8_192khz = (c >> 1) & 0x01;
        m_clk_4_096khz = (c >> 2) & 0x01;
        m_clk_1_024khz = (c >> 4) & 0x01;
    }

    void any_out(){
        using R = RtcRegFile;
        const unsigned ctrl = inf->read(R::REG_CONTROL);
        const unsigned stat = inf->read(R::REG_STATUS);

        if(ctrl & R::CTRL_INTCN){
            const bool irq = ((stat & R::STAT_A1F) && (ctrl & R::CTRL_A1IE)) || ((stat & R::STAT_A2F) && (ctrl & R::CTRL_A2IE));
            int_sqw = !irq;                                 // 中断低有效
        } else {
            switch((ctrl >> 3) & 0x03){                     // RS2:RS1
                case 0b00: int_sqw = clk_1hz.read();          break;
                case 0b01: int_sqw = m_clk_1_024khz.read();   break;
                case 0b10: int_sqw = m_clk_4_096khz.read();   break;
                default:   int_sqw = m_clk_8_192khz.read();   break;
            }
        }
        out32k = (stat & R::STAT_EN32KHZ) ? osc.read() : true;
    }

    sc_core::sc_event m_reset;
    sc_core::sc_signal<unsigned> m_cnt;
    sc_core::sc_signal<bool> m_clk_1_024khz;
    sc_core::sc_signal<bool> m_clk_4_096khz;
    sc_core::sc_signal<bool> m_clk_8_192khz;
};

#endif // RTC_DIVIDER_H
