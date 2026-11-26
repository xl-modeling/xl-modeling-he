#ifndef DS3231_H
#define DS3231_H

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include "utils/configurable.h"
#include "utils/traceable.h"

#include "RtcRegisters.h"
#include "RtcDivider.h"
#include "RtcControl.h"

// ============================================================
// DS3231 实时时钟顶层（由 DS1307 的 RealTimeClock 模型改写）
//
//   片内 TCXO 32.768kHz ──▶ RtcDivider ──1Hz──▶ RtcControl ◀── i2c_slave (TLM)
//                              │                    │（日历、闹钟 → A1F/A2F）
//                              ├▶ INT/SQW            │
//                              └▶ 32kHz        RtcRegFile（00h ~ 12h）
//   - I2C 接口用 TLM-2.0 模拟，按字节访问，支持多字节突发（地址递增）
//       - 延迟按 I2C 帧折算：写 (2 + n) 字节、读 (3 + n) 字节，每字节 9 个 SCL 周期（8 位数据 + ACK）
//   - 写秒寄存器时，复位分频链
//   - 寄存器 00h ~ 12h，访问越界返回 TLM_ADDRESS_ERROR_RESPONSE
//   - 写入规则：
//       状态寄存器 0Fh：OSF、A2F、A1F 只能写 0 清除（写 1 不改变），EN32kHz 可读写，BSY 只读
//       控制寄存器 0Eh：CONV 写 1 时温度转换立即完成（温度为固定值），读回为 0；其余位可读写
//       温度寄存器 11h、12h 只读，固定为 25.00°C（0x19、0x00），温度转换与 64s 周期转换未建模
//       老化寄存器 10h 可读写，仅存储，不影响振荡频率
//   - 上电默认值：时间 01/01/00 星期 1 00:00:00，控制 0x1C（INTCN = 1），状态 0x88（OSF = 1，EN32kHz = 1）
//   - 未建模：VCC / VBAT 电源切换（EOSC、BBSQW 仅存储）、RST 引脚与按键去抖、振荡器频率偏差与温度补偿、老化校准
//   - 对外提供 name / version / latency / power / area 读取接口（数值来自 json）
//
// 数据来源：Maxim Integrated, DS3231 Extremely Accurate I2C-Integrated RTC/TCXO/Crystal, 19-5170 Rev 8（doc/DS3231_cn.pdf）
//   - 引脚与结构：Typical Operating Circuit、Pin Description、Block Diagram
//   - I2C：fSCL 0 ~ 400kHz（AC Electrical Characteristics，Fast mode）
//   - 寄存器与上电默认值：Figure 1. Timekeeping Registers、Control Register (0Eh)、Status Register (0Fh)
//   - 功耗：ICCA = 200µA（VCC = 3.63V，SCL = 400kHz）× VCC 3.3V = 0.66mW（Electrical Characteristics）
// ============================================================

SC_MODULE(DS3231)
    , public Configurable<DS3231>
    , public TraceableSC
{
public:
    sc_core::sc_out<bool> int_sqw;          // INT/SQW 输出（开漏，释放时为 true）
    sc_core::sc_out<bool> out32k;           // 32kHz 输出（开漏，释放时为 true）
    tlm_utils::simple_target_socket<DS3231> i2c_slave;

    CFGS_DECLARE(
        std::string module_name;
        double version;
        double i2c_scl_frequency_hz;  // I2C SCL 时钟频率，用于折算访问延迟
        double osc_frequency_hz;      // 片内振荡器频率
        double latency_us;            // 单字节 I2C 访问延迟 (us)
        double power_mw;              // 功耗 (mW)
        double area_mm2;              // 面积 (mm²)
    );

    // json 为扁平格式（各字段 {type, value, unit, editable}），不含 meta/parameter/configuration，
    // 因此不使用 CFGS_BEGIN/CFGS_END，直接读取顶层字段
    CFGS_FUNC_DECLARE{
        std::ifstream f(json_path, std::ios::in);
        if (!f.is_open())
            throw std::runtime_error(std::string("Cannot open file: ") + json_path);

        nlohmann::json j = nlohmann::json::parse(f);
        configs cfgs;
        cfgs.module_name = j.at("name").at("value");
        cfgs.version = j.at("version").at("value");
        cfgs.i2c_scl_frequency_hz = j.at("i2c_scl_frequency_hz").at("value");
        cfgs.osc_frequency_hz = j.at("osc_frequency_hz").at("value");
        cfgs.latency_us = j.at("latency").at("value");
        cfgs.power_mw = j.at("power").at("value");
        cfgs.area_mm2 = j.at("area").at("value");
        return cfgs;
    }

    DS3231(sc_core::sc_module_name nm, const configs& cfgs)
        : int_sqw("int_sqw"), out32k("out32k"), i2c_slave("i2c_slave"), m_cfgs(cfgs)
        , i2c_latency(9 / cfgs.i2c_scl_frequency_hz, sc_core::SC_SEC)
        , m_reginf("RtcRegInf"), m_clk_1hz("clk_1hz")
        , m_osc("osc", sc_core::sc_time(1.0 / cfgs.osc_frequency_hz, sc_core::SC_SEC))
        , m_control("RtcControl")
        , m_divider("RtcDivider")
        , m_regfile("RtcRegfile", {
              0x00, 0x00, 0x00, 0x01, 0x01, 0x01, 0x00,   // 上电默认 01/01/00 星期 1 00:00:00，24 小时制
              0x00, 0x00, 0x00, 0x00,                     // 闹钟 1
              0x00, 0x00, 0x00,                           // 闹钟 2
              0x1C,                                       // 控制：RS2 = RS1 = 1，INTCN = 1
              0x88,                                       // 状态：OSF = 1，EN32kHz = 1
              0x00,                                       // 老化偏移
              0x19, 0x00                                  // 温度 25.00°C
          })
    {
        i2c_slave.register_b_transport(this, &DS3231::b_transport);
        m_reginf.bind(m_regfile.inf);

        m_control.clk_1hz(m_clk_1hz);
        m_control.inf.bind(m_regfile.inf);

        m_divider.osc(m_osc);
        m_divider.clk_1hz(m_clk_1hz);
        m_divider.int_sqw(int_sqw);
        m_divider.out32k(out32k);
        m_divider.inf.bind(m_regfile.inf);
    }

    const std::string& get_name() const { return m_cfgs.module_name; }
    double get_version() const { return m_cfgs.version; }
    double get_latency() const { return m_cfgs.latency_us; }   // us
    double get_power() const { return m_cfgs.power_mw; }       // mW
    double get_area() const { return m_cfgs.area_mm2; }        // mm²

    void trace_me(sc_core::sc_trace_file* tf) override{
        TRACE_SC_SIGNAL(int_sqw);
        TRACE_SC_SIGNAL(out32k);
        m_control.trace_me(tf);
        m_divider.trace_me(tf);
        m_regfile.trace_me(tf);
    }

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay){
        using R = RtcRegFile;
        uint64_t addr = trans.get_address();
        uint8_t* data = trans.get_data_ptr();
        uint32_t len = trans.get_data_length();
        uint32_t width = trans.get_streaming_width();

        assert(width == 1);
        /* 越界访问 */
        if(addr + len > R::REG_COUNT){
            trans.set_response_status(tlm::tlm_response_status::TLM_ADDRESS_ERROR_RESPONSE);
            return;
        }

        if(trans.get_command() == tlm::tlm_command::TLM_WRITE_COMMAND){
            delay += 2 * i2c_latency;
            for(size_t i = addr; i < addr + len; i++){
                write_reg(i, data[i - addr]);
                delay += i2c_latency;
            }
            /* 写秒寄存器复位分频链 */
            if(addr == R::REG_SEC){
                if(m_clk_1hz.read())            // 复位产生的下降沿不推进日历
                    m_control.skip_next();
                m_divider.reset();
            }
            trans.set_response_status(tlm::tlm_response_status::TLM_OK_RESPONSE);
        }

        if(trans.get_command() == tlm::tlm_command::TLM_READ_COMMAND){
            delay += 3 * i2c_latency;
            for(size_t i = addr; i < addr + len; i++){
                data[i - addr] = m_reginf->read(i);
                delay += i2c_latency;
            }
            trans.set_response_status(tlm::tlm_response_status::TLM_OK_RESPONSE);
        }
    }
private:
    // 按寄存器的写入规则写入
    void write_reg(size_t addr, uint8_t v){
        using R = RtcRegFile;
        switch(addr){
            case R::REG_STATUS: {
                const uint8_t old = m_reginf->read(addr);
                const uint8_t flags = R::STAT_OSF | R::STAT_A2F | R::STAT_A1F;
                // 标志位只能写 0 清除；EN32kHz 可读写；BSY 只读（温度转换未建模，恒为 0）
                m_reginf->write(addr, (old & v & flags) | (v & R::STAT_EN32KHZ));
                break;
            }
            case R::REG_CONTROL:
                m_reginf->write(addr, v & ~R::CTRL_CONV);           // 温度转换立即完成，CONV 读回 0
                break;
            case R::REG_TEMP_MSB:
            case R::REG_TEMP_LSB:
                break;                                              // 只读
            default:
                m_reginf->write(addr, v);
        }
    }

    configs m_cfgs;
    sc_core::sc_time i2c_latency;

    sc_core::sc_port<RtcRegFile::IF> m_reginf;
    sc_core::sc_signal<bool> m_clk_1hz;
    sc_core::sc_clock m_osc;                // 片内 32.768kHz 振荡器
    // 子模块
    RtcControl m_control;
    RtcDivider m_divider;
    RtcRegFile m_regfile;
};

#endif // DS3231_H
