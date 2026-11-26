#include "DS3231.h"

#include "utils/simulator.h"
#include "utils/verification.h"

#include "tlm_utils/simple_initiator_socket.h"

#include <initializer_list>
#include <vector>

using namespace sc_core;

// ============================================================
// DS3231 功能测试：TLM 主机 + 场景激励 + 自检（片内 32.768kHz 振荡器，无外接晶振）
//   1. 模型信息接口；上电默认寄存器（00h ~ 12h）；振荡器上电即运行（无 CH 位）；INT/SQW 释放、32kHz 输出
//   2. 日历：跨日、闰年 / 平年 2 月、30 天月份、12 小时制（11AM→12PM、12PM→1PM、11PM→12AM、12AM→1AM）、
//      Century 位（99 → 00 时翻转）
//   3. 写秒寄存器复位分频链；1Hz 下降沿推进日历
//   4. INTCN = 0 时 SQW 1Hz / 1.024kHz / 4.096kHz / 8.192kHz
//   5. 状态寄存器（OSF / A1F / A2F 只能写 0，EN32kHz 可读写）、控制寄存器 CONV、温度寄存器只读、老化寄存器
//   6. 32kHz：EN32kHz = 1 输出 32.768kHz，= 0 时释放
//   7. 闹钟 1：秒匹配 + A1IE 拉低 INT、清 A1F 释放 INT；A1IE = 0 时只置标志；日期 + 时分秒匹配；星期 + 时分秒匹配
//      闹钟 2：分匹配 + A2IE；每分钟；INTCN = 0 时输出方波而非中断
//   8. 越界访问；I2C 访问延迟（SCL = 400kHz）
// ============================================================
SC_MODULE(Simulator)
    , public AbstractSimulator
{
public:
    sc_signal<bool> int_sqw;
    sc_signal<bool> out32k;

    tlm_utils::simple_initiator_socket<Simulator> i2c_master;

    SC_HAS_PROCESS(Simulator);
    explicit Simulator(sc_module_name name)
        : sc_module(name)
        , int_sqw("int_sqw"), out32k("out32k"), i2c_master("i2c_master")
        , m_fail(0)
    {
        m_tf = sc_create_vcd_trace_file("wave");

        m_cfgs = DS3231::get_configs_from_json("../../json/DS3231.json");
        m_rtc = new DS3231(m_cfgs.module_name.c_str(), m_cfgs);

        m_rtc->int_sqw(int_sqw);
        m_rtc->out32k(out32k);
        i2c_master.bind(m_rtc->i2c_slave);

        m_rtc->trace_me(m_tf);

        SC_THREAD(testbench);
    }

    ~Simulator(){
        sc_close_vcd_trace_file(m_tf);
        delete m_rtc;
    }
private:
    using R = RtcRegFile;

    tlm::tlm_response_status i2c_access(tlm::tlm_command cmd, uint64_t addr, uint8_t* data, uint32_t len, sc_core::sc_time& delay){
        tlm::tlm_generic_payload payload;
        payload.set_command(cmd);
        payload.set_address(addr);
        payload.set_streaming_width(sizeof(uint8_t));
        payload.set_data_ptr(data);
        payload.set_data_length(len);
        payload.set_response_status(tlm::tlm_response_status::TLM_INCOMPLETE_RESPONSE);
        i2c_master->b_transport(payload, delay);
        return payload.get_response_status();
    }
    tlm::tlm_response_status i2c_write(uint64_t addr, uint8_t* data, uint32_t len){
        sc_core::sc_time delay = sc_core::SC_ZERO_TIME;
        return i2c_access(tlm::tlm_command::TLM_WRITE_COMMAND, addr, data, len, delay);
    }
    tlm::tlm_response_status i2c_read(uint64_t addr, uint8_t* data, uint32_t len){
        sc_core::sc_time delay = sc_core::SC_ZERO_TIME;
        return i2c_access(tlm::tlm_command::TLM_READ_COMMAND, addr, data, len, delay);
    }
    // 便捷读写（断言访问成功）
    void wr(uint64_t addr, std::initializer_list<uint8_t> bytes){
        std::vector<uint8_t> v(bytes);
        auto r = i2c_write(addr, v.data(), v.size());
        assert(r == tlm::tlm_response_status::TLM_OK_RESPONSE); (void)r;
    }
    uint8_t rd(uint64_t addr){
        uint8_t v = 0;
        auto r = i2c_read(addr, &v, 1);
        assert(r == tlm::tlm_response_status::TLM_OK_RESPONSE); (void)r;
        return v;
    }
    void rd_time(uint8_t* t){
        auto r = i2c_read(R::REG_SEC, t, 7);
        assert(r == tlm::tlm_response_status::TLM_OK_RESPONSE); (void)r;
    }
    // 设置时间（写秒寄存器同时复位分频链），等待 dt 后读回 7 个时间寄存器与金值比较
    void time_case(const char* what, std::initializer_list<uint8_t> set, std::initializer_list<uint8_t> gold, double dt = 2.5){
        wr(R::REG_SEC, set);
        wait(dt, SC_SEC);
        uint8_t t[7] = {0};
        rd_time(t);
        std::vector<uint8_t> g(gold);
        check_vec(what, t, g.data(), 7, 0, "", m_fail);
    }

    // 测量信号两个相邻上升沿的间隔，返回频率 (Hz)
    double measure_freq(sc_signal<bool>& s){
        wait(s.posedge_event());
        sc_core::sc_time t0 = sc_core::sc_time_stamp();
        wait(s.posedge_event());
        return 1.0 / (sc_core::sc_time_stamp() - t0).to_seconds();
    }

    DS3231::configs m_cfgs;
    size_t m_fail;
    sc_trace_file* m_tf;
    DS3231* m_rtc;

    void testbench(){
        auto bcd2bin = [](uint8_t v){ return 10 * ((v >> 4) & 0x7) + (v & 0x0f); };

        {
            info("模型信息接口");
            info((std::string("name: ") + m_rtc->get_name()).c_str());
            check("version", m_rtc->get_version(), m_cfgs.version, 0, "", m_fail);
            check("latency（单字节 I2C 访问）", m_rtc->get_latency(), m_cfgs.latency_us, 0, "us", m_fail);
            check("power", m_rtc->get_power(), m_cfgs.power_mw, 0, "mW", m_fail);
            check("area", m_rtc->get_area(), m_cfgs.area_mm2, 0, "mm2", m_fail);
        }

        {
            info("上电默认值：01/01/00 星期1 00:00:00，控制 0x1C，状态 0x88，温度 25.00°C");
            uint8_t read[19] = {0};
            assert(i2c_read(0x00, read, 19) == tlm::tlm_response_status::TLM_OK_RESPONSE);
            uint8_t gold[19] = {0x00, 0x00, 0x00, 0x01, 0x01, 0x01, 0x00, 0, 0, 0, 0, 0, 0, 0, 0x1C, 0x88, 0x00, 0x19, 0x00};
            check_vec("检查上电默认寄存器 00h~12h", read, gold, 19, 0, "", m_fail);
            wait(1, SC_MS);
            check("INTCN=1、无闹钟：INT/SQW 释放为高", int_sqw.read(), 1, 0, "", m_fail);
            check("EN32kHz=1：32kHz 输出频率", measure_freq(out32k), 32768.0, 32768.0 * 1e-6, "Hz", m_fail);

            info("振荡器上电即运行（无 CH 位），等待至 2.5s");
            wait(sc_core::sc_time(2.5, SC_SEC) - sc_core::sc_time_stamp());
            uint8_t t[7] = {0};
            rd_time(t);
            uint8_t g[7] = {0x02, 0x00, 0x00, 0x01, 0x01, 0x01, 0x00};
            check_vec("检查 2.5s 时为 00:00:02", t, g, 7, 0, "", m_fail);
        }

        info("日历：跨日、闰年、平年、30 天月份");
        time_case("2026-10-20-02-23:59:58 → 2026-10-21-03-00:00:00", {0x58, 0x59, 0x23, 0x02, 0x20, 0x10, 0x26}, {0x00, 0x00, 0x00, 0x03, 0x21, 0x10, 0x26});
        time_case("2024-02-28-03-23:59:58 → 2024-02-29-04-00:00:00", {0x58, 0x59, 0x23, 0x03, 0x28, 0x02, 0x24}, {0x00, 0x00, 0x00, 0x04, 0x29, 0x02, 0x24});
        time_case("2025-02-28-05-23:59:58 → 2025-03-01-06-00:00:00", {0x58, 0x59, 0x23, 0x05, 0x28, 0x02, 0x25}, {0x00, 0x00, 0x00, 0x06, 0x01, 0x03, 0x25});
        time_case("2026-04-30-04-23:59:58 → 2026-05-01-05-00:00:00", {0x58, 0x59, 0x23, 0x04, 0x30, 0x04, 0x26}, {0x00, 0x00, 0x00, 0x05, 0x01, 0x05, 0x26});

        info("12 小时制（02h bit6 = 1，bit5 = PM）");
        time_case("11:59:58 AM → 12:00:00 PM", {0x58, 0x59, 0x40 | 0x11, 0x04, 0x29, 0x02, 0x24}, {0x00, 0x00, 0x40 | 0x32, 0x04, 0x29, 0x02, 0x24});
        time_case("12:59:58 PM → 01:00:00 PM", {0x58, 0x59, 0x40 | 0x32, 0x04, 0x29, 0x02, 0x24}, {0x00, 0x00, 0x40 | 0x21, 0x04, 0x29, 0x02, 0x24});
        time_case("2024-02-29 11:59:58 PM → 2024-03-01 12:00:00 AM", {0x58, 0x59, 0x40 | 0x31, 0x04, 0x29, 0x02, 0x24}, {0x00, 0x00, 0x40 | 0x12, 0x05, 0x01, 0x03, 0x24});
        time_case("12:59:58 AM → 01:00:00 AM", {0x58, 0x59, 0x40 | 0x12, 0x04, 0x29, 0x02, 0x24}, {0x00, 0x00, 0x40 | 0x01, 0x04, 0x29, 0x02, 0x24});

        info("Century 位：年由 99 进到 00 时翻转（月寄存器 bit7）");
        time_case("Century=0 99-12-31 23:59:58 → Century=1 00-01-01", {0x58, 0x59, 0x23, 0x07, 0x31, 0x12, 0x99}, {0x00, 0x00, 0x00, 0x01, 0x01, 0x81, 0x00});
        time_case("Century=1 99-12-31 23:59:58 → Century=0 00-01-01", {0x58, 0x59, 0x23, 0x07, 0x31, 0x92, 0x99}, {0x00, 0x00, 0x00, 0x01, 0x01, 0x01, 0x00});

        {
            info("写秒寄存器复位分频链：INTCN=0、RS=00（SQW 1Hz），在秒更新后 0.5s 写秒 = 10");
            wr(R::REG_CONTROL, {0x00});
            wait(int_sqw.negedge_event());
            wait(0.5, SC_SEC);
            wr(R::REG_SEC, {0x10});
            sc_core::sc_time t_write = sc_core::sc_time_stamp();
            wait(0.9, SC_SEC);
            check("检查写入后 0.9s 秒寄存器仍为 10（未复位则 0.5s 时已更新）", bcd2bin(rd(R::REG_SEC)), 10, 0, "", m_fail);
            wait(int_sqw.negedge_event());
            check("检查写入后首次秒更新间隔为 1s", (sc_core::sc_time_stamp() - t_write).to_seconds(), 1.0, 1e-4, "s", m_fail);
            wait(1, SC_MS);
            check("检查首次秒更新后秒寄存器为 11", bcd2bin(rd(R::REG_SEC)), 11, 0, "", m_fail);

            info("1Hz 下降沿推进日历：上升沿不更新，下降沿更新");
            wait(int_sqw.posedge_event());
            wait(1, SC_MS);
            check("检查 1Hz 上升沿后秒寄存器不变", bcd2bin(rd(R::REG_SEC)), 11, 0, "", m_fail);
            wait(int_sqw.negedge_event());
            wait(1, SC_MS);
            check("检查 1Hz 下降沿后秒寄存器加 1", bcd2bin(rd(R::REG_SEC)), 12, 0, "", m_fail);
        }

        {
            info("方波输出频率：INTCN=0，RS2:RS1 = 00 / 01 / 10 / 11");
            const uint8_t ctrl[4] = {0x00, 0x08, 0x10, 0x18};
            const double  freq[4] = {1.0, 1024.0, 4096.0, 8192.0};
            const char*   what[4] = {"检查 SQW 频率 1Hz", "检查 SQW 频率 1.024kHz", "检查 SQW 频率 4.096kHz", "检查 SQW 频率 8.192kHz"};
            for(size_t i = 0; i < 4; i++){
                wr(R::REG_CONTROL, {ctrl[i]});
                check(what[i], measure_freq(int_sqw), freq[i], freq[i] * 1e-6, "Hz", m_fail);
            }
        }

        {
            info("状态寄存器：OSF / A2F / A1F 只能写 0 清除，EN32kHz 可读写，BSY 恒为 0");
            wr(R::REG_STATUS, {0xFF});
            check("写 0xFF 后状态 = 0x88（OSF 保持 1，A1F/A2F 不能写 1）", rd(R::REG_STATUS), 0x88, 0, "", m_fail);
            wr(R::REG_STATUS, {0x08});
            check("写 0x08 清 OSF 后状态 = 0x08", rd(R::REG_STATUS), 0x08, 0, "", m_fail);

            info("控制寄存器：CONV 写 1 后温度转换立即完成，读回为 0");
            wr(R::REG_CONTROL, {0x3C});
            check("写 0x3C 后控制寄存器 = 0x1C", rd(R::REG_CONTROL), 0x1C, 0, "", m_fail);

            info("温度寄存器只读，固定 25.00°C；老化寄存器可读写");
            uint8_t temp[2] = {0};
            assert(i2c_read(R::REG_TEMP_MSB, temp, 2) == tlm::tlm_response_status::TLM_OK_RESPONSE);
            uint8_t tgold[2] = {0x19, 0x00};
            check_vec("温度寄存器 11h/12h = 0x19, 0x00（25.00°C）", temp, tgold, 2, 0, "", m_fail);
            wr(R::REG_TEMP_MSB, {0x55, 0xC0});
            assert(i2c_read(R::REG_TEMP_MSB, temp, 2) == tlm::tlm_response_status::TLM_OK_RESPONSE);
            check_vec("写温度寄存器后读回不变", temp, tgold, 2, 0, "", m_fail);
            wr(R::REG_AGING, {0xF3});
            check("老化寄存器写 0xF3 读回", rd(R::REG_AGING), 0xF3, 0, "", m_fail);
        }

        {
            info("32kHz 输出：EN32kHz=0 时释放（保持高），=1 时恢复 32.768kHz");
            wr(R::REG_STATUS, {0x00});
            wait(1, SC_MS);
            sc_core::sc_time t0 = sc_core::sc_time_stamp();
            wait(sc_core::sc_time(1, SC_MS), out32k.value_changed_event());
            check("EN32kHz=0：1ms 内 32kHz 无跳变", (sc_core::sc_time_stamp() - t0).to_seconds() * 1e3, 1.0, 0, "ms", m_fail);
            check("EN32kHz=0：32kHz 为高（释放）", out32k.read(), 1, 0, "", m_fail);
            wr(R::REG_STATUS, {0x08});
            check("EN32kHz=1：32kHz 输出频率", measure_freq(out32k), 32768.0, 32768.0 * 1e-6, "Hz", m_fail);
        }

        {
            info("闹钟 1 秒匹配（A1M1=0，A1M2~4=1，秒=03）+ INTCN=1、A1IE=1");
            wr(R::REG_A1_SEC, {0x03, 0x80, 0x80, 0x80});
            wr(R::REG_CONTROL, {R::CTRL_INTCN | R::CTRL_A1IE});
            wr(R::REG_SEC, {0x00, 0x00, 0x12, 0x03, 0x21, 0x10, 0x26});
            wr(R::REG_STATUS, {0x08});
            wait(2.5, SC_SEC);
            check("12:00:02：A1F = 0", rd(R::REG_STATUS) & R::STAT_A1F, 0, 0, "", m_fail);
            check("12:00:02：INT/SQW 释放", int_sqw.read(), 1, 0, "", m_fail);
            wait(1, SC_SEC);
            check("12:00:03：A1F = 1", rd(R::REG_STATUS) & R::STAT_A1F, 1, 0, "", m_fail);
            wait(1, SC_MS);
            check("12:00:03：INT/SQW 拉低（中断）", int_sqw.read(), 0, 0, "", m_fail);
            wr(R::REG_STATUS, {0x08});
            wait(1, SC_MS);
            check("写 0 清 A1F 后 INT/SQW 释放", int_sqw.read(), 1, 0, "", m_fail);

            info("闹钟 1 每秒（A1M1~4 全为 1）+ A1IE=0：只置标志，不拉低 INT");
            wr(R::REG_A1_SEC, {0x80, 0x80, 0x80, 0x80});
            wr(R::REG_CONTROL, {R::CTRL_INTCN});
            wr(R::REG_STATUS, {0x08});
            wait(1.5, SC_SEC);
            check("每秒闹钟：A1F = 1", rd(R::REG_STATUS) & R::STAT_A1F, 1, 0, "", m_fail);
            check("A1IE=0：INT/SQW 释放", int_sqw.read(), 1, 0, "", m_fail);

            info("闹钟 1 日期 + 时分秒匹配（全不屏蔽，DY/DT=0，21 日 00:00:00）");
            wr(R::REG_A1_SEC, {0x00, 0x00, 0x00, 0x21});
            wr(R::REG_SEC, {0x58, 0x59, 0x23, 0x02, 0x20, 0x10, 0x26});
            wr(R::REG_STATUS, {0x08});
            wait(1.5, SC_SEC);
            check("20 日 23:59:59：A1F = 0", rd(R::REG_STATUS) & R::STAT_A1F, 0, 0, "", m_fail);
            wait(1, SC_SEC);
            check("21 日 00:00:00：A1F = 1", rd(R::REG_STATUS) & R::STAT_A1F, 1, 0, "", m_fail);

            info("闹钟 1 星期 + 时分秒匹配（DY/DT=1，星期 3 00:00:00；日期 20 → 21 与星期 2 → 3）");
            wr(R::REG_A1_SEC, {0x00, 0x00, 0x00, 0x40 | 0x03});
            wr(R::REG_SEC, {0x58, 0x59, 0x23, 0x02, 0x20, 0x10, 0x26});
            wr(R::REG_STATUS, {0x08});
            wait(2.5, SC_SEC);
            check("星期 3 00:00:00：A1F = 1", rd(R::REG_STATUS) & R::STAT_A1F, 1, 0, "", m_fail);
        }

        {
            info("闹钟 2 分匹配（A2M2=0，A2M3/4=1，分=05）+ INTCN=1、A2IE=1");
            wr(R::REG_A1_SEC, {0x00, 0x00, 0x00, 0x00});     // 闹钟 1 设为不可能匹配（日期 00）
            wr(R::REG_A2_MIN, {0x05, 0x80, 0x80});
            wr(R::REG_CONTROL, {R::CTRL_INTCN | R::CTRL_A2IE});
            wr(R::REG_SEC, {0x58, 0x04, 0x12, 0x03, 0x21, 0x10, 0x26});
            wr(R::REG_STATUS, {0x08});
            wait(1.5, SC_SEC);
            check("12:04:59：A2F = 0", rd(R::REG_STATUS) & R::STAT_A2F, 0, 0, "", m_fail);
            wait(1, SC_SEC);
            check("12:05:00：A2F = 1", rd(R::REG_STATUS) & R::STAT_A2F, 2, 0, "", m_fail);
            wait(1, SC_MS);
            check("12:05:00：INT/SQW 拉低（中断）", int_sqw.read(), 0, 0, "", m_fail);

            info("闹钟 2 每分钟（A2M2~4 全为 1，秒 = 00 时触发）");
            wr(R::REG_A2_MIN, {0x80, 0x80, 0x80});
            wr(R::REG_SEC, {0x58, 0x10, 0x12, 0x03, 0x21, 0x10, 0x26});
            wr(R::REG_STATUS, {0x08});
            wait(1.5, SC_SEC);
            check("12:10:59：A2F = 0", rd(R::REG_STATUS) & R::STAT_A2F, 0, 0, "", m_fail);
            wait(1, SC_SEC);
            check("12:11:00：A2F = 1", rd(R::REG_STATUS) & R::STAT_A2F, 2, 0, "", m_fail);

            info("INTCN=0：A2F=1、A2IE=1 时 INT/SQW 仍输出方波（RS=00，1Hz）");
            wr(R::REG_CONTROL, {R::CTRL_A2IE});
            // 切换瞬间 INT/SQW 由中断低电平跳到方波当前电平，产生一个非方波的上升沿，等待 1ms 后再测量
            wait(1, SC_MS);
            check("A2F=1、INTCN=0：INT/SQW 为 1Hz 方波", measure_freq(int_sqw), 1.0, 1e-6, "Hz", m_fail);
        }

        {
            info("越界访问：读 0x13、写 0x10 起 4 字节");
            uint8_t read[1] = {0};
            check("检查读 0x13 返回地址错误", i2c_read(0x13, read, 1), tlm::tlm_response_status::TLM_ADDRESS_ERROR_RESPONSE, 0, "", m_fail);
            uint8_t before[19] = {0}, after[19] = {0};
            assert(i2c_read(0x00, before, 19) == tlm::tlm_response_status::TLM_OK_RESPONSE);
            uint8_t write[4] = {0x11, 0x22, 0x33, 0x44};
            check("检查写 0x10~0x13 返回地址错误", i2c_write(0x10, write, 4), tlm::tlm_response_status::TLM_ADDRESS_ERROR_RESPONSE, 0, "", m_fail);
            assert(i2c_read(0x00, after, 19) == tlm::tlm_response_status::TLM_OK_RESPONSE);
            check_vec("检查越界写未修改 10h~12h", after + 0x10, before + 0x10, 3, 0, "", m_fail);
        }

        {
            info("I2C 访问延迟：SCL=400kHz，每字节 9 个 SCL 周期 = 22.5us");
            uint8_t buf[8] = {0};
            sc_core::sc_time delay = sc_core::SC_ZERO_TIME;
            i2c_access(tlm::tlm_command::TLM_READ_COMMAND, 0x00, buf, 8, delay);
            check("检查读 8 字节延迟 (3+8)*22.5us", delay.to_seconds() * 1e6, 247.5, 1e-6, "us", m_fail);
            delay = sc_core::SC_ZERO_TIME;
            i2c_access(tlm::tlm_command::TLM_WRITE_COMMAND, 0x00, buf, 8, delay);
            check("检查写 8 字节延迟 (2+8)*22.5us", delay.to_seconds() * 1e6, 225.0, 1e-6, "us", m_fail);
        }

        info((std::string("FAIL 数量: ") + std::to_string(m_fail)).c_str());
    }
};

int sc_main(int argc, char* argv[]) {
    Simulator sim("sim");
    SIMULATOR_START(sim, 80, sc_core::SC_SEC);
}
