#ifndef RTC_CONTROL_H
#define RTC_CONTROL_H

#include <systemc>

#include <cstdint>
#include <string>

#include "utils/traceable.h"
#include "RtcRegisters.h"

// ============================================================
// DS3231 日历与闹钟控制：
//   - 1Hz 下降沿推进日历（秒/分/时/星期/日期/月/年，闰年补偿至 2100 年）
//   - 年由 99 进到 00 时，月寄存器的 Century 位翻转
//   - 每次秒更新后比较闹钟 1 / 闹钟 2，匹配时置位状态寄存器 A1F / A2F（标志保持到被写 0）
//       闹钟 1（07h ~ 0Ah，A1M4:A1M1 + DY/DT）：每秒 / 秒匹配 / 分秒匹配 / 时分秒匹配 / 日期或星期+时分秒匹配
//       闹钟 2（0Bh ~ 0Dh，A2M4:A2M2 + DY/DT）：每分（秒 = 00）/ 分匹配 / 时分匹配 / 日期或星期+时分匹配
//     小时按寄存器值比较（含 12/24、AM/PM 位）
//
// 数据来源：Maxim Integrated, DS3231, 19-5170 Rev 8（doc/DS3231_cn.pdf）
//   - Clock and Calendar（Century 位、闰年补偿至 2100 年、12/24 小时模式）
//   - Alarms：Table 2. Alarm Mask Bits
// ============================================================

SC_MODULE(RtcControl)
    , public TraceableSC
{
    using reg = RtcRegFile::reg_type;
    using Table = RtcRegFile::Table;
    sc_core::sc_in<bool> clk_1hz;
    sc_core::sc_port<RtcRegFile::IF> inf;

    SC_HAS_PROCESS(RtcControl);
    explicit RtcControl(sc_core::sc_module_name nm)
    : clk_1hz("clk_1hz"), inf("inf")
    , m_skip_next(false)
    {}

    void end_of_elaboration() override{
        SC_METHOD(negedge_clk_1hz);     // 1Hz 下降沿更新日历（1Hz 方波在秒更新后 500ms 变高）
        sensitive << clk_1hz.negedge_event();
        dont_initialize();
    }

    void trace_me(sc_core::sc_trace_file* tf) override{
        TRACE_SC_SIGNAL(clk_1hz);
    }

    void skip_next() { m_skip_next = true; }

    void negedge_clk_1hz(){
        if(m_skip_next){
            m_skip_next = false;
            return;
        }

        reg sec = inf->read(Table::REG_SEC);
        reg min = inf->read(Table::REG_MIN);
        reg hour = inf->read(Table::REG_HOUR);
        reg day = inf->read(Table::REG_DAY);
        reg date = inf->read(Table::REG_DATE);
        reg mon = inf->read(Table::REG_MONTH);
        reg year = inf->read(Table::REG_YEAR);

        bool is_12h = hour[6];
        bool pm_am = hour[5];
        bool century = mon[7];

        uint8_t sec_d = bcd2bin(sec.range(6, 0));
        uint8_t min_d = bcd2bin(min.range(6, 0));
        uint8_t hour_d = bcd2bin(is_12h ? hour.range(4, 0) : hour.range(5, 0));
        uint8_t day_d = bcd2bin(day.range(2, 0));
        uint8_t date_d = bcd2bin(date.range(5, 0));
        uint8_t mon_d = bcd2bin(mon.range(4, 0));
        uint8_t year_d = bcd2bin(year);

        tick(sec_d, min_d, hour_d, day_d, date_d, mon_d, year_d, pm_am, is_12h, century);

        const uint8_t r_sec  = bin2bcd(sec_d);
        const uint8_t r_min  = bin2bcd(min_d);
        const uint8_t r_hour = is_12h ? (0x40 | pm_am << 5 | bin2bcd(hour_d)) : bin2bcd(hour_d);
        const uint8_t r_day  = bin2bcd(day_d);
        const uint8_t r_date = bin2bcd(date_d);
        inf->write(Table::REG_SEC, r_sec);
        inf->write(Table::REG_MIN, r_min);
        inf->write(Table::REG_HOUR, r_hour);
        inf->write(Table::REG_DAY, r_day);
        inf->write(Table::REG_DATE, r_date);
        inf->write(Table::REG_MONTH, century << 7 | bin2bcd(mon_d));
        inf->write(Table::REG_YEAR, bin2bcd(year_d));

        check_alarms(r_sec, r_min, r_hour, r_day, r_date);
    }
private:
    bool m_skip_next;
    uint8_t bcd2bin(uint8_t bcd) { return 10 * ((bcd & 0xf0) >> 4) + (bcd & 0x0f); }
    uint8_t bin2bcd(uint8_t bin) { uint8_t ten = bin / 10; uint8_t num = bin - ten * 10; return (ten << 4 | num); }
    bool is_leap(size_t year) { return !(year & 0x3); }
    unsigned days_in_month(unsigned mm, unsigned yy){
        static const unsigned days[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
        return (mm == 2 && is_leap(yy)) ? 29 : days[mm - 1];
    }

    // 闹钟比较：各字段按寄存器值比较（屏蔽位 bit7 除外）
    void check_alarms(uint8_t sec, uint8_t min, uint8_t hour, uint8_t day, uint8_t date){
        using R = RtcRegFile;
        auto day_date_match = [&](uint8_t a){
            return (a & 0x40) ? ((a & 0x0F) == day) : ((a & 0x3F) == date);     // DY/DT = 1 比较星期，0 比较日期
        };
        uint8_t stat = inf->read(Table::REG_STATUS);

        // 闹钟 1
        {
            const uint8_t a_sec = inf->read(Table::REG_A1_SEC), a_min = inf->read(Table::REG_A1_MIN);
            const uint8_t a_hour = inf->read(Table::REG_A1_HOUR), a_day = inf->read(Table::REG_A1_DAY);
            const bool m1 = a_sec & 0x80, m2 = a_min & 0x80, m3 = a_hour & 0x80, m4 = a_day & 0x80;
            const bool hit = (m1 || (a_sec & 0x7F) == sec)
                          && (m2 || (a_min & 0x7F) == min)
                          && (m3 || (a_hour & 0x7F) == hour)
                          && (m4 || day_date_match(a_day));
            // 屏蔽位须按手册表 2 的组合设置：低位屏蔽而高位不屏蔽的组合无定义，这里按逐字段屏蔽处理
            if(hit) stat |= R::STAT_A1F;
        }
        // 闹钟 2：无秒寄存器，在秒 = 00 时比较
        if(sec == 0){
            const uint8_t a_min = inf->read(Table::REG_A2_MIN), a_hour = inf->read(Table::REG_A2_HOUR);
            const uint8_t a_day = inf->read(Table::REG_A2_DAY);
            const bool m2 = a_min & 0x80, m3 = a_hour & 0x80, m4 = a_day & 0x80;
            const bool hit = (m2 || (a_min & 0x7F) == min)
                          && (m3 || (a_hour & 0x7F) == hour)
                          && (m4 || day_date_match(a_day));
            if(hit) stat |= R::STAT_A2F;
        }
        if(stat != inf->read(Table::REG_STATUS))
            inf->write(Table::REG_STATUS, stat);
    }

    void tick(uint8_t& sec, uint8_t& min, uint8_t& hour, uint8_t& day, uint8_t& date, uint8_t& mon, uint8_t& year,
              bool& pm_am, bool is_12h, bool& century){
        sec++;
        if(sec > 59)
            sec = 0;
        else
            return;

        min++;
        if(min > 59)
            min = 0;
        else
            return;

        hour++;
        if (is_12h) {
            if(hour > 12) { hour = 1; }
            if(hour > 11) { pm_am = !pm_am; if(pm_am == 1 /* am to pm */) return; } else return;
        } else {
            if (hour > 23) hour = 0; else return;
        }

        day++;
        if(day > 7){
            day = 1;
        }

        date++;
        if(date > days_in_month(mon, year))
            date = 1;
        else
            return;

        mon++;
        if(mon > 12)
            mon = 1;
        else
            return;

        year++;
        if(year > 99){
            year = 0;
            century = !century;
        }
    }
};

#endif // RTC_CONTROL_H
