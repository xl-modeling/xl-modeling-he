#ifndef RTC_REGISTERS_H
#define RTC_REGISTERS_H

#include "utils/regfile.h"

// ========================================================================================
// DS3231 寄存器文件：8 位地址，8 位数据，00h ~ 12h 共 19 个
//   | ADDR | BIT7    | BIT6  | BIT5  | BIT4    | BIT3    | BIT2  | BIT1 | BIT0 | FUNCTION          | RANGE      |
//   | 00h  |  0      |      10 SECONDS         |          SECONDS             | Seconds           | 00-59      |
//   | 01h  |  0      |      10 MINUTES         |          MINUTES             | Minutes           | 00-59      |
//   | 02h  |  0      | 12/24 | AM/PM | 10 HOUR |          HOUR                | Hours             | 1-12+AM/PM |
//   |      |         |       |20 HOUR|         |                              |                   | 00-23      |
//   | 03h  |  0      |  0    |  0    |  0      |  0      |       DAY          | Day               | 1-7        |
//   | 04h  |  0      |  0    |    10 DATE      |          DATE                | Date              | 01-31      |
//   | 05h  | Century |  0    |  0    | 10 MON  |          MONTH               | Month/Century     | 01-12+Cent |
//   | 06h  |         10 YEAR                   |          YEAR                | Year              | 00-99      |
//   | 07h  | A1M1    |      10 SECONDS         |          SECONDS             | Alarm 1 Seconds   | 00-59      |
//   | 08h  | A1M2    |      10 MINUTES         |          MINUTES             | Alarm 1 Minutes   | 00-59      |
//   | 09h  | A1M3    | 12/24 | AM/PM | 10 HOUR |          HOUR                | Alarm 1 Hours     |            |
//   | 0Ah  | A1M4    | DY/DT |    10 DATE      |          DAY / DATE          | Alarm 1 Day/Date  |            |
//   | 0Bh  | A2M2    |      10 MINUTES         |          MINUTES             | Alarm 2 Minutes   | 00-59      |
//   | 0Ch  | A2M3    | 12/24 | AM/PM | 10 HOUR |          HOUR                | Alarm 2 Hours     |            |
//   | 0Dh  | A2M4    | DY/DT |    10 DATE      |          DAY / DATE          | Alarm 2 Day/Date  |            |
//   | 0Eh  | EOSC    | BBSQW | CONV  | RS2     | RS1     | INTCN | A2IE | A1IE | Control           | POR 0x1C   |
//   | 0Fh  | OSF     |  0    |  0    |  0      | EN32kHz | BSY   | A2F  | A1F  | Control/Status    | POR 0x88   |
//   | 10h  | SIGN    |                 DATA                                    | Aging Offset      |            |
//   | 11h  | SIGN    |                 DATA                                    | MSB of Temp       |            |
//   | 12h  | DATA    | DATA  |  0    |  0      |  0      |  0    |  0   |  0   | LSB of Temp       |            |
//
// 数据来源：Maxim Integrated, DS3231 Extremely Accurate I2C-Integrated RTC/TCXO/Crystal, 19-5170 Rev 8（doc/DS3231_cn.pdf）
//   - 寄存器地址与位定义：Figure 1. Timekeeping Registers；POR 值：Control Register (0Eh)、Status Register (0Fh)
// ========================================================================================
SC_MODULE(RtcRegFile)
    , public RegFile<8, 19>
{
    enum Table : uint8_t {
        REG_SEC     = 0x00,
        REG_MIN     = 0x01,
        REG_HOUR    = 0x02,
        REG_DAY     = 0x03,
        REG_DATE    = 0x04,
        REG_MONTH   = 0x05,     // bit7: Century
        REG_YEAR    = 0x06,
        REG_A1_SEC  = 0x07,
        REG_A1_MIN  = 0x08,
        REG_A1_HOUR = 0x09,
        REG_A1_DAY  = 0x0A,
        REG_A2_MIN  = 0x0B,
        REG_A2_HOUR = 0x0C,
        REG_A2_DAY  = 0x0D,
        REG_CONTROL = 0x0E,
        REG_STATUS  = 0x0F,
        REG_AGING   = 0x10,
        REG_TEMP_MSB = 0x11,
        REG_TEMP_LSB = 0x12,
        REG_COUNT   = 0x13
    };

    // 控制寄存器 0Eh 位
    enum Control : uint8_t {
        CTRL_A1IE  = 0x01, CTRL_A2IE = 0x02, CTRL_INTCN = 0x04, CTRL_RS1 = 0x08,
        CTRL_RS2   = 0x10, CTRL_CONV = 0x20, CTRL_BBSQW = 0x40, CTRL_EOSC = 0x80
    };
    // 状态寄存器 0Fh 位
    enum Status : uint8_t {
        STAT_A1F = 0x01, STAT_A2F = 0x02, STAT_BSY = 0x04, STAT_EN32KHZ = 0x08, STAT_OSF = 0x80
    };

    RtcRegFile(sc_core::sc_module_name name) : RegFile<8, 19>(name) {}
    RtcRegFile(sc_core::sc_module_name name, const RegFile<8, 19>::reg_array& regs) : RegFile<8, 19>(name, regs) {}
};

#endif // RTC_REGISTERS_H
