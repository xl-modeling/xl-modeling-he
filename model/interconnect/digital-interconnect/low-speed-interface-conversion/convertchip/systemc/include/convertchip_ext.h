// ConvertChip I2C→SPI桥 —— 两个TLM扩展的固定定义
//
// 本文件由任务书提供，Codex实现的模型必须原样包含并使用，不得增删字段；
// 如发现字段不够用，在derivation记录中写明理由并提出修改建议，由人确认后再改。
// 约定见brief/INTERFACES.md。
#ifndef CONVERTCHIP_EXT_H
#define CONVERTCHIP_EXT_H

#include <cstdint>
#include <vector>
#include <tlm.h>

namespace convertchip {

// I2C事务扩展：挂在i2c套接字的通用载荷上，补充基础字段表达不了的START/STOP形态与逐字节应答结果。
//   通用载荷：address=7位器件地址；command=TLM_WRITE_COMMAND或TLM_READ_COMMAND；
//             写：data=Function ID加payload；读：data_length=主控要读的字节数，data由器件填入。
struct I2cExt : tlm::tlm_extension<I2cExt> {
    // ---- 主控填写 ----
    bool repeated_start = false;  // true：本报文以重复START开始，即上一条报文没有发STOP
    bool stop = true;             // true：本报文以STOP结束；false：以重复START结束，下一条报文须置repeated_start
    bool last_ack = false;        // 仅读：主控对最后一个字节是否发ACK；false即NACK，是正常结束方式
    unsigned bits_in_last_byte = 8;  // 仅读：主控在最后一个字节上实际给出的数据位数1–8，<8表示中途终止；8为完整字节
    // ---- 器件填写 ----
    bool addr_acked = false;      // 地址字节是否被应答
    unsigned data_acked = 0;      // 被应答的数据字节数。写：Function ID与payload中被应答的字节数；读：器件送出并被主控接收的字节数

    tlm::tlm_extension_base* clone() const override { return new I2cExt(*this); }
    void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const I2cExt&>(e); }
};

// SPI事务扩展：挂在spi套接字的通用载荷上。模型在片选撤销时刻调用SPI目标一次。
//   通用载荷：address=片选掩码（bit0–2对应CS0–CS2，1=该片选有效）；command=TLM_WRITE_COMMAND；data=COTI（MOSI）上发出的字节。
struct SpiExt : tlm::tlm_extension<SpiExt> {
    // ---- 器件填写 ----
    unsigned mode = 0;            // SPI模式0–3，即CPOL:CPHA
    bool lsb_first = false;       // true=先发最低位
    unsigned half_period_cycles = 0;  // SCK半周期的系统时钟拍数，取自RTL的分频表
    double sclk_hz = 0;           // 本次传输的SCK频率，Hz，由系统时钟与半周期拍数算出
    // ---- SPI目标填写 ----
    std::vector<uint8_t> miso;    // CITO（MISO）上收到的字节，须与data等长；长度不符或目标未应答时，器件按全1处理

    tlm::tlm_extension_base* clone() const override { return new SpiExt(*this); }
    void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const SpiExt&>(e); }
};

}  // namespace convertchip

#endif
