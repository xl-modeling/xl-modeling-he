// RapidIO 数据包编解码 —— 实现（与具体器件无关，见 include/srio_packet.h）
#include "srio_packet.h"

#include <cstddef>

// ---- 数据包编解码（Part 6 §2.3–2.4，Part 3 §2.4–2.5，Part 1 §4.1.10） ----

// CRC-16：多项式 X16+X12+X5+1（0x1021），初值 0xFFFF，逐位、高位在前（Part 6 §2.4.2）。
// 检验值：对 "123456789" 得 0x29B1（CRC-16/CCITT-FALSE）。
uint16_t SrioPacket::crc16(const uint8_t* d, std::size_t n, uint16_t crc) {
    for (std::size_t i = 0; i < n; ++i) {
        crc ^= uint16_t(d[i]) << 8;
        for (unsigned b = 0; b < 8; ++b) crc = (crc & 0x8000) ? uint16_t((crc << 1) ^ 0x1021) : uint16_t(crc << 1);
    }
    return crc;
}

// 生成线上字节（Part 6 §2.3 Figure 2-1、§2.4.1）：
//   物理头2字节：ackID(6)｜VC(1)｜CRF(1)｜prio(2)｜tt(2)｜ftype(4)；ackID 不参与 CRC，计算时视为0，最后写入；
//   传输层：destID、srcID，tt＝0 为8位、tt＝1 为16位；
//   维护包（ftype＝8）：逻辑层前两字节之后紧跟 hop_count（Part 3 Figure 2-4）；
//   超过80字节（不含CRC）时在第80字节后插入中间CRC（§2.4.1）；末尾2字节CRC；
//   总长不是4的倍数时补0字节，位于CRC之后（Part 6 §2.3）。
std::vector<uint8_t> SrioPacket::encode(const SrioPacket& p) {
    std::vector<uint8_t> b;
    b.push_back(uint8_t(p.crf & 1));  // ackID＝0，VC＝0
    b.push_back(uint8_t((p.prio & 3) << 6 | (p.tt & 3) << 4 | (p.ftype & 0xF)));
    if (p.tt) {
        b.push_back(uint8_t(p.dest >> 8));
        b.push_back(uint8_t(p.dest & 0xFF));
        b.push_back(uint8_t(p.src >> 8));
        b.push_back(uint8_t(p.src & 0xFF));
    } else {
        b.push_back(uint8_t(p.dest & 0xFF));
        b.push_back(uint8_t(p.src & 0xFF));
    }
    if (p.ftype == 8) {
        b.push_back(p.logical[0]);
        b.push_back(p.logical[1]);
        b.push_back(uint8_t(p.hop));
        b.insert(b.end(), p.logical.begin() + 2, p.logical.end());
    } else {
        b.insert(b.end(), p.logical.begin(), p.logical.end());
    }
    if (b.size() > 80) {  // 不含CRC的长度超过80字节：插入中间CRC
        const uint16_t c1 = crc16(b.data(), 80);
        b.insert(b.begin() + 80, {uint8_t(c1 >> 8), uint8_t(c1 & 0xFF)});
    }
    const uint16_t c = crc16(b.data(), b.size());
    b.push_back(uint8_t(c >> 8));
    b.push_back(uint8_t(c & 0xFF));
    while (b.size() % 4) b.push_back(0);  // 补齐到32位边界
    b[0] = uint8_t(b[0] | (p.ackid & 0x3F) << 2);  // ackID 最后写入，不影响 CRC
    return b;
}

// 解析线上字节并校验CRC（Part 6 §2.4.1）。末尾CRC位于 n－4（有2字节0填充）或 n－2（无填充）。
// 先试有填充的情形：若先试无填充，有填充的包会把末尾CRC误当作载荷而通过校验。
// 超过80字节时，第80–81字节为中间CRC，不属于逻辑层，解析时去掉。
bool SrioPacket::decode(const std::vector<uint8_t>& raw, SrioPacket& p) {
    const std::size_t n = raw.size();
    for (unsigned j = 0; j < 2; ++j) {
        const unsigned k = 1 - j;  // k＝1：有填充；k＝0：无填充
        if (n < 6 + 2 * k) continue;
        const std::size_t e = n - 2 - 2 * k;  // 末尾CRC的起始位置
        if (k == 1 && ((n % 4) != 0 || raw[n - 2] != 0 || raw[n - 1] != 0)) continue;  // 填充必须为0
        std::vector<uint8_t> w(raw.begin(), raw.begin() + std::ptrdiff_t(e));
        w[0] = uint8_t(w[0] & 0x03);  // ackID 不参与 CRC
        if (crc16(w.data(), e) != (uint16_t(raw[e]) << 8 | raw[e + 1])) continue;
        if (e > 82 && crc16(w.data(), 80) != (uint16_t(w[80]) << 8 | w[81])) continue;  // 中间CRC
        std::vector<uint8_t> body = w;
        if (e > 82) body.erase(body.begin() + 80, body.begin() + 82);
        p.ackid = raw[0] >> 2;
        p.crf = raw[0] & 1;
        p.prio = raw[1] >> 6;
        p.tt = (raw[1] >> 4) & 3;
        p.ftype = raw[1] & 0xF;
        if (p.tt > 1) return false;
        if (body.size() < (p.tt ? 6u : 4u)) return false;
        std::size_t pos = 2;
        if (p.tt) {
            p.dest = uint16_t(body[pos] << 8 | body[pos + 1]);
            p.src = uint16_t(body[pos + 2] << 8 | body[pos + 3]);
            pos += 4;
        } else {
            p.dest = body[pos];
            p.src = body[pos + 1];
            pos += 2;
        }
        if (p.ftype == 8) {  // 维护包：hop_count 位于逻辑层前两字节之后；逻辑层至少5字节（含地址）
            if (body.size() < pos + 6) return false;
            p.hop = body[pos + 2];
            p.logical.assign(body.begin() + std::ptrdiff_t(pos), body.begin() + std::ptrdiff_t(pos) + 2);
            p.logical.insert(p.logical.end(), body.begin() + std::ptrdiff_t(pos) + 3, body.end());
        } else {
            p.hop = 0;
            p.logical.assign(body.begin() + std::ptrdiff_t(pos), body.end());
        }
        return true;
    }
    return false;
}
