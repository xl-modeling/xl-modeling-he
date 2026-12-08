// RapidIO 数据包的线上字节编码与解码（与具体器件无关）
// 依据：RapidIO Specification Rev 2.2 Part 1（逻辑层）、Part 3（传输层）、Part 6（LP-Serial 物理层）。
// 用途：CPS-1848 模型解析入口包、生成出口包和维护响应；测试平台和将来的其他 SRIO 器件模型（如 Tsi721）共用。
#ifndef SRIO_PACKET_H
#define SRIO_PACKET_H

#include <cstddef>
#include <cstdint>
#include <vector>

// 一个 RapidIO 数据包。字段为解析后的值；encode/decode 负责与线上字节互相转换（含 CRC、中间 CRC、填充）。
struct SrioPacket {
    unsigned prio = 0;                   // 优先级，2位，0–3 (Part 6 §2.3)
    unsigned crf = 0;                    // CRF 位 (Part 6 §2.3)
    unsigned tt = 0;                     // 0＝8位 deviceID，1＝16位 deviceID (Part 3 §2.4)
    unsigned ftype = 0;                  // 格式类型，4位，0b1000＝维护包 (Part 1 Table 4-7)
    unsigned ackid = 0;                  // 链路 ackID，6位；由发送端改写，不参与CRC (Part 6 §2.4)
    uint16_t dest = 0;                   // 目的 deviceID（tt决定8位或16位）
    uint16_t src = 0;                    // 源 deviceID
    unsigned hop = 0;                    // 维护包的 hop_count，8位，仅 ftype＝8 有效 (Part 3 §2.5, Fig 2-4)
    std::vector<uint8_t> logical;        // 逻辑层字节（不含 hop_count、CRC 与填充）；维护包前两字节为 transaction/rdsize、TID

    static std::vector<uint8_t> encode(const SrioPacket& p);             // 线上字节：物理头＋传输层＋逻辑层＋CRC＋填充
    static bool decode(const std::vector<uint8_t>& raw, SrioPacket& p);  // 解析并校验CRC与填充；失败返回 false
    static uint16_t crc16(const uint8_t* d, std::size_t n, uint16_t crc = 0xFFFF);  // CRC-16，多项式0x1021，初值0xFFFF (Part 6 §2.4.2)
};

#endif
