// CPS-1848 维护包与寄存器子集 —— 实现（CPS1848 类的一部分，见 include/cps1848.h）
//   maintenance()：hop_count＝0 的维护请求本地执行并生成响应；csr_read／csr_write：寄存器子集。
// 手册页码：UM 为 CPS-1848 User Manual（CPS-1848_UM.pdf）印刷页码。
#include "cps1848.h"

#include <algorithm>
#include <memory>

using namespace sc_core;

namespace {
// 从维护包逻辑层第 at 字节起取大端32位数据
uint32_t be32(const std::vector<uint8_t>& v, std::size_t at) {
    return uint32_t(v[at]) << 24 | uint32_t(v[at + 1]) << 16 | uint32_t(v[at + 2]) << 8 | v[at + 3];
}
}  // namespace

// ---- 维护（UM §2.3.2.4、§4.7；Part 1 §4.1.10） ----

// hop_count＝0 的维护请求由交换器执行（UM §4.7 p.91）：
//   只支持4字节读写（rdsize／wrsize＝0b1000，地址4字节对齐）；其他情形返回 ERROR 响应，计入 maint_error。
//   响应经入口口发回，destID／srcID 互换，hop_count＝0xFF（Part 3 §2.5），优先级为请求优先级加一，最高为3（Part 6 §5.12）。
//   响应在包末位即可发送，本身不增加延迟（模型假设）。
void CPS1848::maintenance(unsigned in, const Packet& q, sc_time t_eop) {
    ++stats_.maint_local;
    const unsigned trans = q.logical[0] >> 4, size = q.logical[0] & 0xF;
    const uint8_t tid = q.logical[1];
    const uint32_t addr = (uint32_t(q.logical[2]) << 16 | uint32_t(q.logical[3]) << 8 | q.logical[4]) & 0xFFFFFC;
    const bool write = trans == 1;
    const bool ok = (trans <= 1) && size == 0x8 && (!write || q.logical.size() >= 9);

    Packet r;
    r.prio = std::min(q.prio + 1, 3u);
    r.crf = 0;
    r.tt = q.tt;
    r.ftype = 8;
    r.dest = q.src;
    r.src = q.dest;
    r.hop = 0xFF;
    // 响应逻辑层：transaction／status、TID，随后24位保留位（Part 1 Figure 4-5）；读响应再跟4字节数据
    if (!ok) {
        ++stats_.maint_error;
        r.logical = {uint8_t(((write ? 3 : 2) << 4) | 0x7), tid, 0, 0, 0};
    } else if (!write) {
        const uint32_t v = csr_read(addr, in);
        r.logical = {uint8_t(2 << 4), tid, 0, 0, 0, uint8_t(v >> 24), uint8_t(v >> 16), uint8_t(v >> 8), uint8_t(v)};
    } else {
        csr_write(addr, be32(q.logical, 5));
        r.logical = {uint8_t(3 << 4), tid, 0, 0, 0};
    }

    auto pk = std::make_shared<Pkt>();
    pk->p = r;
    pk->in = in;
    pk->seq = seq_++;
    pk->ready[in] = t_eop;
    resp_[in].push_back(pk);
    ev_[in].notify();
}

// 读寄存器子集（UM §10.3–10.4 与 Table 75）。未建模地址读为0并计数，首次警告。
uint32_t CPS1848::csr_read(uint32_t a, unsigned in) {
    switch (a) {
        case 0x000000: return 0x03740038;                    // DEV_IDENT_CAR 复位值（UM p.212 §10.3.1）
        case 0x000004: return 0x00020002;                    // DEV_INF_CAR（UM p.213 §10.3.2）
        case 0x000010: return 0x18000779;                    // PROC_ELEM_FEAT_CAR（UM p.215 §10.3.5）
        case 0x000014: return (kPorts << 8) | in;            // SWITCH_PORT_INF_CAR：TOTAL＝18，PORT＝请求入口（UM p.217 §10.3.6）
        case 0x000070: return rte_destid_;                   // RTE_DESTID_CSR（UM p.223 §10.4.3）
        case 0x000074:                                       // RTE_PORT_CSR（UM p.224 §10.4.4）：域表项未编程时读0xDE
            return ((rte_destid_ >> 8) & 0xFF) ? 0xDE : dev_[rte_destid_ & 0xFF];
        case 0x000078: return default_port_;                 // RTE_DEFAULT_PORT_CSR（UM p.225 §10.4.5）
        case 0x000080: return (mcast_csr_ & ~1u) | (mcast_status_ ? 1u : 0u);  // MCAST_MASK_PORT_CSR（UM p.226 §10.4.6）
        default: break;
    }
    unmodelled(false);
    return 0;
}

// 写寄存器子集。写只读寄存器或未建模地址时忽略，计数并首次警告。
void CPS1848::csr_write(uint32_t a, uint32_t v) {
    switch (a) {
        case 0x000070: rte_destid_ = v & 0xFFFF; return;  // EXTD_EN 未建模，只保留 DESTID_MSB、DESTID_LSB
        case 0x000074: {  // RTE_PORT_CSR：写 DESTID_LSB 对应的设备表项（UM p.224 §10.4.4）
            if (((rte_destid_ >> 8) & 0xFF) != 0) break;  // DESTID_MSB≠0 时写域表，域表不建模
            const uint8_t e = uint8_t(v & 0xFF);
            dev_[rte_destid_ & 0xFF] = (e == 0xDD) ? 0xDF : e;  // 0xDD 写入后表项为 0xDF（UM p.224）
            return;
        }
        case 0x000078: default_port_ = v & 0xFF; return;  // RTE_DEFAULT_PORT_CSR
        case 0x000080: {  // MCAST_MASK_PORT_CSR：对掩码 MCAST_MASK 的端口 EGRESS_PORT 执行 MASK_CMD（UM p.226 §10.4.6）
            const uint32_t mm = v >> 16, egr = (v >> 8) & 0xFF, cmd = (v >> 4) & 7;
            if (mm >= 40) break;
            mcast_csr_ = v & ~1u;
            const uint32_t bit = egr < kPorts ? 1u << egr : 0;
            if (cmd == 0) mcast_status_ = (mask_[mm] & bit) != 0;  // Write_to_Verify：PORT_STATUS
            else if (cmd == 1) mask_[mm] |= bit;                    // 添加端口
            else if (cmd == 2) mask_[mm] &= ~bit;                   // 删除端口
            else if (cmd == 4) mask_[mm] = 0;                       // 删除全部端口
            else if (cmd == 5) mask_[mm] = 0x3FFFF;                 // 添加全部端口（0–17）
            return;
        }
        default: break;
    }
    unmodelled(true);
}

// 未建模寄存器（或写只读寄存器）：计数，首次访问打印警告
void CPS1848::unmodelled(bool write) {
    ++stats_.unmodelled;
    if (unmodelled_warned_) return;
    unmodelled_warned_ = true;
    SC_REPORT_WARNING("CPS1848", write ? "maintenance write to an unmodelled or read-only register is ignored"
                                       : "maintenance read of an unmodelled register returns 0");
}
