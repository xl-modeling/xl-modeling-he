// CPS-1848 模型使用的手册数据表与查表函数，只被 source/cps1848.cpp 包含
// UM 为 CPS-1848 User Manual 印刷页码；DS 为 CPS-1848 Datasheet。
#ifndef CPS1848_TABLES_H
#define CPS1848_TABLES_H

#include <cmath>
#include <stdexcept>

namespace cps1848_tables {

// 通道速率（Gbaud）对应的下标：0–4依次为6.25、5.0、3.125、2.5、1.25，与 DS Table 6 行序一致
inline unsigned baud_index(double b) {
    if (std::abs(b - 6.25) < 1e-9) return 0;
    if (std::abs(b - 5.0) < 1e-9) return 1;
    if (std::abs(b - 3.125) < 1e-9) return 2;
    if (std::abs(b - 2.5) < 1e-9) return 3;
    if (std::abs(b - 1.25) < 1e-9) return 4;
    throw std::runtime_error("lane rate not in DS Table 1");
}

// 端口宽度（通道数 4、2、1）对应的下标：0–2
inline unsigned width_index(unsigned w) { return w == 4 ? 0 : (w == 2 ? 1 : 2); }

// UM Table 30：4x/2x/1x 最小延迟，ns。行：宽度（4x、2x、1x）；列：速率（6.25、5.0、3.125、2.5、1.25 Gbaud）
const double kLatency[3][5] = {
    {106.0, 111.6, 128.4, 139.6, 195.6},
    {109.2, 115.6, 134.8, 147.6, 211.6},
    {115.6, 123.6, 147.6, 163.6, 243.6},
};

// 缓存准入阈值：剩余空闲包数大于该值才接受，下标为优先级0–3。
// 输入队列取 UM Table 26 的“两缓冲每优先级”列（BUF_ALLOC 复位值0）。
// 输出队列取 UM Table 28 的 FB_ALLOC＝0b011 列（复位值；Table 28 中优先级2、1、0 为 3、6、9）。
// BUF_ALLOC、FB_ALLOC 不作为参数：模型只保留复位配置，见说明“与完整版的区别”。
const unsigned kInThr[4] = {6, 4, 2, 0};
const unsigned kOutThr[4] = {9, 6, 3, 0};

// UM Table 20：QUADx_CFG 配置码到端口、通道数、PLL号的映射。
// 每个象限为 kMap[象限][配置码][0..4]，lanes为0表示列表结束；Q2、Q3 的配置码2、3未定义（全0）。
// 通道数即端口宽度（4x＝4、2x＝2、1x＝1）；通道号从低到高连续分配，见 UM Table 20。
struct PortMap {
    unsigned port, lanes, pll;
};
const PortMap kMap[4][4][5] = {
    {  // 象限0：端口0、4、8、12、16；PLL 0、4、8
        {{0, 4, 0}, {4, 4, 4}, {8, 4, 8}},
        {{0, 2, 0}, {12, 2, 0}, {4, 4, 4}, {8, 4, 8}},
        {{0, 2, 0}, {12, 2, 0}, {4, 4, 4}, {8, 2, 8}, {16, 2, 8}},
        {{0, 2, 0}, {12, 1, 0}, {16, 1, 0}, {4, 4, 4}, {8, 4, 8}},
    },
    {  // 象限1：端口1、5、9、13、17；PLL 1、5、9
        {{1, 4, 1}, {5, 4, 5}, {9, 4, 9}},
        {{1, 2, 1}, {13, 2, 1}, {5, 4, 5}, {9, 4, 9}},
        {{1, 2, 1}, {13, 2, 1}, {5, 4, 5}, {9, 2, 9}, {17, 2, 9}},
        {{1, 2, 1}, {13, 1, 1}, {17, 1, 1}, {5, 4, 5}, {9, 4, 9}},
    },
    {  // 象限2：端口2、6、10、14；PLL 2、6、10。配置码2、3未定义
        {{2, 4, 2}, {6, 4, 6}, {10, 4, 10}},
        {{2, 2, 2}, {14, 2, 2}, {6, 4, 6}, {10, 4, 10}},
        {},
        {},
    },
    {  // 象限3：端口3、7、11、15；PLL 3、7、11。配置码2、3未定义
        {{3, 4, 3}, {7, 4, 7}, {11, 4, 11}},
        {{3, 2, 3}, {15, 2, 3}, {7, 4, 7}, {11, 4, 11}},
        {},
        {},
    },
};

}  // namespace cps1848_tables

#endif
