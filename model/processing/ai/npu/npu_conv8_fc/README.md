# npu_conv8_fc

INT8 卷积神经网络处理器（NPU）的 SystemC-TLM 功能模型，分类为处理类 → AI 专用处理器。属于虚拟芯粒，latency、power、area 为 `json/npu_conv8_fc.json` 中的给定估算值，依据见 json 中各字段的 `source`。

## 功能

单层 INT8 卷积：输入 H×W×Cin（HWC 布局），卷积核 K×K（K 取 1 或 3），输出通道 Cout，stride 1/2，padding 0/1，int32 偏置。累加后做重量化（乘 multiplier，算术右移 shift，round-half-up，加 output zero-point，饱和到 int8），可选 ReLU 与 2×2 最大池化。

参数上限（均在 json 中）：H、W ≤ 32，Cin ≤ 16，Cout ≤ 16，K ≤ 3，stride ≤ 2，padding ≤ 1。

## 接口

一个 `tlm_utils::simple_target_socket`（`target_socket`），采用 TLM-2.0 阻塞传输。主机按“写层描述 → 写 IFM/WGT/BIAS → START → 查询 STATUS → 读 OFM”的顺序访问。

| 偏移 | 名称 | 访问 | 说明 |
| --- | --- | --- | --- |
| `0x0000` | CONTROL | 写 32 位 | bit0 START 启动计算，bit1 RESET 清空缓冲区、层描述与状态 |
| `0x0004` | STATUS | 读 32 位 | 1 IDLE，2 READY，4 BUSY，8 DONE，16 ERROR |
| `0x0010` | IN_H | 读写 32 位 | 输入高度 H |
| `0x0014` | IN_W | 读写 32 位 | 输入宽度 W |
| `0x0018` | IN_C | 读写 32 位 | 输入通道 Cin |
| `0x001C` | OUT_C | 读写 32 位 | 输出通道 Cout |
| `0x0020` | KSIZE | 读写 32 位 | 卷积核尺寸 K，取 1 或 3 |
| `0x0024` | STRIDE | 读写 32 位 | 步长 S，取 1 或 2 |
| `0x0028` | PAD | 读写 32 位 | padding P，取 0 或 1 |
| `0x002C` | FLAGS | 读写 32 位 | bit0 RELU，bit1 POOL2X2，其余位须为 0 |
| `0x0030` | REQ_MULT | 读写 32 位 | 重量化乘子，1 ~ 2³¹−1 |
| `0x0034` | REQ_SHIFT | 读写 32 位 | 重量化右移位数，0 ~ 31 |
| `0x0038` | OUT_ZP | 读写 32 位 | 输出零点，−128 ~ 127 |
| `0x003C` | OFM_H | 读 32 位 | 输出高度（池化之后），描述非法时为 0 |
| `0x0040` | OFM_W | 读 32 位 | 输出宽度（池化之后），描述非法时为 0 |
| `0x0044` | CYCLES | 读 32 位 | 当前层描述的总周期数 |
| `0x1000` | IFM | 读写 | 输入特征图缓冲区，容量 16 KB，`[(y·W+x)·Cin+c]`，INT8 |
| `0x8000` | WGT | 读写 | 权重缓冲区，容量 4 KB，`[((co·K+ky)·K+kx)·Cin+ci]`，INT8 |
| `0xA000` | BIAS | 读写 | 偏置缓冲区，容量 256 字节，每通道 int32 小端 |
| `0xC000` | OFM | 读 | 输出特征图缓冲区，仅 DONE 时可读，`[(oy·OFM_W+ox)·Cout+co]`，INT8 |

控制、状态与层描述寄存器为 32 位小端。每次访问在返回的 delay 上累加 `access_latency`。层描述非法（越界、K/S/P 取值非法、保留位非零、POOL 时输出过小等）时 STATUS 为 ERROR，START 被拒绝。

时序：MAC 数 = Ho·Wo·Cout·K²·Cin，周期数 = ⌈MAC / 256⌉ + 64，完成时刻 = 启动时刻 + 周期数 / 400 MHz。

## 构建与测试

依赖 C++17 和 SystemC 2.3.4。`include/utils/` 内含 nlohmann/json 与 fmt 头文件。SystemC 不在默认路径时设置 `SYSTEMC_HOME`。

```bash
cd test
cmake -S . -B build
cmake --build build
cd build && ./npu_conv8_fc_tb          # 或在 build 目录执行 ctest
```

参考向量由 numpy 独立实现生成，脚本与数据位于 `test/fixtures/`：

```bash
cd test/fixtures && python3 gen_npu_vectors.py     # 重新生成 npu_conv8_fc_vectors.txt
```

测试台覆盖信息接口、状态流程、手算小例子、31 组 numpy 参考向量（stride、padding、ReLU、池化、饱和边界）、完成时刻、层描述与缓冲区越界、忙时访问和复位。全部通过时返回 0。结果见 `doc/npu_conv8_fc芯粒自测试报告.docx`。
