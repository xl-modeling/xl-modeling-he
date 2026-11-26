# GEMMINI_SPI16_FC 芯粒 SystemC 模型

处理类 AI 张量加速器，XL 封装版本 0.1。模型复用 `mid_test/suites/processing_systemc/gemmini` 的手写 SystemC 功能核心及原向量。`gemmini_functional.hpp` 和 `gemmini_functional.cpp` 保留原实现，`gemmini_spi16_fc.h` 和 `gemmini_spi16_fc.cpp` 提供 XL 模型顶层。完整功能边界见本目录 `CONTRACT.md`。

## 功能和参数

- 16×16 运算阵列，INT8 输入和 INT32 累加，含 4 KiB 暂存区和 4 KiB 累加区。覆盖已验证的 WS 矩阵运算、数据搬运、转置、饱和和 ReLU。
- 内部工作线程保留原核心的 25 ns 调度步长。该步长用于命令处理和等待事件，芯粒时延、面积及功耗以 json 为准：时延取 25 ns 调度步，面积与功耗的依据见 json 中各字段的 source。
- 功能模型保留命令邮箱、状态和数据传输行为。真实 SPI 位级时序、TileLink 信号级时序和完整 Gemmini 指令集不属于功能范围。

## TLM 接口

`target_socket` 接受小端、对齐的 4 字节阻塞寄存器事务，流宽至少 4，字节使能为空。原 SPI 字地址乘以 4 得到 TLM 字节地址。`memory_socket` 发起外部内存的 DMA 字节块读写，测试夹具通过此端提供数据。

| 字节地址 | 方向 | 含义 |
|---|---|---|
| `0x000` | 读 | 标识 `0x474D3136` |
| `0x004` | 读 | 状态，位 0 为待接收命令，位 4 为忙，位 7 为错误 |
| `0x008` | 写 | 置位 0 提交快照 |
| `0x040`–`0x054` | 写 | funct、rs1 低/高字、rs2 低/高字、FLAGS |
| `0x400` | 写 | 写 `1` 复位寄存器和控制状态，保留已写入的本地数据 |

地址、长度、字节使能或命令不合法时返回相应 TLM 错误。原功能模型未实现的响应和 DMA 控制寄存器访问返回命令错误。

## 回归测试

在芯粒目录运行以下命令。测试使用随包固定向量，依赖 C++17、CMake 和 SystemC 2.3.4。

```sh
cmake -S test -B /tmp/gemmini-xl-build
cmake --build /tmp/gemmini-xl-build
ctest --test-dir /tmp/gemmini-xl-build --output-on-failure
```

回归使用历史 44 组向量和 12 组定向测试，另检查顶层事务拒绝、错误状态和故意修改的矩阵期望值。
