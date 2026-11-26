# gemmini_spi16_fc

GEMMINI-SPI16-FC 矩阵 AI 芯粒的 SystemC-TLM 功能模型，分类为 **处理类 → AI 专用处理器**。模型为手写 SystemC 2.3.4 功能实现，不依赖 Verilator、VCS 或门级库。时延、功耗和面积取值及依据见 `json/gemmini_spi16_fc.json`。

## 分类与参数

| 项 | 取值 |
| --- | --- |
| 计算阵列 | 16×16，INT8 输入与权重，INT32 累加 |
| 存储 | 4 KiB 暂存区（256 行 × 16 字节），4 KiB 累加区（64 行 × 16 个 INT32） |
| 数据流 | WS 矩阵乘；单位缩放；A 或 B 单独转置；INT8 饱和与 ReLU |
| 调度步长 | 25 ns（对应 40 MHz 系统时钟） |
| 时延 / 功耗 / 面积 | 25 ns / 35 mW / 2.4649 mm²（功耗为估算值，见 json） |

## 接口

两个 TLM-2.0 套接字：

- `target_socket`：32 位小端、对齐的阻塞寄存器事务，TLM 字节地址 = SPI 字地址 × 4。
- `memory_socket`：外部内存 DMA 字节块读写，由上层系统或测试夹具提供数据。

| 字节地址 | 访问 | 说明 |
| --- | --- | --- |
| `0x000` | 读 | ID `0x474D3136` |
| `0x004` | 读 | STATUS：bit0 待接收命令，bit4 忙，bit7 错误 |
| `0x008` | 写 | bit0 提交命令快照 |
| `0x040`–`0x054` | 写 | funct、rs1 低/高字、rs2 低/高字、FLAGS |
| `0x400` | 写 | 写 `1` 复位控制状态，保留已写入的本地数据 |

地址、长度、字节使能或命令不合法时返回对应 TLM 错误响应。未建模的 DMA 控制寄存器访问返回命令错误。功能边界与未覆盖项见 `doc/CONTRACT.md`。

## 构建与测试

依赖 C++17、CMake 与 SystemC 2.3.4。若 SystemC 不在默认路径，设置 `SYSTEMC_HOME`。

```bash
cmake -S test -B test/build
cmake --build test/build -j8
cd test/build && ./gemmini_spi16_fc_tb        # 或 ctest --test-dir . --output-on-failure
```

测试台默认读取 `json/gemmini_spi16_fc.json` 与 `test/fixtures/cases.txt`，也可以通过命令行参数指定：`./gemmini_spi16_fc_tb <json> <cases.txt>`。全部检查通过返回 0，否则返回 1。

## 覆盖范围

- 信息接口：name、version、category、阵列参数、latency、power、area。
- 寄存器协议：非法地址、长度、字节使能、空指针、无效命令、复位写入等 11 类拒绝及状态不变检查。
- 单元用例 SC-U01 至 SC-U12：复位、只写读零、满邮箱、命令快照、零填充、传输中复位、内存有效性、非法命令、暂存区末行、复位保留内存、未建模接口。
- 功能向量 44 组（4 组往返、16 组矩阵乘、24 组扩展），SystemC 输出与 `test/fixtures/generate_cases.py` 生成的独立 Python 整数参考逐元素比对。
- 负对照：故意改坏 `matmul_0` 的一个期望元素，比对必须检出。

回归结果与测试报告见 `doc/gemmini_spi16_fc芯粒自测试报告.docx`。
