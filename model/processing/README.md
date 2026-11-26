# 处理类 SystemC 模型

10 个处理类 SystemC/TLM 模型，覆盖 CPU、GPU、AI 加速器、DSP、可重构阵列和专用处理器。

[芯粒清单](Processor.xlsx)

| 模型 | 二级分类 | 核心功能 |
| --- | --- | --- |
| [rv32i](cpu/risc-v/rv32i/README.md) | 通用计算器CPU | 64 KiB 指令存储和 64 KiB 数据存储，执行 RV32I 指令，支持程序加载、运行和结果读取。 |
| [e203_p32_fc](cpu/risc-v/e203_p32_fc/README.md) | 通用计算器CPU | RV32IMAC 指令执行，访问外部存储并通过邮箱返回完成码。 |
| [gpu_t8_fc](gpu/general-purpose/gpu_t8_fc/README.md) | 图形处理器GPU | 双核、每核 4 线程的 8 位 SIMD 功能模型，检查内核写回与失败回滚。 |
| [gemmini_spi16_fc](ai/tpu/gemmini_spi16_fc/README.md) | AI专用处理器 | 16×16 INT8 矩阵阵列，支持权重驻留矩阵乘、转置、饱和、ReLU 和 TLM DMA。 |
| [npu_conv8_fc](ai/npu/npu_conv8_fc/README.md) | AI专用处理器 | 支持单层 INT8 卷积、重量化、ReLU 与 2×2 最大池化。 |
| [dsp_mac16_fc](dsp/fixed-point/dsp_mac16_fc/README.md) | 数字信号处理器DSP | 16 位有符号乘法和 40 位模累加，支持清零、乘法、乘加和乘减。 |
| [dsp_fp32_fc](dsp/floating-point/dsp_fp32_fc/README.md) | 数字信号处理器DSP | 支持 FIR、点积、逐元素算术、FFT 和 IFFT。 |
| [cgra_4x4_fc](fpga/cgra/cgra_4x4_fc/README.md) | 可重构计算器FPGA | 16 个可配置的处理单元，逐拍执行整数算术、逻辑、移位和乘累加。 |
| [img_sobel8_fc](special-purpose/image/img_sobel8_fc/README.md) | 专用处理器 | 使用 3×3 灰度窗口计算 Sobel 横纵梯度并输出饱和幅值。 |
| [audio_eq_fc](special-purpose/audio/audio_eq_fc/README.md) | 专用处理器 | 处理 48 kHz、16 位立体声，支持每声道 5 段定点 IIR、音量与限幅。 |

## 构建与运行

在任意模型目录中执行以下命令。CMake 需能找到用 C++17 构建的 SystemC 2.3.4。

```bash
cmake -S test -B test/build -DCMAKE_BUILD_TYPE=Release
cmake --build test/build
ctest --test-dir test/build --output-on-failure
```

模型参数位于 `json/`，自测试报告位于 `doc/`。延迟、功耗和面积的定义与出处见模型配置。
