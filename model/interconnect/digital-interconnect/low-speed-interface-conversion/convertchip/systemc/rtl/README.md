# ConvertChip RTL

本目录放 ConvertChip（I²C→SPI 桥）的 RTL 源码，作为 SystemC 模型的推导依据和参考。**交付物是 SystemC 模型**，RTL 仿真不属于 `ctest`。

| 文件 | 内容 |
| --- | --- |
| `*.sv`、`files.f` | 芯片顶层 `i2c_spi_bridge_chip_top` 与 9 个模块，`files.f` 中的路径相对于模型目录 |
| `harness/harness_top.sv` | 引脚级测试外壳：主控开漏驱动、上拉和只读观测，不改动 DUT |
| `harness/rtl_driver.cpp` | Verilator 驱动：按场景逐位驱动引脚，输出事件轨迹（jsonl） |
| `run_rtl_sim.sh` | 编译 RTL，回放 `test/golden/scenarios` 的全部场景，并与 `test/golden/rtl_traces` 逐文件比对 |

运行：

```sh
bash rtl/run_rtl_sim.sh          # 需要 verilator 5.x 和 C++17 编译器，输出只写到 build/rtl/
```

SystemC 模型的测试（`test/convertchip_tb.cpp`）直接读取 `test/golden/` 中已经生成好的轨迹，不需要先跑 RTL。
