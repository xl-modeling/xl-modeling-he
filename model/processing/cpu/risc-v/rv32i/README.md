# rv32i

RV32I 通用计算器 CPU 芯粒的 SystemC-TLM 架构功能模型，分类为处理类 → 通用计算器CPU → 精简指令集 CPU → RISC-V。虚拟芯粒：单核、单硬件线程、RV32I 整数指令集，64 KiB 指令存储和 64 KiB 数据存储，无缓存。

核心是 mid_test 中两份原 RTL（`suites/cpu/architecture/rtl/rv32i_core.sv`、`suites/cpu/benchmarks/rtl/rv32i_cpu_bench_soc.sv`，提交 fe9b11b）经 Verilator 5.020 生成的 SystemC 周期模型（`source/generated/`，运行时见 `source/verilator/`）。本目录只交付 SystemC 代码，RTL 不随附，来源版本和生成命令见 `doc/provenance.json`。外层 `Rv32i` 以 TLM-2.0 控制接口提供复位、运行、程序装载及输出读取。时序按 10 MHz 参考时钟（100 ns 周期）推进。latency、area、power 为虚拟芯粒估算值，依据见 `json/rv32i.json` 中对应字段的 `source`。

## 接口

一个 `tlm_utils::simple_target_socket`（`control`），采用 TLM-2.0 阻塞传输，4 字节小端对齐事务。地址单位为字节。

| 地址 | 访问 | 含义 |
| --- | --- | --- |
| `0x00` | 读写 | 低有效复位，0 为复位，1 为释放 |
| `0x04` | 读写 | 运行使能，0 暂停，1 运行 |
| `0x08` | 读写 | 4 位程序装载数据（0 ~ 15） |
| `0x0C` | 读写 | 程序装载写使能 |
| `0x10` | 只读 | 位 0 为停机，位 1 为异常 |
| `0x14` | 只读 | 4 位 GPIO |
| `0x18` | 只读 | 32 位程序结果 |
| `0x1C` | 只读 | 位 7:0 为控制台字符，位 8 为字符有效 |

加载程序时保持运行关闭，按每个 32 位字从低位到高位依次送入 8 个半字节，写使能有效时由时钟上升沿接收。装载完成后关闭写使能并开启运行。非法地址、长度、命令、字节使能、取值越界及只读写入返回对应 TLM 错误状态，控制状态保持原值。发起端的到达时间注释由目标先消耗，再驱动信号。

`get_name()`、`get_version()`、`get_latency()`、`get_power()`、`get_area()` 与 `get_configs()` 读取 json 中的配置。

## 目录

| 目录 | 内容 |
| --- | --- |
| `include/` | `rv32i.h`，SystemC 顶层 `Rv32i` 与公有接口 |
| `source/` | `rv32i.cpp`（TLM 控制逻辑）、`generated/`（Verilator 生成的 SystemC 源码）、`verilator/`（运行时支持源码） |
| `json/` | 扁平格式的参数、性能参数、图标尺寸与端口 |
| `test/` | `rv32i_tb.cpp`、`CMakeLists.txt`、`malformed_image.cmake`、`fixtures/`（11 个定向程序及畸形镜像） |
| `doc/` | `rv32i芯粒自测试报告.docx`、`provenance.json`（生成命令与源码路径）、`licenses/`（Verilator 相关许可证） |

## 构建与测试

依赖 C++17、CMake 和 SystemC 2.3.4。Verilator 生成的源码已随包提供，构建不需要 Verilator。

```bash
cd test
cmake -S . -B build
cmake --build build -j8
cd build
./rv32i_tb ../../json/rv32i.json      # 依次运行协议测试、11 个定向程序和畸形镜像检查，全部通过返回 0
ctest --test-dir . --output-on-failure  # 按用例注册的 13 项
```

单独运行一个定向程序，例如 `./rv32i_tb ../../json/rv32i.json ../test/fixtures/integer_control.hex integer_control 0 0 1 2`，参数依次为配置、镜像、名称、期望 trap、期望结果（16 进制）、是否检查暂停及复跑次数。仅运行协议测试使用 `./rv32i_tb ../../json/rv32i.json protocol`。

## 覆盖范围

| 项目 | 原测试（mid_test 归档） | 本测试台 |
| --- | --- | --- |
| CTest 用例 | 13 项：协议测试 1、定向程序 11、畸形镜像 1 | 13 项，与原用例一一对应 |
| 定向程序 | 11 个，其中 `integer_control`、`memory_width_capacity` 各复跑 2 次并检查暂停保持 | 相同 11 个程序，参数不变 |
| 检查项 | 以程序结果与 TLM 响应为主 | 默认模式共 231 项 `check` 结果，全部 PASS |

测试台以 `check()` 与 `info()` 输出结果，全部通过返回 0，任一项失败返回 1。定向程序的期望结果来自 `test/fixtures/manifest.json`（每个程序的范围与预期结果）。

## 参考资料

- `doc/provenance.json`：Verilator 版本、生成命令、源码提交号与生成文件清单。
- `doc/licenses/`：Verilator 运行时的 GPL-3、LGPL-3 与版权声明。
