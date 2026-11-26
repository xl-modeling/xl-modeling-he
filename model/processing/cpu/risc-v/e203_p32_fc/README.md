# e203_p32_fc

E203-P32-FC 处理器芯粒的 SystemC-TLM 指令功能模型，分类为处理类 → 通用计算器CPU。单核 RV32IMAC 处理器，通过外部存储夹具访问程序与数据。模型为手写的指令功能模型（`include/e203_isa.hpp`），不链接 RTL 或仿真器；指令执行后等待 `instruction_step_ns`（默认 1 ns）作为调度步长，不代表硬件周期。

latency（25 ns，一个 40 MHz 系统时钟周期）、area（3.17 mm²）来自数据手册；power（4.0 mW）为虚拟估算。数据手册未给出 CPI 与功耗数值，依据见 `json/e203_p32_fc.json` 中的 `source`。数据手册与模型契约见 `doc/`。

## 接口

一个 `tlm_utils::simple_target_socket`（`target_socket`），采用 TLM-2.0 阻塞传输，4 字节小端对齐事务，字节使能为空。

| 地址 | 访问 | 含义 |
| --- | --- | --- |
| `0x80000000` ~ `0x8000FFFC` | 读写 | 64 KiB 外部程序与数据存储夹具（运行中只读） |
| `0x00` | 读 | 标识 `0x45323033` |
| `0x04` | 写 | 1 清除状态和存储，2 从空闲状态启动 |
| `0x08` | 读 | 0 空闲，1 运行，2 通过，3 失败 |
| `0x0C` | 读 | 完成邮箱值 |
| `0x10` ~ `0x1C` | 读 | 指令数、压缩指令数、加载数、存储数 |

完成邮箱地址为 `0x8000FFF0`，程序写入 1 表示通过。

`get_name()`、`get_version()`、`get_latency()`、`get_power()`、`get_area()` 与 `get_configs()` 读取 json 中的配置。

## 目录

| 目录 | 内容 |
| --- | --- |
| `include/` | `e203_p32_fc.h`（SystemC 顶层），`e203_isa.hpp`（原指令核心） |
| `source/` | `e203_p32_fc.cpp`（JSON 配置、调度与 TLM 寄存器接口） |
| `json/` | 扁平格式的参数、性能参数、图标尺寸与端口 |
| `test/` | `e203_p32_fc_tb.cpp`、`CMakeLists.txt`、`fixtures/`（62 个共同程序映像及清单 `programs.txt`） |
| `doc/` | `e203_p32_fc芯粒自测试报告.docx`、数据手册 PDF、`CONTRACT.md`、`model.md`、`upstream_source.json`（上游版本与配置）、`LICENSE.E203` |

## 构建与测试

依赖 C++17、CMake 和 SystemC 2.3.4。程序映像已随包提供，构建不需要 RISC-V 工具链。

```bash
cd test
cmake -S . -B build
cmake --build build -j8
cd build
./e203_p32_fc_tb ../../json/e203_p32_fc.json   # 全部检查通过返回 0
ctest --test-dir . --output-on-failure           # 1 项
```

## 覆盖范围

| 项目 | 原测试（mid_test 归档） | 本测试台 |
| --- | --- | --- |
| 共同程序 | 62 个，每个须向完成邮箱写入 1；另有 UBSan 构建复跑 | 62 个，与原清单相同，每个检查完成码、邮箱、状态与计数 |
| 事务边界 | 10 类拒绝检查 | 10 类，与原检查一一对应，另检查失败事务不改变状态 |
| 负对照 | 完成码 3 的 `rv32ui-simple` 须被检出 | 相同 |
| CTest 用例 | 1 项 | 1 项（默认模式包含全部检查） |

测试台以 `check()` 与 `info()` 输出结果。默认模式下共 210 项检查全部 PASS，返回 0。

## 参考资料

- `doc/CONTRACT.md`：指令、CSR、存储及时序的覆盖边界与不覆盖范围。
- `doc/model.md`：功能、参数及 TLM 接口说明。
- `doc/e203_p32_fc_datasheet.pdf`：数据手册（Rev 1.1）。
