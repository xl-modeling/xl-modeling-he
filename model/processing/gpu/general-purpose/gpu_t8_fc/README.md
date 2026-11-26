# gpu_t8_fc

GPU-T8-FC 图形处理器芯粒的 SystemC-TLM 指令功能模型，分类为处理类 → 图形处理器GPU。虚拟芯粒：2 个计算核心，每核心 4 线程的 8 位整数 SIMD 通用计算 GPU，16 位指令，256 条程序空间与 256 字节数据空间。模型逐线程解释归档 tiny-gpu 指令，不包括光栅化、纹理与显示输出。

模型以 1 ns 作为指令调度步长，不代表硬件周期，硬件并行调度与吞吐量未标定。latency（25 ns，一个 40 MHz 系统时钟周期）、area（3.17 mm²）来自数据手册；power（12.0 mW）为虚拟估算。依据见 `json/gpu_t8_fc.json` 中的 `source`，数据手册与归档契约见 `doc/`。

## 接口

一个 `tlm_utils::simple_target_socket`（`target_socket`），32 位总线，阻塞传输。多字节数据均为小端序。

| 地址 | 访问 | 含义 |
| --- | --- | --- |
| `0x0000` ~ `0x01FF` | 读写 | 256 条 16 位指令（程序空间） |
| `0x1000` ~ `0x10FF` | 读写 | 256 字节数据存储 |
| `0x2000` | 读写 | 本次运行的线程数，4、8、12、16，受 `max_threads` 限制 |
| `0x2004` | 写 | 写 1 启动一次运行，START 事务消耗发起端的时间注释 |
| `0x2008` | 读 | 位 0 忙，位 1 完成，位 2 运行错误 |
| `0x200C` | 读 | 最近一次成功运行的写事件数量 |
| `0x3000 + 4*i` | 读 | 第 `i` 次写事件，低 8 位为地址，随后 8 位为数据 |

运行失败（非法指令、除零或指令预算耗尽）时，数据存储和写事件恢复为启动前状态，状态寄存器置运行错误位。每次启动前调用方应装载程序与数据，并写入线程数。

`get_name()`、`get_version()`、`get_latency()`、`get_power()`、`get_area()` 与 `get_configs()` 读取 json 中的配置。

## 目录

| 目录 | 内容 |
| --- | --- |
| `include/` | `gpu_t8_fc.h`（SystemC 顶层与 TLM 接口），`detail/gpu_model.hpp`（逐线程指令解释器） |
| `source/` | `gpu_t8_fc.cpp`（地址映射、运行控制与回滚） |
| `json/` | 扁平格式的参数、性能参数、图标尺寸与端口 |
| `test/` | `gpu_t8_fc_tb.cpp`、`CMakeLists.txt`、`fixtures/`（`cases.json`、`kernels.txt`、独立参考脚本 `reference.py`） |
| `doc/` | `gpu_t8_fc芯粒自测试报告.docx`、数据手册 PDF、`ARCHIVED_CONTRACT.md`、`provenance.json`（上游提交与文件清单） |

## 构建与测试

依赖 C++17、CMake 和 SystemC 2.3.4。构建和运行测试不需要 Python。

```bash
cd test
cmake -S . -B build
cmake --build build -j8
cd build
./gpu_t8_fc_tb ../../json/gpu_t8_fc.json   # 通过时输出 SYSTEMC_PASS 与 TLM_TRANSACTION_VALIDATION_PASS，返回 0
ctest --test-dir . --output-on-failure      # 1 项
```

## 覆盖范围

| 项目 | 原测试（mid_test 归档） | 本测试台 |
| --- | --- | --- |
| 归档内核 | 56 个（4/8/12/16 线程，两种存储等待配置）逐项比对全部 256 字节数据存储 | 相同 56 个内核，DONE、256 字节输出逐字节比对 |
| 写事件 | 560 笔，逐项排序后比对 | 相同，合计 560 笔 |
| 事务边界 | 越界、非法启动、非法命令等拒绝检查 | 9 类拒绝检查，并增加线程数、事件地址与空数据检查 |
| 回滚 | 非法指令运行后内存与写事件恢复 | 相同 |
| CTest 用例 | 1 项 | 1 项 |

测试台以 `check()` 与 `info()` 输出结果，默认模式共 80 项检查全部 PASS。期望值由归档独立参考脚本 `test/fixtures/reference.py` 生成，并记录在 `cases.json` 与 `kernels.txt` 中，不由被测模型生成。

## 参考资料

- `doc/ARCHIVED_CONTRACT.md`：验收配置、指令覆盖及不覆盖范围（除零、非 4 倍数线程、线程分支发散）。
- `doc/provenance.json`：上游 tiny-gpu 提交与归档文件清单。上游未附独立 LICENSE。
