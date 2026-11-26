# rng90

RNG90 真随机数发生器芯粒的 SystemC-TLM 架构功能模型，分类为对抗类 → 真随机数发生器TRNG。属于虚拟芯粒，参考器件为 Microchip RNG90（DS40002499A），执行时间取数据手册典型档，功耗与面积取自数据手册，具体来源见 `json/rng90.json` 中各字段的 `source`。

## 接口

一个 `tlm_utils::simple_target_socket`（`socket`），采用 TLM-2.0 阻塞传输。主机提交 Random 命令、轮询状态、读取结果；物理熵源与厂商内部 DRBG 不建模，结果块由外部数据源回调 `BlockSource` 提供。

| 地址 | 访问 | 说明 |
| --- | --- | --- |
| `0x00` | 写 24 字节 | `16 00 00 00` 加 20 字节数据。接受后进入忙状态并替换旧结果；忙时拒绝写入 |
| `0x04` | 读 1 字节 | 状态：0 空闲、1 忙、2 成功结果就绪、3 错误结果就绪 |
| `0x08` | 读 32 字节或 1 字节 | 成功时读取 32 字节随机块，错误时读取 1 字节错误码（`0x03` 解析错误、`0x0F` 数据源无数据）；可重复读取；空闲或忙时拒绝 |
| `0x0C` | 写 1 字节 `0x01` | 开始新的仿真会话，清除结果并取消未完成的操作，下条命令恢复首次执行时间 |

时序：首次 Random 执行时间（含自检）与后续执行时间分别由 `first_latency`、`latency` 给出，典型档为 57.0 ms 与 20.2 ms（DS40002499A 表 5-6，第21页）。给 `b_transport` 的延时在消费后才处理事务。TLM 层拒绝空指针、零长度、环绕、字节使能等非法访问，返回对应的 TLM 响应。

构造方式：

- `Rng90(name, source, timing = {})`：原有接口，直接给定数据源和执行时间。
- `Rng90(name, const configs& cfgs, source)` 与 `Rng90(name, config_file, source)`：从扁平 json 读取配置，`source` 仍由调用者提供。

模型提供 `get_name()`、`get_version()`、`get_latency()`（后续执行时间，ns）、`get_first_latency()`（首次执行时间，ns）、`get_power()`（mW）、`get_area()`（mm²）、`get_configs()`。

## 构建与测试

依赖 C++17 和 SystemC 2.3.4。`include/utils/` 内含 nlohmann/json 与 fmt 头文件。SystemC 不在默认路径时设置 `SYSTEMC_HOME`。

```bash
cd test
cmake -S . -B build
cmake --build build
cd build && ctest --output-on-failure
```

`ctest` 包含三项：典型档（`json/rng90.json`）、最大档（`test/fixtures/rng90_max.json`，执行时间 72.0 ms 与 25.3 ms）、负对照（故意改坏一个期望值，应返回非零，ctest 以 `WILL_FAIL` 判定通过）。可选的 UBSan 版本用 `cmake -S . -B build-ubsan -DRNG90_UBSAN=ON` 配置。

测试台 `rng90_tb` 的用法：`rng90_tb [config.json] [--profile typical|maximum] [--negative-control]`。测试覆盖配置接口、寄存器访问与 TLM 错误响应、命令解析错误、首次与后续执行时序、固定外部数据块、全零块、数据源耗尽与恢复、重启取消。自测试报告见 `doc/rng90芯粒自测试报告.docx`，数据手册见 `doc/RNG90-CryptoAuthentication-Data-Sheet-DS40002499.pdf`。

## 覆盖范围与限制

模型只验证架构级的命令契约与调度行为，不涉及物理随机性、熵质量、I²C 帧与引脚时序、其他设备命令和内部自检。执行时间为仿真调度参数，不代表芯片实测时延。功耗 4.125 mW 为保守估计（最大计算电流与最高电压），数据手册未给典型计算电流。面积取 8-Pad UDFN 的 2 mm × 3 mm 封装足迹。
