# ConvertChip 阶段一黄金参考

输入是 `scenarios/*.json`，输出是原始 RTL 引脚/只读内部观测的 `rtl_traces/*.jsonl`。没有 SystemC 模型参与生成。行为来源、完整状态机和 R01–R34 规则见 [反推记录](../derivation/rtl_derivation_record.md)。

## 运行与文件

从工作区根目录执行：

```bash
bash out/rtl_harness/run_all.sh
```

脚本离线调用 Verilator `--cc --exe --build`，构建放 `work/stage1/obj/`，编译日志放 `work/stage1/build.log`；然后逐个读取现有 JSON，重新生成全部 JSONL，运行测量/覆盖断言，最后运行只读目录校验。无需先运行场景生成器，也不依赖旧 obj、trace 或 summary。本工作区已存在 Verilator 5.048、g++-10 和 `/mnt/d/CodeOnly/.deps/include/nlohmann/json.hpp`；可用 `CXX`、`JSON_INCLUDE` 指向已有本地依赖，不访问网络。

| 文件 | 作用 |
|---|---|
| `../rtl_harness/harness_top.sv` | 实例化原始芯片顶层；tri1 上拉，主控 SDA/SCL 只能拉低或释放；内部信号只读别名 |
| `../rtl_harness/rtl_driver.cpp` | 原生 C++ 逐位 I²C 主控、SPI 引脚从机、ps/cycle 记录；不模拟芯片命令行为，不直接写 DUT 内存或寄存器 |
| `../rtl_harness/generate_scenarios.py` | 可选的确定性场景编写工具；已有 JSON 才是阶段一/二共用输入；`00_smoke` 手工编写，不会被此脚本改写 |
| `../rtl_harness/analyze_traces.py` | 检查 MOSI/MISO 与激励、拍数公式、复位/本地操作、总线周期及覆盖集合；不生成任何引脚事件 |
| `timing_measurements.json` / `.md` | 从原始 JSONL 提取的逐传输时序和本地命令/复位测量 |
| `validation_summary.json` | 是否通过、断言数、场景动作/事件/传输数及实际覆盖集合 |
| `sha256_manifest.json` | RTL、测试平台、输入场景和输出 JSONL 的 SHA-256；用于复现检查，不替代 `tools/readonly.sha256` |

## JSON 格式

顶层字段：`schema:1`、`name`、`i2c_clock`（100000 或 400000）、`actions`（按序执行）。整数均为十进制；字节范围 0..255；地址为 **7 位地址**。每个动作可有 `label` 和 `expect`，后者是观测结果的字段子集，失败即退出非零。

```json
{
  "schema": 1,
  "name": "example",
  "i2c_clock": 400000,
  "actions": [
    {"op":"reset", "addr_pins":0},
    {"op":"i2c_write", "address":40, "data":[1,150,60], "spi_miso":[105,165], "expect_spi":{"mask":1,"length":2}},
    {"op":"wait_irq", "timeout_cycles":10000},
    {"op":"i2c_read", "address":40, "length":2, "last_ack":false},
    {"op":"wait", "cycles":30},
    {"op":"status", "expect":{"result_valid":true,"result_length":2,"irq_asserted":false}}
  ]
}
```

| op | 字段及默认值 | 对应阶段二接口动作 |
|---|---|---|
| `reset` | `addr_pins=0`，`assert_cycles=4`，`settle_cycles=10`，`release_bus=true` | 地址引脚赋值，rst_n 拉低/释放，再等待；release_bus 是位级主控在复位后恢复空闲总线的清理动作 |
| `i2c_write` | `address=40`，`data=[]`，可选 `function`，`stop=true`，`repeated_start=false`，`bits_in_last_byte=8`，`continue_after_nack=false`，可选 `spi_miso` | TLM_WRITE；function 若给出就前插到 data；按顺序给 I2cExt；spi_miso 是此命令的外部 SPI 目标预设应答 |
| `i2c_read` | `address=40`，`length=0`，`stop=true`，`repeated_start=false`，`last_ack=false`，`bits_in_last_byte=8`，`ack_clock=true` | TLM_READ；最后字节默认 NACK，前面完整字节 ACK；部分末字节不生成第九位；最后完整字节可省略第九位用于 STOP 边界测试 |
| `wait` | `cycles` 或 `time_ps` 二选一；可选 `addr_pins` 在等待前改引脚 | 等待对应时间；可选字段映射到已有 addr_pins 信号，用于验证运行时地址引脚不重新锁存 |
| `wait_irq` | `asserted=true`，`timeout_cycles=10000000` | 等待 irq_n 对应电平，已满足立即返回；超时失败 |
| `status` | 无写入字段 | 读取 Status；不推进时间，不改状态 |

`data` 和 `spi_miso` 可以是字节数组，或 `{ "count":N, "seed":S, "stride":D }`。后者展开为第 i 字节 `(S+i*D)&255`；`function` 不计入 count。阶段二也先做此纯数据展开，再调用 TLM，不能把生成器长度当成芯片预知的报文长度。

`expect` 对写可检查 `addr_acked`、`data_acked`（含 Function ID）、逐字节 `acks`；对读可检查 `addr_acked`、`data`；对 reset/wait/wait_irq/status 可检查 Status 的任意字段。每个预期完成的 SPI 命令用 `expect_spi` 标注 mask/length，预期复位中断的 SPI 命令用 `expect_abort_spi:true` 标注；分析器要求预期集合与实际传输一一匹配，防止遗漏或多发。这些是测试完整性断言，不是 RTL 返回值。黄金参考仍以 JSONL 中的实际 ACK、数据、事件和时间为准。

### 报文边界与部分字节

- `repeated_start` 描述 **当前动作的起始边界**。一条 I²C 动作 stop=false 时，下一条 I²C 动作必须 repeated_start=true；wait/status 不改变边界，reset 清掉边界。测试平台实际产生对应的 START，不只修改软件标志。
- `stop=false` 不自动在动作末尾制造重复 START，允许在下一条动作之前等待、读 Status 或复位。阶段二要保留未提交帧，直到下一个边界决定丢弃/提交，不能看到一次调用结束就执行。
- `bits_in_last_byte<8` 时最后数组元素只驱动指定数量的高位，没有 ACK 周期；它不是完整字节，不计入 data_acked。读返回的部分元素为已采到的比特组成的低位整数，JSONL 同时给 `bits` 和 `complete=false`。阶段二比较时对模型返回的末字节取 `(byte >> (8-bits)) & ((1<<bits)-1)`，不能把部分元素当成完整读取的芯片字节。
- `ack_clock=false` 只用于最后一个完整读字节后直接 STOP 的测量，表示没有第九位。这个字段在既定 I2cExt 中没有同名位；阶段二需按反推记录“待确认”第 2 项声明计时映射。last_ack=true 表示已实际驱动 ACK；不能把省略 ACK 时钟等同于驱动 NACK。
- 部分读 STOP/重复 START 必须能够在开漏 SDA 上真正发生。本场景使用 FF 应答，使这些边界附近 SDA 可释放；测试平台遇到目标仍拉低 SDA 的 STOP 请求会失败，不伪造 STOP 事件。
- `continue_after_nack=true` 会在第一个数据 NACK 后继续发剩余字节，用于记录整帧无效后的 NACK 保持；默认在首 NACK 后停止发送后续数据。

以上是测试脚本/接口映射的定义；对应实际 RTL 提交/取消、部分读及开漏行为的依据为 `rtl/packet_receiver.sv:42-60`、`rtl/i2c_target_frontend.sv:180-198,292-325`、`rtl/i2c_spi_bridge_chip_top.sv:19`。

## JSONL 事件与计时

每行独立 JSON，均有 `event`、`time_ps`（整数 ps）、`cycle`（已发生的系统上升沿计数）、`action`（0 起的场景动作索引，初始化为 -1）。30 MHz 采用 `floor(k*50000/3)` ps 的半沿调度；同一 ps 内的不同事件按 JSONL 行序排序。时间推进来自 RTL 时钟与真实引脚驱动，未用公式回填时间戳。

| event | 内容 |
|---|---|
| `metadata` | schema、场景名、Verilator 版本、系统周期和外部 I²C 速率 |
| `action_begin` / `action_end` | 动作与观测结果；expect 失败不会产生最终 scenario_pass |
| `reset_pin` | 主控断言/释放 rst_n，含地址引脚设置 |
| `i2c_start_pin` / `i2c_stop_pin` | 从解析后的真实 SCL/SDA 电平检测物理边界 |
| `i2c_ack` | 地址/写数据的每个第九位采样，role、index、byte、acked；器件与主控开漏共同决定 SDA |
| `i2c_read_byte` / `i2c_master_ack` | 引脚采出的字节或部分比特；主控实际 ACK/NACK 的时间 |
| `i2c_partial_write` / `i2c_result` | 截断元素、整条报文地址 ACK、写 ACK 数或读取值 |
| `spi_cs` | mask、建立/撤销、mode、lsb_first、half_period_cycles、transfer 序号 |
| `spi_edge` | 每个 SCK 边沿的序号、电平、MOSI、MISO、是否采样；MISO 在移位沿后准备，采样沿前稳定 |
| `spi_transfer` | 从采样引脚拼出的 MOSI/MISO、边沿数、样本数、complete、CS 起止时间与测量拍数、发起命令 request_action |
| `irq` | 实际上拉 IRQ 引脚的每次电平变化，asserted=true 表示低 |
| `rtl_state` | 只读状态/脉冲的变化，帮助定位同步延迟、提交、busy、结果发布、GAP；这类事件不是额外的公开模型端口 |
| `status` / `scenario_pass` | 公开状态快照；场景完成和传输计数 |

SPI mode/位序/H 的声明值由只读的 engine 锁存寄存器给出（`rtl/spi_host_engine.sv:211-215`），MOSl/MISO 数据、边沿和 CS/IRQ 时间由引脚观测，不从 RAM 读回凑结果。reset 中断的传输 `complete=false`，不当成正常完成的 SPI 目标调用；它仍保留已经发生的边沿。

物理 STOP 与内部 bus_stop 的时间戳有区别。busy 探测期间其他报文的 STOP 不覆盖正在进行的 SPI 的发起 STOP；每个 SPI 在 CS↓时锁存它自己的时间基准。CS 高电平间隔以 release→engine ready 单独记录，不能误用两条 I²C 命令之间的空闲时间代替 RTL GAP。

## 场景覆盖表

| 场景 | 覆盖要点 | 反推规则 |
|---|---|---|
| `00_smoke` | 配置、两字节 SPI、读回、IRQ 清除 | R16–R22、R25、R27–R29 |
| `01_spi_matrix` | 4 速度×4 模式×2 位序，轮转覆盖全部 7 mask；保留位屏蔽；字节边界预取 | R16–R22 |
| `02_unsupported_ids` | 全部 245 个不支持 ID；NACK 后继续发数据保持 NACK；空写 probe | R06、R10、R12 |
| `03_local_commands` | F0 0/1/多 payload，F1/F2/FE 额外字节错误；结果/IRQ 保持；FE 完整字符串与越界；Idle 及匹配/不匹配探测 | R05、R11、R16、R23–R26、R30 |
| `04_buffer_boundaries` | 0/1/2/1023/1024/1025 payload；长读超过 1024 不回绕；有效与无效结果 | R08–R12、R20、R25–R26 |
| `05_read_termination_irq` | 首字节部分读、地址后直接 STOP、完整读无第九位、ACK 后 STOP、NACK 提前结束、重复 START、有完整字节后截断 | R25–R29 |
| `06_abort_and_truncation` | 重复 START 丢弃 F0/SPI 暂存；旧结果失效；1/3 bit 截断；I²C 完整/部分写中途复位 | R07–R15、R31 |
| `07_busy_reset` | SPI 忙时读/写地址 NACK；慢速 SPI 已产生边沿后的复位；无结果发布/IRQ 残留 | R04、R18、R22、R31 |
| `08_addresses` | 8 种地址引脚；运行时改引脚不改变已锁存地址 | R02–R05 |
| `09_i2c_100khz` | 同一动作格式换 100kHz 外部时钟，覆盖四个 SPI 档 | R03、R16–R22 |
| `10_idle_and_irq_retention` | Idle 下匹配读地址因无结果 NACK 仍唤醒；FE 保留已有 IRQ | R05、R23–R24、R29 |

覆盖集合和计数由 `validation_summary.json` 核对。没有把这些定向场景说成所有数据/相位组合的穷举；详细不足与阶段二接口问题见反推记录的“待确认”和第 8 节。
