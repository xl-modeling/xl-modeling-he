# convertchip 模型说明

本模型仅根据本工作区 RTL 和阶段一 Verilator 黄金轨迹实现，分类为低速接口转换。不宣称与其他同类器件兼容。行为规则以冻结的 [阶段一记录](../../derivation/rtl_derivation_record.md) 的 R01–R34 为索引；阶段二解释和待确认事项见 [changes_stage2.md](../../derivation/changes_stage2.md)。

## 文件

| 路径 | 内容 |
| --- | --- |
| `include/convertchip.h` | `ConvertChip`、固定端口、只读 `Status`、全部成员说明 |
| `include/convertchip_ext.h` | 任务提供的扩展，逐字节保持原样 |
| `source/convertchip.cpp` | 逐字节接收、独立 manager/SPI/reset 进程；函数注释引用 R 编号 |
| `json/convertchip.json` | 元数据、RTL 常数、外部总线时间、每项 source 和范围 |
| `test/convertchip_tb.cpp` | 同场景驱动、黄金轨迹逐项对照、敏感性及复位/对端合同检查 |
| `test/check_config.py` | 合法配置和 12 个非法配置的构造检查 |
| `test/CMakeLists.txt` | SystemC 2.3.4、nlohmann/json 3.12.0，4 项 CTest |
| `doc/stage2_validation.json` | 最终计数、时序误差、敏感性、冻结文件检查的机器可读摘要 |

在工作区根目录构建，不需要网络：

```bash
export SYSTEMC_HOME=$HOME/opt/systemc-2.3.4
cmake -S out/chiplet/test -B work/build_model -DNLOHMANN_JSON_INCLUDE_DIR=/mnt/d/CodeOnly/.deps/include
cmake --build work/build_model
(cd work/build_model && ctest --output-on-failure)
bash tools/verify_rtl_unchanged.sh
```

本环境采用 SystemC 配置给出的 C++17，g++ 10.5.0。构建启用 `-Wall -Wextra -Wpedantic`。生成文件和结果都在 `work/build_model/`；编译日志在 `work/stage2/`。运行 `work/build_model/convertchip --untimed --output work/my_results` 可单独执行零时间模式；`--scenario 00_smoke` 选择单组；`--contract` 运行补充检查。手动运行的 `--output` 也须位于 `out/` 或 `work/`。

## 结构与接口

```mermaid
flowchart LR
  I[I²C 主控 SC_THREAD] -->|I2cExt + TLM| F[transport 逐字节接收]
  F --> P[帧暂存与 STOP 提交]
  P --> M[manager_thread 验证和本地命令]
  F <--> R[单个 1024 B RAM]
  M <--> R
  M --> S[spi_thread 预装/建立/移位/保持/GAP]
  S <--> R
  S -->|CS 撤销时一次 TLM| T[SPI 目标 + SpiExt.miso]
  X[reset_assert/reset_release] --> F
  X --> M
  X --> S
  S --> O[drive_outputs: CS/IRQ]
  M --> O
```

| 端口 | 类型 | 载荷/约定 | 依据 |
| --- | --- | --- | --- |
| `i2c` | `simple_target_socket<ConvertChip>` | 7 位地址；写 data 为 ID+payload，读 data 为结果；一调用一报文；线程内调用 | R03/R06/R25；接口 §3 |
| `spi` | `simple_initiator_socket<ConvertChip>` | address 为三位并行片选 mask，data 为 MOSI；目标填 `SpiExt.miso`，须同长 | R17/R20；接口 §4 |
| `rst_n` | `sc_in<bool>` | 异步低有效；释放、地址锁存、ready 分开处理 | R02/R31 |
| `addr_pins` | `sc_in<sc_uint<3>>` | 复位释放后锁存一次 | R02 |
| `spi_csb` | `sc_out<sc_uint<3>>` | 低有效，无传输为 111 | R17/R34 |
| `irq_n` | `sc_out<bool>` | 低有效，1 表示开漏释放 | R30/R34 |

`status()` 返回初始化就绪、manager 忙、锁存地址、配置、结果有效/长度、IRQ、Idle；`ready` 严格取 `address_valid && bus_ready`。另有只读 `spi_ready` 与 `spi_phase` 用于观察独立 GAP 和分段时间，不增加命令。`get_name()/get_version()/get_latency()` 只读，不推进时间。不提供功耗、面积、能耗 API。

## 参数与依据

每项都从 JSON 读取。固定产品参数的 `valid_range` 为单点，数组还用 `element_ranges` 逐元素锁定原 RTL 值。范围、类型、缺字段、固定数组形状不符时构造抛异常。`i2c_clock` 除范围检查外还限制为 100000 或 400000。测试更换 SPI 档位通过 F0 完成，不修改固定的分频表。

| 参数 | 值 | 单位 | source/依据 |
| --- | --- | --- | --- |
| `name` | "convertchip" | — | brief/INTERFACES.md:6 |
| `version` | 0.1 | — | brief/INTERFACES.md:6 |
| `category` | "Interconnect-Digital-InterfaceConversion-LowSpeedInterfaceConversion" | — | brief/INTERFACES.md:6 |
| `timing_enabled` | true | — | brief/MODELING_RULES.md:4.3; functional abstraction |
| `system_clock` | 30000000 | Hz | R01 rtl/i2c_spi_bridge_chip_top.sv:23 |
| `i2c_clock` | 400000 | Hz | External stimulus: out/rtl_harness/rtl_driver.cpp:129-130; golden 09_i2c_100khz |
| `buffer_depth` | 1024 | bytes | R01 rtl/i2c_spi_bridge_chip_top.sv:23 |
| `num_cs` | 3 | — | R01 rtl/i2c_spi_bridge_chip_top.sv:23 |
| `address_prefix` | 40 | — | R03 rtl/i2c_spi_bridge_top.sv:106 |
| `spi_id_min` | 1 | — | R06 rtl/packet_receiver.sv:38 |
| `spi_id_max` | 7 | — | R06 rtl/packet_receiver.sv:38 |
| `function_config` | 240 | — | R06 rtl/packet_receiver.sv:39 |
| `function_irq_clear` | 241 | — | R06 rtl/packet_receiver.sv:39 |
| `function_idle` | 242 | — | R06 rtl/packet_receiver.sv:40 |
| `function_info` | 254 | — | R06 rtl/packet_receiver.sv:40 |
| `config_mask` | 47 | — | R16 rtl/transaction_manager.sv:229 |
| `speed_mask` | 3 | — | R18 rtl/spi_host_engine.sv:215 |
| `cpha_bit` | 2 | — | R19 rtl/spi_host_engine.sv:212 |
| `cpol_bit` | 3 | — | R19 rtl/spi_host_engine.sv:211 |
| `order_bit` | 5 | — | R19 rtl/spi_host_engine.sv:213 |
| `reset_config` | 0 | — | R31 rtl/transaction_manager.sv:189 |
| `bits_per_byte` | 8 | — | R07 rtl/i2c_target_frontend.sv:261-267 |
| `i2c_clocks_per_byte` | 9 | — | brief/INTERFACES.md:3; R07 rtl/i2c_target_frontend.sv:261-284 |
| `spi_edges_per_byte` | 16 | — | R19 rtl/spi_host_engine.sv:245-246 |
| `stop_sync_cycles` | 2.5 | cycles | R13 rtl/i2c_bus_sync.sv:47-54; measured falling-edge stimulus, out/golden/timing_measurements.md |
| `stop_to_submit_cycles` | 2 | cycles | R12/R15 rtl/i2c_target_frontend.sv:180-185; rtl/packet_receiver.sv:57; rtl/transaction_manager.sv:215-221 |
| `validate_cycles` | 1 | cycles | R12 rtl/transaction_manager.sv:156-158 |
| `config_wait_cycles` | 1 | cycles | R16 rtl/transaction_manager.sv:169 |
| `spi_preload_cycles` | 4 | cycles | R21 rtl/spi_host_engine.sv:112-114,133-142,227-229; golden timing_measurements.md |
| `spi_handshake_cycles` | 1 | cycles | R18 rtl/transaction_manager.sv:171,255; rtl/spi_host_engine.sv:203-222 |
| `bus_stop_to_cs_cycles` | 8 | cycles | R21 measured out/golden/timing_measurements.md; 2+1+1+4 |
| `spi_setup_half_periods` | 1 | — | R21 rtl/spi_host_engine.sv:231-244 |
| `spi_hold_half_periods` | 1 | — | R21 rtl/spi_host_engine.sv:299-309 |
| `spi_gap_half_periods` | 2 | — | R22 rtl/spi_host_engine.sv:309,315-319 |
| `publish_cycles` | 1 | cycles | R22 rtl/transaction_manager.sv:256-260 |
| `reset_release_cycles` | 1.5 | cycles | R02 rtl/i2c_spi_bridge_top.sv:38-45; measured second rising edge after falling-edge release |
| `address_latch_cycles` | 2.5 | cycles | R02 rtl/i2c_spi_bridge_top.sv:48-55; third rising edge after falling-edge release |
| `ready_cycles` | 4.5 | cycles | R03 rtl/i2c_bus_sync.sv:45-55; golden reset fifth rising edge |
| `address_sample_sync_cycles` | 3.5 | cycles | R04 rtl/i2c_bus_sync.sv:47-50; rtl/i2c_target_frontend.sv:203-222; falling-edge stimulus |
| `byte_accept_sync_cycles` | 4.5 | cycles | R07 rtl/i2c_bus_sync.sv:47-50; rtl/i2c_target_frontend.sv:278-283; rtl/packet_receiver.sv:100-111 |
| `read_nack_clear_cycles` | 3.5 | cycles | R27/R29 rtl/i2c_target_frontend.sv:306-313; rtl/transaction_manager.sv:85-86; rtl/irq_controller.sv:15-16 |
| `read_boundary_clear_cycles` | 2 | cycles | R28/R29 bus_start/stop to IRQ: rtl/i2c_target_frontend.sv:187-190; rtl/transaction_manager.sv:85-86 |
| `latency` | 4800 | ns | brief/DECISIONS_STAGE2.md:5; R21 bus_stop to CS release, N=1,H=8: [8+(16*1+1)*8]/30MHz = 4800ns |
| `half_period_cycles` | [8, 33, 130, 259] | cycles | R18 rtl/spi_host_engine.sv:73-83 |
| `info_data` | ASCII I2CSPIB 1.0.0 + 3×00（16 B） | bytes | R24 rtl/transaction_manager.sv:88-107 |
| `i2c_low_fraction` | 0.52 | — | Golden driver external stimulus: 400kHz=39/75; 100kHz=.5 selected by i2c_clock; out/rtl_harness/rtl_driver.cpp:129-130 |
| `i2c_low_fraction_100k` | 0.5 | — | Golden driver external stimulus: 150/300; out/rtl_harness/rtl_driver.cpp:129-130 |
| `info_write_cycles` | 1 | cycles | R24 rtl/transaction_manager.sv:119-123,246-253 |
| `manager_poll_cycles` | 1 | cycles | R18 rtl/transaction_manager.sv:171,255; spi_ready sampled each system cycle |

`ports` 也是带 type/value/editable/source 的参数对象；value 内每个端口的 `io_type` 见上表。没有 power、area、dimensions 或 cost 字段。

时间公式：T=1/system_clock；H 从表按 config[1:0] 选取。SPI CS 低电平由建立 H、其余 (16N−1)H 移位、末沿保持 H 构成，总计 (16N+1)H。物理 STOP 后同步 2.5T，manager 提交 2T、验证 1T、握手 1T、首次预装 4T，即 bus_stop→CS↓ 为 8T。CS↑后 1T 发布结果并置 IRQ；engine GAP 总长 2HT，发布等待占其中 1T，剩余等待为 (2H−1)T，时间没有重复计算。

`latency=4800 ns` 仅表示 N=1、复位默认 H=8 时 bus_stop→CS↑：`[8+(16×1+1)×8]T=144T`。它不包含物理 STOP 前的报文时间，也不代表任意长度、任意档位的典型业务分布。

I²C 完整字节统一计 9 个 SCL，包括地址。为了与冻结主控激励相同，START 另计 low+2high、STOP 另计一个 SCL；这些是外部主控的时间配置，不是器件增加的状态。400 kHz 的 low/high 为 39/36 系统拍，100 kHz 为 150/150 拍；部分写另保留原主控逐位之间的 low 等待。STOP 后同步只由 manager 进程计一次，不再加一份 9-SCL 总线时间。

## 行为与依据

下表保留阶段一规则及其 RTL 行号，模型没有引入同类器件手册行为。R32 明确不实现；R19 的位级波形由元数据和总时间表达，见未建模边界。

| 规则 | 行为 | 模型位置 | RTL 依据 |
| --- | --- | --- | --- |
| R01 | 产品固定 30 MHz、1024 字节、3 个片选；不能把测试参数范围当成产品可配置性 | `构造函数、json 范围校验` | `rtl/i2c_spi_bridge_chip_top.sv:21-28`、`rtl/i2c_spi_bridge_top.sv:25-29` |
| R02 | 外部复位低有效、异步断言；内部释放两级同步，地址随后仅锁存一次；运行中改 addr_i 不改器件地址 | `reset_assert()/reset_release()` | `rtl/i2c_spi_bridge_top.sv:38-55` |
| R03 | 器件地址 `{4'b0101,address_latched}`，前端识别 START 需 address_valid && bus_ready；不输出 SCL、不做时钟拉伸 | `transport()/Status.ready` | `rtl/i2c_spi_bridge_top.sv:100-106`、`rtl/i2c_target_frontend.sv:8-19` |
| R04 | 写地址 ACK 当且仅当地址匹配且 !busy；读地址另需 result_valid；ACK 决定在第八位锁存，随后第九位保持，不因 busy 改变翻转 | `transport() 地址第八位决定` | `rtl/i2c_target_frontend.sv:94-102,203-239` |
| R05 | 地址匹配事件不以 ACK 为前提；即使匹配读地址因结果无效而 NACK，也会清 idle_mode；不匹配不唤醒 | `transport() 地址匹配唤醒` | `rtl/i2c_target_frontend.sv:209-222`、`rtl/transaction_manager.sv:198-200` |
| R06 | 写地址 ACK 后开始接帧；唯一支持 ID 为 01..07、F0、F1、F2、FE，其余 ID NACK，不能按手册扩充 | `supported()/receive_byte()` | `rtl/i2c_target_frontend.sv:234-239`、`rtl/packet_receiver.sv:38-49` |
| R07 | 接受字节需 receiving && byte_valid_i && byte_acked_i && !frame_invalid && !abort_i；仅接满 8 位不能写 RAM 或计长度，须第九位确认 | `transport() 第九位接受时点` | `rtl/packet_receiver.sv:42-54,100-111`、`rtl/i2c_target_frontend.sv:269-283` |
| R08 | SPI ID 01..07 接受后立即使旧结果 valid=0、length=0；即使之后零 payload、溢出、重复 START 或截断，也无回滚；不自动清 IRQ | `receive_byte() 使旧结果失效` | `rtl/packet_receiver.sv:53-54`、`rtl/transaction_manager.sv:85-86,201-204` |
| R09 | SPI payload 的前 1024 字节 ACK 并从 RAM 地址 0 开始写；第 1025 字节 NACK，已写内容不回滚 | `receive_byte()/ram_` | `rtl/packet_receiver.sv:29,46-52,108`、`rtl/transaction_manager.sv:129-133` |
| R10 | 帧内第一次数据 NACK 锁存 frame_invalid，此后直到帧结束均 NACK；不能靠长度停止增长再次变合法 | `invalid_ 锁存` | `rtl/packet_receiver.sv:32-49,100-103` |
| R11 | F0 恰好 1 个 payload 才合法：首 payload ACK，后续 NACK；0 个 payload 不执行。F1/F2/FE 恰好 0 个 payload，额外 payload NACK。配置暂存不占 RAM，失败的本地帧保留旧结果 | `receive_byte()/Request.valid` | `rtl/packet_receiver.sv:35,46-60,109-110`、`rtl/transaction_manager.sv:158,224-243` |
| R12 | 仅 STOP 且 receiving && have_function 发 submit；有效性另需 !frame_invalid && !write_abort_i 和合法长度。仅地址 probe 不提交；非法提交仍经过 1 拍 VALIDATE | `transport()/submit_event_/manager_thread()` | `rtl/packet_receiver.sv:55-60`、`rtl/transaction_manager.sv:156-158` |
| R13 | START 优先重新收地址；活动写在重复 START 上 abort、不 end，所以不提交旧帧；STOP 活动写同时产生 end 和截断判定。若 START/STOP 同拍，START 优先 | `bus_open_/clear_frame()/end_read()` | `rtl/i2c_target_frontend.sv:87-90,180-198` |
| R14 | 干净写结束要求 state==RECEIVE 且 bit_count==0，或 bit_count==1 且 !receive_clock_fell（形成 STOP 的一次 SCL 上升沿）；已完成额外位时钟、ACK 未结束等截断均作废 | `末字节部分位检测、invalid_` | `rtl/i2c_target_frontend.sv:62-66,184-185,261-289` |
| R15 | manager 仅 STOP 后验证与执行 busy；写接收和读回发生于 IDLE，不能把整条 I²C 报文都标 busy。提交沿取 valid/function/config/length 快照 | `manager_thread()/Request` | `rtl/transaction_manager.sv:69-79,156-172,215-221` |
| R16 | F0 提交合法时 config=payload & 0x2F；bit1:0 速度、bit2 CPHA、bit3 CPOL、bit5 LSB-first；其他位忽略，留 CONFIG_WAIT 一拍让 SCK 应用 CPOL | `manager_thread()/state_.spi_config` | `rtl/transaction_manager.sv:163,169,227-229`、`rtl/spi_host_engine.sv:203-215` |
| R17 | SPI ID 低 3 位是并行片选 mask，01..07 都支持；CS 输出低有效取反，01/02/04 单选，03/05/06/07 多选 | `spi_thread()/spi_csb/SpiExt` | `rtl/transaction_manager.sv:78,159-160`、`rtl/spi_host_engine.sv:86-87,214,229` |
| R18 | SPI start 必须等 engine ready；engine start 锁配置/长度/mask，活动中不跟随外部配置。半周期 8/33/130/259 拍 | `spi_ready/spi_config_/半周期表` | `rtl/transaction_manager.sv:76-79,171`、`rtl/spi_host_engine.sv:66,73-87,203-222` |
| R19 | SPI leading/trailing 以 CPOL 为基准；edge_index 偶数为 leading，采样奇偶==CPHA；LSB-first 对调字节内移位方向，不逆序字节；完整输出每字节 16 个边沿 | `SpiExt.mode/lsb_first、16N 沿时间` | `rtl/spi_host_engine.sv:48,61-63,239-295` |
| R20 | 每字节读取 TX 后由 RX 原位覆盖；末位采样用包含当前 MISO 的 rx_sample，不能漏最后一位；后续 TX 预取不暂停分频 | `spi_thread()/ram_ 原位写回` | `rtl/spi_host_engine.sv:61-63,128-145,183-197,247-295` |
| R21 | 首字节预取后才拉低 CS；CS 建立 H 拍、16NH 拍移位、末沿再保持 H 拍；完成时已写回最终 RX，CS 释放当拍发 done | `spi_phase/pause()、建立/移位/保持` | `rtl/spi_host_engine.sv:112-121,227-244,299-309` |
| R22 | done 后下一拍 manager 发布 valid、length 并置 IRQ；engine 同时独立运行 2H 拍 GAP，busy 清零不意味着 engine 立刻 ready | `publish_cycles/spi_ready/GAP` | `rtl/transaction_manager.sv:73,76-86,172,256-260`、`rtl/spi_host_engine.sv:122,308-319` |
| R23 | F1 合法提交仅清 IRQ，不清 result_valid/length，不产生 SPI；F2 合法提交置 idle_mode，仅使 spi_enable=0，不是关时钟或 RAM 清零 | `manager_thread() F1/F2` | `rtl/transaction_manager.sv:74,85-86,165,231-234` |
| R24 | FE 进入 LOCAL_INFO 先失效旧结果，独占 RAM 写 16 字节，最后才发布长度 16；内容为 `I2CSPIB 1.0.0` 加 3 个零；FE 不新置 IRQ，也不主动清已有 IRQ | `manager_thread() FE/info_data` | `rtl/transaction_manager.sv:83-107,119-123,235-253` |
| R25 | 读地址需有效结果；每条读从索引 0 开始，先在地址周期预取 current，再预取 next；部分读后下一条重新从 0 开始，结果不会被正常读消耗 | `transport() 每次读从 0 开始` | `rtl/i2c_target_frontend.sv:209-222,248-252,316-326`、`rtl/transaction_manager.sv:195-209,246-260` |
| R26 | index>=result_length 的有效读返回 0，仍正常发送；索引在 1024 饱和，不回绕泄露 RAM[0]；不在无 valid 时暴露无复位 RAM | `transport() 饱和索引及补零` | `rtl/i2c_target_frontend.sv:68-73,209-213,323-325`、`rtl/transaction_manager.sv:69-81,134-136,195-196`、`rtl/buffer_ram.sv:15-22` |
| R27 | 读第八个数据上升沿即标记本次 read_complete_byte；主控 NACK 在第九位触发 read_end 并停止发送；不必读满 result_length | `read_complete_/end_read()` | `rtl/i2c_target_frontend.sv:292-314` |
| R28 | 活动读在 STOP 或重复 START 上，只要本次已有至少一个完整字节就 read_end；首字节中途结束不清 IRQ；先有完整字节、再中途结束下一字节也会清 IRQ | `read_active_/STOP 与下次 START` | `rtl/i2c_target_frontend.sv:180-195,292-295` |
| R29 | read_end 清 IRQ，但不清结果有效性；NACK 后 read_active=0，所以后续 STOP 不重复发正常 read_end | `end_read()/irq_clear_` | `rtl/i2c_target_frontend.sv:187-190,306-313`、`rtl/transaction_manager.sv:85-86,201-209,246-260` |
| R30 | IRQ 为保持状态，优先异步 reset > set > clear；新 SPI 完成 set 与 clear 同拍时 set 胜出；不因仅忙/接受新 SPI ID 而清 IRQ | `drive_outputs() 的 reset > set > clear` | `rtl/irq_controller.sv:10-16`、`rtl/transaction_manager.sv:84-86` |
| R31 | 复位取消 I²C 与 SPI、释放 SDA/CS/IRQ、配置归零、结果无效；RAM 自身不复位，必须靠 valid 屏蔽；已中断 SPI 不会正常 done | `generation_/reset_event_/所有等待` | `rtl/i2c_target_frontend.sv:118-144`、`rtl/packet_receiver.sv:117-124`、`rtl/transaction_manager.sv:179-192`、`rtl/spi_host_engine.sv:150-172`、`rtl/buffer_ram.sv:15-22`、`rtl/irq_controller.sv:11-12` |
| R32 | 内部 fault（前端预取不足、SPI 下溢/非法状态等）优先取消完整事务并使结果无效，退出 idle；配置不因此清零，IRQ 也没有单独的 fault 清除路径 | `按阶段二决定 9 未建模` | `rtl/i2c_target_frontend.sv:253-258,327-342`、`rtl/spi_host_engine.sv:90-92,176-181,256-280,307-325`、`rtl/transaction_manager.sv:66-86,205-213` |
| R33 | 单 RAM 的分配优先本地信息写 > SPI 请求 > IDLE packet 写 > IDLE 合法结果读；读请求须 !packet_write_i && !submit_i；registered read 返回由 valid 标记，不能直接当组合 RAM | `ram_；只保留对外可见时序` | `rtl/transaction_manager.sv:68-71,110-137,194-197`、`rtl/buffer_ram.sv:16-22` |
| R34 | SDA 与 IRQ 只能主动驱低，OE=0 为释放，由测试平台上拉；spi_csb 是普通寄存输出 | `drive_outputs()、IRQ 释放表示为 1` | `rtl/i2c_spi_bridge_chip_top.sv:17-20`、`rtl/i2c_spi_bridge_top.sv:86`、`rtl/spi_host_engine.sv:172,229,303` |

## 核心指标在模型中的位置（表 13）

| 编号 | 核心指标 | 本模型位置和边界 |
| --- | --- | --- |
| 1–5 | 方向、角色、接口类型/数量、拓扑 | 一个 I²C target、一个 SPI initiator；三个 CS 共用一个引擎，无 GPIO 扩展 |
| 6 | 数据单元 | I²C 报文为 ID+字节；SPI 为一个 mask 下的字节序列及 SpiExt |
| 7 | 方向与双工 | I²C 按读/写命令半双工；SPI 同长度 MOSI/MISO 全双工 |
| 8 | 映射规则 | receive_byte()/manager_thread()/spi_thread()；ID 不进入 SPI，RX 原位覆盖 RAM |
| 9 | 缓存 | ram_ 1024 B；第 1025 payload NACK，前缀写入不回滚，旧结果已失效 |
| 10 | 数据速率 | i2c_clock 配置覆盖 100/400 kHz，不能从此推定 RTL 的电气速率上限；SPI 最大 30MHz/(2×8)=1.875MHz |
| 11 | 事务 | 01–07、F0/F1/F2/FE、有效结果读；其余 ID 全部 NACK |
| 12 | 位格式/模式 | config&0x2F；CPOL、CPHA、位序在启动时锁存并传给 SpiExt |
| 13 | 配置 | F0；addr_pins 复位后一次锁存；JSON 的外部总线时间配置 |
| 14 | 复位 | generation_、异步取消、同步释放；RAM 不复位，由 valid 屏蔽 |
| 15 | 错误策略 | 地址忙/无结果 NACK，逐字节 NACK 锁帧无效；TLM 对端失败按既定接口全 1；内部 fault 不建模 |
| 16 | 硬件流控 | 无握手引脚、不输出 SCL、不建时钟拉伸，R03 |
| 17 | 延迟 | wait() 分段计时；SPI 与其他 I²C 地址探测可并行；get_latency 采用人工指定参考 |
| 18 | 波特率误差容限 | 无异步串口；不从 RTL 推定电气容限 |
| 19–22 | 电压、电流、温度、功耗 | 阶段二决定 6 排除；不读 PPA 构造状态功率 |
| 23–24 | 尺寸、面积 | 阶段二决定 6 排除 |

## 模型约定与验证边界

1. `repeated_start` 表示当前报文以重复 START 开始。stop=false 后必须在下条报文设置它，wait/status 不改变这个关系，复位清除它。没有 STOP 的写不提交，下一 START 才丢弃暂存。
2. 接收判断仅使用已经接受的前缀；TLM data_length 只控制循环、时间和末字节截断。SPI 长度只在 STOP 时从已接受计数生成。
3. 固定接口没有 continue_after_nack 位。测试平台从冻结轨迹中读取主控实际发送的完整字节数量，回放实际发送前缀及部分末字节；不会把黄金 ACK 值传给 DUT。逐字节 ACK 数组由返回的 data_acked 和 R10 的“首 NACK 后全 NACK”表达，同时对照黄金数组、每次读的完整字节数、TLM 响应和后续状态。外部使用者若把全部剩余字节一次送进 TLM，表示继续发送，仍逐字节 NACK 和计时。
4. bits_in_last_byte 同时映射阶段一已有的写截断场景；固定扩展文件的注释写“仅读”，这一文字口径列入 changes_stage2 待确认，文件本身未修改。部分读返回整个候选字节，测试平台按黄金规则截取有效高位。
5. SPI 目标在 CS 释放时同步提供 MISO，不应主动等待或附加延迟；模型负责全部 SPI 时间。目标失败或长度不符的全 1 兜底属于给定 TLM 接口，不能解释为 RTL 内部 fault 行为。
6. 初始 C++ 容器的值不作为芯片上电 RAM 值。RAM 不随复位清空，只有有效结果和有效长度以内才可读。
7. 所有校准的同步时间均针对黄金激励的系统下降沿相位；不能把 2.5T STOP 同步推广为任意输入相位的固定值。无 clk 端口，不模拟同步器亚稳态。
8. timing_enabled=false 时所有模型和总线的 sc_time 均为 0。内部使用 delta 次序保留忙探测、GAP、并发取消等因果关系，测试平台的等待也转为相同 delta 次序；delta 数不作为性能或真实时钟拍数报告。两个模式分别与同一黄金参考的行为对照。

## 未建模与仍有差异

- 不产生 SCL/SDA/SCK/MOSI/MISO 的逐位波形；SPI 模式、位序、频率和字节由 SpiExt 表示。setup/shift/hold 阶段只提供只读时间观察，不声称电气波形等价。
- IRQ 用 bool=1 表示开漏释放，不表达上拉 RC、其他驱动者或多 SPI 目标争用 MISO。
- SPI 采用释放时一次回调。复位中断会产生 CS 部分区间，但目标不收到已发出的那部分字节；RTL 引脚已经发生的部分移位不回放给目标。
- 单口 RAM 的逐拍仲裁和预取由时序公式抽象，保留首次预装、原位覆盖、长度和可见性；不提供任意内部请求冲突入口。
- R32 内部故障、非法 FSM、下溢/预取不足不建模，按阶段二决定 9；不添加公开故障命令。
- 部分读 STOP/重复 START 仅覆盖现有黄金中的 FF 数据、指定 bit 位置，不承诺任意值/任意位上都能物理生成 STOP。
- 阶段二决定 2 指定的无第九位完整读（05 场景 action=9，索引从 0 开始）不执行、不更改扩展。由于省去该动作后原 IRQ 保持，紧邻 action=10/11 的两个 irq_asserted 字段也不作等价通过；其余字段仍比较。黄金中 action=10 的 IRQ 清除边沿和 action=13 的再次置位边沿属于这次跳过的依赖链，明确排除；下一笔 SPI 的结果发布恢复共同状态。action=13 的 wait_irq 在这次依赖链内改等候 result_valid && !busy，避免旧 IRQ 造成提前返回，不修改 DUT。合计每种运行模式报告 5 个已跳过比较项：1 个动作、2 个状态字段、2 个依赖 IRQ 边沿。测试没有偷偷用一次普通 NACK 读代替无第九位读。
- 未穷举所有长度/模式/复位注入相位，也未动态强制验证 IRQ set/clear 同拍竞争。代码保留 reset > set > clear；原黄金覆盖边界不扩大为形式等价、PPA 或硅测量结论。

## 测试结果

| 检查 | 通过 | 失败 | 明确跳过 |
| --- | ---: | ---: | ---: |
| 11 组定时黄金对照 | 7689 | 0 | 5 |
| 11 组零时间黄金对照 | 7626 | 0 | 5 |
| 接口合同、速率/总线敏感性、运行中复位 | 71 | 0 | 0 |
| 构造校验（1 合法+12 非法） | 13 | 0 | 0 |

4/4 CTest 通过，构建没有编译警告。定时运行含 513 个相对时间检查，最大误差 0.048368 个系统拍，小于 1 拍限值。

同样 N=2 时，H=8/33 的实测 CS 低电平分别为 264/1089 拍（8800/36300 ns），与黄金参考一致；SCLK 为 1.875 MHz / 454545.455 Hz。相同 F0 配置报文在 I²C 400/100 kHz 下耗时 2211/8850 系统拍，倍率 4.002713704；同样 2 字节 SPI 命令的 I²C 入口报文为 2886/11550 拍。倍率略偏离 4 来自冻结主控的 START 低/高占比（400 kHz=39/36，100 kHz=150/150），不改变 SPI CS 时长或数据。

完成时 `bash tools/verify_rtl_unchanged.sh` 输出 **OK**；本轮开始冻结的 74 个文件哈希及目录文件集合全部保持一致，包括阶段一记录、黄金、RTL harness 和固定扩展。机器可读结果见 [stage2_validation.json](stage2_validation.json)。

所有 11 组场景（1061 个原始动作）均被读取，模型实际回放 1060 个动作；50 次完整 SPI 回调、1 次复位中断 CS 区间逐一配对，不允许多发/漏发。覆盖 245 个不支持 ID、全部支持 ID、4×4×2 SPI 设置、7 个 CS mask、0/1/2/1023/1024/1025 payload、结果读/越界/截断、重复 START、忙探测、Idle、8 种地址和复位。例外范围按上节显式列出，不能把这些已跳过项算成通过。

时间比较是相对间隔，不比绝对时间戳；包括 STOP→CS↓、bus_stop→CS↓、CS 低电平、建立、保持、释放→结果/IRQ、释放→engine ready（独立 GAP）以及每次 manager busy 区间。SPI 位边沿本身按事务抽象排除。模型 trace 的 timing_check 逐项保留 observed/rtl/error，最大误差见结果表。功能模式还逐次检查 sc_time_stamp()==0。

补充合同检查与 RTL 黄金验证分开统计：前者检查 TLM 兜底、构造拒绝和运行中复位，不据此增加 RTL 的功能覆盖声明。

## 待确认

没有在已比较场景中遗留未解释的模型数据或时序差异。仍请人工确认的文字和验证口径为：固定扩展中 bits_in_last_byte 的“仅读”注释，以及无第九位读被跳过后上述 4 个依赖 IRQ 观察的明确排除范围。没有据此扩展接口、修改黄金数据或补充 RTL 行为。任意部分位 STOP、电气输入相位和内部故障保持未建模，后续扩展须先有 RTL 证据与接口决定。
