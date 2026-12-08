# sn65dsi83 模型说明

TI SN65DSI83，MIPI DSI（单通道，1–4 条数据通道）到单路 FlatLink LVDS 桥，归入“高速接口转换”。样本手册为 `doc/SN65DSI83.pdf`（SLLSEC1I，2020-10，SHA-256 `683def90…`），下文页码均指印刷页码。模型在包级／行级：DSI 侧一次 `b_transport` 是一个 DSI 包，LVDS 侧一次 `b_transport` 是一整行（逐像素时钟的 7 位符号），不含 D-PHY 位流和 LVDS 电气。

## 文件

| 路径 | 内容 | 行数 |
| --- | --- | --- |
| `include/sn65dsi83.h` | 类声明、LVDS 行扩展 `SN65DSI83::LvdsLineExtension`、接口约定、每个端口和成员的说明 | 216 |
| `source/sn65dsi83.cpp` | CSR、PLL、DSI 包处理、行展开与位映射、I2C、功耗的实现，每个函数注明手册页码 | 700 |
| `json/sn65dsi83.json` | 基本信息、功能配置、性能参数；每个参数在 `source` 中注明手册页码与工况 | 175 |
| `test/sn65dsi83_tb.cpp`、`test/CMakeLists.txt` | 测试平台，ctest 注册 3 个运行 | 965＋34 |
| `doc/SN65DSI83.pdf` | 样本手册 | |

构建与运行（在 `/tmp` 中构建，不在芯粒目录内生成文件）：

```bash
export SYSTEMC_HOME=$HOME/opt/systemc-2.3.4          # C++14 用 systemc-2.3.4-cxx14
cmake -S test -B /tmp/sn65dsi83_build && cmake --build /tmp/sn65dsi83_build && (cd /tmp/sn65dsi83_build && ctest --output-on-failure)
```

手工运行：`sn65dsi83 <json> [--untimed] [--addr1]`。`--addr1` 令 ADDR 引脚为 1（器件地址 0x2D），ctest 中已注册（`sn65dsi83_addr1`）。测试程序在当前目录写出改过参数的配置副本（`sn65dsi83_run*.json`），请在构建目录运行。

## 器件功能

DSI 通道 A 收到 VSS／HSS／VSE 同步事件包和 18／24 bpp 像素流包，经行缓冲转成单路 LVDS：A_Y0–A_Y3 四条数据通道加 A_CLK，每个像素时钟每条通道 7 位。LVDS 像素时钟由 DSI HS 时钟分频（HS_CLK_SRC=1，÷1–÷25）或 REFCLK 倍频（×1–×4）得到，范围 25–154 MHz。经本地 I2C（地址 0x2C／0x2D）配置 CSR，EN 为低时关断复位，IRQ 上报 DSI 包错误与 PLL 失锁。

| 状态 | 条件 | 电流（1.8 V） |
| --- | --- | --- |
| 关断 | EN 低 | IRST 0.04 mA → 0.072 mW |
| ULPS 待机 | DSI 所有通道进入 ULPS | IULPS 7.7 mA → 13.86 mW |
| 工作 | EN 高且非 ULPS | ICC 77 mA → 138.6 mW |

## 结构与接口

```
DSI主机 ──TLM包──▶ dsi ─ 包时间 ─ handle_packet(ECC/CRC) ─┬─ 同步包：line_start（关闭上一行，开始新行）
                                                           └─ 像素包：add_pixels（挂到当前行）
                                      close_line（展开成逐时钟符号）─▶ out_q_ ─ lvds_thread ──TLM行──▶ lvds ─▶ 面板
I2C主机 ──TLM报文─▶ i2c ─▶ CSR ─▶ PLL／视频参数／IRQ使能        en(sc_in) ─▶ 关断复位       irq(sc_out) ◀─ 错误状态
```

| 端口 | 类型 | 约定 |
| --- | --- | --- |
| `dsi` | TLM 目标套接字 | `address=0`：一个 DSI 包；`data` 为线上字节：短包 `DI, WC_L, WC_H, ECC`；长包 `DI, WC_L, WC_H, ECC, 负载[WC], CRC_L, CRC_H`。`DI` 的 bit7:6 为虚拟通道（本器件不支持，忽略），bit5:0 为数据类型：0x01 VSS、0x11 VSE、0x21 HSS、0x31 HSE、0x1E／0x2E／0x3E 像素流（18bpp 紧凑／18bpp 松散／24bpp）、0x09 空包、0x19 消隐包、0x08 EoTp。`b_transport` 在包的最后一个字节到达时返回，时间＝⌈字节数／通道数⌉×8 位／(2×DSI 时钟)；返回 `OK`＝已接收（包内容有误只记入 IRQ 状态，不改响应）；EN 低或在 ULPS 中返回 `GENERIC_ERROR`，不占时间。`address=1`：所有通道进入 ULPS；`address=2`：退出 ULPS（`data_length` 为 0）。须在 SC_THREAD 中调用。 |
| `lvds` | TLM 发起套接字 | 一次 `b_transport`＝一条 LVDS 输出行，在该行最后一个像素时钟离开引脚的时刻（即下一行 HS 起点）调用。`data` 为 N×5 字节：`data[5k+p]` 是第 k 个像素时钟、物理引脚 p 的符号，p＝0..3 为 A_Y0..A_Y3，p＝4 为 A_CLK，已含 `CHA_REVERSE_LVDS` 重排；符号 bit0＝CLK 上升沿后第 1 个串行位置，bit6＝第 7 个位置，即与手册图 7-4..7-7 从左到右一致；DE、VS、HS 已按极性放在 A_Y2 的 bit0..bit2；时钟符号固定 0x0F（高电平 4/7）。扩展 `LvdsLineExtension`：行起点时间、像素周期、行长 N、HS 宽度、DE 起点与长度、欠载像素数、帧序号、帧内行号、VS、24bpp 标志。接收方返回错误计为丢行，不重发（LVDS 不能反压）。 |
| `i2c` | TLM 目标套接字 | 与 pca9555 同一约定：`address`＝7 位器件地址（0x2C｜ADDR），一次 `b_transport`＝一条完整报文；写时 `data[0]` 为 CSR 子地址，其后为数据字节，子地址逐字节自增；读从当前子地址起连续读并自增，子地址在报文间保持，复位为 0。地址不符或 EN 低返回 `ADDRESS_ERROR`（不应答）。每字节 9 个 SCL，按 json `i2c_clock`。 |
| `en` | `sc_in<bool>` | 低＝关断：CSR 回复位值，PLL、ULPS 和视频通路复位，输出高阻，DSI 与 I2C 不响应（p.15）。 |
| `irq` | `sc_out<bool>` | 高＝IRQ_EN 为 1 且某个状态位与其使能位同时为 1；低含高阻（建模不区分）。 |

对外读取接口 `get_name/get_version/get_latency/get_power/get_area` 在 `.cpp` 中实现；可测性接口：`reg(a)`、`i2c_address()`、`locked()`、`pll_enabled()`、`running()`、`ulps()`、`pixel_period()`、`dsi_lanes()`、`packet_time()`、各计数器、`power_now_mw()`、`energy_nj()`；静态辅助 `dsi_ecc/dsi_ecc_error_bit/dsi_crc` 供测试生成 DSI 包。

## CSR（Table 7-4..7-9，p.24–29）

| 地址 | 内容 | 复位值 | 模型 |
| --- | --- | --- | --- |
| 0x00–0x08 | ID：地址 0x08..0x00＝01 20 20 20 44 53 49 38 35 | 同左 | 只读 |
| 0x09 | SOFT_RESET，W/O，自清零 | 读 0 | 写 1：清视频通路、允许通路运行，CSR 不变 |
| 0x0A | bit7 PLL 状态（只读）；bit3:1 LVDS_CLK_RANGE；bit0 HS_CLK_SRC | 0x0A | 见“PLL” |
| 0x0B | bit7:3 DSI_CLK_DIVIDER（0–24 ⇒ ÷1–÷25）；bit1:0 REFCLK_MULTIPLIER（×1–×4） | 0x00 | |
| 0x0D | bit0 PLL_EN | 0x00 | 上升沿开始锁定，下降沿失锁 |
| 0x10 | bit4:3 CHA_DSI_LANES（00＝4 条 … 11＝1 条）；bit6:5 保留 | 0x38 | 通道数决定 DSI 包时间 |
| 0x11 | DSI 均衡 | 0x00 | 只存储 |
| 0x12 | CHA_DSI_CLK_RANGE（0x08＝40–45 MHz … 0x64＝500 MHz） | 0x00 | 用于 PLL 合法性检查 |
| 0x18 | bit7 DE 负极性；bit6 HS 负极性；bit5 VS 负极性；bit4 保留；bit3 CHA_24BPP_MODE；bit1 CHA_24BPP_FORMAT1 | 0x70 | 决定位映射与极性 |
| 0x19、0x1B | LVDS 摆幅、共模 | 0x04、0x00 | 只存储（电气不建模） |
| 0x1A | bit5 CHA_REVERSE_LVDS；bit1 CHA_LVDS_TERM | 0x02 | bit5 重排引脚 |
| 0x20／0x21 | CHA_ACTIVE_LINE_LENGTH 低 8／高 4 位 | 0 | DE 有效时钟数 |
| 0x24／0x25、0x36、0x38、0x3A | 垂直显示大小、垂直后肩、水平前肩、垂直前肩 | 0 | 仅测试图样用，只存储 |
| 0x28／0x29 | CHA_SYNC_DELAY 低 8／高 4 位 | 0 | 同步包到 HS 的延迟（像素时钟） |
| 0x2C／0x2D | CHA_HSYNC_PULSE_WIDTH 低 8／高 2 位 | 0 | HS 有效时钟数 |
| 0x30／0x31 | CHA_VSYNC_PULSE_WIDTH 低 8／高 2 位 | 0 | VS 有效行数 |
| 0x34 | CHA_HORIZONTAL_BACK_PORCH | 0 | 仅测试图样用，只存储 |
| 0x3C | bit4 CHA_TEST_PATTERN | 0 | 置位警告，见范围外 |
| 0xE0 | bit0 IRQ_EN | 0 | |
| 0xE1 | 各错误使能（bit7、6、5、4、3、2、0） | 0 | |
| 0xE5 | 错误状态，R/W1C（bit7 SYNCH、6 CRC、5 UNC_ECC、4 COR_ECC、3 LLP、2 SOT_BIT、0 PLL_UNLOCK） | 0x01 | 写 1 清零 |

未列出的地址读 0、写忽略；各寄存器按手册位宽屏蔽高位（0x21、0x25、0x29 低 4 位，0x2D、0x31 低 2 位）。

## 行为与依据

| 行为 | 手册 | 代码位置 |
| --- | --- | --- |
| EN 低＝关断，CSR 复位；EN 低须保持 ≥10 ms，否则警告 | p.15、p.10 | `on_en()`、`reset_csr()` |
| 像素时钟：DSI HS 时钟 ÷(DIV+1) 或 REFCLK ×(MUL+1)；范围 25–154 MHz；LVDS_CLK_RANGE、CHA_DSI_CLK_RANGE 须与实际相符 | p.14、p.24–25 | `pll_config()` |
| PLL_EN 置位后 3 ms 锁定；先清 PLL_EN 再改 0x0A／0x0B（改动则警告，运行中的时钟不变） | p.24–25、p.30 | `pll_start()`、`on_lock()`、`write_csr()` |
| 锁定→失锁置 PLL_UNLOCK（复位值 1） | p.29 | `drop_lock()` |
| 初始化序列：配置 CSR → PLL_EN → 等待 → SOFT_RESET → 开始视频流 | p.16 | `soft_reset()`、`running()` |
| DSI 通道数 1–4，字节在通道间轮流分布；HS 数据 DDR，1 Gbps／通道＠500 MHz | p.1、p.19、p.8 | `packet_time()` |
| 同步事件：第一行以 VSS 开头，其余行以 VSE 或 HSS 开头；HS 在同步包后延迟 CHA_SYNC_DELAY＋约 10 个像素时钟；HS 宽度、VS 行数可编程 | p.21、p.27 | `line_start()`、`close_line()` |
| 像素包：18bpp 松散 0x2E（3 像素／9 字节）、18bpp 紧凑 0x1E（4 像素／9 字节）、24bpp 0x3E（3 像素／9 字节） | p.20–21 图 7-9..7-11 | `add_pixels()` |
| LVDS 位映射：18bpp 图 7-4；24bpp 格式 2（MSB 在 A_Y3）图 7-5；格式 1（LSB 在 A_Y3）图 7-6；24→18 转换图 7-7 | p.16–18 | `lane_symbols()` |
| 消隐期输出零像素并保持 HS／VS；像素队列空时输出零（欠载） | p.16、p.21 | `close_line()` |
| DE／HS／VS 极性 | p.25 | `close_line()` |
| CHA_REVERSE_LVDS：A_Y0↔A_Y3、A_Y1↔A_CLK | p.26 | `close_line()` |
| ECC／CRC／同步错误上报，IRQ＝IRQ_EN 与状态位和使能位 | p.29–30 | `handle_packet()`、`drive_irq()` |
| ULPS：CSR 仍可访问；退出后等 PLL 锁定再 SOFT_RESET；ten ≤ 1 ms | p.14、p.10 | `dsi_transport()` |
| I2C 地址 010110X，400 kHz，写后读从该子地址开始 | p.22–23 | `i2c_transport()` |
| 功耗：ICC 77 mA、IULPS 7.7 mA、IRST 0.04 mA，VCC 1.8 V | p.7–8 | `set_power()` |

### 时间

- DSI 包：⌈字节数／通道数⌉ 个字节时间，字节时间＝4／f(DSI 时钟)，500 MHz 下 8 ns；4 条通道时 4 字节同步包 8 ns，54 字节像素包 112 ns（1／2／3 条通道：432／216／144 ns）。
- 同步事件到 HS 起点：(CHA_SYNC_DELAY＋10) 个像素时钟；32 个时钟的最小延迟、83.33 MHz 像素时钟（12 ns）下为 504 ns，即 json `latency`。
- 像素包到 DE：包末尾＋10 个像素时钟后第一个可用时钟，且不早于本行 HS 起点。
- 一行的长度＝相邻两个同步事件对应 HS 起点的间隔，按像素时钟四舍五入；LVDS 时钟连续，后一行起点接在前一行末尾（栅格）。
- PLL 锁定 3 ms，ULPS 退出后重新锁定 1 ms；功能运行（`timing_enabled=false` 或 `--untimed`）为 0，流水线 10 个时钟为 0，I2C 总线时间为 0，能耗为 0。DSI 字节时间和 LVDS 像素时钟来自外部时钟，功能运行时仍推进（与 sn65lv1023a 的 TCLK 同理）。同步延迟寄存器是用户设定的 HS 位置，不当作器件延迟。

## 参数表（json）

| 参数 | 值 | 来源 |
| --- | --- | --- |
| `timing_enabled` | true | 功能运行开关 |
| `i2c_address_pin` | 0 | Table 7-3，p.23 |
| `dsi_clock_frequency` | 500 MHz（40–500） | p.8、p.31 |
| `refclk_frequency` | 0＝未接（0–154 MHz） | p.5、p.10 |
| `i2c_clock` | 400 kHz | p.8、p.23 |
| `max_line_clocks` | 4096（模型假设） | 见假设 5 |
| `pll_lock_time` | 3 ms | p.24、p.30 |
| `enable_time` | 1 ms | p.10 ten 最大值 |
| `reset_time` | 10 ms | p.10、p.15 |
| `pipeline_delay` | 10 个像素时钟 | p.27 |
| `sync_delay_min` | 32 个像素时钟 | p.27 |
| `supply_voltage` | 1.8 V（1.65–1.95） | p.6 |
| `supply_current_active/ulps/shutdown` | 77／7.7／0.04 mA（典型值） | p.7–8 |
| `latency` | 504 ns | 推导：(32＋10)×12 ns |
| `area` | 25 mm²（64 引脚 nFBGA 5 mm×5 mm） | p.1 |
| `power` | 138.6 mW | 1.8 V×77 mA |

## 测试覆盖

`test/sn65dsi83_tb.cpp`：`Bench` 线程按顺序驱动 EN、I2C、DSI；`Partner` 接收 LVDS 行并可拒收。LVDS 位映射用手册图 7-4..7-7 的符号表（字符串）在测试中独立展开，不复用模型代码；行起点、行长、DE 位置按手册公式和栅格假设由主机侧记录的时刻独立推算，并对一行做了与公式无关的硬编码核对（HS 起点＝同步包末尾＋(32＋流水线)×12 ns，行长 60，DE 起点 11）。

| 场景 | 主要检查 |
| --- | --- |
| EN 低 | I2C 不应答、DSI 返回错误、功率 0.072 mW；EN 低 100 µs 的能耗 |
| CSR | 256 个地址的复位值逐一核对；ID 只读；0x09 读 0；0x0A.7 只读；写自增与位宽屏蔽；读自增与子地址保持；未定义地址；0xE5 W1C；ADDR 地址与错误地址；3 字节写 67.5 µs |
| ECC／CRC 向量 | VSS／HSS／HSE／VSE 与两个 DCS 包头的 ECC，CRC-16 检验值 0x6F91，24 个包头位的校验子互异且不是单比特 |
| PLL | 范围设错、DSI 范围设错、分频保留值都不锁定；正确配置锁定时刻精确为写入后 3 ms（±1 ps）；像素周期 12000 ps；失锁置 PLL_UNLOCK；使能中改 0x0A 警告且时钟不变；REFCLK ×2（13333 ps）、×3（8889 ps） |
| IRQ | IRQ_EN 与使能位缺一不可；W1C 后撤销；COR_ECC、CRC 错误触发 |
| 视频通路 | SOFT_RESET 前同步包为意外包（SYNCH_ERR）；同步延迟 <32 警告；6 行帧的起点、行长、行末送出时刻、VS（行 0–1）、HS 宽度、DE 起点；像素先于 HS 时 DE 钳到 0；行间隔 730／725 ns 的栅格取整；VSYNC_PULSE_WIDTH 0 与 3 |
| 位映射 | 24bpp 格式 2、格式 1，24→18（FORMAT1=0／1），18bpp 紧凑与松散包，18bpp 数据按 24bpp 输出，极性（DE 负／HS 正／VS 正等），引脚重排；24bpp 数据覆盖每个分量 0–255 全部取值（256 个时钟），18bpp 覆盖 0–63 |
| 像素包 | 虚拟通道被忽略；两包拼一行（及时：不欠载；晚到：欠载 8 个像素输出零，位置按公式核对）；24 像素进 16 像素行丢 8 个；行长 0 全丢；无所属行丢弃 |
| 超长行 | 行长超过 `max_line_clocks`（测试取 512）按该长度截断，之后空闲无记录，`lines_overlong` 计数 |
| 错误注入 | 30 个单比特错（24 个包头位＋6 个 ECC 位）全部纠正并按原包处理，COR_ECC 置位；5 个双比特错置 UNC_ECC 且包被丢弃；CRC 错置 CRC_ERR 但像素照用；长包不完整置 LLP_ERR；空包、消隐包、EoTp、HSE 被忽略；16bpp 类型警告 |
| DSI 通道数 | 1–4 条通道下同步包与 54 字节像素包的时间精确相等 |
| 测试图样 | 置位警告，通路停止，包被丢弃；清除后恢复 |
| 接收方拒收 | 拒收 2 行：`lines_lost`＝2、`lines_sent`＝1 |
| SOFT_RESET | CSR 保留，当前行丢弃（之后的像素无所属行） |
| ULPS | 功率 13.86 mW、ULPS 中 CSR 可访问、DSI 包被拒、PLL_UNLOCK 置位；退出后恰 1 ms 重新锁定；未再 SOFT_RESET 前通路不运行；100 µs 能耗 |
| EN 复位 | 排队行被丢弃（`lines_dropped`）；CSR 回复位值；<10 ms 警告、≥10 ms 不警告 |
| 功耗 | 三个状态的功率与能耗；工作态 1 ms 能耗 138600 nJ；功能运行能耗为 0 |

结果（SystemC 2.3.4，g++ 9.4，`-Wall -Wextra -Wpedantic`，C++17 与 C++14 各一次；另加 `-Werror` 各一次，均无警告）：

| 运行 | 检查 | 结果 |
| --- | --- | --- |
| ctest `sn65dsi83`（定时，ADDR=0） | 1309 项 | 全部通过 |
| ctest `sn65dsi83_untimed` | 1306 项 | 全部通过 |
| ctest `sn65dsi83_addr1`（定时，ADDR=1，地址 0x2D） | 1309 项 | 全部通过 |

定时运行 METRIC：像素周期 12000 ps；同步包末尾到 HS 504.000 ns（功能运行 384.000 ns）；DSI 54 字节包 432／216／144／112 ns（1–4 条通道）；功率：关断 0.072 mW、ULPS 13.86 mW、工作 138.6 mW；工作态 1 ms 能耗 138600 nJ；晚到包欠载 8 个像素。

为确认测试能发现错误，对模型做了 8 处变异（格式 2 的 R5／R4 互换、PLL 锁定时间 2.9 ms、HS 宽度加 1、ECC 校验位覆盖表改一位、引脚重排表错、18bpp 松散包掩码错、行长取整改为截断、PLL_UNLOCK 不置位），测试均报错。

## 模型假设（手册未规定，需审阅）

1. **包级输入**：DSI 包以线上字节（含包头 ECC 和尾部 CRC）给出，到达时间按 DSI 时钟与通道数计，只含 HS 数据字节，不含 SoT／EoT／LP 间隔。ECC 生成式和 CRC 多项式取自 MIPI DSI 规范（手册没有给出），用公开包头向量核对。ECC 单比特错纠正并置 COR_ECC，双比特错丢包并置 UNC_ECC；CRC 错只置 CRC_ERR、像素照用（手册没说 CRC 错后怎么处理）。
2. **虚拟通道**：手册 p.22 说不支持虚拟通道；模型取为忽略 VC 字段、任何 VC 的包都处理。
3. **PLL 状态位**：Table 7-5 称 0x0A.7 为 PLL_EN_STAT（“1＝PLL 使能”，随后“再等 3 ms 锁定”），7.3.2 节称它为 PLL_LOCK。模型取“锁定后读 1”，这样“先轮询再等待”与“直接等 3 ms”两种软件都能工作。PLL_EN 的写入不立即反映到该位。
4. **PLL 配置检查**：手册说 LVDS_CLK_RANGE 和 CHA_DSI_CLK_RANGE 设错 PLL“不能正确工作”。模型取为永不锁定（不是锁定但输出错误）；REFCLK 作源时不检查 DSI 时钟范围；PLL_EN 置位时锁存时钟，之后改 0x0A／0x0B 只警告。锁定时间取手册“至少等待 3 ms”的 3 ms（手册没有给最大值）。
5. **行与栅格**：LVDS 行从 HS 起点到下一行 HS 起点，在行末送出（因此最后一行要等下一个同步事件，或行长超过 `max_line_clocks`）。行长按像素时钟四舍五入，LVDS 时钟连续，行起点落在栅格上。`max_line_clocks`（4096）是模型自设的上限：超出的行按该长度截断，其后没有记录（相当于停止送行），直到下一个同步事件，新行从原始起点开始。
6. **DE 位置**：手册 p.21 只说明 HS 相对同步包的延迟；DE 位置由像素到达决定：像素包末尾＋10 个像素时钟（流水线）后的第一个像素时钟，且不早于本行 HS 起点（像素在行缓冲里等待）。像素包按包末尾可用（包级建模），所以先于后续字节输出的部分缓冲不建模；多包拼一行时，晚到的像素按各自包的可用时间判断欠载，欠载输出零（p.21）。流水线延迟 10 个像素时钟取自 CHA_SYNC_DELAY 的说明（p.27），用于像素通路是模型假设。
7. **VS**：VSS 把计数置为 VSYNC_PULSE_WIDTH，之后每行（含 VSS 行）计数非 0 则 VS 有效并减 1（p.21 说 VS 在第一行 HS 起有效，持续编程的行数）。VSE 与 HSS 一样开始新行，不影响 VS；HSE 被忽略。VSYNC_PULSE_WIDTH＝0 时 VS 不出现。HS 宽度超过行长时钳到行长。
8. **HS／DE 极性与零数据**：极性位 0 为正（有效时 1），1 为负（有效时 0）；非 DE 期间像素输出零，HS／VS 按状态输出。
9. **符号顺序与时钟符号**：符号 bit0 对应 CLK 上升沿后第 1 个位置 t0，位序取手册图中从左到右；时钟引脚符号取 0x0F（t0 对齐上升沿，高 4/7）。重排（CHA_REVERSE_LVDS）把 A_Y1 的数据放到时钟引脚上、时钟放到 A_Y1 上，因此 `lvds` 数据含时钟引脚。
10. **18bpp 与 24→18**：18bpp 映射（图 7-4）与格式 1 去掉 A_Y3 的映射（图 7-7）在 6 位分量取 8 位分量高 6 位时完全相同，因此 FORMAT1 在 24bpp 模式＝0 时同样适用：24bpp 数据在 18bpp 模式下取高 6 位。18bpp 数据在 24bpp 模式下低 2 位为 0。18bpp 松散包的 6 位分量取在字节 bit7:2（按图 7-9，R0 在 bit2）。
11. **同步错误**：CHA_SYNCH_ERR 描述为“意外的同步包”。模型把“视频通路未运行时收到同步包”定义为意外（对应 p.30 的注：配置前开始视频流会置错误位）；其他意外情形（如 VS 计数与 VSE 不符）不判。
12. **视频通路启动**：SOFT_RESET 须在 PLL 锁定后执行（p.16 Init seq 7），模型用 `reset_done_` 记录；PLL_EN 下降沿、ULPS 进入、EN 低使之失效，SOFT_RESET 写入时若同步延迟 <32 警告。p.34 示例脚本在配置完成后只置 PLL_EN 而不再 SOFT_RESET，与 Table 7-2 不一致；模型只在 PLL_EN 的下降沿（而非上升沿）清除 `reset_done_`，使两种顺序都能运行。
13. **I2C**：写自增（手册只明说读自增）；读写子地址保持，复位清零；地址字节与每个数据字节各 9 个 SCL，不计 START／STOP。EN 低时 I2C 不应答（p.15 “CMOS 输入被忽略”）；EN 高后立即可访问（手册建议等 10 ms，不强制）。
14. **功耗**：ICC 只给了一个工况（83 MHz、4 条 DSI 通道、1280×800），EN 高且非 ULPS 的所有状态都按它计（包括 PLL 未使能、视频未运行），不随像素时钟或通道数变化。待机状态取 IULPS（手册的“Device standby current”条件即 ULPS）。VCC 1.8 V。
15. **IRQ**：IRQ_EN 为 0 时“高阻”，建模为低。IRQ 状态按 CSR 变化即时更新，无延迟。
16. **EN**：仿真开始时的 EN 初值不算下降沿；低电平短于 10 ms 只警告，不改变行为。

## 范围外（未建模）

- 测试图样（CHA_TEST_PATTERN，p.14、p.28）：手册只说有三种模式、由 0x20–0x3A 配置，没有给出图样内容。置位时警告，视频通路停止（手册：图样模式下不接收 DSI 数据），不产生 LVDS 输出；相关的 0x24／0x25／0x36／0x38／0x3A／0x34 寄存器只存储。
- D-PHY：HS／LP 切换、SoT／EoT、LP11 与时钟通道状态、HS 建立保持时间 tsetup／thold、均衡（0x11）、DSI 毛刺抑制 tGS；LLP_ERR（低层协议错误）与 SOT_BIT_ERR 状态位只能被写入清除，模型不产生它们（仅长包长度不足置 LLP_ERR）。
- LVDS 电气：VOD、VOCM、共模调整、终端、上升下降时间 tr／tf、各位置延迟 t0–t6 的 ±0.15 ns、输出抖动、片内 1 kΩ 下拉。
- 展频（SSC，p.10）、REFCLK 的抖动与占空比要求。
- 双通道／通道 B：本器件只有通道 A。
- 非视频的 DSI 内容：DCS、通用读写、16bpp、BTA、反向传输（p.22）。收到未支持的类型警告并忽略。
- “LVDS 输出速率须不大于 DSI 输入速率”（p.21）：模型不检查，速率不够时表现为欠载。
- VCC 上电斜坡与 EN 的时序（图 7-1）、温度与 VCC 对电流的影响（图 8-2）。

## 手册疑点

1. 0x0A.7 的名称与含义前后不一致：Table 7-5 称 PLL_EN_STAT（PLL 使能），7.3.2 节称 PLL_LOCK（锁定）；见假设 3。
2. 7.4.2 的 Table 7-2 要求 PLL_EN 后等待再 SOFT_RESET，p.34 示例脚本把 SOFT_RESET 放在最前、PLL_EN 放在最后，没有再复位；见假设 12。
3. Table 7-6 的 0x10 只列出 bit7、6:5、4:3、0，示例脚本写入 0x26（bit2:1＝11，还把“DSI Ch Mode”写成双／单通道），表与脚本不一致（脚本注释还把该寄存器当作双通道芯片的配置，可能与同系列器件共用脚本）。模型按表给出复位值 0x38，所有位可读写。
4. 6.5 节 |VOD| 表 A_CLKP/N 部分有两行同写 `CSR 0x19.3:2 = 01`（应有一行为 10），电气量，未建模。
5. 手册寄存器说明里 CHA_SYNC_DELAY_HIGH 写作“lower 4 bits”，按 12 位值应为高 4 位；模型按高 4 位处理。
6. 6.7 节 ten（EN 或 ULPS 后的使能时间，最大 1 ms，条件 tc(o)＝12.9 ns）与 Table 7-2 的“EN 后等待 10 ms”是两回事；模型把 ten 当作 ULPS 退出后的重新锁定时间，EN 高后 I2C 立即可用。
7. ICC 的测试条件（p.8 注 2）写 “SINGLE Channel DSI to SINGLE Channel DSI”“RGB888, LVDS 18 bpp”，同一注里又写 3 条 LVDS 数据通道，而图 8-2 注写“RGB666”；ICC 典型值 77 mA 对应哪种数据格式不确定。
8. 手册没有“EN 高但视频流未运行”状态的电流，也没有给出像素包到 DE 的延迟、行缓冲深度（“partial line buffer”）和 LVDS 输出相对 DSI 的总延迟。
