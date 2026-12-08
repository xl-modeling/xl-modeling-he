# 互连芯粒 SystemC 模型

本目录按互连芯粒的分级分类组织。目前只有数字互连（`digital-interconnect/`）的 21 个架构功能仿真模型，模拟互连暂未放入。

共 21 个，按细类：高速接口转换 3、低速接口转换 6、单一协议交换 5、混合协议交换 2、低速总线接口扩展 5。点击模型名进入对应目录；每个模型的详细说明见其 `doc/<模型>_说明.md`。

| 细分类别 | 模型 | 器件 | 典型功能 | 模型接口 |
| --- | --- | --- | --- | --- |
| 高速接口转换 | [sn65lv1023a](digital-interconnect/high-speed-interface-conversion/sn65lv1023a/systemc) | TI SN65LV1023A | 10 位并行字→LVDS 串行：每个 TCLK（10–66 MHz）采样 10 位，加起始/停止位组成 12 位帧串行发出；SYNC 同步图样、PLL 锁定、DEN／PWRDN 高阻 | 并行 TLM 目标 → 串行帧 TLM 发起；控制脚 sc_in |
| 高速接口转换 | [sn65dsi83](digital-interconnect/high-speed-interface-conversion/sn65dsi83/systemc) | TI SN65DSI83 | MIPI DSI 视频→单链路 LVDS 显示：把 DSI 视频包按行转成 4 对 LVDS 数据和时钟，支持 24／18 bpp 两种位映射；PLL、ECC／CRC 校验、I²C 配置寄存器和中断 | DSI 包 TLM 目标 → LVDS 行 TLM 发起；I²C 目标；EN、IRQ |
| 高速接口转换 | [tfp410](digital-interconnect/high-speed-interface-conversion/tfp410/systemc) | TI TFP410 | 并行 RGB 像素→DVI／TMDS：12／24 位像素编码成三通道 10 位 TMDS 字符（转换最少、直流平衡、控制字符），I²C 寄存器或引脚配置，DE 生成、接收端检测 | 像素 TLM 目标 → TMDS 字符 TLM 发起；I²C 目标；PD、MSEN 等 |
| 低速接口转换 | [sc18is606](digital-interconnect/low-speed-interface-conversion/sc18is606/systemc) | NXP SC18IS606 | I²C→SPI 桥：I²C 写入 1 KB 缓冲，STOP 后按片选执行 SPI 传输，结果经 I²C 读回；SPI 模式／时钟可配，片选脚可改作 GPIO，完成中断 | I²C TLM 目标 → SPI TLM 发起；INT、RESET、CS |
| 低速接口转换 | [sc18is604](digital-interconnect/low-speed-interface-conversion/sc18is604/systemc) | NXP SC18IS604 | SPI→I²C 桥：SPI 主机下命令，器件在 I²C 总线上做主控读写，255 字节收发缓冲、状态寄存器、中断和 5 路 GPIO | SPI TLM 目标 → I²C TLM 发起；INT、RESET、GPIO |
| 低速接口转换 | [sc16is750](digital-interconnect/low-speed-interface-conversion/sc16is750/systemc) | NXP SC16IS750 | I²C／SPI→UART：单路 UART，64 字节收发 FIFO、波特率发生器、RTS／CTS 流控、中断，8 路 GPIO | I²C 或 SPI TLM 目标 → UART 流 TLM；RTS、CTS、IRQ、GPIO |
| 低速接口转换 | [convertchip](digital-interconnect/low-speed-interface-conversion/convertchip/systemc) | ConvertChip（自研 RTL） | I²C→SPI 桥（由 RTL 反推建模）：1 KB 缓冲、SPI 模式 0–3、三路片选、F0／F1／F2／FE 命令、开漏完成中断；与 RTL 黄金轨迹逐项比对，附 RTL | I²C TLM 目标 → SPI TLM 发起；RST、IRQ |
| 低速接口转换 | [mcp2515](digital-interconnect/low-speed-interface-conversion/mcp2515/systemc) | Microchip MCP2515 | SPI→CAN 2.0B 控制器：3 个发送缓冲按优先级发送，2 个接收缓冲＋6 滤波器／2 掩码，回环／只听／睡眠模式，按位时序算帧时间（含位填充） | SPI TLM 目标；CAN 帧 TLM 发起／目标；INT、RXnBF、TXnRTS |
| 低速接口转换 | [ds2482](digital-interconnect/low-speed-interface-conversion/ds2482/systemc) | Analog Devices DS2482-100 | I²C→1-Wire 主控：把 I²C 命令转成 1-Wire 时序——复位／存在检测、读写字节、单位、三位搜索（ROM 搜索），标准／高速两档，强上拉 | I²C TLM 目标 → 1-Wire TLM 发起；PCTLZ |
| 单一协议交换 | [ksz9477](digital-interconnect/single-protocol-switching/ksz9477/systemc) | Microchip KSZ9477S | 7 端口千兆以太网交换：源地址学习与老化、目的地址查表转发、泛洪与过滤、256 KB 共享缓存、出口严格优先级 | 每端口一对帧级 TLM（入口目标、出口发起） |
| 单一协议交换 | [ksz9897s](digital-interconnect/single-protocol-switching/ksz9897s/systemc) | Microchip KSZ9897S | 7 端口千兆以太网交换（5 个集成 PHY 口＋RGMII 口＋SGMII 口）：VLAN 表、地址学习转发、256 KB 共享缓存、严格优先级 | 每端口一对帧级 TLM |
| 单一协议交换 | [ksz9563r](digital-interconnect/single-protocol-switching/ksz9563r/systemc) | Microchip KSZ9563R | 3 端口千兆以太网交换（2 个集成 PHY 口＋1 个 MAC 口）：VLAN 表、地址学习转发、共享缓存、WRR／严格优先级 | 每端口一对帧级 TLM |
| 单一协议交换 | [cps1848](digital-interconnect/single-protocol-switching/cps1848/systemc) | IDT／Renesas CPS-1848 | 18 端口 RapidIO（SRIO）Gen2 交换：按目的 ID 查路由表转发数据包，每口输入／输出队列，包重试流控，维护包访问 CSR | 每端口一对数据包级 TLM |
| 单一协议交换 | [usb2514b](digital-interconnect/single-protocol-switching/usb2514b/systemc) | Microchip USB2514B | 4 口 USB 2.0 集线器：集线器枚举与端口管理（供电、复位、挂起、状态变化），把传输转发到下游设备，单／多 TT，过流检测，SMBus 配置 | 上游 TLM 目标、4 个下游 TLM 发起；SMBus 目标；PRTPWR、OCS 等 |
| 混合协议交换 | [usb4604](digital-interconnect/mixed-protocol-switching/usb4604/systemc) | Microchip USB4604 | USB 2.0 四口集线器＋内部 USB→I²C 桥（HFC）：下游转发之外，主机发给内部 HFC 的厂商请求转成 I²C 主控读写 | 上游 TLM 目标、4 个下游 TLM 发起、I²C TLM 发起 |
| 混合协议交换 | [lan9514](digital-interconnect/mixed-protocol-switching/lan9514/systemc) | Microchip LAN9514 | USB 2.0 集线器＋内部 USB→10/100 以太网控制器：4 个外部下游口；内部口上的以太网控制器把 USB 批量传输转成以太网帧（及反向），MAC 地址／组播过滤、收发 FIFO | 上游 TLM 目标、4 个下游 TLM 发起、以太网帧 TLM 发起／目标；LED、PRTPWR 等 |
| 低速总线接口扩展 | [pca9555](digital-interconnect/low-speed-bus-extension/pca9555/systemc) | NXP PCA9555 | I²C→16 位 GPIO：方向、输出、极性反转寄存器，输入变化中断 | I²C TLM 目标；16 位 IO、INT |
| 低速总线接口扩展 | [mcp23017](digital-interconnect/low-speed-bus-extension/mcp23017/systemc) | Microchip MCP23017 | I²C→16 位 GPIO：方向、上拉、极性、电平／变化中断（INTA／INTB，可镜像），BANK 两种寄存器编排 | I²C TLM 目标；16 位 IO、INTA／INTB、RESET |
| 低速总线接口扩展 | [mcp23s17](digital-interconnect/low-speed-bus-extension/mcp23s17/systemc) | Microchip MCP23S17 | SPI→16 位 GPIO：寄存器同 MCP23017，SPI 访问，硬件地址（HAEN）允许同一片选上挂多片 | SPI TLM 目标；16 位 IO、INTA／INTB、RESET |
| 低速总线接口扩展 | [mcp23008](digital-interconnect/low-speed-bus-extension/mcp23008/systemc) | Microchip MCP23008 | I²C→8 位 GPIO：方向、上拉、极性、电平／变化中断，单个 INT（极性和开漏可配） | I²C TLM 目标；8 位 IO、INT、RESET |
| 低速总线接口扩展 | [pca9548a](digital-interconnect/low-speed-bus-extension/pca9548a/systemc) | NXP PCA9548A | 8 通道 I²C 开关：控制寄存器选择任意组合的下游通道，上游报文转发到已打开的通道，复位脚断开全部通道 | 上游 I²C TLM 目标、8 个下游 I²C TLM 发起；RESET |

## 目录与运行

每个芯粒一个目录，SystemC 模型放在其下的 `systemc/` 中（按《模型统一运行规范》，数字模型文件夹名为 `systemc`）：

```
digital-interconnect/<细分类别>/<芯粒>/systemc/
├── run.sh          统一运行入口
├── doc/            数据手册、模型说明 <芯粒>_说明.md、芯粒自测试报告
├── include/        头文件（含 nlohmann/json 3.12.0 单头文件）
├── json/           参数配置，每个参数带 source 字段注明手册页码
├── source/         模型实现
├── test/           测试平台与 CMakeLists.txt
└── tools/          波形绘图与视图配置；无仿真的检查用例保留日志截图
```

ConvertChip 另有 `rtl/`（RTL 源码，仅作参考，见其中 README）。

运行一个模型（环境：C++17，SystemC 2.3.4，CMake 3.16 及以上；Python ≥3.8、matplotlib ≥3.5 与 Pillow ≥7.0 用于生成图片）：

```sh
export SYSTEMC_HOME=/path/to/systemc-2.3.4
cd digital-interconnect/<细分类别>/<芯粒>/systemc
./run.sh
```

`run.sh` 不接受参数：编译到 `build/`，依次运行全部用例（定时运行、功能运行等），每个用例的日志和图片写到 `results/<用例>/`，最后打印汇总，末行为 `RESULT <芯粒> PASS|FAIL`。

波形输出为 `results/<用例>/waveform.png`、`waveform.vcd`、`waveform.gtkw` 和 `waveform.csv`。测试平台记录实际引脚变化及 TLM 调用；PNG 默认选择一段代表性时间窗，VCD/CSV 保留完整记录。`tools/waveform_view.json` 定义显示信号及取景规则，`waveform_view.csv` 记录本次实际取景范围。

`active` 表示 `b_transport` 调用仍在执行，并非重建的总线时钟；`data_head` 是载荷前至多四个字节按顺序拼成的十六进制值，`payload_hash` 是用于关联收发载荷的 FNV-1a 指纹，不是协议 CRC 或包编号。CAN 和 1-Wire 另记录扩展中的帧标识符或时隙字段。零时间用例的 PNG 按事件顺序显示；VCD 保留真实仿真时间，同一时刻的中间变化可查 CSV 的 delta/order。ConvertChip 的纯配置校验用例没有仿真波形。

## 模型约定

- 接口为 TLM-2.0 套接字（`b_transport`），控制、中断和 GPIO 引脚为 `sc_in`/`sc_out`。
- 参数全部来自 `json/<模型>.json`，json 的 `category` 是完整分类路径，如 `Interconnect-Digital-SwitchingAndInterfaceExtension-LowSpeedBusExtension`（英文名为暂定）。
- 名称、版本、延迟、功耗、面积由 `get_name()`、`get_version()`、`get_latency()`、`get_power()`、`get_area()` 提供。
- 同一份代码有两种运行方式：定时运行（数据手册时间参数）和功能运行（`--untimed`，所有器件延迟与能耗为 0）。
- 不依赖 SystemC 以外的库；`test/CMakeLists.txt` 以仓库 `template/CMakeLists.txt` 为基础（C++17、`-Wall -Werror`、gold 链接器），不要求 SystemC-AMS 与 Boost。

## 同协议模型的连接

同协议的端点共用 `digital-interconnect/protocols/` 中相应的 C++ 类型。协议头约定传输的起止点、返回数据与线路计时，各器件继续实现自己的寄存器、FIFO、队列、复位和中断。已有 `sc_in`、`sc_out` 控制引脚仍按各模型说明连接。单独分发模型时，请一并分发公共头并保留 `digital-interconnect/<类别>/<器件>/systemc/` 与 `digital-interconnect/protocols/` 的相对位置。

| 协议 | 主控、目标和转发器之间的约定 |
| --- | --- |
| [I²C](digital-interconnect/protocols/i2c.h) | 普通事务的地址为 7 位，命令给出读写方向。组合写后读使用一笔 WRITE，写数据放在载荷中，公共扩展中的 `read_len` 请求重复 START 后的读取，`rx` 返回读数据。转发器传递两个阶段及其应答。接收方记录是否已计入 SCL 时间，发起方仅补未计时的区间。SMBus 块配置仍按 USB2514B 的专用格式处理。 |
| [SPI](digital-interconnect/protocols/spi.h) | 一笔 WRITE 跨越一个片选区间。地址为有效片选位掩码，载荷为 MOSI，公共扩展携带模式、位序、SCLK 频率并返回等长的 MISO。帧首注入由目标按字节计时；在片选释放时交付已发送的帧，目标在该时刻执行并返回。帧尾交付提供整帧结果；需要观察帧内寄存器生效时刻的台架使用帧首注入。 |
| [USB](digital-interconnect/protocols/usb.h) | 一次普通传输描述设备地址、端点、方向、类型及可选 SETUP。总线探测、复位等事件与普通数据传输分开处理。扩展携带握手结果与实际返回长度；设备速度、描述符、端点类型和厂商请求的支持范围见各器件说明。 |
| [以太网](digital-interconnect/protocols/ethernet.h) | 一次 WRITE 传一帧，字节从目的地址至 FCS。普通载荷在帧首注入，由接收端计算线路与帧间隔。已完成串行发送的 MAC 附上 `FrameEnd`，在最后一位到达时交付，后继立即收帧，发送端自行维持下一帧的间隔。前导码、SFD 和帧间隔只参与计时。 |

公共接口收到带非零 `delay` 的事务时，先推进到发起方指定的到达时刻，再访问器件。功能模式将器件自身延迟置零，发起方给出的到达偏移仍然有效。

**I²C 应答与分段。** 对端实现组合写后读时，填满 `rx` 后设置 `combined_handled = true`。PCA9548A 每次转发都重新收集应答，按整笔事务的字节位置报告 NACK。显式分段由 `stop` 指示总线是否释放，地址或数据 NACK 后主控仍可发重复 START。主控可取消 `session` 放弃未发 STOP 的分段。完整写后读失败时自动结束其子会话。USB4604 在命令失败、上游复位或 HFC 端口复位时关闭会话，ConvertChip 丢弃暂存写入，下一笔从新 START 开始。ConvertChip 保留原 RTL 扩展，SPI 发起端同时提供公共帧。

**USB 连接探测。** 启动时每个父集线器探测已绑定的端口。USB2514B 和 LAN9514 在探测应答中提供可选的 `attachment_changed` 事件。子设备随后上线或掉线时，父集线器重新探测并更新端口状态，主机通过原有枚举流程给端口复位和分配地址。

**USB 转发计时。** USB4604、USB2514B 和 LAN9514 转发控制或批量 IN 时，ACK 按 `actual_length` 计数据时间，NAK 和 STALL 仅计协议开销。批量 IN 地址无人应答时，只有根集线器计一次空载荷的上游总线时间。失败的控制传输按零字节数据阶段近似计时。

批量 OUT 收到 ACK 时计入整个载荷。普通 OUT 的 DATA 包先于握手上总线。公共事务只提供整笔传输的握手，模型假定 NAK 或 STALL 发生在首个 DATA 包，按该包长度计时（高速最多 512 字节、全速最多 64 字节）。级联各层沿用该长度，主机另发事务重试。[USB 2.0 规范 §8.5.2 图 8-30](https://www.usb.org/document-library/usb-20-specification)

在本仓库根目录运行跨型号回归（C++17、SystemC 2.3.4），测试使用各模型随附的 JSON 配置：

```bash
cmake -S model/interconnect/digital-interconnect/protocols/tests -B /tmp/xl-protocol-tests
cmake --build /tmp/xl-protocol-tests --parallel
(cd /tmp/xl-protocol-tests && ctest --output-on-failure)
```

单个型号的定时和功能自测仍使用其 `systemc/run.sh`。

SC18IS604 的超时中断受下游阻塞回调的返回时刻约束。若目标在一次 `b_transport` 内推进完整笔 I²C 事务，主控将在回调返回后报告超时状态 `F8` 并产生中断。
