# aes_spi256

AES-SPI256 芯粒的 SystemC-TLM 架构模型，分类为对抗类 → 加解密 → 分组密码 → AES。对应实体芯粒型号 AES-SPI256（模型版本 AES-SPI256-TLM-v1.1），依据数据手册 Rev 1.2，见 `doc/AES-SPI256数据手册Rev1.2.md`。

## 功能与接口

实现 AES-128 / AES-256 加密与解密（FIPS 197），128 位分组。INIT 展开密钥，NEXT 处理一个分组。模型对外只有一个 `tlm_utils::simple_target_socket`（`target_socket`），采用 TLM-2.0 阻塞传输，寄存器访问是 SPI 从机的事务级抽象。TLM 字节地址等于 SPI 字地址乘 4，寄存器按小端编码。

| 字地址 | TLM 字节地址 | 名称 | 访问 | 说明 |
| --- | --- | --- | --- | --- |
| 0 / 1 / 2 | 0x00 / 0x04 / 0x08 | NAME0 / NAME1 / VERSION | 读 | 身份字 0x61657320、0x20202020、0x302E3630 |
| 8 | 0x20 | CONTROL | 写 / 读 | 写：bit0 INIT，bit1 NEXT；读：bit2 方向，bit3 密钥长度 |
| 9 | 0x24 | STATUS | 读 | bit0 READY（空闲），bit1 VALID（结果有效） |
| 10 | 0x28 | CONFIG | 写 | bit0 方向（1 加密，0 解密），bit1 密钥长度（1 为 AES-256）；读回 0 |
| 16～23 | 0x40～0x5C | KEY0～KEY7 | 写 | 密钥字，AES-128 只用 KEY0～KEY3；读回 0 |
| 32～35 | 0x80～0x8C | BLOCK0～BLOCK3 | 写 | 输入分组字；读回 0 |
| 48～51 | 0xC0～0xCC | RESULT0～RESULT3 | 读 | 输出分组字，INIT 与复位后为 0 |

未定义地址读回 0、写入被忽略。越界、非 4 字节对齐、运算中写可写寄存器或再次启动、未初始化或密钥长度不匹配的 NEXT、INIT 与 NEXT 同时置位，均返回 `TLM_ADDRESS_ERROR_RESPONSE`；字节使能非空、数据长度不为 4 返回 `TLM_GENERIC_ERROR_RESPONSE`。

### 时序

INIT 与 NEXT 的完成时刻分别由 json 中的 `init_latency`（100 ns）和 `latency`（200 ns）给出。这两个值是模型的事件调度延迟，只保证运算完成的先后顺序，不代表硅片或 SPI 引脚时序，也不等于数据手册第 8 节的硬件周期（AES-128 53 周期、AES-256 73 周期，40 MHz 下约 1.3 μs 与 1.8 μs）。json 中 `timing_scope` 固定为 `event_order_only`，配置校验会拒绝改动。

### 配置与模型接口

配置为扁平 json（`json/aes_spi256.json`），由 `Configurable` 直接读取，不经过中间 `.cfg`。解析严格：拒绝重复键、未知字段、缺项、类型错误、非有限数和超范围值。寄存器映射是硬件固定值，只能核验，不能重映射。

公有接口：`get_name()`、`get_version()`、`get_latency()`（NEXT，ns/分组）、`get_init_latency()`（INIT，ns）、`get_power()`（mW，典型工况）、`get_area()`（mm²）、`get_configs()`，以及 `reset()`。

### 功耗与面积来源

- 功耗 0.976906 mW：布线后门级网表（core SDF TT/MAXIMUM）经 VCS 仿真 20 项 AES-128/256 SPI 加解密活动得到 VCD，再由 PrimePower 平均功耗分析（含核心与 IO 寄生）。适用条件：TT、25 ℃、VDD 0.9 V、VDDD 3.3 V、核心时钟 40 MHz、SPI 4 MHz、MISO 负载 10 pF。数据手册 Rev 1.2 第 3.4 节标称 0.98 mW，偏差约 -0.3%。这是仿真估计值，不是硅片实测值。
- 面积 0.3136 mm²：后端集成记录 `integration.json` 中 `die_side_um = 560`，即 0.56 mm × 0.56 mm。数据手册第 9 节的 WLCSP-16 外形为 0.235 mm × 0.235 mm，与该裸片尺寸不一致，模型采用裸片值，未采用封装外形。两者的差异需要由项目方确认。

## 构建与测试

依赖 C++17 与 SystemC 2.3.4，无其他外部库。`include/utils/` 内含 nlohmann/json 与 fmt 头文件。

```bash
cd test
cmake -S . -B build
cmake --build build
cd build && ./aes_spi256_tb ../../json/aes_spi256.json ../../test/fixtures   # 或在 build 目录执行 ctest
```

可选 UBSan 构建：`cmake -S . -B build_ubsan -DAES_UBSAN=ON`。

ctest 包含两个用例：正常运行（返回 0）和负对照（`inject` 参数将第一项标准向量的期望值改坏一位，测试台必须返回 1，ctest 以 WILL_FAIL 判定）。

向量文件位于 `test/fixtures/`：

- `standard_vectors.json`：20 项 NIST 标准向量（FIPS 197 附录 C.1/C.3，SP 800-38A 附录 F.1），原样抄录；`aes_standard.txt` 由 `gen_fixtures.py` 生成，并用 OpenSSL 复核。
- `aes_extended.txt`：44 项扩展向量，固定种子 0x0A35C0DE，期望值由 OpenSSL AES-ECB（无填充）计算，与被测代码无关。
- `gen_fixtures.py`：生成上述文本向量，只依赖标准库与 `openssl` 命令。

## 测试覆盖

完整测试（`aes_spi256_tb`）共 138 项检查，备用配置 6 项，合计 144 项。覆盖：模型信息接口与功耗面积；复位默认值与配置生效；寄存器访问与 CONTROL 镜像；协议异常；密钥复用与方向切换；运算中复位与重启；时序；20 项标准向量；44 项 OpenSSL 向量；15 类非法配置输入（含空文件与功耗条件缺项）的拒绝。自测试报告见 `doc/aes_spi256芯粒自测试报告.docx`。

## 与原始架构测试的差异

- 原测试中以中间 `.cfg` 与 Python 比较器完成的检查，改为测试台内直接判断，逐项期望值仍保留。
- 原模型的协议错误是抛出异常，现改为返回 TLM 错误响应，符合 TLM 约定。
- 复位后立即重新启动时，原实现的计时线程会把新运算推迟到旧截止时刻。现改为复位可中止计时（`wait(delay, reset_event)`），正常时序不受影响。测试台中有对应检查。
- 原测试的宿主软件运行时间记录只描述仿真宿主效率，不是通过/失败判据，未保留。
- 原测试中的 CONFIG 中间文件校验、门级与 SPICE 相关内容不属于本模型范围，未迁移。
