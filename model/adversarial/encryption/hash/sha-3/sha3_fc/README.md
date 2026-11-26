# sha3_fc

SHA-3 系列杂凑与可扩展输出函数（XOF）芯粒的 SystemC-TLM 功能模型，分类为对抗类 → 加解密 → 杂凑算法 → SHA-3。属于虚拟芯粒，算法遵循 FIPS 202，延迟、功耗和面积为 `json/sha3_fc.json` 中的给定值。

## 支持的算法

| 模式值 | 算法 | 填充后缀 | rate（字节） | 输出长度 |
| --- | --- | --- | --- | --- |
| 0 | SHA3-224 | 0x06 | 144 | 28 字节 |
| 1 | SHA3-256 | 0x06 | 136 | 32 字节 |
| 2 | SHA3-384 | 0x06 | 104 | 48 字节 |
| 3 | SHA3-512 | 0x06 | 72 | 64 字节 |
| 4 | SHAKE128 | 0x1F | 168 | 1–256 字节，由 OUT_LEN 设定 |
| 5 | SHAKE256 | 0x1F | 136 | 1–256 字节，由 OUT_LEN 设定 |

内部为 Keccak-f[1600]（24 轮）海绵结构。SHAKE 的输出长度上限 `max_output_bytes` 为 256 字节，受 DIGEST 寄存器窗口约束。

## 接口

一个 `tlm_utils::simple_target_socket`（`target_socket`），采用 TLM-2.0 阻塞传输。主机按“设模式 → 设输出长度 → 写消息 → 写长度 → 启动 → 查询完成 → 读输出”的顺序访问，填充由芯粒内部完成。

| 偏移 | 名称 | 访问 | 说明 |
| --- | --- | --- | --- |
| `0x0000` | CONTROL | 写 32 位 | bit0 START 启动计算，bit1 RESET 清空缓冲区并恢复默认模式（SHA3-256）与输出长度（32） |
| `0x0004` | STATUS | 读 32 位 | 1 IDLE，2 READY，4 BUSY，8 DONE，16 ERROR |
| `0x0008` | MSG_LEN | 读写 32 位 | 消息字节数，超过 `max_message_bytes` 时置 ERROR |
| `0x000C` | BLOCKS | 读 32 位 | 最近一次计算的 Keccak-f 置换次数（吸收与挤压合计） |
| `0x0010` | MODE | 读写 32 位 | 0–5，见上表；其他值置 ERROR |
| `0x0014` | OUT_LEN | 读写 32 位 | SHAKE 输出字节数，范围 1 至 `max_output_bytes`；SHA3 模式下忽略其值，越界仍置 ERROR |
| `0x0040` | DIGEST | 读 1–256 字节 | 摘要 / XOF 输出，DONE 时可读，超出有效输出长度返回地址错误 |
| `0x1000` | DATA_IN | 写 | 消息缓冲区，可从任意偏移写入，越界返回地址错误 |

控制和状态寄存器为 32 位小端。计算中写 MODE、OUT_LEN、MSG_LEN 或再次启动，以及未就绪读摘要，均返回 `TLM_ADDRESS_ERROR_RESPONSE`；带字节使能的访问返回 `TLM_GENERIC_ERROR_RESPONSE`。

## 时序

每次 Keccak-f[1600] 置换计为一个 rate 分组，按 24 轮加 2 拍开销计时：26 个周期，在 200 MHz 下为 130 ns。

- 吸收阶段：`floor(len / rate) + 1` 次置换（填充后的分组数）；
- 挤压阶段：输出长度超过 rate 时额外 `ceil(out / rate) - 1` 次置换；
- 完成时刻 = 启动时刻 + 置换次数 × 130 ns，置换次数由 BLOCKS 寄存器读出。

每次访问在返回的 `delay` 上累加 `access_latency`。

模型提供 `get_name()`、`get_version()`、`get_latency()`（ns/rate 分组）、`get_power()`（mW）、`get_area()`（mm²），静态函数 `Sha3Fc::sha3()` 可单独调用。

## 构建与测试

依赖 C++17 和 SystemC 2.3.4。`include/utils/` 内含 nlohmann/json 与 fmt 头文件。SystemC 不在默认路径时设置 `SYSTEMC_HOME`。

```bash
cd test
cmake -S . -B build
cmake --build build
cd build && ./sha3_fc_tb          # 或在 build 目录执行 ctest
```

测试台覆盖信息接口、默认模式与状态转换、SHA3-224/256/384/512 与 SHAKE128/256 共 32 组向量（空消息、`"abc"`、200 字节 `0xA3`、1000 字节模式消息，SHAKE 输出 32/64/256 字节）、置换次数与完成时刻，以及参数、窗口、计算中操作和访问错误等异常处理，全部通过时返回 0。

期望值由 `test/fixtures/gen_sha3_vectors.py` 用 Python `hashlib` 生成，结果保存在 `test/fixtures/sha3_vectors.txt`；测试台中的向量表与该文件一致。
