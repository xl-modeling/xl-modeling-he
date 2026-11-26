# sha1_fc

SHA-1 杂凑芯粒的 SystemC-TLM 功能模型，分类为对抗类 → 加解密 → 杂凑算法 → SHA-1。属于虚拟芯粒，算法遵循 FIPS 180-4，延迟、功耗和面积为 `json/sha1_fc.json` 中的给定值。

**注意：SHA-1 已不推荐用于数字签名（NIST SP 800-131A）。** 本模型仅用于兼容性验证，不应用于新的签名或抗碰撞场景。

## 接口

一个 `tlm_utils::simple_target_socket`（`target_socket`），采用 TLM-2.0 阻塞传输。主机按“写消息 → 写长度 → 启动 → 查询完成 → 读摘要”的顺序访问，消息填充由芯粒内部完成。

| 偏移 | 名称 | 访问 | 说明 |
| --- | --- | --- | --- |
| `0x0000` | CONTROL | 写 32 位 | bit0 START 启动计算，bit1 RESET 清空缓冲区与状态 |
| `0x0004` | STATUS | 读 32 位 | 1 IDLE，2 READY，4 BUSY，8 DONE，16 ERROR |
| `0x0008` | MSG_LEN | 读写 32 位 | 消息字节数，超过 `max_message_bytes` 时置 ERROR |
| `0x000C` | BLOCKS | 读 32 位 | 最近一次计算的分组数（含填充） |
| `0x0040` | DIGEST | 读 1–20 字节 | 摘要，FIPS 180-4 大端字节序，DONE 时可读，超过 20 字节返回地址错误 |
| `0x1000` | DATA_IN | 写 | 消息缓冲区，可从任意偏移写入，越界返回地址错误 |

控制和状态寄存器为 32 位小端。每次访问在返回的 `delay` 上累加 `access_latency`。启动后经过“分组数 × `latency`”进入 DONE，计算中写 RESET 会立即中止。计算中再次启动、未就绪读摘要、非法地址和越界访问返回 `TLM_ADDRESS_ERROR_RESPONSE`，带字节使能的访问返回 `TLM_GENERIC_ERROR_RESPONSE`。

每个 512 位分组按 80 轮迭代（每轮 1 拍）加 1 拍中间值累加计时，即 81 个周期，在 200 MHz 下为 405 ns。

模型提供 `get_name()`、`get_version()`、`get_latency()`（ns/分组）、`get_power()`（mW）、`get_area()`（mm²），静态函数 `Sha1Fc::sha1()` 可单独调用。

## 构建与测试

依赖 C++17 和 SystemC 2.3.4。`include/utils/` 内含 nlohmann/json 与 fmt 头文件。SystemC 不在默认路径时设置 `SYSTEMC_HOME`。

```bash
cd test
cmake -S . -B build
cmake --build build
cd build && ./sha1_fc_tb          # 或在 build 目录执行 ctest
```

测试台覆盖信息接口、状态转换、FIPS 180-4 标准向量、与 hashlib 交叉验证的长消息向量（1000 与 4000 字节）、百万字节 `'a'` 纯算法向量、分组计时和异常访问，全部通过时返回 0。

长消息向量由 `test/fixtures/gen_sha1_vectors.py` 用 Python `hashlib` 生成，结果保存在 `test/fixtures/sha1_vectors.txt`；测试台中的期望值与该文件一致。
