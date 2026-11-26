# tdes_fc

3DES（TDEA EDE）分组密码芯粒的 SystemC-TLM 功能模型，分类为对抗类 → 加解密 → 对称算法 → 3DES。属于虚拟芯粒，算法遵循 NIST SP 800-67，延迟、功耗和面积为 `json/tdes_fc.json` 中的给定值。

## 接口

一个 `tlm_utils::simple_target_socket`（`target_socket`），采用 TLM-2.0 阻塞传输。主机按“写配置（含 keying option）→ 写密钥 → 写 IV（CBC）→ 写长度 → 写数据 → 启动 → 查询完成 → 读输出”的顺序访问。

| 偏移 | 名称 | 访问 | 说明 |
| --- | --- | --- | --- |
| `0x0000` | CONTROL | 写 32 位 | bit0 START 启动计算，bit1 RESET 清空缓冲区、输出、密钥、IV 与状态，CONFIG 恢复默认 |
| `0x0004` | STATUS | 读 32 位 | 1 IDLE，2 READY，4 BUSY，8 DONE，16 ERROR |
| `0x0008` | CONFIG | 读写 32 位 | bit0 CBC，bit1 DECRYPT，bit3:2 keying option（1/2/3，0 非法），其余位须为 0；复位后为 keying option 1 |
| `0x000C` | LEN | 读写 32 位 | 消息字节数，须为 8 的正整数倍且不超过 `max_message_bytes` |
| `0x0010` | BLOCKS | 读 32 位 | 最近一次计算的分组数 |
| `0x0020` | KEY | 写 24 字节 | 密钥 K1 ‖ K2 ‖ K3，须整体写入；读返回地址错误 |
| `0x0040` | IV | 读写 8 字节 | CBC 初始向量，须整体写入 |
| `0x1000` | DATA_IN | 写 | 消息缓冲区，可从任意偏移写入，越界返回地址错误 |
| `0x2000` | DATA_OUT | 读 | 输出缓冲区，DONE 时可读，未就绪或越界返回地址错误 |

keying option 含义（NIST SP 800-67）：

- 1：K1、K2、K3 独立，使用全部 24 字节。
- 2：K3 = K1，使用 K1、K2，寄存器中的 K3 字节被忽略。
- 3：K1 = K2 = K3，等效单 DES，使用 K1，寄存器中的 K2、K3 字节被忽略。

加密为 `E_K1(D_K2(E_K3(P)))`，解密为 `D_K3(E_K2(D_K1(C)))`。每分组 3 × 17 = 51 拍，约为 DES 的 3 倍。

控制、状态、配置和长度寄存器为 32 位小端。每次访问在返回的 `delay` 上累加 `access_latency`。启动后经过“分组数 × `latency`”进入 DONE，计算中写 RESET 会立即中止。

READY 要求密钥已写入且长度合法；LEN 或 CONFIG 参数非法（含 keying option 为 0 或含未定义位）时进入 ERROR，ERROR 下启动无效，写入合法参数或 RESET 可清除。计算中的非法操作与越界访问返回 `TLM_ADDRESS_ERROR_RESPONSE`；带字节使能的访问返回 `TLM_GENERIC_ERROR_RESPONSE`。

模型提供 `get_name()`、`get_version()`、`get_latency()`（ns/分组）、`get_power()`（mW）、`get_area()`（mm²）和 `get_configs()`。

## 构建与测试

依赖 C++17 和 SystemC 2.3.4。`include/utils/` 内含 nlohmann/json 与 fmt 头文件。SystemC 不在默认路径时设置 `SYSTEMC_HOME` 或 `SystemCLanguage_DIR`。

```bash
cd test
cmake -S . -B build
cmake --build build
cd build && ./tdes_fc_tb             # 或在 build 目录执行 ctest
```

期望值向量由 `test/fixtures/gen_tdes_vectors.py` 生成，结果写入 `test/fixtures/tdes_vectors.h`。脚本依赖 python `cryptography` 与 openssl 3.0（`-provider legacy -provider default`），并要求两者结果一致；keying option 3 的结果还与单 DES 比较。

```bash
cd test/fixtures && python3 -I gen_tdes_vectors.py
```

测试台覆盖信息接口、状态转换、14 组向量（keying option 1/2/3，ECB/CBC，加解密，含 K2、K3 字节被忽略的情形）、128 分组计时以及多类异常访问，全部通过时返回 0。结果见 `doc/tdes_fc芯粒自测试报告.docx`。

## 向量来源

- keying option 3 的经典样例 `133457799BBCDFF1` ×3 / `0123456789ABCDEF` → `85E813540F0AB405`，与单 DES 结果相同（SP 800-67 向后兼容性）。
- 其余向量为脚本用独立库计算并经 openssl 交叉验证的结果，不是标准文件中的 KAT。
