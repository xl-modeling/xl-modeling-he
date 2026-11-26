# ecc_p256_fc

NIST P-256（secp256r1）椭圆曲线运算芯粒的 SystemC-TLM 功能模型，分类为对抗类 → 加解密 → 非对称算法 → ECC。属于虚拟芯粒，曲线参数与运算定义遵循 FIPS 186-5 与 SEC 2，延迟、功耗和面积为 `json/ecc_p256_fc.json` 中的估算值。

大整数与椭圆曲线运算由 `source/p256_arith.cpp` 自行实现（32 位 limb，模 p / 模 n 的加减乘、移位减法约减、费马求逆，Jacobian 坐标点加、倍点与二进制标量乘），只依赖 C++17 标准库。

**注意：本模型是功能建模，不是常数时间实现，也不做任何侧信道防护。** 运算耗时由 json 中的周期数决定，与操作数的取值无关，但仿真内部的实际执行时间依赖数据，不能据此评估真实硬件的侧信道安全性。

## 接口

一个 `tlm_utils::simple_target_socket`（`target_socket`），采用 TLM-2.0 阻塞传输。主机按“写操作码与操作数 → 启动 → 查询完成 → 读结果”的顺序访问。

| 偏移 | 名称 | 访问 | 说明 |
| --- | --- | --- | --- |
| `0x0000` | CONTROL | 写 32 位 | bit0 START 启动当前操作码对应的运算，bit1 RESET 清空操作数、输出与状态 |
| `0x0004` | STATUS | 读 32 位 | 1 IDLE，2 READY，4 BUSY，8 DONE，16 ERROR |
| `0x0008` | OPCODE | 读写 32 位 | 1 PUBKEY，2 ECDH，3 SIGN，4 VERIFY，5 POINT_CHECK；写入清除 ERROR 并置 READY |
| `0x000C` | RESULT | 读 32 位 | VERIFY / POINT_CHECK 结果，1 为有效或在曲线上，0 为无效 |
| `0x0010` | CYCLES | 读 32 位 | 最近一次启动的运算周期数 |
| `0x0100` | D | 写 32 字节 | 私钥 d，大端（PUBKEY、ECDH、SIGN） |
| `0x0120` | K | 写 32 字节 | ECDSA 随机数 k，大端（SIGN） |
| `0x0140` | E | 写 32 字节 | 杂凑 e，大端（SIGN、VERIFY） |
| `0x0160` | QX | 写 32 字节 | 公钥 Qx 或对端公钥 Qx（ECDH、VERIFY、POINT_CHECK） |
| `0x0180` | QY | 写 32 字节 | 公钥 Qy 或对端公钥 Qy |
| `0x01A0` | R | 写 32 字节 | 签名 r（VERIFY） |
| `0x01C0` | S | 写 32 字节 | 签名 s（VERIFY） |
| `0x0200` | OUT_X | 读 32 字节 | PUBKEY 输出 Qx，ECDH 输出共享密钥 x 坐标；DONE 后可读 |
| `0x0220` | OUT_Y | 读 32 字节 | PUBKEY 输出 Qy；DONE 后可读 |
| `0x0240` | OUT_R | 读 32 字节 | SIGN 输出 r；DONE 后可读 |
| `0x0260` | OUT_S | 读 32 字节 | SIGN 输出 s；DONE 后可读 |

控制、状态、操作码和结果寄存器为 32 位小端，只允许 4 字节访问。操作数窗口可分段写入，但不能跨出窗口（偏移加长度不超过 32）；窗口只写，读取返回地址错误。输出窗口只在 DONE 时可读，对不产生该输出的操作，其内容为全 0。

每次访问在返回的 `delay` 上累加 `access_latency`。启动后经过“周期数 × 1 / `clock_frequency`”进入 DONE，计算中写 RESET 会立即中止并丢弃结果。

### 状态与错误

- 参数错误在启动时检查，不占用计算时间，状态直接置为 ERROR：PUBKEY、ECDH、SIGN 的 d 不在 [1, n−1]；ECDH 的对端点不在曲线上或为无穷远点（编码为 (0, 0)）；SIGN 的 k 不在 [1, n−1]；VERIFY 的公钥不合法；操作码非法。
- SIGN 在计算结束时若得到 r = 0 或 s = 0，同样置 ERROR。
- VERIFY 的签名不匹配（包括 r、s 不在 [1, n−1]）不是错误，状态为 DONE，RESULT 为 0。
- POINT_CHECK 的结果写入 RESULT，无穷远点或不在曲线上的点为 RESULT = 0，状态仍为 DONE。
- ERROR 状态下再次 START 无效，需写 OPCODE 或 RESET 清除。

### 访问错误

非法地址、非 4 字节访问控制/状态类寄存器、跨窗口访问、输出窗口未就绪时读取、操作数窗口读取，以及计算中再次启动或写操作数/OPCODE 时，均返回 `TLM_ADDRESS_ERROR_RESPONSE`；带字节使能或长度为 0 的访问返回 `TLM_GENERIC_ERROR_RESPONSE`。

模型提供 `get_name()`、`get_version()`、`get_latency()`（ns，单次标量乘 PUBKEY 耗时）、`get_power()`（mW）、`get_area()`（mm²）与 `get_configs()`。

## 时序

| 操作 | 周期数（json 字段） | 默认时钟 200 MHz 下耗时 |
| --- | --- | --- |
| POINT_CHECK | `cycles_point_check` = 300 | 1.5 µs |
| PUBKEY | `cycles_pubkey` = 60000 | 300 µs |
| ECDH | `cycles_ecdh` = 60300 | 301.5 µs |
| SIGN | `cycles_sign` = 72000 | 360 µs |
| VERIFY | `cycles_verify` = 132000 | 660 µs |

周期数是估算值，依据见 json 中各字段的 `source`。

## 构建与测试

依赖 C++17 和 SystemC 2.3.4。`include/utils/` 内含 nlohmann/json 与 fmt 头文件。SystemC 不在默认路径时设置 `SYSTEMC_HOME`。

```bash
cd test
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
cd build && ./ecc_p256_fc_tb          # 或在 build 目录执行 ctest
```

测试台运行约 5 秒（Release 构建）。全部通过时返回 0。结果见 `doc/ecc_p256_fc芯粒自测试报告.docx`。

### 期望值来源

期望值全部来自独立来源，不使用被测代码生成，统一放在 `test/fixtures/`：

- `KAS_ECC_CDH_P256.txt`：NIST CAVP KAS ECC CDH Primitive（SP 800-56A 5.7.1.2）P-256 段原文件的摘录（CAVS 14.1），共 25 组，用于 PUBKEY 与 ECDH 测试。
- `gen_ecc_vectors.py`：生成头文件 `ecc_p256_vectors.h` 的脚本，使用 python `cryptography` 41.0.7 与纯 python 大整数运算。它包含：
  - RFC 6979 附录 A.2.5（P-256，SHA-256，消息 "sample" 与 "test"）的私钥、公钥、k、r、s；脚本先校验这些值与 python 公式一致，再写入头文件。
  - 随机密钥的公钥、ECDH 共享密钥、由 cryptography 签名的 VERIFY 向量，以及由 python 公式按指定 k 算出的 SIGN 向量。
  - 曲线点校验向量。
- `check_model_signatures.py`：独立验签脚本。测试台运行后会在 build 目录写出 `model_sig_records.txt`（模型 SIGN 输出的 Q、e、r、s），用 `python3 -I test/fixtures/check_model_signatures.py <file>` 用 cryptography 验证。

重新生成向量：`python3 -I test/fixtures/gen_ecc_vectors.py`（在任意目录执行均可，输出写到脚本所在目录）。

## 覆盖范围

测试台 `test/ecc_p256_fc_tb.cpp` 共 136 项检查，分为以下 5 类：

1. 模型信息接口：name、category、version、latency、power、area 与 json 一致。
2. 状态寄存器：IDLE → READY → BUSY → DONE，RESET 复位，CYCLES 寄存器。
3. 功能正确性：RFC 6979 A.2.5 的 PUBKEY 与 SIGN 逐字节一致，VERIFY 有效并能检出 e、r、s 的篡改；CAVP P-256 CDH 25 组的 PUBKEY 与 ECDH；python 随机密钥的 PUBKEY 与 ECDH（含 d = n−1）；VERIFY 与 SIGN 随机向量；POINT_CHECK。
4. 时序：PUBKEY、ECDH、SIGN、VERIFY、POINT_CHECK 的完成时刻与 周期数 / f 的差值不超过 16 ns（采样粒度约 15 ns）。
5. 异常处理：d = 0、d = n、对端点不在曲线上、无穷远点、x ≥ p、k = 0、k = n、VERIFY 公钥为无穷远点、非法操作码均置 ERROR；ERROR 下启动无效；忙时启动、写操作数、写 OPCODE 返回地址错误；计算中 RESET 立即中止且不会迟到置 DONE；非法地址、非 4 字节访问与跨窗口访问返回地址错误。

测试台中的 `wait_done` 以 10 ns 间隔轮询 STATUS，因此耗时测量的分辨率约为 15 ns。
