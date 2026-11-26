# 对抗类 SystemC 模型

10 个对抗类 SystemC/TLM 模型，包含 8 个加解密与杂凑模型、2 个随机数发生器模型。

[芯粒清单](Adversarial.xlsx)

| 模型 | 二级分类 | 核心功能 |
| --- | --- | --- |
| [aes_spi256](encryption/symmetric/aes/aes_spi256/README.md) | 加解密 | 通过 TLM 寄存器装载 128/256 位密钥，执行 AES 分组加解密。 |
| [des_fc](encryption/symmetric/des/des_fc/README.md) | 加解密 | 支持 DES 的 ECB/CBC 分组加密与解密。 |
| [tdes_fc](encryption/symmetric/3des/tdes_fc/README.md) | 加解密 | 支持三种密钥选项和 ECB/CBC 分组加解密。 |
| [keeloq_fc](encryption/symmetric/keeloq/keeloq_fc/README.md) | 加解密 | 执行 32 位数据、64 位密钥的 KeeLoq 分组加解密。 |
| [ecc_p256_fc](encryption/asymmetric/ecc/ecc_p256_fc/README.md) | 加解密 | 支持公钥生成、ECDH、ECDSA 签名与验签，以及曲线点检查。 |
| [sha1_fc](encryption/hash/sha-1/sha1_fc/README.md) | 加解密 | 支持变长消息的 SHA-1 功能仿真，用于兼容性验证。 |
| [sha256_fc](encryption/hash/sha-256/sha256_fc/README.md) | 加解密 | 支持变长消息输入、分组计时和 256 位摘要读取。 |
| [sha3_fc](encryption/hash/sha-3/sha3_fc/README.md) | 加解密 | 支持四种 SHA-3 摘要长度和 SHAKE128/256 可变长输出。 |
| [rng90](trng/rng90/README.md) | 真随机数发生器TRNG | 建模 I²C 命令层行为、随机数据源注入及典型和最大执行时序。 |
| [trng_ro_fc](trng/trng_ro_fc/README.md) | 真随机数发生器TRNG | 仿真环振采样、RCT/APT 健康测试、输出调理与 FIFO。 |

## 构建与运行

在任意模型目录中执行以下命令。CMake 需能找到用 C++17 构建的 SystemC 2.3.4。

```bash
cmake -S test -B test/build -DCMAKE_BUILD_TYPE=Release
cmake --build test/build
ctest --test-dir test/build --output-on-failure
```

模型参数位于 `json/`，自测试报告位于 `doc/`。延迟、功耗和面积的定义与出处见模型配置。
