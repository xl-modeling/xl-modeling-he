# trng_ro_fc

环形振荡器（Ring Oscillator）真随机数发生器芯粒的 SystemC-TLM 功能模型，分类为对抗类 → 真随机数发生器TRNG。属于虚拟芯粒：熵源、健康测试与调理结构按 NIST SP 800-90B 组织，时序和面积、功耗为 `json/trng_ro_fc.json` 中的给定值。

**仿真中用确定性伪随机过程替代物理熵，不代表真实熵质量。** 模型的噪声由种子确定的 `mt19937_64` 生成，相同种子必然输出相同序列。输出通过了本测试台中的频率检验，但这只说明模型实现与调理逻辑正确，不能据此推断真实芯片的熵率或安全性。`entropy_claim_h` 为设计声明值，未经实测。

## 结构

1. **熵源**：`ro_count` 个环形振荡器，名义频率 `ro_base_frequency`，器件失配在 `±ro_mismatch` 范围内（由 `device_seed` 确定）。每个采样周期（`sample_clock` 的一个周期）各振荡器的相位累加并叠加高斯抖动（`jitter_rms`，以振荡周期计），相位小数部分与占空比阈值（0.5 + `duty_bias`）比较得到单路比特，各路比特异或得到原始比特，每个采样周期输出 1 比特。
2. **健康测试**（作用于原始比特，SP 800-90B 4.4）：
   - RCT（重复计数）：连续相同比特数达到 `C = 1 + ceil(20 / H)` 时报警。H = 0.8 时 C = 26。
   - APT（自适应比例）：二值窗口 `W = 1024`，窗口首个样本为参考值，窗口内与之相同的计数达到 `C_apt` 时报警。`C_apt` 取满足 `P[X >= C] <= α` 的最小整数，`X ~ Binomial(W, 2^-H)`，`α = 2^-20`。H = 0.8 时 C_apt = 664（与 H = 1.0 的对照值 589 一并由 `test/fixtures/gen_trng_vectors.py` 独立计算）。
   - 报警后置 HEALTH_FAIL，输出停止，FIFO 清空，必须 RESET 才能恢复。
3. **调理**：每 `raw_bits_per_output` = 1024 个原始比特打包后经 SHA-256 压缩为 256 位，拆成 8 个 32 位字写入输出 FIFO（深度 `fifo_depth_words` = 16 字，即两个输出）。SHA-256 代码复制在 `include/sha256_core.h`，目录自包含。
4. **故障注入**：`FAULT_MODE` 可强制输出固定 0、固定 1，或以 `fault_bias_p1`（0.7）的概率输出 1，用于验证健康测试能检出故障。

## 接口

一个 `tlm_utils::simple_target_socket`（`target_socket`），采用 TLM-2.0 阻塞传输。主机启动采样后，轮询 FIFO_COUNT 或 STATUS，并以 32 位字读取 RANDOM。

| 偏移 | 名称 | 访问 | 说明 |
| --- | --- | --- | --- |
| `0x0000` | CONTROL | 写 32 位 | bit0 START 启动采样（需 IDLE），bit1 RESET 停止、清空 FIFO、恢复默认配置（故障模式 NONE、种子为 default_seed） |
| `0x0004` | STATUS | 读 32 位 | 1 IDLE，2 RUN，4 DATA_VALID（FIFO 非空），8 FIFO_FULL（采样暂停），16 HEALTH_FAIL |
| `0x0008` | FIFO_COUNT | 读 32 位 | FIFO 中的 32 位字数 |
| `0x000C` | RAW_BITS | 读 32 位 | 已采样的原始比特数（按分组更新） |
| `0x0010` | FAULT_MODE | 读写 32 位 | 0 NONE，1 STUCK0，2 STUCK1，3 HIGH_BIAS；运行中写入或值大于 3 返回地址错误 |
| `0x0014` | SEED | 读写 32 位 | 噪声种子；运行中写入返回地址错误，START 时生效 |
| `0x0018` | ALARM_CODE | 读 32 位 | 0 无报警，1 RCT，2 APT |
| `0x001C` | ALARM_POS | 读 32 位 | 报警时的原始比特序号（从 1 计） |
| `0x0020` | CUTOFF_RCT | 读 32 位 | RCT 截止值 C |
| `0x0024` | CUTOFF_APT | 读 32 位 | APT 截止值 C_apt |
| `0x0040` | RANDOM | 读 32 位 | 弹出 FIFO 一个字；FIFO 空、报警后或非 4 字节访问返回地址错误 |

控制和状态寄存器为 32 位小端。字节使能非空返回 `TLM_GENERIC_ERROR_RESPONSE`。

## 时序

- 每个原始比特占一个采样周期 `T_s = 1 / sample_clock`，即 100 MHz 下 10 ns；
- 一个分组的 1024 个比特采样完成后，调理期间暂停采样，调理时间为 `3 × 65 / 200 MHz = 975 ns`（128 字节输入经 SHA-256 填充后为 3 个分组）；
- 每个 256 位输出的间隔 = `N × T_s + 调理时间` = 10240 + 130 = **11215 ns**，名义输出速率 `f_s × 256 / N` = 25 Mb/s（不含调理时间）；
- 第 `pos` 个原始比特的采样完成时刻 = `pos × T_s + floor((pos - 1) / N) × 调理时间`；
- FIFO 满（两个输出未取走）时采样暂停，直到主机读出至少 8 个字。

## 健康测试的理论检出范围

- 固定 0 或固定 1：RCT 在连续第 C 个相同比特时报警，检出所需比特数恰为 C = 26。
- 高偏置 P(1) = 0.7：RCT 在该偏置下每个位置出现 26 个连续 1 的概率约为 9.4×10⁻⁵，单次运行中通常不先于 APT 触发。APT 窗口内以参考值为 1 时的计数期望为 716.8，高于 C_apt = 664，因此参考值为 1 的窗口可以报警；参考值为 0 的窗口不报警。因此检出位置的理论范围为 `[C_apt, 2W]` = `[664, 2048]`。

## 构建与测试

依赖 C++17 和 SystemC 2.3.4。`include/utils/` 内含 nlohmann/json 与 fmt 头文件。SystemC 不在默认路径时设置 `SYSTEMC_HOME`。

```bash
cd test
cmake -S . -B build
cmake --build build
cd build && ./trng_ro_fc_tb       # 或在 build 目录执行 ctest
```

测试台覆盖信息接口与截止值、RESET 默认值、FIFO 满时暂停采样与空读报错、4 个输出的间隔（11215 ns）、2^20 比特正常输出的健康测试与 SP 800-22 频率检验（p 值 > 0.01）、固定 0/1 与高偏置故障注入的检出位置和耗时、报警后的输出停止与复位恢复、可复现性、运行中改配置等异常访问，以及 SHA-256 调理器的已知答案。全部通过时返回 0。

参考值由 `test/fixtures/gen_trng_vectors.py` 独立计算，结果保存在 `test/fixtures/trng_vectors.txt`。SHA-256 已知答案取自 hashlib。

## 限制

- 未对真实物理振荡器建模（温度、电压、供电噪声的相关性等）；抖动与偏置参数为仿真给定值。
- 健康测试只实现 SP 800-90B 4.4 节的 RCT 与 APT，未实现熵估计（第 3 章）及其他统计检验。
- 熵率未经实测，`entropy_claim_h = 0.8` 只是设计声明，调理比例 4:1 据此取值。
