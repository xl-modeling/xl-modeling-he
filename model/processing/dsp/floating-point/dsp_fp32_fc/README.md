# dsp_fp32_fc

FP32 浮点 DSP 芯粒的 SystemC-TLM 功能模型，分类为处理类 → 数字信号处理器 DSP。属于虚拟芯粒，延迟、功耗和面积为 `json/dsp_fp32_fc.json` 中的给定值（依据见各字段的 `source`）。

## 功能

- 数据格式为 IEEE 754 binary32，数据存储器按 32 位字编址，容量 `mem_words` 字（默认 16384 字，即 64 KB）。
- 命令描述符驱动，8 个 FP32 乘加单元（`mac_units`）：
  - FIR（opcode 1）：`y[n] = Σ_{k<taps} h[k]·x[n-k]`，`taps` ≤ 64，`x[<0] = 0`。
  - DOT（2）：`r = Σ x[i]·y[i]`，结果进 RESULT 寄存器。
  - VADD（3）、VMUL（4）：逐元素加、乘。
  - SCALE（5）：`z[i] = x[i]·SCALAR`。
  - FFT（6）、IFFT（7）：基 2 DIT 复数 FFT，N = 2^k，2 ≤ N ≤ 1024。旋转因子表 `W^t = exp(-2πi t/N)`（t = 0..N/2-1，re/im 交织，N 个字）由主机写入 COEF 区域；IFFT 取共轭并在输出端乘 1/N（2 的幂，缩放无舍入误差）。
- 定点（浮点）规则：逐操作 round-to-nearest 舍入，不使用 FMA，累加顺序为索引递增（FIR 按抽头 k 递增，DOT 按 i 递增）。

## 接口

一个 `tlm_utils::simple_target_socket`（`target_socket`），采用 TLM-2.0 阻塞传输。主机按“写描述符和数据 → 启动 → 查询 STATUS 直到 DONE → 读 RESULT 或 DATA”的顺序访问。

| 偏移 | 名称 | 访问 | 说明 |
| --- | --- | --- | --- |
| `0x0000` | CONTROL | 写 32 位 | bit0 START 启动计算，bit1 RESET 清空存储器与全部状态并中止计算 |
| `0x0004` | STATUS | 读 32 位 | 1 IDLE，2 READY，4 BUSY，8 DONE，16 ERROR |
| `0x0008` | OPCODE | 读写 32 位 | 运算类型，0 为无效，1–7 见上 |
| `0x000C` | SRC | 读写 32 位 | 源地址（字） |
| `0x0010` | COEF | 读写 32 位 | 系数或旋转因子表地址（字） |
| `0x0014` | DST | 读写 32 位 | 目的地址（字） |
| `0x0018` | LENGTH | 读写 32 位 | 长度 N，FFT 为复数点数 |
| `0x001C` | TAPS | 读写 32 位 | FIR 抽头数 |
| `0x0020` | SCALAR | 读写 32 位 | 标量，FP32 位型 |
| `0x0024` | RESULT | 读 32 位 | DOT 结果，FP32 位型，仅 DONE 时可读 |
| `0x0028` | CYCLES | 读 32 位 | 最近一次启动运算的周期数 |
| `0x002C` | ERR_CODE | 读 32 位 | 最近一次错误码 |
| `0x1000` | DATA | 读写 | 数据存储器窗口，字对齐，长度为 4 的倍数，计算中访问返回地址错误 |

控制、状态与描述符寄存器均为 32 位小端，访问长度必须为 4。写描述符或数据后进入 READY；START 只在 READY 时有效，描述符非法时进入 ERROR（错误码 1 非法 opcode，2 长度为 0 或超过存储器，3 地址越界，4 taps 为 0 或超过 64，5 FFT 点数不是 2 的幂或超过 1024），写描述符或数据后清除 ERROR。每次访问在返回的 `delay` 上累加 `access_latency`。非法地址、越界、计算中修改描述符或访问数据，以及计算中再次启动，返回 `TLM_ADDRESS_ERROR_RESPONSE`；带字节使能、空指针或零长度的访问返回 `TLM_GENERIC_ERROR_RESPONSE`。

## 时序

时钟 500 MHz，每周期 2 ns（`latency`）。运算周期数（MAC 单元数 M = 8，流水开销 P = 12）：

- FIR：`cycles = ceil(N·taps / M) + P`
- DOT、VADD、VMUL、SCALE：`cycles = ceil(N / M) + P`
- FFT、IFFT：`cycles = k·ceil(2N / M) + P`，k = log2(N)（每级 N/2 个蝶形，每个蝶形 4 次实数乘法）

完成时刻 = 启动时刻 + cycles × latency。

## 构建与测试

依赖 C++17 和 SystemC 2.3.4。`include/utils/` 内含 nlohmann/json 与 fmt 头文件。SystemC 不在默认路径时设置 `SYSTEMC_HOME`。

```bash
cd test
cmake -S . -B build
cmake --build build
cd build && ./dsp_fp32_fc_tb          # 或在 build 目录执行 ctest
```

期望值由 `test/fixtures/gen_dsp_vectors.py` 生成（numpy float32 参考实现，只依赖 numpy），输出 `test/fixtures/dsp_fp32_vectors.txt`，容差说明见脚本文件头。重新生成：

```bash
cd test/fixtures && python3 -I gen_dsp_vectors.py
```

测试台覆盖信息接口、状态流转、手算小例子（单位冲激 FIR、FFT 冲激与 IFFT 往返）、7 组 numpy float32 参考向量与 FFT→IFFT 往返、周期数与完成时刻、7 类非法描述符与 6 类访问错误、忙时访问与复位，全部通过时返回 0。结果见 `doc/dsp_fp32_fc芯粒自测试报告.docx`。
