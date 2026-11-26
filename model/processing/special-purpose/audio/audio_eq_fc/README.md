# audio_eq_fc

16 位立体声音频处理器（数字均衡器）的 SystemC-TLM 功能模型，分类为处理类 → 专用处理器 → 音频。属于虚拟芯粒，采样率 48 kHz，结构参数（EQ 段数、帧缓冲容量、时钟）由 `json/audio_eq_fc.json` 配置；latency、power、area 为该文件中的给定值，依据见对应字段的 `source`。

## 处理链与定点规则

每个采样对（一帧）依次经过两声道独立的处理：

1. **EQ**：每声道 N 段（json `eq_sections`，默认 5）双二阶节级联，第 s 段的输出作为第 s+1 段的输入。
2. **主音量**：Q1.15 增益。
3. **硬限幅**：幅值限制在 `[-LIMIT, +LIMIT]`。

bypass 位置 1 时输出等于输入（逐位透传），EQ、音量、限幅均不作用，滤波状态不更新。

定点规则（与 `include/audio_eq_fc.h` 文件头一致，Python 参考实现逐位对齐）：

| 项目 | 规则 |
| --- | --- |
| 系数 b0、b1、b2、a1、a2 | int32，Q2.30（真值 = 整数 / 2^30），a0 已归一化为 1，由主机写入 |
| 样本 | int16，各段输出、音量输出、限幅输出均为 int16 |
| 饱和 | sat16(x) 饱和到 [-32768, 32767] |
| 双二阶 DF-I | acc = b0·x + b1·x1 + b2·x2 − a1·y1 − a2·y2，全部在 int64 中精确计算 |
| 舍入 | y = sat16((acc + 2^29) >> 30)，即 round-half-up 后算术右移 30 位 |
| 状态 | 每声道每段保存 x1、x2、y1、y2 四个 int16（直接形式 I，y 为饱和后的值），复位后为 0 |
| 音量 | v = sat16((y · VOLUME + 2^14) >> 15)，VOLUME 为 int16 Q1.15，范围 [-1, 1) |
| 限幅 | v = clamp(v, −LIMIT, +LIMIT)，LIMIT 合法范围 0 ~ 32767 |

“>>” 为算术右移（向负无穷取整）。

## 接口寄存器

一个 `tlm_utils::simple_target_socket`（`target_socket`），采用 TLM-2.0 阻塞传输。主机按“写系数与音量/限幅 → 写输入帧 → 写帧数 → 启动 → 等待完成 → 读输出帧”的顺序访问。控制、状态、参数寄存器为 32 位小端，访问长度必须为 4。

| 偏移 | 名称 | 访问 | 说明 |
| --- | --- | --- | --- |
| `0x0000` | CONTROL | 读写 | bit0 START 启动（脉冲），bit1 RESET 复位（脉冲），bit2 BYPASS 旁路（粘滞，每次写 CONTROL 都会更新，故 START 写入须携带当前 BYPASS 值） |
| `0x0004` | STATUS | 读 | 1 IDLE，2 READY，4 BUSY，8 DONE，16 ERROR |
| `0x0008` | FRAMES | 读写 | 本次处理的帧数，范围 0 ~ max_frames，越界置 ERROR |
| `0x000C` | VOLUME | 读写 | 主音量 Q1.15，低 16 位有符号，读回符号扩展 |
| `0x0010` | LIMIT | 读写 | 限幅阈值 0 ~ 32767，越界时不写入并置 ERROR |
| `0x0100` | COEF | 读写 | 系数数组，词地址 `COEF + ((ch·N + sec)·5 + k)·4`，ch = 0(L)/1(R)，k = 0:b0 1:b1 2:b2 3:a1 4:a2，共 2·N·5 词 |
| `0x1000` | DATA_IN | 写 | 输入帧缓冲（交织 L,R 的 int16），偏移与长度须为偶数，最大 max_frames·4 字节 |
| `0x2000` | DATA_OUT | 读 | 输出帧缓冲，仅 DONE 状态下有效，读取范围为 F·4 字节以内 |

控制语义：

- START 要求 STATUS 为 READY，即已写入合法 FRAMES；非 READY 或 ERROR 时写 START 被忽略。
- RESET 立即中止计算（结果丢弃），清空两声道滤波状态、输入/输出缓冲区、FRAMES 与 ERROR，回到 IDLE。系数、音量、限幅与 bypass 保持不变。
- ERROR 由 FRAMES 或 LIMIT 越界置位（两者分别记录）。对应寄存器的合法写入清除该项，RESET 清除全部。
- 计算中（BUSY）只接受 RESET。写系数、音量、限幅、FRAMES、CONTROL 的 START/BYPASS、DATA_IN，以及读 DATA_OUT，均返回地址错误；读 STATUS、FRAMES、VOLUME 等配置寄存器不受限制。
- 未 DONE 时读 DATA_OUT 返回地址错误。DONE 状态下写 DATA_IN 不影响已完成的输出，写 FRAMES 会清除 DONE。
- 非法地址、长度不为 4 的寄存器访问、越界或奇数偏移/长度的缓冲区访问返回 `TLM_ADDRESS_ERROR_RESPONSE`；带字节使能、空指针、零长度返回 `TLM_GENERIC_ERROR_RESPONSE`。
- 每次访问在返回的 delay 上累加 `access_latency`。

## 时序

每帧耗时 `latency = cycles_per_frame / clock_frequency`，json 中为 10 拍 / 100 MHz = 100 ns。F 帧的处理时间为 F × latency，完成时刻为启动时刻加上该值。计算线程以 `wait(F × latency, reset_event)` 计时，因此 RESET 可以在计算中途打断。

## 构建与测试

依赖 C++17 和 SystemC 2.3.4。`include/utils/` 内含 nlohmann/json 与 fmt 头文件。SystemC 不在默认路径时设置 `SYSTEMC_HOME`。

```bash
cd test
cmake -S . -B build
cmake --build build
cd build && ./audio_eq_fc_tb          # 或在 build 目录执行 ctest
```

测试台默认读取 `../fixtures/audio_eq_vectors.txt`（相对 build 目录），可在第二个参数中指定其他向量文件。

`test/fixtures/` 中的 `gen_audio_eq_vectors.py` 是独立的 Python 整数参考实现，输出 `audio_eq_vectors.txt`，其中包括 RBJ 双二阶设计、逐位参考输出，以及由 numpy 解析频响得到的正弦幅度理论值。重新生成向量：

```bash
cd test/fixtures && python3 -I gen_audio_eq_vectors.py
```

测试台覆盖以下内容：

- 模型信息接口（name、version、latency、power、area、eq_sections）与寄存器读写。
- 状态机：IDLE、READY、BUSY、DONE、ERROR，以及 RESET 清除 ERROR。
- 手算小例：round-half-up 舍入、一阶 IIR 冲激响应、音量 0.5 的舍入。
- 功能向量（9 组，逐位比对）：冲激响应、随机多段 EQ（两块连续处理，验证状态跨 START 保持）、饱和、音量极值、限幅、bypass 透传、正弦幅频响应、满缓冲（1024 帧）、声道独立。
- 正弦幅度：最后 480 帧做单频 DFT，与 numpy 理论幅频响应比对，容差为 0.5% 加 1 LSB。
- 时序：每个块耗时与 F × latency 比较，允许误差 16 ns（1 ns 轮询步长加访问延迟）。
- 异常处理：FRAMES 与 LIMIT 越界、缓冲区越界与奇数访问、未 DONE 读输出、非法地址与长度、字节使能、空指针、零长度。
- 忙时访问：计算中的写操作与读输出均被拒绝，且不影响结果。
- 计算中复位：中止计算，之后重新运行向量逐位一致。

全部通过时测试台返回 0。结果见 `doc/audio_eq_fc芯粒自测试报告.docx`。
