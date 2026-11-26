# dsp_mac16_fc

DSP-MAC16-FC 定点乘累加芯粒的 SystemC-TLM 模型，分类为 **处理类 → 数字信号处理器 DSP**。模型以 16 位有符号数为输入，结果为 40 位二补码累加值。时延、功耗和面积取值及依据见 `json/dsp_mac16_fc.json`。

## 分类与参数

| 项 | 取值 |
| --- | --- |
| 操作数 | 16 位二补码，`a × b` 为 32 位乘积 |
| 累加结果 | 40 位，按模 2^40 截断，无饱和 |
| 操作码 | 0 CLR 清零，1 MUL 乘法，2 MAC 乘加，3 MSUB 乘减 |
| 时序 | 命令接受后第 5 个周期结果有效，即 125 ns（周期 25 ns） |
| 时延 / 功耗 / 面积 | 125 ns / 5.0 mW / 3.1684 mm²（功耗为估算值，见 json） |

## 接口

一个 TLM-2.0 target socket（32 位总线，阻塞传输）。主机按“提交、等待、读取”顺序访问：

| 访问 | 长度 | 说明 |
| --- | --- | --- |
| `WRITE 0x00` | 24 字节 | 提交一拍输入，每次有效提交推进一个 `cycle_period_ns`，并在返回的时间上累加 |
| `READ 0x20` | 12 字节 | 读取上一拍边沿前锁存的握手与结果，不推进模型；采样前读取返回通用错误 |

输入字节：0 `reset_n`，1 `in_valid`，2 `out_ready`，3 `opcode`，4–5 `a`，6–7 `b`，8–16 窗口像素（本模型不使用），17–23 保留写 0。
输出字节：0 `in_ready`，1 `out_valid`，2–3 保留读 0，4–11 `result`（小端 64 位）。

## 构建与测试

依赖 C++17、CMake 与 SystemC 2.3.4。

```bash
cmake -S test -B test/build
cmake --build test/build -j8
cd test/build && ./dsp_mac16_fc_tb           # 或 ctest --test-dir . --output-on-failure
```

测试台默认读取 `../json/dsp_mac16_fc.json` 与 `test/fixtures/vectors.txt`，也可以传入 json 路径。全部检查通过返回 0，否则返回 1。

## 覆盖范围

- 信息接口：name、version、category、周期、latency（与 `pipeline_cycles × 周期` 一致）、power、area。
- TLM 协议：采样前读取、未知地址、命令错误、长度错误、非法 `reset_n` 取值，拒绝事务不消耗时间。
- 逐周期比对 18000 拍：`in_ready`、`out_valid`、结果与 `test/fixtures/reference.py` 生成的独立参考逐拍一致，覆盖复位、输出阻塞、满幅值与 40 位环绕，并在第 128 拍检查保留字段拒绝。
- 计数与时序：接收 2430 次、完成 2427 次，仿真时间等于周期数乘以周期。

回归结果与测试报告见 `doc/dsp_mac16_fc芯粒自测试报告.docx`。
