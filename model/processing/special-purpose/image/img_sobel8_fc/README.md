# img_sobel8_fc

IMG-SOBEL8-FC 图像边缘处理芯粒的 SystemC-TLM 模型，分类为 **处理类 → 专用处理器**。输入 3×3 灰度窗口，输出饱和的 L1 边缘强度。时延、功耗和面积取值及依据见 `json/img_sobel8_fc.json`。

## 分类与参数

| 项 | 取值 |
| --- | --- |
| 输入 | 3×3 窗口，8 位灰度像素 p0–p8（按行排列，左上为 p0） |
| 计算 | `Gx = -p0+p2-2p3+2p5-p6+p8`，`Gy = p0+2p1+p2-p6-2p7-p8`，输出 `min(255, abs(Gx)+abs(Gy))`；中心像素 p4 不参与梯度 |
| 结果 | 8 位，单级弹性结果寄存器 |
| 时序 | 窗口接受后下一拍结果有效，持续 ready 时每周期一个窗口 |
| 时延 / 功耗 / 面积 | 25 ns / 3.0 mW / 3.1684 mm²（功耗为估算值，见 json） |

## 接口

一个 TLM-2.0 target socket（32 位总线，阻塞传输）：

| 访问 | 长度 | 说明 |
| --- | --- | --- |
| `WRITE 0x00` | 24 字节 | 提交一个窗口，每次有效提交推进一个 `cycle_period_ns`，并在返回的时间上累加 |
| `READ 0x20` | 12 字节 | 读取上一拍边沿前锁存的握手与结果，不推进模型；采样前读取返回通用错误 |

输入字节：0 `reset_n`，1 `in_valid`，2 `out_ready`，3 `opcode`（取 0–3），4–7 保留，8–16 像素 p0–p8，17–23 保留写 0。
输出字节：0 `in_ready`，1 `out_valid`，2–3 保留读 0，4–11 `result`（小端 64 位，低 8 位为强度）。

## 构建与测试

依赖 C++17、CMake 与 SystemC 2.3.4。

```bash
cmake -S test -B test/build
cmake --build test/build -j8
cd test/build && ./img_sobel8_fc_tb          # 或 ctest --test-dir . --output-on-failure
```

测试台默认读取 `../json/img_sobel8_fc.json` 与 `test/fixtures/vectors.txt`，也可以传入 json 路径。全部检查通过返回 0，否则返回 1。

## 覆盖范围

- 信息接口：name、version、category、周期、latency（与 `pipeline_cycles × 周期` 一致）、power、area。
- TLM 协议：采样前读取、未知地址、命令错误、长度错误、非法 `reset_n` 取值，拒绝事务不消耗时间。
- 逐周期比对 2200 拍：`in_ready`、`out_valid`、结果与 `test/fixtures/reference.py` 生成的独立参考逐拍一致，覆盖复位、常量窗口、阶跃与棋盘边缘、饱和及随机窗口。
- 计数与时序：接收 1356 次、完成 1353 次，仿真时间等于周期数乘以周期。

回归结果与测试报告见 `doc/img_sobel8_fc芯粒自测试报告.docx`。
