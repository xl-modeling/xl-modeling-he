# cgra_4x4_fc

4×4 粗粒度可重构阵列（CGRA）的 SystemC-TLM 功能模型，分类为处理类 → 可重构计算器 FPGA。属于虚拟芯粒，latency、power、area 为 `json/cgra_4x4_fc.json` 中的给定估算值，依据见 json 中各字段的 `source`。

## 功能

16 个 PE 组成 4×4 阵列，每个 PE 由一个 32 位配置字决定操作码（NOP、ADD、SUB、MUL、AND、OR、XOR、SHL、SHR、MIN、MAX、PASS、MAC）和两个操作数来源（N、S、E、W 邻居上一拍的输出，西侧或北侧输入流，本 PE 常数 CONST，本 PE 累加器 ACC）。阵列同步工作：每拍所有 PE 用上一拍的邻居输出计算并寄存输出；输入流从阵列西侧与北侧进入，结果从东侧第 0~3 行采集。32 位整数按补码回绕，SHL/SHR 取 B 的低 5 位作为移位数，SHR 为算术右移。

## 接口

一个 `tlm_utils::simple_target_socket`（`target_socket`），采用 TLM-2.0 阻塞传输。主机按“写配置字与常数 → 写运行拍数 → 写输入流 → START → 查询 STATUS → 读输出”的顺序访问。

| 偏移 | 名称 | 访问 | 说明 |
| --- | --- | --- | --- |
| `0x0000` | CONTROL | 写 32 位 | bit0 START 启动运行，bit1 RESET 清空配置、缓冲区与状态 |
| `0x0004` | STATUS | 读 32 位 | 1 IDLE，2 READY，4 BUSY，8 DONE，16 ERROR |
| `0x0008` | RUN_CYCLES | 读写 32 位 | 运行拍数 N，1 ~ 64 |
| `0x000C` | CYCLES | 读 32 位 | 最近一次启动的总拍数 N + 4 |
| `0x0100` + 4·pe | CFG | 读写 32 位 | PE 配置字，pe = 0..15 |
| `0x0140` + 4·pe | CONST | 读写 32 位 | PE 常数寄存器，pe = 0..15 |
| `0x1000` | IN | 读写 | 输入流缓冲区，2 KB，字 `t·8+r` 为西侧第 r 行，字 `t·8+4+c` 为北侧第 c 列 |
| `0x2000` | OUT | 读 | 输出缓冲区，1 KB，仅 DONE 时可读，字 `t·4+r` 为东侧第 r 行，有效长度 16·N 字节 |

配置字编码：bits[3:0] 操作码，bits[6:4] 来源 A，bits[9:7] 来源 B，bits[31:10] 必须为 0。来源编码 0 N、1 S、2 E、3 W、4 CONST、5 ACC。阵列边界上 N（第 0 行）与 W（第 0 列）取输入流，S（第 3 行）与 E（第 3 列）读为 0。MAC 更新 ACC 并输出新值，ACC 在每次 START 时清零。

非法配置字或 RUN_CYCLES 越界时返回地址错误并置 ERROR，ERROR 直到 RESET 才清除。运行中拒绝配置、RUN、输入写入与 START。每次访问在返回的 delay 上累加 `access_latency`。

时序：运行 N 拍耗时 (N + 4) × 2 ns（4 拍为每次启动的配置开销，2 ns 为 500 MHz 时钟周期）。

## 构建与测试

依赖 C++17 和 SystemC 2.3.4。`include/utils/` 内含 nlohmann/json 与 fmt 头文件。SystemC 不在默认路径时设置 `SYSTEMC_HOME`。

```bash
cd test
cmake -S . -B build
cmake --build build
cd build && ./cgra_4x4_fc_tb          # 或在 build 目录执行 ctest
```

参考向量由 `test/fixtures/gen_cgra_vectors.py` 生成：三个内核的 numpy 闭式期望（逐元素加、`np.convolve`、`np.cumsum`）与 Python 逐拍参考模型交叉校验，随机配置的期望值由逐拍参考模型给出。

```bash
cd test/fixtures && python3 gen_cgra_vectors.py     # 重新生成 cgra_4x4_fc_vectors.txt
```

测试台覆盖信息接口、状态流程、手算小例子、三类内核、24 组随机配置、运行时序、非法配置与参数、缓冲区越界、忙时访问与运行中 RESET。全部通过时返回 0。结果见 `doc/cgra_4x4_fc芯粒自测试报告.docx`。
