# DSP 定点乘累加模型

该模型以 16 位有符号数为输入，结果保留为 40 位补码。操作码 0、1、2、3 分别对应累加器清零、乘法、乘加和乘减。一次只接受一条在途命令，接收命令后第 5 个后续边沿置结果有效，结果遇到背压时保持。像素字段不参与计算。 XL 封装提供 `tlm_utils::simple_target_socket`，采用 TLM-2.0 阻塞传输。`json/dsp_mac16_fc.json` 中的图标尺寸和接口位置使用相对坐标。时延、面积及功耗以 json 为准，依据见各字段的 source。

## TLM 访问

`WRITE 0x00` 提交一拍输入，长度为 24 字节。每次有效提交使内核推进一拍，并在返回的时间标注中累加 `cycle_period_ns`，默认 25 ns。发起端负责推进仿真时间。随后的 `READ 0x20` 返回该拍上升沿前锁存的握手与结果，长度为 12 字节，读取不推进模型。第一次提交前读取样本将得到错误响应。多字节字段使用小端序。

| 请求字节 | 字段 |
| --- | --- |
| 0、1、2 | `reset_n`、`in_valid`、`out_ready`，各取 0 或 1 |
| 3 | `opcode`，取 0 至 3 |
| 4–5、6–7 | 两个 16 位操作数 |
| 8–16 | 按行排列的 9 个窗口像素 |
| 17–23 | 保留，写 0 |

| 响应字节 | 字段 |
| --- | --- |
| 0、1 | `in_ready`、`out_valid` |
| 2–3 | 保留，读为 0 |
| 4–11 | 结果，`out_valid` 为 1 时有效 |

复位为低电平有效并在仿真边沿采样。使用方应按提交、等待、读取的顺序推进。周期参数定义仿真步长；时延、面积及功耗以 json 为准。

## 构建与回归

使用 C++17、CMake 和 SystemC，从本模型目录执行以下命令。

```sh
cmake -S test -B /tmp/xl_dsp_mac16_fc
cmake --build /tmp/xl_dsp_mac16_fc
(cd /tmp/xl_dsp_mac16_fc && ctest -V)
```

回归通过实际 `target_socket` 传输输入并读取结果。归档回归覆盖 18000 个时钟周期，期望接收 2430 个输入并完成 2427 个输出。 通过后输出 `SYSTEMC_PASS` 和 `TLM_TRANSACTION_VALIDATION_PASS`。用例与独立参考结果保存在 `test/fixtures/`，其中 `reference.py` 供离线追溯。构建和运行测试无需 Python。

核心实现沿用归档文件，来源见 `provenance.json`，历史接口语义见 `ARCHIVED_CONTRACT.md`。
