#!/usr/bin/env python3
"""cgra_4x4_fc 参考向量生成器。

包含两部分：
  1. 三个内核（向量加、4 抽头 FIR、点积累加），期望值由 numpy 闭式公式给出
     （np.convolve、逐元素加、np.cumsum），并与逐拍参考模型的输出逐字比对；
  2. 随机配置用例，期望值由下方的逐拍参考模型（纯 Python 整数，显式回绕）给出。

逐拍参考模型与 C++ 实现独立编写，语义见 README.md 与 npu/cgra 头文件注释。

用法: python3 gen_cgra_vectors.py [输出文件]   （默认写到本脚本同目录 cgra_4x4_fc_vectors.txt）

文件格式（# 为注释）:
  CASE <name> <N>            运行拍数 N
  CFG <16 个 32 位字>          PE 配置字，下标 = 行 × 4 + 列（十六进制）
  CONST <16 个 32 位字>        PE 常数，下标同上
  IN <8·N 个 32 位字>          输入流：字 t·8 + r 为西侧第 r 行在第 t 拍的输入，字 t·8 + 4 + c 为北侧第 c 列
  OUT <4·N 个 32 位字>         期望输出：字 t·4 + r 为第 t 拍东侧边缘第 r 行的输出
  KREF <row> <N 个 32 位字>    仅内核用例：numpy 闭式期望在东侧第 row 行上的序列（与 OUT 对应行一致）
"""
import os
import sys

import numpy as np

SEED = 20261126
N_RANDOM = 24

OPS = dict(NOP=0, ADD=1, SUB=2, MUL=3, AND=4, OR=5, XOR=6, SHL=7, SHR=8, MIN=9, MAX=10, PASS=11, MAC=12)
SRC = dict(N=0, S=1, E=2, W=3, CONST=4, ACC=5)


def enc(op, sa, sb):
    return OPS[op] | (SRC[sa] << 4) | (SRC[sb] << 7)


def w32(x):
    return ((x + 2 ** 31) % 2 ** 32) - 2 ** 31


def u32(x):
    return x % 2 ** 32


def model(cfg, const, n, inw):
    """逐拍参考模型。所有 PE 同步：每拍用上一拍的邻居输出计算，结果在本拍末寄存。"""
    out = [[0] * 4 for _ in range(4)]
    acc = [[0] * 4 for _ in range(4)]
    res_words = []
    for t in range(n):
        nout = [[0] * 4 for _ in range(4)]
        nacc = [[acc[r][c] for c in range(4)] for r in range(4)]

        def src(code, r, c):
            if code == 0:                       # N：北邻居上一拍输出；第 0 行取北侧输入流
                return inw[t * 8 + 4 + c] if r == 0 else out[r - 1][c]
            if code == 1:                       # S：南邻居上一拍输出；第 3 行读 0
                return 0 if r == 3 else out[r + 1][c]
            if code == 2:                       # E：东邻居上一拍输出；第 3 列读 0
                return 0 if c == 3 else out[r][c + 1]
            if code == 3:                       # W：西邻居上一拍输出；第 0 列取西侧输入流
                return inw[t * 8 + r] if c == 0 else out[r][c - 1]
            if code == 4:                       # CONST：本 PE 常数
                return const[r * 4 + c]
            if code == 5:                       # ACC：本 PE 累加器（上一拍末值）
                return acc[r][c]
            raise ValueError("非法源编码")

        for r in range(4):
            for c in range(4):
                w = cfg[r * 4 + c]
                op, sa, sb = w & 0xF, (w >> 4) & 7, (w >> 7) & 7
                A = w32(src(sa, r, c))
                B = w32(src(sb, r, c))
                if op == 0:
                    res = 0
                elif op == 1:
                    res = A + B
                elif op == 2:
                    res = A - B
                elif op == 3:
                    res = A * B
                elif op == 4:
                    res = A & B
                elif op == 5:
                    res = A | B
                elif op == 6:
                    res = A ^ B
                elif op == 7:
                    res = A << (B & 31)
                elif op == 8:
                    res = A >> (B & 31)
                elif op == 9:
                    res = min(A, B)
                elif op == 10:
                    res = max(A, B)
                elif op == 11:
                    res = A
                elif op == 12:
                    nacc[r][c] = w32(acc[r][c] + A * B)
                    res = nacc[r][c]
                else:
                    raise ValueError("非法 opcode")
                nout[r][c] = w32(res)
        out, acc = nout, nacc
        for r in range(4):
            res_words.append(u32(out[r][3]))
    return res_words


def kernel_cases(rng):
    cases = []
    # 1. 向量加：PE(0,0)=ADD(N,W)，PE(0,1..3)=PASS(W)，东侧第 0 行 = x[t-3] + y[t-3]
    n = 16
    x = rng.integers(-1000, 1001, size=n).astype(np.int32)
    y = rng.integers(-1000, 1001, size=n).astype(np.int32)
    exp = np.concatenate([np.zeros(3, np.int32), (x + y).astype(np.int32)])[:n]
    inw = [0] * (n * 8)
    for t in range(n):
        inw[t * 8 + 0] = int(y[t])
        inw[t * 8 + 4] = int(x[t])
    cfg = [0] * 16
    cfg[0] = enc("ADD", "N", "W")
    cfg[1] = cfg[2] = cfg[3] = enc("PASS", "W", "N")
    cases.append(("kernel_vadd", n, cfg, [0] * 16, inw, exp, "row0"))
    # 2. 4 抽头 FIR：y[n] = Σ h[k] x[n-k]，转置型结构；东侧第 2 行第 t 拍 = conv[t-5]
    n = 24
    h = np.array([3, -1, 2, 5], dtype=np.int32)
    xs = np.zeros(n, dtype=np.int32)
    xs[:16] = rng.integers(-100, 101, size=16).astype(np.int32)
    conv = np.convolve(xs[:16].astype(np.int64), h.astype(np.int64))           # 长度 19
    exp = np.concatenate([np.zeros(5, np.int64), conv])[:n].astype(np.int32)
    inw = [0] * (n * 8)
    for t in range(n):
        for c in range(4):
            inw[t * 8 + 4 + c] = int(xs[t])
    cfg = [0] * 16
    for k in range(4):
        cfg[k] = enc("MUL", "N", "CONST")
        cfg[4 + k] = enc("ADD", "N", "E")
    cfg[8] = enc("PASS", "N", "N")
    cfg[9] = cfg[10] = cfg[11] = enc("PASS", "W", "N")
    const = [0] * 16
    for k in range(4):
        const[k] = int(h[k])
    cases.append(("kernel_fir4", n, cfg, const, inw, exp, "row2"))
    # 3. 点积累加：PE(0,0)=MAC(N,W)，PE(0,1..3)=PASS(W)，东侧第 0 行 = S[t-3]，S 为 Σ a·b 的部分和
    n = 16
    a = rng.integers(-1000, 1001, size=n).astype(np.int32)
    b = rng.integers(-1000, 1001, size=n).astype(np.int32)
    prod = (a.astype(np.int64) * b.astype(np.int64))
    cs = np.cumsum(prod)
    cs = ((cs + 2 ** 31) % 2 ** 32 - 2 ** 31).astype(np.int64)
    exp = np.concatenate([np.zeros(3, np.int64), cs])[:n].astype(np.int32)
    inw = [0] * (n * 8)
    for t in range(n):
        inw[t * 8 + 4] = int(a[t])
        inw[t * 8 + 0] = int(b[t])
    cfg = [0] * 16
    cfg[0] = enc("MAC", "N", "W")
    cfg[1] = cfg[2] = cfg[3] = enc("PASS", "W", "N")
    cases.append(("kernel_dot_mac", n, cfg, [0] * 16, inw, exp, "row0"))
    return cases


def random_cases(rng):
    cases = []
    for i in range(N_RANDOM):
        n = int(rng.integers(1, 65)) if i >= 2 else (64 if i == 0 else 1)
        cfg = []
        for _ in range(16):
            op = int(rng.integers(0, 13))
            sa, sb = (int(v) for v in rng.integers(0, 6, size=2))
            cfg.append(op | (sa << 4) | (sb << 7))
        full = (i % 3 == 2)                      # 部分用例使用全 32 位随机数，覆盖回绕
        lo, hi = (-2 ** 31, 2 ** 31) if full else (-1000, 1001)
        const = [int(v) for v in rng.integers(lo, hi, size=16)]
        inw = [int(v) for v in rng.integers(lo, hi, size=n * 8)]
        exp = model(cfg, [w32(v) for v in const], n, [w32(v) for v in inw])
        cases.append((f"rand_{i:02d}", n, cfg, const, inw, exp, "all"))
    return cases


def words_hex(ws):
    return " ".join(f"{int(w) & 0xFFFFFFFF:08x}" for w in ws)


def write_file(path, cases, krefs):
    with open(path, "w", encoding="utf-8") as f:
        f.write("# cgra_4x4_fc 参考向量（gen_cgra_vectors.py 生成），勿手工修改\n")
        for name, n, cfg, const, inw, exp, _ in cases:
            f.write(f"CASE {name} {n}\n")
            f.write("CFG " + words_hex(cfg) + "\n")
            f.write("CONST " + words_hex(const) + "\n")
            f.write("IN " + words_hex(w32(v) for v in inw) + "\n")
            f.write("OUT " + words_hex(exp) + "\n")
            if name in krefs:
                row, seq = krefs[name]
                f.write(f"KREF {row} " + words_hex(seq) + "\n")


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                             "cgra_4x4_fc_vectors.txt")
    rng = np.random.default_rng(SEED)
    kernels = kernel_cases(rng)
    # 交叉校验：三个内核的 numpy 闭式期望与逐拍模型必须逐字一致
    krefs = {}
    for name, n, cfg, const, inw, exp, row in kernels:
        ref = model(cfg, const, n, [w32(v) for v in inw])
        r = 0 if row == "row0" else 2
        got = [ref[t * 4 + r] for t in range(n)]
        exp_u = [int(v) & 0xFFFFFFFF for v in exp]
        assert got == exp_u, f"{name}: 逐拍模型与 numpy 闭式不一致"
        krefs[name] = (r, exp_u)
        print(f"{name}: 逐拍模型与 numpy 闭式一致（{n} 拍）")
    # 内核的完整输出（4 行）按逐拍模型生成，供测试台检查全部 4 行
    kernels_full = []
    for name, n, cfg, const, inw, exp, row in kernels:
        full = model(cfg, const, n, [w32(v) for v in inw])
        kernels_full.append((name, n, cfg, const, inw, full, row))
    cases = kernels_full + random_cases(rng)
    write_file(out, cases, krefs)
    print(f"写入 {len(cases)} 个用例到 {out}")


if __name__ == "__main__":
    main()
