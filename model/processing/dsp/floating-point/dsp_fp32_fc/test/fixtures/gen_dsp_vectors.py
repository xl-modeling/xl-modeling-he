#!/usr/bin/env python3
"""生成 dsp_fp32_fc 测试向量：numpy float32 参考实现 + 逐点误差界。

用法: python3 -I gen_dsp_vectors.py [输出文件]   （默认输出到本脚本同目录的 dsp_fp32_vectors.txt）
只依赖 numpy（1.26 可用）。

文件格式（空白分隔的记号流）：
  case <name> <op> <src> <coef> <dst> <n> <taps> <scalar_hex>
  in   <count> <hex words...>     源数据（字，按 SRC 起始写入）
  co   <count> <hex words...>     系数数据（按 COEF 起始写入；FFT 为旋转因子表）
  out  <count> <hex words...>     期望输出（DOT 为 1 个字；其余按 DST 起始）
  bnd  <count> <decimal...>       每个输出字的容差（归一化误差 = |误差| / 容差 须 <= 1）
  rtb  <count> <decimal...>       仅 fft 用例：FFT -> IFFT 往返结果与原输入比较的容差

容差依据（u = 2^-24 为 float32 单位舍入误差）：
  FIR/DOT：n 项顺序累加的误差界 gamma_n · sum|项|，取 gamma_n ≈ (n+1)·u，并乘 2 作余量；
           参考实现与模型累加顺序相同，理论上可逐位相等，容差只用于接受其他合理的累加顺序。
  VADD/VMUL/SCALE：单次舍入，误差 <= u·|精确值|，取 2u·|精确值|。
  FFT/IFFT：log2(N) 级蝶形的 2-范数误差界 c·k·u·||X||_2，取 c = 8，逐点使用该范数界。
  FFT->IFFT 往返：两次变换的误差界之和，取 16·k·u·||x||_2。
"""
import sys
from pathlib import Path

import numpy as np

U = 2.0 ** -24          # float32 单位舍入误差
MIN_NORMAL = 2.0 ** -126
SEED = 20261126
MEM_WORDS = 16384


def hexw(arr):
    return [format(int(v), "08x") for v in np.asarray(arr, dtype=np.float32).view(np.uint32)]


def decw(arr):
    return ["%.9e" % float(v) for v in arr]


def twiddle(n):
    """前向旋转因子表 W^t = exp(-2πi t/N)，t = 0..N/2-1，re/im 交织，float32。"""
    t = np.arange(n // 2)
    ang = -2.0 * np.pi * t / n
    tw = np.empty(n, dtype=np.float32)
    tw[0::2] = np.cos(ang)
    tw[1::2] = np.sin(ang)
    return tw


def bitrev(n):
    k = n.bit_length() - 1
    return np.array([int(format(i, "0%db" % k)[::-1], 2) for i in range(n)])


def ref_fft(words, tw, n, inverse):
    """float32 迭代基 2 DIT（与模型同一蝶形顺序）。逆变换取共轭旋转因子，输出乘 1/N。"""
    a = np.empty(n, dtype=np.complex64)
    a.real = words[0::2]
    a.imag = words[1::2]
    w_all = np.empty(n // 2, dtype=np.complex64)
    w_all.real = tw[0::2]
    w_all.imag = tw[1::2]
    if inverse:
        w_all = np.conj(w_all)
    a = a[bitrev(n)]
    m = 2
    while m <= n:
        half, step = m // 2, n // m
        w = w_all[np.arange(half) * step]
        a = a.reshape(-1, m)
        t = w[None, :] * a[:, half:]
        u = a[:, :half]
        a = np.concatenate([u + t, u - t], axis=1).reshape(-1)
        m *= 2
    if inverse:
        a = a * np.float32(1.0 / n)
    out = np.empty(2 * n, dtype=np.float32)
    out[0::2] = a.real
    out[1::2] = a.imag
    return out


def check_fft_against_numpy(words_in, out, n, inverse):
    """用 float64 numpy.fft 校验参考实现本身，超出 8·k·u·||X|| 即报错。"""
    x = words_in[0::2].astype(np.float64) + 1j * words_in[1::2].astype(np.float64)
    ideal = np.fft.ifft(x) if inverse else np.fft.fft(x)
    got = out[0::2].astype(np.float64) + 1j * out[1::2].astype(np.float64)
    k = n.bit_length() - 1
    tol = 8.0 * k * U * np.linalg.norm(ideal)
    err = np.max(np.abs(got - ideal))
    if not err <= tol:
        raise SystemExit("参考 FFT 与 numpy 不一致: err=%g tol=%g" % (err, tol))
    return err, tol


def ref_fir(x, h, n):
    y = np.zeros(n, dtype=np.float32)
    s = np.zeros(n, dtype=np.float64)
    for k in range(h.size):
        y[k:] += h[k] * x[: n - k]
        s[k:] += np.abs(h[k].astype(np.float64) * x[: n - k].astype(np.float64))
    return y, 2.0 * (h.size + 1) * U * s + MIN_NORMAL


def ref_dot(x, y):
    acc = np.float32(0.0)
    for i in range(x.size):
        acc = np.float32(acc + x[i] * y[i])
    s = float(np.sum(np.abs(x.astype(np.float64) * y.astype(np.float64))))
    return np.array([acc], dtype=np.float32), np.array([2.0 * (x.size + 1) * U * s + MIN_NORMAL])


def ref_elementwise(kind, a, b=None, scalar=None):
    if kind == "vadd":
        out = (a + b).astype(np.float32)
        exact = a.astype(np.float64) + b.astype(np.float64)
    elif kind == "vmul":
        out = (a * b).astype(np.float32)
        exact = a.astype(np.float64) * b.astype(np.float64)
    else:
        s = np.float32(scalar)
        out = (a * s).astype(np.float32)
        exact = a.astype(np.float64) * float(s)
    return out, 2.0 * U * np.abs(exact) + MIN_NORMAL


def main():
    out_path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent / "dsp_fp32_vectors.txt"
    rng = np.random.default_rng(SEED)
    lines = []

    def emit(name, op, src, coef, dst, n, taps, scalar_bits, inp, co, out, bnd, rtb=None):
        lines.append("case %s %d %d %d %d %d %d %08x" % (name, op, src, coef, dst, n, taps, scalar_bits))
        lines.append("in %d %s" % (len(inp), " ".join(inp)))
        lines.append("co %d %s" % (len(co), " ".join(co)))
        lines.append("out %d %s" % (len(out), " ".join(out)))
        lines.append("bnd %d %s" % (len(bnd), " ".join(decw(bnd))))
        if rtb is not None:
            lines.append("rtb %d %s" % (len(rtb), " ".join(decw(rtb))))

    # 1. FIR：N = 256，taps = 64
    n, taps = 256, 64
    x = rng.uniform(-1.0, 1.0, n).astype(np.float32)
    h = rng.uniform(-0.5, 0.5, taps).astype(np.float32)
    y, b = ref_fir(x, h, n)
    emit("fir", 1, 0, 512, 1024, n, taps, 0, hexw(x), hexw(h), hexw(y), b)

    # 2. DOT：N = 512
    n = 512
    x = rng.uniform(-1.0, 1.0, n).astype(np.float32)
    y2 = rng.uniform(-1.0, 1.0, n).astype(np.float32)
    r, b = ref_dot(x, y2)
    emit("dot", 2, 2048, 2560, 0, n, 0, 0, hexw(x), hexw(y2), hexw(r), b)

    # 3-4. VADD / VMUL：N = 300
    n = 300
    x = rng.uniform(-2.0, 2.0, n).astype(np.float32)
    y3 = rng.uniform(-2.0, 2.0, n).astype(np.float32)
    z, b = ref_elementwise("vadd", x, y3)
    emit("vadd", 3, 3072, 3584, 4096, n, 0, 0, hexw(x), hexw(y3), hexw(z), b)
    z, b = ref_elementwise("vmul", x, y3)
    emit("vmul", 4, 4608, 5120, 5632, n, 0, 0, hexw(x), hexw(y3), hexw(z), b)

    # 5. SCALE：N = 300，标量 0.37
    scalar = np.float32(0.37)
    z, b = ref_elementwise("scale", x, scalar=scalar)
    scalar_bits = int(scalar.view(np.uint32))
    emit("scale", 5, 6144, 0, 6656, n, 0, scalar_bits, hexw(x), [], hexw(z), b)

    # 6. FFT：N = 1024
    n = 1024
    tw = twiddle(n)
    xc = rng.uniform(-1.0, 1.0, 2 * n).astype(np.float32)
    X = ref_fft(xc, tw, n, inverse=False)
    check_fft_against_numpy(xc, X, n, inverse=False)
    k = n.bit_length() - 1
    tol = 8.0 * k * U * np.linalg.norm(X.astype(np.float64))
    bnd = np.full(2 * n, tol)
    rtb = np.full(2 * n, 16.0 * k * U * np.linalg.norm(xc.astype(np.float64)))
    emit("fft", 6, 8192, 10240, 12288, n, 0, 0, hexw(xc), hexw(tw), hexw(X), bnd, rtb)

    # 7. IFFT：N = 1024，输入为随机频谱
    Y = rng.uniform(-1.0, 1.0, 2 * n).astype(np.float32)
    Z = ref_fft(Y, tw, n, inverse=True)
    check_fft_against_numpy(Y, Z, n, inverse=True)
    tol = 8.0 * k * U * np.linalg.norm(Z.astype(np.float64))
    emit("ifft", 7, 8192, 10240, 12288, n, 0, 0, hexw(Y), hexw(tw), hexw(Z), np.full(2 * n, tol))

    assert max(8192 + 2 * 1024, 12288 + 2 * 1024, 10240 + 1024) <= MEM_WORDS
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("wrote %s (%d cases)" % (out_path, sum(1 for s in lines if s.startswith("case "))))


if __name__ == "__main__":
    main()
