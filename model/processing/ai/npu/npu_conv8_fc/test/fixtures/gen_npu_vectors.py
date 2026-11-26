#!/usr/bin/env python3
"""npu_conv8_fc 参考向量生成器。

用 numpy 独立实现 INT8 卷积 + 重量化 + ReLU + 2×2 最大池化（不调用被测 C++ 代码），
生成定向边界用例与随机用例，写入 npu_conv8_fc_vectors.txt。

用法: python3 gen_npu_vectors.py [输出文件]   （默认写到本脚本同目录）

文件格式（每个用例 4 行，以 # 开头为注释）:
  CASE <name> H W CIN COUT K S P FLAGS MULT SHIFT ZP_OUT OFM_H OFM_W CYCLES
  IFM  <hex>   HWC 布局，有符号 INT8 的十六进制字节
  WGT  <hex>   [co][ky][kx][ci] 布局
  BIAS <int> ... 每个输出通道一个 int32（十进制）
  OFM  <hex>   HWC 布局，池化后输出
FLAGS: bit0 ReLU，bit1 2×2 最大池化。CYCLES = ceil(MAC / 256) + 64，MAC 为池化前卷积 MAC 数。
"""
import os
import sys

import numpy as np

SEED = 20261126
PE_MACS = 256        # 16×16 MAC 阵列
OVERHEAD = 64        # 固定开销拍数
N_RANDOM = 16


def out_size(n, k, s, p):
    return (n + 2 * p - k) // s + 1


def conv_ref(ifm, wgt, bias, mult, shift, zp_out, relu, pool, s, p):
    """ifm: (H,W,CIN) int8；wgt: (COUT,K,K,CIN) int8；bias: (COUT,) int32。返回 (OH2,OW2,COUT) int8。"""
    h, w, cin = ifm.shape
    cout, k, _, _ = wgt.shape
    oh, ow = out_size(h, k, s, p), out_size(w, k, s, p)
    xp = np.zeros((h + 2 * p, w + 2 * p, cin), dtype=np.int64)
    xp[p:p + h, p:p + w, :] = ifm.astype(np.int64)          # padding 值为 0
    acc = np.zeros((oh, ow, cout), dtype=np.int64)
    for ky in range(k):
        for kx in range(k):
            patch = xp[ky:ky + s * (oh - 1) + 1:s, kx:kx + s * (ow - 1) + 1:s, :]
            acc += np.einsum('hwc,oc->hwo', patch, wgt[:, ky, kx, :].astype(np.int64))
    acc += bias.astype(np.int64)[None, None, :]
    assert acc.min() >= -2 ** 31 and acc.max() < 2 ** 31, "用例会导致 int32 回绕，参数需调整"
    prod = acc * np.int64(mult)
    if shift > 0:
        r = (prod + (np.int64(1) << (shift - 1))) >> shift   # 算术右移，round-half-up
    else:
        r = prod
    v = np.clip(r + zp_out, -128, 127)
    if relu:
        v = np.maximum(v, 0)
    if pool:
        oh2, ow2 = oh // 2, ow // 2
        v = v[:2 * oh2, :2 * ow2, :].reshape(oh2, 2, ow2, 2, cout).max(axis=(1, 3))
    return v.astype(np.int8)


def cycles_of(h, w, cin, cout, k, s, p):
    oh, ow = out_size(h, k, s, p), out_size(w, k, s, p)
    macs = oh * ow * cout * k * k * cin
    return -(-macs // PE_MACS) + OVERHEAD


def make_case(name, rng, h, w, cin, cout, k, s, p, relu, pool, mult, shift, zp_out,
              ifm=None, wgt=None, bias=None):
    if ifm is None:
        ifm = rng.integers(-128, 128, size=(h, w, cin), dtype=np.int64).astype(np.int8)
    if wgt is None:
        wgt = rng.integers(-16, 17, size=(cout, k, k, cin), dtype=np.int64).astype(np.int8)
    if bias is None:
        bias = rng.integers(-(1 << 14), 1 << 14, size=(cout,), dtype=np.int64).astype(np.int32)
    ofm = conv_ref(ifm, wgt, bias, mult, shift, zp_out, relu, pool, s, p)
    flags = (1 if relu else 0) | (2 if pool else 0)
    return dict(name=name, h=h, w=w, cin=cin, cout=cout, k=k, s=s, p=p, flags=flags,
                mult=mult, shift=shift, zp_out=zp_out, oh=ofm.shape[0], ow=ofm.shape[1],
                cycles=cycles_of(h, w, cin, cout, k, s, p), ifm=ifm, wgt=wgt, bias=bias, ofm=ofm)


def directed_cases(rng):
    ones = lambda *shape: np.ones(shape, dtype=np.int8)
    full = lambda v, *shape: np.full(shape, v, dtype=np.int8)
    cases = []
    # 饱和边界：正向上溢、负向下溢、零点偏移导致的饱和
    cases.append(make_case("sat_hi", rng, 4, 4, 16, 2, 3, 1, 0, False, False, 1, 0, 0,
                           ifm=full(127, 4, 4, 16), wgt=full(127, 2, 3, 3, 16), bias=np.zeros(2, np.int32)))
    cases.append(make_case("sat_lo", rng, 4, 4, 16, 2, 3, 1, 0, False, False, 1, 0, 0,
                           ifm=full(127, 4, 4, 16), wgt=full(-128, 2, 3, 3, 16), bias=np.zeros(2, np.int32)))
    cases.append(make_case("sat_zp", rng, 4, 4, 1, 1, 1, 1, 0, False, False, 1, 0, 100,
                           ifm=full(127, 4, 4, 1), wgt=full(1, 1, 1, 1, 1), bias=np.zeros(1, np.int32)))
    # 舍入：acc = 41 与 -41 与 shift=1 的半值情形，round-half-up 应分别得 21 与 -20
    tie_ifm = np.arange(1, 10, dtype=np.int8).reshape(3, 3, 1)
    cases.append(make_case("round_tie_pos", rng, 3, 3, 1, 1, 3, 1, 0, False, False, 1, 1, 0,
                           ifm=tie_ifm, wgt=ones(1, 3, 3, 1), bias=np.array([-4], np.int32)))
    cases.append(make_case("round_tie_neg", rng, 3, 3, 1, 1, 3, 1, 0, False, False, 1, 1, 0,
                           ifm=tie_ifm, wgt=ones(1, 3, 3, 1), bias=np.array([-86], np.int32)))
    cases.append(make_case("round_tie_relu", rng, 3, 3, 1, 1, 3, 1, 0, True, False, 1, 1, 0,
                           ifm=tie_ifm, wgt=ones(1, 3, 3, 1), bias=np.array([-86], np.int32)))
    # 步长 2、填充 1、ReLU
    cases.append(make_case("s2_p1_k3_relu", rng, 7, 9, 5, 3, 3, 2, 1, True, False, 40, 10, -3))
    # 池化：奇数尾部丢弃，Cout 与 Cin 不等
    cases.append(make_case("pool_odd_k3_p1", rng, 7, 5, 3, 4, 3, 1, 1, False, True, 40, 10, 0))
    cases.append(make_case("pool_relu_k1_s2", rng, 8, 8, 16, 16, 1, 2, 0, True, True, 90, 12, 5))
    cases.append(make_case("pool_pad_small", rng, 2, 2, 1, 1, 3, 1, 1, False, True, 50, 8, 0))
    # 极值形状：最大尺寸、3×3、步长 1、填充 1、ReLU + 池化
    cases.append(make_case("max_k3_s1_p1_relu_pool", rng, 32, 32, 16, 16, 3, 1, 1, True, True, 12, 13, 0))
    # 1×1 卷积、最小尺寸
    cases.append(make_case("k1_s1_p0_1x1", rng, 1, 1, 1, 1, 1, 1, 0, False, False, 7, 4, 0))
    # 重量化边界：乘子 1 / 右移 0；乘子 2^31-1 / 右移 31（近似恒等）
    cases.append(make_case("mult1_shift0", rng, 5, 5, 4, 3, 3, 1, 1, False, False, 1, 0, 0))
    cases.append(make_case("mult_max_shift31", rng, 5, 5, 4, 3, 3, 1, 1, False, False, 2 ** 31 - 1, 31, 0))
    # 输出零点为负，ReLU 把负值截为 0
    cases.append(make_case("zp_neg_relu", rng, 6, 6, 8, 5, 3, 2, 0, True, False, 30, 9, -40))
    return cases


def random_cases(rng):
    cases = []
    while len(cases) < N_RANDOM:
        k = int(rng.choice([1, 3]))
        s = int(rng.choice([1, 2]))
        p = int(rng.choice([0, 1]))
        pool = bool(rng.integers(0, 2))
        relu = bool(rng.integers(0, 2))
        h, w = (int(v) for v in rng.integers(2, 25, size=2))
        cin, cout = (int(v) for v in rng.integers(1, 17, size=2))
        if h + 2 * p < k or w + 2 * p < k:
            continue
        oh, ow = out_size(h, k, s, p), out_size(w, k, s, p)
        if pool and (oh < 2 or ow < 2):
            continue
        # 选取重量化参数，使输出分布落在 int8 中部附近，少量饱和
        acc_std = np.sqrt(k * k * cin) * 74.0 * 9.0
        target = 60.0 / acc_std * rng.uniform(0.5, 1.5)
        shift = int(rng.integers(8, 21))
        mult = max(1, min(2 ** 31 - 1, int(round(target * (1 << shift)))))
        zp_out = int(rng.integers(-10, 11))
        cases.append(make_case(f"rand_{len(cases):02d}", rng, h, w, cin, cout, k, s, p,
                               relu, pool, mult, shift, zp_out))
    return cases


def hexs(arr):
    return np.ascontiguousarray(arr).astype(np.int8).tobytes().hex()


def write_file(path, cases):
    with open(path, "w", encoding="utf-8") as f:
        f.write("# npu_conv8_fc 参考向量：numpy 独立实现生成（gen_npu_vectors.py），勿手工修改\n")
        f.write("# 布局：IFM/OFM 为 HWC，WGT 为 [co][ky][kx][ci]，字节均为有符号 INT8\n")
        for c in cases:
            f.write(f"CASE {c['name']} {c['h']} {c['w']} {c['cin']} {c['cout']} {c['k']} {c['s']} {c['p']} "
                    f"{c['flags']} {c['mult']} {c['shift']} {c['zp_out']} {c['oh']} {c['ow']} {c['cycles']}\n")
            f.write("IFM " + hexs(c["ifm"]) + "\n")
            f.write("WGT " + hexs(c["wgt"]) + "\n")
            f.write("BIAS " + " ".join(str(int(b)) for b in c["bias"]) + "\n")
            f.write("OFM " + hexs(c["ofm"]) + "\n")


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                             "npu_conv8_fc_vectors.txt")
    rng = np.random.default_rng(SEED)
    cases = directed_cases(rng) + random_cases(rng)
    write_file(out, cases)
    sat = sum(int(np.sum((c["ofm"] == 127) | (c["ofm"] == -128))) for c in cases)
    total = sum(c["ofm"].size for c in cases)
    print(f"写入 {len(cases)} 个用例到 {out}")
    print(f"饱和输出元素 {sat} / {total}")


if __name__ == "__main__":
    main()
