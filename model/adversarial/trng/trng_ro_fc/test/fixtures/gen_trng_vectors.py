#!/usr/bin/env python3
"""生成 trng_ro_fc 测试台使用的独立参考值（Python 标准库 math / hashlib）。

用法: python3 -I gen_trng_vectors.py > trng_vectors.txt
内容:
  1. SP 800-90B 4.4 截止值：
       RCT: C = 1 + ceil(20 / H)，H = 0.8
       APT: 最小 C 使 P[X >= C] <= 2^-20，X ~ Binomial(1024, 2^-H)，H = 0.8（另给出 H = 1.0 的对照值）
  2. 调理器 SHA-256 向量：packed[i] = (131*i+7) & 0xFF，长度 128 字节（1024 个原始比特）
  3. 频率检验（SP 800-22 2.1）的阈值与公式参数
"""
import hashlib
import math

def apt_cutoff(W, H, alpha_exp):
    p = 2.0 ** (-H)
    alpha = 2.0 ** (-alpha_exp)
    def pmf(k):
        return math.exp(math.lgamma(W + 1) - math.lgamma(k + 1) - math.lgamma(W - k + 1)
                        + k * math.log(p) + (W - k) * math.log1p(-p))
    tail = 0.0
    c = W + 1
    for k in range(W, -1, -1):
        tail += pmf(k)
        if tail > alpha:
            break
        c = k
    return c

H = 0.8
print("# trng_ro_fc 参考值")
print(f"rct_cutoff(H=0.8, alpha=2^-20) = {1 + math.ceil(20 / H)}")
print(f"apt_cutoff(W=1024, H=0.8, alpha=2^-20) = {apt_cutoff(1024, 0.8, 20)}")
print(f"apt_cutoff(W=1024, H=1.0, alpha=2^-20) = {apt_cutoff(1024, 1.0, 20)}  (对照：按公式计算的 H=1 结果，SP 800-90B 原表取值请人工核对)")
packed = bytes((131 * i + 7) & 0xFF for i in range(128))
print(f"sha256(pattern 128 B) = {hashlib.sha256(packed).hexdigest()}")
print(f"sha256(\"abc\") = {hashlib.sha256(b'abc').hexdigest()}")
