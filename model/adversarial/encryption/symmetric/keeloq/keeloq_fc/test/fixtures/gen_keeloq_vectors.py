#!/usr/bin/env python3
"""KeeLoq 分组密码的独立 Python 参考实现，并生成 keeloq_fc 测试台的期望向量（test/fixtures/keeloq_vectors.h）。

算法（分组 32 位，密钥 64 位，528 轮，NLF = 0x3A5C742E）：
  状态 x 为 32 位整数，第 j 位记为 bit j（bit0 为最低位）；密钥 K 为 64 位整数，第 i 位记为 k_i。
  加密第 r 轮（r = 0..527）：f = x0 ^ x16 ^ NLF(x31, x26, x20, x9, x1) ^ k_(r mod 64)，x <- (x >> 1) | (f << 31)
  NLF(a, b, c, d, e) = (0x3A5C742E >> (16a + 8b + 4c + 2d + e)) & 1
  密文 = 528 轮后的 x；解密为加密的逆过程，轮密钥位逆序取用 k_((15 - j) mod 64)。

两种独立写法互相校验：
  方法 A：移位寄存器形式（上式）。
  方法 B：比特递推形式，L_(i+32) = k_(i mod 64) ^ L_i ^ L_(i+16) ^ NLF(L_(i+31), L_(i+26), L_(i+20), L_(i+9), L_(i+1))，
          解密时从 i = 527 逆向递推求 L_i。
两种方法的加密、解密结果必须逐一相同，且加解密往返必须还原明文，否则脚本报错退出。

说明：检索未找到可核实的公开 KeeLoq 测试向量（明文/密钥/密文三元组），因此向量完全由本脚本生成，
不声称任何外部出处。字节序约定：密钥与分组均按大端字节序解释为整数（首字节为最高字节）。

用法: python3 -I gen_keeloq_vectors.py   输出固定写到本脚本所在目录的 keeloq_vectors.h
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "keeloq_vectors.h")
NLF = 0x3A5C742E
ROUNDS = 528
MASK32 = 0xFFFFFFFF


def bit(v, j):
    return (v >> j) & 1


def nlf_a(x):
    idx = bit(x, 1) | (bit(x, 9) << 1) | (bit(x, 20) << 2) | (bit(x, 26) << 3) | (bit(x, 31) << 4)
    return (NLF >> idx) & 1


def enc_a(p, key):
    x = p & MASK32
    for r in range(ROUNDS):
        f = bit(x, 0) ^ bit(x, 16) ^ nlf_a(x) ^ bit(key, r & 63)
        x = (x >> 1) | (f << 31)
    return x


def dec_a(c, key):
    x = c & MASK32
    for j in range(ROUNDS):
        kb = bit(key, (15 - j) & 63)
        idx = bit(x, 0) | (bit(x, 8) << 1) | (bit(x, 19) << 2) | (bit(x, 25) << 3) | (bit(x, 30) << 4)
        b0 = bit(x, 31) ^ bit(x, 15) ^ ((NLF >> idx) & 1) ^ kb
        x = ((x << 1) | b0) & MASK32
    return x


def nlf_b(a, b, c, d, e):
    return (NLF >> (16 * a + 8 * b + 4 * c + 2 * d + e)) & 1


def enc_b(p, key):
    L = [bit(p, j) for j in range(32)]
    for i in range(ROUNDS):
        L.append(L[i] ^ L[i + 16] ^ bit(key, i % 64)
                 ^ nlf_b(L[i + 31], L[i + 26], L[i + 20], L[i + 9], L[i + 1]))
    return sum(L[ROUNDS + j] << j for j in range(32))


def dec_b(c, key):
    L = [0] * (ROUNDS + 32)
    for j in range(32):
        L[ROUNDS + j] = bit(c, j)
    for i in range(ROUNDS - 1, -1, -1):
        L[i] = (L[i + 32] ^ bit(key, i % 64) ^ L[i + 16]
                ^ nlf_b(L[i + 31], L[i + 26], L[i + 20], L[i + 9], L[i + 1]))
    return sum(L[j] << j for j in range(32))


def encrypt(p, key):
    a, b = enc_a(p, key), enc_b(p, key)
    if a != b:
        sys.exit("KeeLoq 加密两种写法不一致: p=%08X k=%016X" % (p, key))
    return a


def decrypt(c, key):
    a, b = dec_a(c, key), dec_b(c, key)
    if a != b:
        sys.exit("KeeLoq 解密两种写法不一致: c=%08X k=%016X" % (c, key))
    return a


def block_bytes(v):
    return v.to_bytes(4, "big")


def main():
    # 往返检查（固定样本 + 伪随机样本，确定性 LCG）
    seed = 0x12345678
    samples = [(0, 0), (MASK32, (1 << 64) - 1), (0x01234567, 0x0123456789ABCDEF)]
    for _ in range(64):
        seed = (seed * 6364136223846793005 + 1442695040888963407) & ((1 << 64) - 1)
        p = seed >> 32
        seed = (seed * 6364136223846793005 + 1442695040888963407) & ((1 << 64) - 1)
        samples.append((p & MASK32, seed))
    for p, k in samples:
        c = encrypt(p, k)
        assert decrypt(c, k) == p, "round trip failed p=%08X k=%016X" % (p, k)

    # 测试向量：(名称, 方向, 密钥, 输入字节, 期望输出字节)，解密向量的输入是加密输出
    cases = [
        ("zero_key_zero_block", 0x0000000000000000, [0x00000000]),
        ("all_ones", 0xFFFFFFFFFFFFFFFF, [0xFFFFFFFF]),
        ("pattern_a", 0x0123456789ABCDEF, [0x01234567]),
        ("pattern_b", 0x0F1E2D3C4B5A6978, [0xA5A5A5A5]),
        ("key_bit0_only", 0x0000000000000001, [0x00000000]),
        ("key_bit63_only", 0x8000000000000000, [0x00000001]),
        ("ecb_8blocks", 0x0123456789ABCDEF, [0x00112233 * i + 0x01020304 for i in range(1, 9)]),
    ]
    rows = []
    for name, key, plains in cases:
        pin = b"".join(block_bytes(p) for p in plains)
        cout = b"".join(block_bytes(encrypt(p, key)) for p in plains)
        rows.append((name, "ENC", key, pin, cout))
        # 解密：输入为密文，输出为明文
        dout = b"".join(block_bytes(decrypt(int.from_bytes(cout[i:i + 4], "big"), key))
                        for i in range(0, len(cout), 4))
        assert dout == pin, "decrypt vector mismatch: %s" % name
        rows.append((name, "DEC", key, cout, pin))

    with open(OUT, "w", encoding="utf-8") as f:
        f.write("// 由 gen_keeloq_vectors.py 生成，勿手工修改。\n")
        f.write("// 字段：名称, 方向(ENC/DEC), 密钥(8B hex, 大端), 输入(hex), 期望输出(hex)\n")
        f.write("// 向量来源：本脚本的独立 Python 参考实现（两种写法互校、加解密往返通过），未找到可核实的公开向量。\n")
        f.write("#ifndef KEELOQ_VECTORS_H\n#define KEELOQ_VECTORS_H\n\n")
        f.write("struct KeeloqVector { const char* name; const char* dir; const char* key; "
                "const char* in; const char* out; };\n\n")
        f.write("static const KeeloqVector kKeeloqVectors[] = {\n")
        for name, d, key, din, dout in rows:
            f.write('    {"%s", "%s", "%016X",\n     "%s",\n     "%s"},\n'
                    % (name, d, key, din.hex().upper(), dout.hex().upper()))
        f.write("};\n\n#endif // KEELOQ_VECTORS_H\n")
    print("wrote %s (%d vectors, %d round-trip samples)" % (OUT, len(rows), len(samples)))


if __name__ == "__main__":
    main()
