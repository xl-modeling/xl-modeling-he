#!/usr/bin/env python3
"""生成 sha3_fc 测试台使用的独立参考向量（Python hashlib，OpenSSL 实现，FIPS 202）。

用法: python3 -I gen_sha3_vectors.py > sha3_vectors.txt
消息类型:
  empty   空消息
  abc     "abc"
  A3x200  200 字节 0xA3（FIPS 202 示例消息）
  pat1000 1000 字节，msg[i] = (131*i+7) & 0xFF
输出每行: 算法 | 消息 | 输出字节数 | 摘要(hex)
"""
import hashlib

def msg_of(kind):
    if kind == "empty":
        return b""
    if kind == "abc":
        return b"abc"
    if kind == "A3x200":
        return b"\xa3" * 200
    if kind == "pat1000":
        return bytes((131 * i + 7) & 0xFF for i in range(1000))
    raise ValueError(kind)

rows = []
for kind in ["empty", "abc", "A3x200", "pat1000"]:
    m = msg_of(kind)
    for alg in ["sha3_224", "sha3_256", "sha3_384", "sha3_512"]:
        out = hashlib.new(alg, m).digest()
        rows.append((alg, kind, len(out), out.hex()))
for kind in ["empty", "abc", "A3x200", "pat1000"]:
    m = msg_of(kind)
    for alg, n in [("shake_128", 32), ("shake_128", 256), ("shake_256", 64), ("shake_256", 256)]:
        out = hashlib.new(alg, m).digest(n)
        rows.append((alg, kind, n, out.hex()))

print("# sha3_fc 参考向量（hashlib 生成，FIPS 202）")
for alg, kind, n, h in rows:
    print(f"{alg} | {kind} | {n} | {h}")
