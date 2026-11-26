#!/usr/bin/env python3
"""生成 sha1_fc 测试台使用的独立参考向量（Python hashlib，OpenSSL 实现）。

用法: python3 -I gen_sha1_vectors.py > sha1_vectors.txt
输出每行: 名称 | 消息描述 | 消息长度(字节) | 摘要(hex)
长消息由确定性公式生成：msg[i] = (131*i + 7) & 0xFF，测试台用同一公式构造输入。
"""
import hashlib

rows = []
rows.append(("empty", "\"\"", b""))
rows.append(("abc", "\"abc\"", b"abc"))
rows.append(("448bit", "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq",
             b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"))
rows.append(("896bit", "abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu",
             b"abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu"))
rows.append(("a x 1000", "'a' x 1000", b"a" * 1000))
rows.append(("pattern x 4000", "(131*i+7)&0xFF, i<4000", bytes((131 * i + 7) & 0xFF for i in range(4000))))
rows.append(("pattern x 1000", "(131*i+7)&0xFF, i<1000", bytes((131 * i + 7) & 0xFF for i in range(1000))))

print("# sha1_fc 参考向量（hashlib 生成，SHA-1 为 OpenSSL 实现）")
for name, desc, msg in rows:
    print(f"{name} | {desc} | {len(msg)} | {hashlib.sha1(msg).hexdigest()}")
