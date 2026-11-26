#!/usr/bin/env python3
"""生成 aes_spi256 测试台使用的向量文件（test/fixtures/）。

  aes_standard.txt  20 项 NIST 标准向量（FIPS 197 附录 C.1/C.3、SP 800-38A 附录 F.1），
                    来源见 standard_vectors.json；同时用 OpenSSL AES-ECB 复核每项结果。
  aes_extended.txt  44 项扩展向量：固定种子 0x0A35C0DE，AES-128/256 × 加密/解密 各 11 项
                    （全 0、全 1 各 1 项，随机 9 项）；预期结果由 OpenSSL AES-ECB（无填充）独立计算。

用法：python3 -I gen_fixtures.py        （需要 openssl 命令；只使用标准库，不读取被测模型代码）
每行格式：编号 密钥长度 方向(1 加密/0 解密) 密钥(64 位十六进制，AES-128 取前 32 位) 输入分组 预期输出
"""
import json
import pathlib
import random
import subprocess
import sys

HERE = pathlib.Path(__file__).resolve().parent
SEED = 0x0A35C0DE


def openssl(bits, enc, key_hex, block_hex):
    cmd = ['openssl', 'enc', f'-aes-{bits}-ecb', '-K', key_hex[:bits // 4], '-nosalt', '-nopad'] + ([] if enc else ['-d'])
    return subprocess.run(cmd, input=bytes.fromhex(block_hex), capture_output=True, check=True).stdout.hex()


def standard_rows():
    data = json.loads((HERE / 'standard_vectors.json').read_text(encoding='utf-8'))
    rows = []
    for v in data['vectors']:
        ref = openssl(v['bits'], v['enc'], v['key'], v['input'])
        if ref != v['expected']:
            sys.exit(f"标准向量 {v['id']} 与 OpenSSL 结果不一致")
        rows.append((v['id'], v['bits'], v['enc'], v['key'], v['input'], v['expected']))
    return rows


def extended_rows():
    rng = random.Random(SEED)
    rows = []
    for bits in (128, 256):
        for enc in (0, 1):
            for i in range(11):
                fill = 0 if i == 0 else 0xFF
                key = bytes([fill] * (bits // 8)) if i < 2 else bytes(rng.randrange(256) for _ in range(bits // 8))
                block = bytes([fill] * 16) if i < 2 else bytes(rng.randrange(256) for _ in range(16))
                key_hex = key.hex().ljust(64, '0')
                rows.append((f'EXT-{len(rows) + 1:02d}', bits, enc, key_hex, block.hex(),
                             openssl(bits, enc, key_hex, block.hex())))
    return rows


def write(name, rows):
    (HERE / name).write_text(''.join(' '.join(map(str, r)) + '\n' for r in rows), encoding='utf-8')


if __name__ == '__main__':
    write('aes_standard.txt', standard_rows())
    write('aes_extended.txt', extended_rows())
    print('aes_standard.txt 20 项、aes_extended.txt 44 项已生成')
