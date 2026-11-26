#!/usr/bin/env python3
"""生成 tdes_fc 测试台使用的 3DES（TDEA EDE）期望向量（test/fixtures/tdes_vectors.h）。

密钥寄存器为 24 字节 K1|K2|K3。keying option（NIST SP 800-67）：
  1：K1、K2、K3 独立（使用全部 24 字节）
  2：K3 = K1（只使用 K1|K2；寄存器中的 K3 字节被忽略，脚本中故意填入非 K1 的值以检验这一点）
  3：K1 = K2 = K3（只使用 K1；寄存器中的 K2、K3 字节被忽略）
独立参考：python `cryptography` 41 的 TripleDES（统一用 24 字节有效密钥调用）；
交叉验证：本机 openssl 3.0 的 `des-ede3` / `des-ede3-cbc`（需要 `-provider legacy -provider default`）。
两者不一致时脚本报错退出。keying option 3 的结果还与单 DES（openssl des-ecb / des-cbc）比较，
依据 SP 800-67 的向后兼容性（K1=K2=K3 时 3TDEA 等同于单 DES）。

用法: python3 -I gen_tdes_vectors.py   输出固定写到本脚本所在目录的 tdes_vectors.h
"""
import os
import subprocess
import sys

from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "tdes_vectors.h")

K1 = "0123456789ABCDEF"
K2 = "23456789ABCDEF01"
K3 = "456789ABCDEF0123"
GARB = "FEDCBA9876543210"          # 寄存器中故意填入、模型应忽略的密钥字节
PT_TXT = ("Now is the time for all " ).encode("ascii").hex().upper()
PAT4 = "00112233445566778899AABBCCDDEEFF0102030405060708A0B0C0D0E0F00011"
PAT8 = "".join("%016X" % (0x1111111111111111 * i) for i in range(1, 9))
PAT128 = "".join("%02X" % ((i * 37 + 11) & 0xFF) for i in range(1024))

# (名称, keying option, 模式, 方向, 寄存器密钥 K1|K2|K3 (48 hex), IV hex, 输入 hex)；
# 输入为 None 时取上一条同名加密向量的输出（解密向量）
CASES = [
    ("sp800_67_opt3_equals_des", "3", "ECB", "ENC", "133457799BBCDFF1" * 3, "", "0123456789ABCDEF"),
    ("sp800_67_opt3_equals_des", "3", "ECB", "DEC", "133457799BBCDFF1" * 3, "", None),
    ("opt2_k3_register_ignored", "2", "ECB", "ENC", K1 + K2 + GARB, "", PT_TXT),
    ("opt2_k3_register_ignored", "2", "ECB", "DEC", K1 + K2 + GARB, "", None),
    ("opt1_independent_keys", "1", "ECB", "ENC", K1 + K2 + K3, "", PT_TXT),
    ("opt1_independent_keys", "1", "ECB", "DEC", K1 + K2 + K3, "", None),
    ("opt1_cbc_3blocks", "1", "CBC", "ENC", K1 + K2 + K3, "1234567890ABCDEF", PT_TXT),
    ("opt1_cbc_3blocks", "1", "CBC", "DEC", K1 + K2 + K3, "1234567890ABCDEF", None),
    ("opt2_cbc_4blocks", "2", "CBC", "ENC", "A1B2C3D4E5F60718" + "0F1E2D3C4B5A6978" + "1122334455667788",
     "0F1E2D3C4B5A6978", PAT4),
    ("opt2_cbc_4blocks", "2", "CBC", "DEC", "A1B2C3D4E5F60718" + "0F1E2D3C4B5A6978" + "1122334455667788",
     "0F1E2D3C4B5A6978", None),
    ("opt3_ecb_8blocks", "3", "ECB", "ENC", "FEDCBA9876543210" + "0000000000000000" + "FFFFFFFFFFFFFFFF",
     "", PAT8),
    ("opt3_ecb_8blocks", "3", "ECB", "DEC", "FEDCBA9876543210" + "0000000000000000" + "FFFFFFFFFFFFFFFF",
     "", None),
    ("opt1_cbc_128blocks", "1", "CBC", "ENC", "0F0E0D0C0B0A09080102030405060708A1B2C3D4E5F60718",
     "A5A5A5A5A5A5A5A5", PAT128),
    ("opt1_cbc_128blocks", "1", "CBC", "DEC", "0F0E0D0C0B0A09080102030405060708A1B2C3D4E5F60718",
     "A5A5A5A5A5A5A5A5", None),
]


def effective_key(opt, reg):
    """按 keying option 从寄存器密钥得到实际使用的 24 字节 K1|K2|K3。"""
    k1, k2, k3 = reg[0:16], reg[16:32], reg[32:48]
    if opt == "1":
        return reg
    if opt == "2":
        return k1 + k2 + k1
    if opt == "3":
        return k1 + k1 + k1
    raise ValueError(opt)


def crypt_crypto(key24, iv, mode, direction, data):
    m = modes.CBC(iv) if mode == "CBC" else modes.ECB()
    c = Cipher(algorithms.TripleDES(key24), m)
    op = c.encryptor() if direction == "ENC" else c.decryptor()
    return op.update(data) + op.finalize()


def crypt_openssl(key, iv, mode, direction, data, single_des=False):
    if single_des:
        name = "des-cbc" if mode == "CBC" else "des-ecb"
        key = key[:8]
    else:
        name = "des-ede3-cbc" if mode == "CBC" else "des-ede3"
    cmd = ["openssl", "enc", "-" + name, "-provider", "legacy", "-provider", "default",
           "-K", key.hex(), "-nopad"]
    if mode == "CBC":
        cmd += ["-iv", iv.hex()]
    if direction == "DEC":
        cmd += ["-d"]
    return subprocess.run(cmd, input=data, stdout=subprocess.PIPE, check=True).stdout


def main():
    rows = []   # (名称, opt, 模式, 方向, 寄存器密钥, IV, 输入, 输出)
    for name, opt, mode, direction, reg_hex, ivh, dh in CASES:
        reg = bytes.fromhex(reg_hex)
        eff = bytes.fromhex(effective_key(opt, reg_hex))
        iv = bytes.fromhex(ivh) if ivh else bytes(8)
        if dh is None:
            enc = [r for r in rows if r[0] == name and r[3] == "ENC"][-1]
            data_in = bytes.fromhex(enc[7])
        else:
            data_in = bytes.fromhex(dh)
        out = crypt_crypto(eff, iv, mode, direction, data_in)
        if out != crypt_openssl(eff, iv, mode, direction, data_in):
            sys.exit("cryptography/openssl 结果不一致: %s opt%s %s %s" % (name, opt, mode, direction))
        if opt == "3" and out != crypt_openssl(eff, iv, mode, direction, data_in, single_des=True):
            sys.exit("keying option 3 与单 DES 结果不一致: %s" % name)
        rows.append((name, opt, mode, direction, reg_hex, ivh or "0" * 16,
                     data_in.hex().upper(), out.hex().upper()))

    # 往返检查：加密结果经解密应还原明文
    for name, opt, mode, direction, reg_hex, ivh, din, dout in rows:
        if direction == "ENC":
            eff = bytes.fromhex(effective_key(opt, reg_hex))
            back = crypt_crypto(eff, bytes.fromhex(ivh), mode, "DEC", bytes.fromhex(dout))
            assert back.hex().upper() == din, "round trip failed: %s" % name

    with open(OUT, "w", encoding="utf-8") as f:
        f.write("// 由 gen_tdes_vectors.py 生成，勿手工修改。\n")
        f.write("// 字段：名称, keying option(1/2/3), 模式(ECB/CBC), 方向(ENC/DEC), 寄存器密钥 K1|K2|K3 (24B hex),\n")
        f.write("//       IV(8B hex), 输入(hex), 期望输出(hex)\n")
        f.write("#ifndef TDES_VECTORS_H\n#define TDES_VECTORS_H\n\n")
        f.write("struct TdesVector { const char* name; const char* opt; const char* mode; const char* dir; "
                "const char* key; const char* iv; const char* in; const char* out; };\n\n")
        f.write("static const TdesVector kTdesVectors[] = {\n")
        for name, opt, mode, direction, reg_hex, ivh, din, dout in rows:
            f.write('    {"%s", "%s", "%s", "%s",\n     "%s", "%s",\n     "%s",\n     "%s"},\n'
                    % (name, opt, mode, direction, reg_hex, ivh, din, dout))
        f.write("};\n\n#endif // TDES_VECTORS_H\n")
    print("wrote %s (%d vectors)" % (OUT, len(rows)))


if __name__ == "__main__":
    main()
