#!/usr/bin/env python3
"""生成 des_fc 测试台使用的 DES 期望向量（test/fixtures/des_vectors.h）。

独立参考：python `cryptography` 41 的 TripleDES（8 字节密钥即单 DES，见 SP 800-67 向后兼容性）；
交叉验证：本机 openssl 3.0 的 `des-ecb` / `des-cbc`（需要 `-provider legacy -provider default`）。
两者结果不一致时脚本报错退出。

用法: python3 -I gen_des_vectors.py  （在任意目录执行，输出固定写到本脚本所在目录的 des_vectors.h）
"""
import os
import subprocess
import sys

from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "des_vectors.h")

# (名称, 模式, 方向, 密钥hex, IV hex, 明文/密文 hex)
# 标准向量：
#   133457799BBCDFF1 / 0123456789ABCDEF -> 85E813540F0AB405：经典 DES 样例（FIPS 46-3 算法的常用手算例）
#   0101010101010101 / 0000000000000000 -> 8CA64DE9C1B123A7：弱密钥（NBS SP 500-20 所列弱密钥）
#   0E329232EA6D0D73 / 8787878787878787 -> 0000000000000000：变密钥样例（NBS 变密钥 KAT 常见例）
# 其余为本脚本生成的交叉验证向量。
def ascii_hex(s):
    return s.encode("ascii").hex().upper()

CASES = [
    ("std_fips_classic", "ECB", "ENC", "133457799BBCDFF1", "", "0123456789ABCDEF"),
    ("std_fips_classic", "ECB", "DEC", "133457799BBCDFF1", "", "85E813540F0AB405"),
    ("parity_bits_ignored", "ECB", "ENC", "133457799BBCDFF0", "", "0123456789ABCDEF"),
    ("weak_key_all01", "ECB", "ENC", "0101010101010101", "", "0000000000000000"),
    ("variable_key", "ECB", "ENC", "0E329232EA6D0D73", "", "8787878787878787"),
    ("ecb_3blocks", "ECB", "ENC", "0123456789ABCDEF", "", ascii_hex("Now is the time for all ")),
    ("ecb_3blocks", "ECB", "DEC", "0123456789ABCDEF", "", "3FA40E8A984D48156A271787AB8883F9893D51EC4B563B53"),
    ("cbc_3blocks", "CBC", "ENC", "0123456789ABCDEF", "1234567890ABCDEF", ascii_hex("Now is the time for all ")),
    ("cbc_3blocks", "CBC", "DEC", "0123456789ABCDEF", "1234567890ABCDEF",
     "E5C7CDDE872BF27C43E934008C389C0F683788499A7C05F6"),
    ("cbc_4blocks_rand", "CBC", "ENC", "A1B2C3D4E5F60718", "0F1E2D3C4B5A6978",
     "00112233445566778899AABBCCDDEEFF0102030405060708A0B0C0D0E0F00011"),
    ("cbc_4blocks_rand", "CBC", "DEC", "A1B2C3D4E5F60718", "0F1E2D3C4B5A6978",
     None),  # 占位：由 ENC 结果反推密文，见 main()
    ("ecb_8blocks_rand", "ECB", "ENC", "FEDCBA9876543210", "",
     "".join("%016X" % (0x1111111111111111 * i) for i in range(1, 9))),
    ("ecb_8blocks_rand", "ECB", "DEC", "FEDCBA9876543210", "", None),
    ("cbc_128blocks", "CBC", "ENC", "0F0E0D0C0B0A0908", "A5A5A5A5A5A5A5A5",
     "".join("%02X" % ((i * 37 + 11) & 0xFF) for i in range(1024))),
    ("cbc_128blocks", "CBC", "DEC", "0F0E0D0C0B0A0908", "A5A5A5A5A5A5A5A5", None),
]


def crypt_crypto(key, iv, mode, direction, data):
    m = modes.CBC(iv) if mode == "CBC" else modes.ECB()
    c = Cipher(algorithms.TripleDES(key), m)
    op = c.encryptor() if direction == "ENC" else c.decryptor()
    return op.update(data) + op.finalize()


def crypt_openssl(key, iv, mode, direction, data):
    name = "des-cbc" if mode == "CBC" else "des-ecb"
    cmd = ["openssl", "enc", "-" + name, "-provider", "legacy", "-provider", "default",
           "-K", key.hex(), "-nopad"]
    if mode == "CBC":
        cmd += ["-iv", iv.hex()]
    if direction == "DEC":
        cmd += ["-d"]
    return subprocess.run(cmd, input=data, stdout=subprocess.PIPE, check=True).stdout


def main():
    rows = []
    for name, mode, direction, kh, ivh, dh in CASES:
        key = bytes.fromhex(kh)
        iv = bytes.fromhex(ivh) if ivh else bytes(8)
        data_in = bytes.fromhex(dh) if dh is not None else None
        if data_in is None:
            # 解密向量的输入是对应加密向量的输出
            enc_name = name
            enc_row = [r for r in rows if r[0] == enc_name and r[2] == "ENC"][-1]
            data_in = bytes.fromhex(enc_row[6])
        out = crypt_crypto(key, iv, mode, direction, data_in)
        ref = crypt_openssl(key, iv, mode, direction, data_in)
        if out != ref:
            sys.exit("cryptography/openssl 结果不一致: %s %s %s" % (name, mode, direction))
        rows.append((name, mode, direction, kh, ivh or "0" * 16, data_in.hex().upper(), out.hex().upper()))

    # 往返检查：解密 ENC 结果应还原明文
    for name, mode, direction, kh, ivh, din, dout in rows:
        if direction == "ENC":
            dec = crypt_crypto(bytes.fromhex(kh), bytes.fromhex(ivh), mode, "DEC", bytes.fromhex(dout))
            assert dec.hex().upper() == din, "round trip failed: %s" % name

    with open(OUT, "w", encoding="utf-8") as f:
        f.write("// 由 gen_des_vectors.py 生成，勿手工修改。\n")
        f.write("// 字段：名称, 模式(ECB/CBC), 方向(ENC/DEC), 密钥(8B hex), IV(8B hex), 输入(hex), 期望输出(hex)\n")
        f.write("#ifndef DES_VECTORS_H\n#define DES_VECTORS_H\n\n")
        f.write("struct DesVector { const char* name; const char* mode; const char* dir; "
                "const char* key; const char* iv; const char* in; const char* out; };\n\n")
        f.write("static const DesVector kDesVectors[] = {\n")
        for name, mode, direction, kh, ivh, din, dout in rows:
            f.write('    {"%s", "%s", "%s", "%s", "%s",\n     "%s",\n     "%s"},\n'
                    % (name, mode, direction, kh, ivh, din, dout))
        f.write("};\n\n#endif // DES_VECTORS_H\n")
    print("wrote %s (%d vectors)" % (OUT, len(rows)))


if __name__ == "__main__":
    main()
