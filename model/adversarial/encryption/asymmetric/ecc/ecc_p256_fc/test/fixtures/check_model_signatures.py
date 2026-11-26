#!/usr/bin/env python3
"""独立验签：读取测试台导出的模型签名记录，用 python cryptography 41 逐条验证。

记录格式（每行，十六进制，空格分隔）：name qx qy e r s
  - qx、qy：签名所用公钥（来自向量文件）
  - e：传给椭圆曲线模型的 32 字节预哈希整数；r、s：被测模型 SIGN 输出的寄存器值

用法: python3 -I check_model_signatures.py <model_sig_records.txt>
"""
import sys

from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives import hashes
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.asymmetric.utils import Prehashed, encode_dss_signature

CURVE = ec.SECP256R1()


def main(path):
    ok = bad = 0
    with open(path, encoding="utf-8") as f:
        for line in f:
            parts = line.split()
            if len(parts) != 6:
                continue
            name, qx, qy, e, r, s = parts
            pub = ec.EllipticCurvePublicNumbers(int(qx, 16), int(qy, 16), CURVE).public_key()
            try:
                pub.verify(encode_dss_signature(int(r, 16), int(s, 16)), bytes.fromhex(e),
                           ec.ECDSA(Prehashed(hashes.SHA256())))
            except InvalidSignature:
                bad += 1
                print(f"FAIL {name}")
                continue
            ok += 1
            print(f"OK   {name}")
    print(f"python 验签: 通过 {ok}，失败 {bad}")
    return 0 if bad == 0 and ok > 0 else 1


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    sys.exit(main(sys.argv[1]))
