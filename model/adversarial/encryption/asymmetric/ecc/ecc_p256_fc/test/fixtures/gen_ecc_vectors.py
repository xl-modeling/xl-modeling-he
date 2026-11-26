#!/usr/bin/env python3
"""生成 ecc_p256_fc 测试台使用的期望向量头文件 ecc_p256_vectors.h。

期望值来源（均与被测 C++ 代码相互独立）：
  1. NIST CAVP KAS ECC CDH Primitive（P-256 段）：KAS_ECC_CDH_P256.txt，原文件见同目录；
     本脚本用 cryptography 复算每条 QIUT（dIUT·G）与 ZIUT（dIUT·QCAVS 的 x 坐标）并与文件比对。
  2. RFC 6979 附录 A.2.5（P-256，SHA-256，"sample" / "test"）：私钥、公钥、k、r、s 硬编码于本脚本，
     先用 python 大整数公式与 cryptography 校验一致后才写入头文件。
  3. python cryptography 41：随机密钥对的公钥、ECDH 共享密钥、签名（VERIFY 向量由 cryptography 签名生成）、
     曲线点校验（on_curve）。
  4. 指定 k 的 SIGN 向量：r = (k·G).x mod n，s = k^-1 (e + r·d) mod n，由 python 大整数计算，
     并用 cryptography 验签确认。

用法: python3 -I gen_ecc_vectors.py      （输出写到本脚本所在目录，不依赖绝对路径）
"""
import hashlib
import os
import random
import sys

from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives import hashes
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.asymmetric.utils import (
    Prehashed, decode_dss_signature, encode_dss_signature)

HERE = os.path.dirname(os.path.abspath(__file__))
CURVE = ec.SECP256R1()
P = 0xFFFFFFFF00000001000000000000000000000000FFFFFFFFFFFFFFFFFFFFFFFF
N = 0xFFFFFFFF00000000FFFFFFFFFFFFFFFFBCE6FAADA7179E84F3B9CAC2FC632551
GX = 0x6B17D1F2E12C4247F8BCE6E563A440F277037D812DEB33A0F4A13945D898C296
GY = 0x4FE342E2FE1A7F9B8EE7EB4A7C0F9E162BCE33576B315ECECBB6406837BF51F5


def hx(v):
    return f"{v:064x}"


def priv(d):
    return ec.derive_private_key(d, CURVE)


def pub_xy(d):
    nums = priv(d).public_key().public_numbers()
    return nums.x, nums.y


def on_curve(x, y):
    try:
        ec.EllipticCurvePublicNumbers(x, y, CURVE).public_key()
        return True
    except ValueError:
        return False


def ecdsa_rs_with_k(d, k, e):
    """FIPS 186-5 6.4.1 公式的纯 python 计算：r = (k·G).x mod n，s = k^-1 (e + r·d) mod n。"""
    r = pub_xy(k)[0] % N
    s = pow(k, -1, N) * (e + r * d) % N
    return r, s


def cc_verify(qx, qy, e, r, s):
    """用 cryptography 41 的 ECDSA 验签（e 为 32 字节杂凑，按预哈希方式验证）。"""
    pub = ec.EllipticCurvePublicNumbers(qx, qy, CURVE).public_key()
    try:
        pub.verify(encode_dss_signature(r, s), e.to_bytes(32, "big"),
                   ec.ECDSA(Prehashed(hashes.SHA256())))
        return True
    except InvalidSignature:
        return False



def cc_sign(d, digest):
    der = priv(d).sign(digest, ec.ECDSA(Prehashed(hashes.SHA256())))
    return decode_dss_signature(der)


def fail(msg):
    print("ERROR: " + msg, file=sys.stderr)
    sys.exit(1)


# ---------------------------------------------------------------- 1. CAVP
def parse_cavp(path):
    entries, cur = [], None
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line.startswith("COUNT"):
                if cur:
                    entries.append(cur)
                cur = {"COUNT": int(line.split("=")[1])}
            elif "=" in line and cur is not None:
                k, v = (t.strip() for t in line.split("=", 1))
                cur[k] = v
    if cur:
        entries.append(cur)
    return entries


cavp = parse_cavp(os.path.join(HERE, "KAS_ECC_CDH_P256.txt"))
if len(cavp) != 25:
    fail(f"CAVP P-256 条目数应为 25，实际 {len(cavp)}")
cavp_rows = []
for en in cavp:
    d = int(en["dIUT"], 16)
    qcx, qcy = int(en["QCAVSx"], 16), int(en["QCAVSy"], 16)
    qix, qiy = pub_xy(d)
    if (qix, qiy) != (int(en["QIUTx"], 16), int(en["QIUTy"], 16)):
        fail(f"CAVP COUNT {en['COUNT']}: QIUT 与 cryptography 不一致")
    z = priv(d).exchange(ec.ECDH(), ec.EllipticCurvePublicNumbers(qcx, qcy, CURVE).public_key())
    if z.hex() != en["ZIUT"]:
        fail(f"CAVP COUNT {en['COUNT']}: ZIUT 与 cryptography 不一致")
    cavp_rows.append((en["COUNT"], hx(d), hx(qcx), hx(qcy), hx(qix), hx(qiy), en["ZIUT"]))

# ---------------------------------------------------------------- 2. RFC 6979 A.2.5
RFC_D = 0xC9AFA9D845BA75166B5C215767B1D6934E50C3DB36E89B127B8A622B120F6721
RFC_UX = 0x60FED4BA255A9D31C961EB74C6356D68C049B8923B61FA6CE669622E60F29FB6
RFC_UY = 0x7903FE1008B8BC99A41AE9E95628BC64F2F1B20C2D7E9F5177A3C294D4462299
RFC_CASES = [
    ("sample", "sample",
     0xA6E3C57DD01ABE90086538398355DD4C3B17AA873382B0F24D6129493D8AAD60,
     0xEFD48B2AACB6A8FD1140DD9CD45E81D69D2C877B56AAF991C34D0EA84EAF3716,
     0xF7CB1C942D657C41D436C7A1B6E29F65F3E900DBB9AFF4064DC4AB2F843ACDA8),
    ("test", "test",
     0xD16B6AE827F17175E040871A1C7EC3500192C4C92677336EC2537ACAEE0008E0,
     0xF1ABB023518351CD71D881567B1EA663ED3EFCF6C5132B354F28D3B0B7D38367,
     0x019F4113742A2B14BD25926B49C649155F267E60D3814B4C0CC84250E46F0083),
]
if pub_xy(RFC_D) != (RFC_UX, RFC_UY):
    fail("RFC 6979 公钥与 cryptography 不一致")
rfc_rows = []
for name, msg, k, r_exp, s_exp in RFC_CASES:
    e = int.from_bytes(hashlib.sha256(msg.encode()).digest(), "big")
    r, s = ecdsa_rs_with_k(RFC_D, k, e)
    if (r, s) != (r_exp, s_exp):
        fail(f"RFC 6979 {name}: r/s 与 python 公式不一致")
    if not cc_verify(RFC_UX, RFC_UY, e, r, s):
        fail(f"RFC 6979 {name}: cryptography 验签失败")
    rfc_rows.append((name, hx(RFC_D), hx(RFC_UX), hx(RFC_UY), hx(k), hx(e), hx(r), hx(s)))

# ---------------------------------------------------------------- 3/4. 随机向量
rng = random.Random(20261126)
pub_rows = []
for i in range(4):
    d = rng.randrange(1, N)
    qx, qy = pub_xy(d)
    pub_rows.append((f"rand-{i + 1}", hx(d), hx(qx), hx(qy)))
pub_rows.append(("n-1", hx(N - 1), hx(GX), hx((P - GY) % P)))  # (n-1)·G = -G
if pub_xy(N - 1) != (GX, (P - GY) % P):
    fail("(n-1)·G 不等于 -G")

ecdh_rows = []
for i in range(3):
    da, db = rng.randrange(1, N), rng.randrange(1, N)
    qbx, qby = pub_xy(db)
    z = priv(da).exchange(ec.ECDH(), priv(db).public_key())
    ecdh_rows.append((f"rand-{i + 1}", hx(da), hx(qbx), hx(qby), z.hex()))

verify_rows = []
for i in range(3):
    d = rng.randrange(1, N)
    qx, qy = pub_xy(d)
    digest = hashlib.sha256(f"ecc-verify-{i + 1}".encode()).digest()
    r, s = cc_sign(d, digest)
    if not cc_verify(qx, qy, int.from_bytes(digest, "big"), r, s):
        fail("cryptography 自签名验签失败")
    verify_rows.append((f"py-sign-{i + 1}", hx(qx), hx(qy), digest.hex(), hx(r), hx(s)))

sign_rows = []
for i in range(3):
    d = rng.randrange(1, N)
    k = rng.randrange(1, N)
    qx, qy = pub_xy(d)
    e = int.from_bytes(hashlib.sha256(f"ecc-sign-{i + 1}".encode()).digest(), "big")
    r, s = ecdsa_rs_with_k(d, k, e)
    if not cc_verify(qx, qy, e, r, s):
        fail("python 公式签名验签失败")
    sign_rows.append((f"k-{i + 1}", hx(d), hx(qx), hx(qy), hx(k), hx(e), hx(r), hx(s)))

point_rows = []
for name, x, y in [("pub-rand-1", pub_rows[0][2], pub_rows[0][3]),
                   ("pub-rand-2", pub_rows[1][2], pub_rows[1][3]),
                   ("G", hx(GX), hx(GY))]:
    point_rows.append((name, x, y, 1))
point_rows.append(("G-y+1", hx(GX), hx((GY + 1) % P), 0))
point_rows.append(("pub-rand-1-x+1", hx((int(pub_rows[0][2], 16) + 1) % P), pub_rows[0][3], 0))
for name, x, y, want in point_rows:
    if on_curve(int(x, 16), int(y, 16)) != bool(want):
        fail(f"点 {name} 的 on_curve 与期望不一致")

# ---------------------------------------------------------------- 输出头文件
def c_str(s):
    return '"' + s + '"'


lines = [
    "// 自动生成：python3 -I test/fixtures/gen_ecc_vectors.py（cryptography 41.0.7）。请勿手工修改。",
    "// 期望值来源见 gen_ecc_vectors.py 文件头。",
    "#ifndef ECC_P256_VECTORS_H",
    "#define ECC_P256_VECTORS_H",
    "",
    "namespace ecc_vec {",
    "",
    "// NIST CAVP KAS ECC CDH Primitive（P-256），dIUT 派生 QIUT，dIUT 与 QCAVS 求 ZIUT",
    "struct CavpCdh { unsigned count; const char* d; const char* qcavs_x; const char* qcavs_y;",
    "                 const char* qiut_x; const char* qiut_y; const char* z_x; };",
    "// RFC 6979 附录 A.2.5 P-256 确定性 ECDSA",
    "struct Rfc6979 { const char* name; const char* d; const char* qx; const char* qy;",
    "                 const char* k; const char* e; const char* r; const char* s; };",
    "// 公钥派生（d·G）",
    "struct Pubkey { const char* name; const char* d; const char* qx; const char* qy; };",
    "// ECDH：d 与对端公钥 (peer_x, peer_y)，期望共享密钥 x 坐标",
    "struct Ecdh { const char* name; const char* d; const char* peer_x; const char* peer_y; const char* z_x; };",
    "// VERIFY：python cryptography 签名后的 (Q, e, r, s)，期望有效",
    "struct Verify { const char* name; const char* qx; const char* qy; const char* e; const char* r; const char* s; };",
    "// SIGN：指定 k，r/s 为 python 大整数公式结果",
    "struct Sign { const char* name; const char* d; const char* qx; const char* qy;",
    "              const char* k; const char* e; const char* r; const char* s; };",
    "// POINT_CHECK：on_curve 为 cryptography 判定结果",
    "struct Point { const char* name; const char* x; const char* y; bool on_curve; };",
    "",
]


def emit(decl, rows, fmt):
    lines.append(decl + " = {")
    for row in rows:
        lines.append("    {" + ", ".join(fmt(v) for v in row) + "},")
    lines.append("};")
    lines.append("")


emit("inline constexpr CavpCdh kCavpCdh[]", cavp_rows,
     lambda v: str(v) if isinstance(v, int) else c_str(v))
emit("inline constexpr Rfc6979 kRfc6979[]", rfc_rows, c_str)
emit("inline constexpr Pubkey kPubkey[]", pub_rows, c_str)
emit("inline constexpr Ecdh kEcdh[]", ecdh_rows, c_str)
emit("inline constexpr Verify kVerify[]", verify_rows, c_str)
emit("inline constexpr Sign kSign[]", sign_rows, c_str)
lines.append("inline constexpr Point kPoint[] = {")
for name, x, y, want in point_rows:
    lines.append(f"    {{{c_str(name)}, {c_str(x)}, {c_str(y)}, {'true' if want else 'false'}}},")
lines.append("};")
lines.append("")
lines.append("}  // namespace ecc_vec")
lines.append("")
lines.append("#endif // ECC_P256_VECTORS_H")

out = os.path.join(HERE, "ecc_p256_vectors.h")
with open(out, "w", encoding="utf-8") as f:
    f.write("\n".join(lines) + "\n")
print(f"wrote {out}: CAVP {len(cavp_rows)}, RFC {len(rfc_rows)}, PUBKEY {len(pub_rows)}, "
      f"ECDH {len(ecdh_rows)}, VERIFY {len(verify_rows)}, SIGN {len(sign_rows)}, POINT {len(point_rows)}")
