#include "p256_arith.h"

#include <cstring>
#include <stdexcept>

namespace p256 {
namespace {

constexpr const char* kPHex = "FFFFFFFF00000001000000000000000000000000FFFFFFFFFFFFFFFFFFFFFFFF";
constexpr const char* kNHex = "FFFFFFFF00000000FFFFFFFFFFFFFFFFBCE6FAADA7179E84F3B9CAC2FC632551";
constexpr const char* kBHex = "5AC635D8AA3A93E7B3EBBD55769886BC651D06B0CC53B0F63BCE3C3E27D2604B";
constexpr const char* kGxHex = "6B17D1F2E12C4247F8BCE6E563A440F277037D812DEB33A0F4A13945D898C296";
constexpr const char* kGyHex = "4FE342E2FE1A7F9B8EE7EB4A7C0F9E162BCE33576B315ECECBB6406837BF51F5";

int hex_digit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    throw std::invalid_argument("p256: bad hex digit");
}

// 带进位加法：返回 a + b 的低 256 位，carry 为最高进位
U256 add_with_carry(const U256& a, const U256& b, uint32_t& carry) {
    U256 r;
    uint64_t c = 0;
    for (size_t i = 0; i < 8; i++) {
        c += uint64_t(a.w[i]) + b.w[i];
        r.w[i] = uint32_t(c);
        c >>= 32;
    }
    carry = uint32_t(c);
    return r;
}

// 带借位减法：返回 a - b 的低 256 位，borrow 为最高借位
U256 sub_with_borrow(const U256& a, const U256& b, uint32_t& borrow) {
    U256 r;
    uint32_t bw = 0;
    for (size_t i = 0; i < 8; i++) {
        const uint64_t rhs = uint64_t(b.w[i]) + bw;
        bw = uint64_t(a.w[i]) < rhs ? 1 : 0;
        r.w[i] = uint32_t(uint64_t(a.w[i]) - rhs);
    }
    borrow = bw;
    return r;
}

U256 one() {
    U256 r;
    r.w[0] = 1;
    return r;
}

// Jacobian 坐标点，Z = 0 表示无穷远点
struct Jac {
    U256 X, Y, Z;
};

bool jac_is_inf(const Jac& p) { return is_zero(p.Z); }

Jac to_jac(const Affine& a) {
    if (a.infinity) return Jac{};
    return Jac{a.x, a.y, one()};
}

Affine to_affine(const Jac& p) {
    Affine a;
    if (jac_is_inf(p)) {
        a.infinity = true;
        return a;
    }
    const Modulus& F = field_p();
    const U256 zi = F.inv(p.Z);
    const U256 zi2 = F.sqr(zi);
    const U256 zi3 = F.mul(zi2, zi);
    a.x = F.mul(p.X, zi2);
    a.y = F.mul(p.Y, zi3);
    return a;
}

// a = -3 的 Jacobian 倍点（dbl-2001-b）
Jac jac_double(const Jac& p) {
    if (jac_is_inf(p)) return p;
    const Modulus& F = field_p();
    const U256 delta = F.sqr(p.Z);
    const U256 gamma = F.sqr(p.Y);
    const U256 beta = F.mul(p.X, gamma);
    U256 alpha = F.mul(F.sub(p.X, delta), F.add(p.X, delta));
    alpha = F.add(F.add(alpha, alpha), alpha);                 // 3 (X - δ)(X + δ)
    U256 beta4 = F.add(beta, beta);
    beta4 = F.add(beta4, beta4);                               // 4β
    U256 beta8 = F.add(beta4, beta4);                          // 8β
    Jac r;
    r.X = F.sub(F.sqr(alpha), beta8);
    r.Z = F.sub(F.sub(F.sqr(F.add(p.Y, p.Z)), gamma), delta);
    U256 gamma8 = F.sqr(gamma);
    gamma8 = F.add(gamma8, gamma8);
    gamma8 = F.add(gamma8, gamma8);
    gamma8 = F.add(gamma8, gamma8);                            // 8γ²
    r.Y = F.sub(F.mul(alpha, F.sub(beta4, r.X)), gamma8);
    return r;
}

// 通用 Jacobian 点加（add-2007-bl 变体）
Jac jac_add(const Jac& p, const Jac& q) {
    if (jac_is_inf(p)) return q;
    if (jac_is_inf(q)) return p;
    const Modulus& F = field_p();
    const U256 z1z1 = F.sqr(p.Z);
    const U256 z2z2 = F.sqr(q.Z);
    const U256 u1 = F.mul(p.X, z2z2);
    const U256 u2 = F.mul(q.X, z1z1);
    const U256 s1 = F.mul(F.mul(p.Y, q.Z), z2z2);
    const U256 s2 = F.mul(F.mul(q.Y, p.Z), z1z1);
    const U256 h = F.sub(u2, u1);
    const U256 rr = F.sub(s2, s1);
    if (is_zero(h)) {
        if (is_zero(rr)) return jac_double(p);   // P == Q
        return Jac{};                            // P == -Q
    }
    const U256 hh = F.sqr(h);
    const U256 hhh = F.mul(h, hh);
    const U256 v = F.mul(u1, hh);
    Jac r;
    r.X = F.sub(F.sub(F.sqr(rr), hhh), F.add(v, v));
    r.Y = F.sub(F.mul(rr, F.sub(v, r.X)), F.mul(s1, hhh));
    r.Z = F.mul(F.mul(p.Z, q.Z), h);
    return r;
}

}  // namespace

U256 from_be(const uint8_t* bytes) {
    U256 r;
    for (size_t i = 0; i < 8; i++) {
        const size_t o = 28 - 4 * i;
        r.w[i] = (uint32_t(bytes[o]) << 24) | (uint32_t(bytes[o + 1]) << 16) |
                 (uint32_t(bytes[o + 2]) << 8) | uint32_t(bytes[o + 3]);
    }
    return r;
}

void to_be(const U256& a, uint8_t* out) {
    for (size_t i = 0; i < 8; i++) {
        const size_t o = 28 - 4 * i;
        out[o] = uint8_t(a.w[i] >> 24);
        out[o + 1] = uint8_t(a.w[i] >> 16);
        out[o + 2] = uint8_t(a.w[i] >> 8);
        out[o + 3] = uint8_t(a.w[i]);
    }
}

U256 from_hex(const char* hex) {
    if (std::strlen(hex) != 64) throw std::invalid_argument("p256: hex must be 64 digits");
    uint8_t bytes[32];
    for (size_t i = 0; i < 32; i++) bytes[i] = uint8_t(hex_digit(hex[2 * i]) * 16 + hex_digit(hex[2 * i + 1]));
    return from_be(bytes);
}

bool is_zero(const U256& a) {
    for (uint32_t x : a.w)
        if (x) return false;
    return true;
}

int compare(const U256& a, const U256& b) {
    for (size_t i = 8; i-- > 0;) {
        if (a.w[i] != b.w[i]) return a.w[i] < b.w[i] ? -1 : 1;
    }
    return 0;
}

Modulus::Modulus(const U256& m) : m_(m) {}

// 逐位移位减法：r = 2r + bit，若 r >= m 则减 m。输入任意长度，逐位从高到低处理
U256 Modulus::reduce(const uint32_t* t, size_t limbs) const {
    U256 r;
    for (size_t bit = limbs * 32; bit-- > 0;) {
        const uint32_t b = (t[bit / 32] >> (bit % 32)) & 1u;
        const uint32_t top = r.w[7] >> 31;
        for (size_t j = 7; j > 0; j--) r.w[j] = (r.w[j] << 1) | (r.w[j - 1] >> 31);
        r.w[0] = (r.w[0] << 1) | b;
        if (top || compare(r, m_) >= 0) {
            uint32_t bw = 0;
            r = sub_with_borrow(r, m_, bw);   // 真值 2^256·top + r 减 m 后低 256 位即为结果
        }
    }
    return r;
}

U256 Modulus::add(const U256& a, const U256& b) const {
    uint32_t carry = 0;
    U256 s = add_with_carry(a, b, carry);
    if (carry || compare(s, m_) >= 0) {
        uint32_t bw = 0;
        s = sub_with_borrow(s, m_, bw);
    }
    return s;
}

U256 Modulus::sub(const U256& a, const U256& b) const {
    uint32_t bw = 0;
    U256 d = sub_with_borrow(a, b, bw);
    if (bw) {
        uint32_t c = 0;
        d = add_with_carry(d, m_, c);
    }
    return d;
}

U256 Modulus::mul(const U256& a, const U256& b) const {
    uint32_t t[16] = {0};
    for (size_t i = 0; i < 8; i++) {
        uint64_t carry = 0;
        for (size_t j = 0; j < 8; j++) {
            const uint64_t cur = uint64_t(t[i + j]) + uint64_t(a.w[i]) * b.w[j] + carry;
            t[i + j] = uint32_t(cur);
            carry = cur >> 32;
        }
        t[i + 8] = uint32_t(carry);
    }
    return reduce(t, 16);
}

U256 Modulus::pow(const U256& a, const U256& e) const {
    U256 result = one();
    for (size_t i = 256; i-- > 0;) {
        result = sqr(result);
        if ((e.w[i / 32] >> (i % 32)) & 1u) result = mul(result, a);
    }
    return result;
}

U256 Modulus::inv(const U256& a) const {
    U256 two;
    two.w[0] = 2;
    uint32_t bw = 0;
    const U256 e = sub_with_borrow(m_, two, bw);   // m - 2
    return pow(a, e);
}

const Modulus& field_p() {
    static const Modulus p(from_hex(kPHex));
    return p;
}

const Modulus& order_n() {
    static const Modulus n(from_hex(kNHex));
    return n;
}

const Affine& generator() {
    static const Affine g{from_hex(kGxHex), from_hex(kGyHex), false};
    return g;
}

bool is_valid_point(const U256& x, const U256& y) {
    const Modulus& F = field_p();
    if (compare(x, F.value()) >= 0 || compare(y, F.value()) >= 0) return false;
    if (is_zero(x) && is_zero(y)) return false;          // 无穷远点的编码
    const U256 lhs = F.sqr(y);
    const U256 x3 = F.mul(F.sqr(x), x);
    const U256 three_x = F.add(F.add(x, x), x);
    const U256 rhs = F.add(F.sub(x3, three_x), from_hex(kBHex));
    return compare(lhs, rhs) == 0;
}

Affine scalar_mul(const U256& k, const Affine& pt) {
    const Jac base = to_jac(pt);
    Jac r{};
    for (size_t i = 256; i-- > 0;) {
        r = jac_double(r);
        if ((k.w[i / 32] >> (i % 32)) & 1u) r = jac_add(r, base);
    }
    return to_affine(r);
}

Affine scalar_mul_base(const U256& k) { return scalar_mul(k, generator()); }

Affine point_add(const Affine& a, const Affine& b) { return to_affine(jac_add(to_jac(a), to_jac(b))); }

}  // namespace p256
