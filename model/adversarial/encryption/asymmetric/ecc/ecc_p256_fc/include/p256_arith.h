#ifndef P256_ARITH_H
#define P256_ARITH_H

// ============================================================
// NIST P-256（secp256r1）大整数与椭圆曲线运算，仅依赖 C++17 标准库
//   - 大整数：8 个 32 位 limb，w[0] 为最低有效字；与外部交互使用 32 字节大端
//   - 模运算：模 p（素域）与模 n（群阶）的加、减、乘、移位减法约减、费马求逆
//   - 点运算：Jacobian 坐标 (X:Y:Z)，x = X/Z^2，y = Y/Z^3，a = -3 的倍点与点加，二进制标量乘
//   - 注意：本实现不是常数时间实现，也不做侧信道防护，仅用于功能建模
// ============================================================

#include <array>
#include <cstddef>
#include <cstdint>

namespace p256 {

struct U256 {
    std::array<uint32_t, 8> w{};
};

U256 from_be(const uint8_t* bytes);        // 32 字节大端 -> U256
void to_be(const U256& a, uint8_t* out);   // U256 -> 32 字节大端
U256 from_hex(const char* hex);            // 64 个十六进制字符
bool is_zero(const U256& a);
int compare(const U256& a, const U256& b); // -1 / 0 / 1

// 素数模数，提供加、减、乘、约减与求逆（p 与 n 各一个实例）
class Modulus {
public:
    explicit Modulus(const U256& m);
    const U256& value() const { return m_; }
    // 任意长度整数（limbs 个 32 位字）对 m 取模，移位减法实现
    U256 reduce(const uint32_t* t, size_t limbs) const;
    U256 reduce_small(const U256& a) const { return reduce(a.w.data(), 8); }
    U256 add(const U256& a, const U256& b) const;   // a, b 均小于 m
    U256 sub(const U256& a, const U256& b) const;   // a, b 均小于 m
    U256 mul(const U256& a, const U256& b) const;   // a, b 均小于 m
    U256 sqr(const U256& a) const { return mul(a, a); }
    U256 pow(const U256& a, const U256& e) const;   // a^e mod m
    U256 inv(const U256& a) const;                  // 费马小定理 a^(m-2)，要求 m 为素数且 a != 0
private:
    U256 m_;
};

const Modulus& field_p();   // P-256 素域 p
const Modulus& order_n();   // P-256 群阶 n

// 仿射点；无穷远点 infinity = true。对外编码中无穷远点记为 (0, 0)
struct Affine {
    U256 x;
    U256 y;
    bool infinity = false;
};

const Affine& generator();                             // 基点 G
bool is_valid_point(const U256& x, const U256& y);     // 坐标 < p、非 (0,0)、满足 y^2 = x^3 - 3x + b
Affine scalar_mul(const U256& k, const Affine& pt);    // k·P
Affine scalar_mul_base(const U256& k);                 // k·G
Affine point_add(const Affine& a, const Affine& b);    // P1 + P2

}  // namespace p256

#endif // P256_ARITH_H
